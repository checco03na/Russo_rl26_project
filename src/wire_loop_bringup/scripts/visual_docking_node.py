#!/usr/bin/env python3
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry
from wire_loop_interfaces.action import VisualDock


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class VisualDockingNode(Node):
    def __init__(self):
        super().__init__('visual_docking_node')
        # Geometric offset from cyan dock_cue (0.48, 0.45) to wire axis (y = 0.0)
        self.declare_parameter('cue_lateral_offset', 0.45)
        self.declare_parameter('cam_x_offset', 0.091)

        self.cb_group = ReentrantCallbackGroup()
        self.has_odom = False
        self.cur_x = 0.0
        self.cur_y = 0.0
        self.cur_yaw = 0.0

        self.cue_odom_x = None
        self.cue_odom_y = None
        self.cue_samples = 0
        self.locked = False
        self.latest_cue_err_x = 0.0
        self.latest_cue_dist = 1.0

        self.create_subscription(Odometry, '/odom', self.odom_cb, 20, callback_group=self.cb_group)
        self.create_subscription(PointStamped, '/wire_vision/dock_cue', self.cue_cb, 10, callback_group=self.cb_group)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self._as = ActionServer(
            self, VisualDock, 'visual_dock',
            execute_callback=self.execute_cb,
            goal_callback=self.goal_cb,
            cancel_callback=self.cancel_cb,
            callback_group=self.cb_group,
        )
        self.get_logger().info('VisualDockingNode ready (vision-localized pose docking on /visual_dock).')

    def odom_cb(self, msg: Odometry):
        self.cur_x = msg.pose.pose.position.x
        self.cur_y = msg.pose.pose.position.y
        self.cur_yaw = yaw_from_quat(msg.pose.pose.orientation)
        self.has_odom = True

    def cue_cb(self, msg: PointStamped):
        if not self.has_odom or self.locked:
            return
        # Reject stale camera detections (older than 0.4s in sim time)
        now_ns = self.get_clock().now().nanoseconds
        msg_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if msg_ns > 0 and now_ns > 0 and abs(now_ns - msg_ns) > 400_000_000:
            return
        x_cam = msg.point.x
        y_cam = msg.point.y
        self.latest_cue_err_x = msg.point.z
        self.latest_cue_dist = math.hypot(x_cam, y_cam)

        if not (0.25 < x_cam < 2.5):
            return
        if self.cue_samples == 0:
            self.get_logger().info(
                f'First dock_cue: cam=({x_cam:.3f}, {y_cam:.3f}), odom=({self.cur_x:.3f}, {self.cur_y:.3f}, yaw={self.cur_yaw:.3f})'
            )

        cam_x_off = float(self.get_parameter('cam_x_offset').value)
        rx = x_cam + cam_x_off
        ry = y_cam

        c = math.cos(self.cur_yaw)
        s = math.sin(self.cur_yaw)
        meas_x = self.cur_x + c * rx - s * ry
        meas_y = self.cur_y + s * rx + c * ry

        if self.cue_odom_x is None:
            self.cue_odom_x = meas_x
            self.cue_odom_y = meas_y
            self.cue_samples = 1
        else:
            alpha = 0.25
            self.cue_odom_x = (1.0 - alpha) * self.cue_odom_x + alpha * meas_x
            self.cue_odom_y = (1.0 - alpha) * self.cue_odom_y + alpha * meas_y
            self.cue_samples += 1

    def goal_cb(self, goal_request):
        return GoalResponse.ACCEPT

    def cancel_cb(self, goal_handle):
        return CancelResponse.ACCEPT

    def stop_base(self):
        self.cmd_pub.publish(Twist())

    def execute_cb(self, goal_handle):
        target_dist = goal_handle.request.target_distance if goal_handle.request.target_distance > 0.1 else 0.55
        cue_lat = float(self.get_parameter('cue_lateral_offset').value)

        # Reset cue filter for fresh visual observation
        self.locked = False
        self.cue_odom_x = None
        self.cue_odom_y = None
        self.cue_samples = 0

        self.get_logger().info(f'VisualDock started: target_dist={target_dist:.2f}m, cue_lat={cue_lat:.2f}m')

        fb = VisualDock.Feedback()
        res = VisualDock.Result()
        start_sim_ns = self.get_clock().now().nanoseconds
        start_wall = time.monotonic()
        aligned_ticks = 0

        def sim_elapsed():
            now_ns = self.get_clock().now().nanoseconds
            if start_sim_ns > 0 and now_ns >= start_sim_ns:
                return (now_ns - start_sim_ns) * 1e-9
            return time.monotonic() - start_wall

        # Stage 1: Acquire cyan cue with front camera (wait 1.0s sim stationary first, then gentle scan if needed)
        while rclpy.ok() and self.cue_samples < 5:
            if goal_handle.is_cancel_requested:
                self.stop_base()
                goal_handle.canceled()
                res.aligned = False
                return res
            elapsed = sim_elapsed()
            if elapsed > 12.0 or (time.monotonic() - start_wall) > 90.0:
                self.get_logger().warn('VisualDock: timeout acquiring cyan cue.')
                break
            if self.cue_samples == 0 and elapsed > 1.0:
                tw = Twist()
                tw.angular.z = 0.20 if (elapsed < 4.0) else -0.20
                self.cmd_pub.publish(tw)
            else:
                self.stop_base()
            time.sleep(0.05)

        self.stop_base()
        if self.cue_odom_x is None:
            res.aligned = False
            res.final_err_x = 1.0
            res.final_err_dist = 1.0
            goal_handle.abort()
            return res

        self.locked = True
        self.get_logger().info(
            f'VisualDock locked cyan cue in odom: ({self.cue_odom_x:.3f}, {self.cue_odom_y:.3f}) '
            f'after {self.cue_samples} visual frames.'
        )

        # Stage 2: Closed-loop drive to docking pose (x_cue - target_dist, y_cue - cue_lat, yaw = 0.0)
        stage = 'APPROACH'
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                self.stop_base()
                goal_handle.canceled()
                res.aligned = False
                return res
            if sim_elapsed() > 35.0 or (time.monotonic() - start_wall) > 180.0:
                self.get_logger().warn('VisualDock timeout during approach.')
                break

            x_dock = self.cue_odom_x - target_dist
            y_dock = self.cue_odom_y - cue_lat
            dx = x_dock - self.cur_x
            dy = y_dock - self.cur_y
            dist_err = math.hypot(dx, dy)
            yaw_err = normalize_angle(0.0 - self.cur_yaw)

            fb.err_x = float(dy)
            fb.err_dist = float(dist_err)
            goal_handle.publish_feedback(fb)

            tw = Twist()
            if stage == 'APPROACH':
                if dist_err < 0.035:
                    stage = 'ALIGN_YAW'
                    self.stop_base()
                else:
                    heading_to_goal = math.atan2(dy, dx)
                    head_err = normalize_angle(heading_to_goal - self.cur_yaw)
                    # If target is behind us and close, reverse gently instead of spinning 180 deg
                    if abs(head_err) > 2.2 and dist_err < 0.35:
                        rev_err = normalize_angle(heading_to_goal + math.pi - self.cur_yaw)
                        tw.linear.x = -max(0.04, min(0.10, 0.35 * dist_err))
                        tw.angular.z = max(-0.45, min(0.45, 1.2 * rev_err))
                    elif abs(head_err) > 0.35:
                        tw.angular.z = max(-0.45, min(0.45, 1.2 * head_err))
                        tw.linear.x = 0.0
                    else:
                        tw.linear.x = max(0.05, min(0.16, 0.45 * dist_err))
                        tw.angular.z = max(-0.45, min(0.45, 1.4 * head_err))
                    self.cmd_pub.publish(tw)
            else:  # ALIGN_YAW
                if abs(yaw_err) < 0.04:
                    aligned_ticks += 1
                    self.stop_base()
                    if aligned_ticks >= 4:
                        res.aligned = True
                        res.final_err_x = float(dy)
                        res.final_err_dist = float(dist_err)
                        goal_handle.succeed()
                        self.get_logger().info(
                            f'VisualDock SUCCEEDED! odom=({self.cur_x:.3f}, {self.cur_y:.3f}, yaw={self.cur_yaw:.3f}), '
                            f'dock=({x_dock:.3f}, {y_dock:.3f}), dist_err={dist_err:.3f}m'
                        )
                        return res
                else:
                    aligned_ticks = 0
                    tw.angular.z = max(-0.35, min(0.35, 1.2 * yaw_err))
                    self.cmd_pub.publish(tw)

            time.sleep(0.05)

        self.stop_base()
        res.aligned = aligned_ticks >= 2
        res.final_err_x = float(fb.err_x)
        res.final_err_dist = float(fb.err_dist)
        if res.aligned:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return res


def main(args=None):
    rclpy.init(args=args)
    node = VisualDockingNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
