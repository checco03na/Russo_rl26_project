#!/usr/bin/env python3
import math
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, Float64
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class BaseWireDriverNode(Node):
    def __init__(self):
        super().__init__('base_wire_driver_node')
        self.declare_parameter('travel_target', 2.42)
        self.declare_parameter('enable_vision_autostop', True)
        self.declare_parameter('min_travel_autostop', 1.0)
        self.declare_parameter('wire_lost_stop_sec', 1.8)
        self.declare_parameter('enable_adaptive_speed', True)

        self.active = False
        self.base_speed = 0.08
        self.avoid_obstacles = True
        self.start_x = None
        self.cur_x = 0.0
        self.cur_y = 0.0
        self.cur_yaw = 0.0

        self.min_front = 10.0
        self.min_left = 10.0
        self.min_right = 10.0

        # Bidirectional cooperation feedback from iiwa arm & wrist vision
        self.arm_err = 0.0
        self.wire_slope = 0.0
        self.last_wire_seen_sim = None

        self.create_subscription(Bool, '/base_wire_driver/active', self.active_cb, 10)
        self.create_subscription(Float64, '/base_wire_driver/speed', self.speed_cb, 10)
        self.create_subscription(Bool, '/base_wire_driver/avoid_obstacles', self.avoid_cb, 10)
        self.create_subscription(LaserScan, '/lidar', self.scan_cb, 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 20)
        self.create_subscription(Float64, '/wire_follow/tracking_error', self.arm_err_cb, 20)
        self.create_subscription(Float64, '/wire_vision/wire_slope', self.wire_slope_cb, 10)
        self.create_subscription(Bool, '/wire_vision/wire_visible', self.wire_visible_cb, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.done_pub = self.create_publisher(Bool, '/base_wire_driver/done', 10)
        self.timer = self.create_timer(0.05, self.loop)
        self.get_logger().info(
            'BaseWireDriverNode ready (LiDAR avoidance + bidirectional arm/wire adaptive speed + vision auto-stop).'
        )

    def sim_now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def active_cb(self, msg: Bool):
        if msg.data and not self.active:
            self.start_x = self.cur_x
            self.arm_err = 0.0
            self.wire_slope = 0.0
            self.last_wire_seen_sim = self.sim_now_sec()
            self.get_logger().info(
                f'BaseWireDriver ACTIVATED at odom=({self.cur_x:.3f}, {self.cur_y:.3f}, yaw={self.cur_yaw:.3f})'
            )
        elif not msg.data and self.active:
            self.cmd_pub.publish(Twist())
        self.active = msg.data

    def speed_cb(self, msg: Float64):
        if msg.data > 0.01:
            self.base_speed = min(0.25, float(msg.data))

    def avoid_cb(self, msg: Bool):
        self.avoid_obstacles = msg.data

    def arm_err_cb(self, msg: Float64):
        # Mild EMA smoothing on 50 Hz arm YZ tracking error
        self.arm_err = 0.6 * self.arm_err + 0.4 * max(0.0, float(msg.data))

    def wire_slope_cb(self, msg: Float64):
        self.wire_slope = 0.6 * self.wire_slope + 0.4 * max(0.0, float(msg.data))

    def wire_visible_cb(self, msg: Bool):
        if msg.data:
            self.last_wire_seen_sim = self.sim_now_sec()

    def odom_cb(self, msg: Odometry):
        self.cur_x = msg.pose.pose.position.x
        self.cur_y = msg.pose.pose.position.y
        self.cur_yaw = yaw_from_quat(msg.pose.pose.orientation)

    def scan_cb(self, msg: LaserScan):
        mf, ml, mr = 10.0, 10.0, 10.0
        ang = msg.angle_min
        min_valid = max(0.22, msg.range_min)
        for r in msg.ranges:
            if math.isfinite(r) and min_valid < r < msg.range_max:
                a_deg = math.degrees(math.atan2(math.sin(ang), math.cos(ang)))
                if -20.0 <= a_deg <= 20.0:
                    mf = min(mf, r)
                elif 20.0 < a_deg <= 80.0:
                    ml = min(ml, r)
                elif -80.0 <= a_deg < -20.0:
                    mr = min(mr, r)
            ang += msg.angle_increment
        self.min_front, self.min_left, self.min_right = mf, ml, mr

    def _finish_course(self, reason: str, traveled: float):
        self.cmd_pub.publish(Twist())
        self.active = False
        done_msg = Bool()
        done_msg.data = True
        self.done_pub.publish(done_msg)
        self.get_logger().info(f'BaseWireDriver finished ({reason})! traveled={traveled:.3f}m')

    def loop(self):
        if not self.active:
            return
        if self.start_x is None:
            self.start_x = self.cur_x

        travel_target = float(self.get_parameter('travel_target').value)
        traveled = self.cur_x - self.start_x
        if traveled >= travel_target:
            self._finish_course('travel_target reached', traveled)
            return

        if bool(self.get_parameter('enable_vision_autostop').value):
            min_tr = float(self.get_parameter('min_travel_autostop').value)
            lost_sec = float(self.get_parameter('wire_lost_stop_sec').value)
            if (
                traveled >= min_tr
                and self.last_wire_seen_sim is not None
                and (self.sim_now_sec() - self.last_wire_seen_sim) >= lost_sec
            ):
                self._finish_course('end of yellow wire detected by vision', traveled)
                return

        tw = Twist()
        tw.linear.x = self.base_speed

        # Desired lateral offset: 0 by default, shifted smoothly away from nearby obstacles
        y_ref = 0.0
        if self.avoid_obstacles:
            if self.min_front < 0.55:
                tw.linear.x = self.base_speed * 0.55
                y_ref = 0.14 if self.min_left > self.min_right else -0.14
            elif self.min_left < 0.43 and self.min_left < self.min_right:
                y_ref = -0.14 * (0.43 - self.min_left) / 0.21
            elif self.min_right < 0.43:
                y_ref = 0.14 * (0.43 - self.min_right) / 0.21

        y_ref = max(-0.13, min(0.13, y_ref))
        yaw_des = max(-0.20, min(0.20, 1.8 * (y_ref - self.cur_y)))
        ang_z = 2.0 * (yaw_des - self.cur_yaw)
        tw.angular.z = max(-0.22, min(0.22, ang_z))

        # Bidirectional adaptive speed scaling (safety brake only on large arm error or extreme bends)
        turn_scale = max(0.55, 1.0 - 1.8 * abs(tw.angular.z)) if abs(tw.angular.z) > 0.06 else 1.0
        coop_scale = 1.0
        if bool(self.get_parameter('enable_adaptive_speed').value):
            err_scale = max(0.85, 1.0 - (self.arm_err - 0.028) / 0.05) if self.arm_err > 0.028 else 1.0
            slope_scale = max(0.85, 1.0 - 0.25 * (self.wire_slope - 0.90)) if self.wire_slope > 0.90 else 1.0
            coop_scale = min(err_scale, slope_scale)
        tw.linear.x *= turn_scale * coop_scale
        tw.angular.z *= coop_scale

        self.cmd_pub.publish(tw)


def main(args=None):
    rclpy.init(args=args)
    node = BaseWireDriverNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
