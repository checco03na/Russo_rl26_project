#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, ActionClient, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from std_msgs.msg import Bool, Float64
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from wire_loop_interfaces.action import VisualDock, WireFollow, ExecuteWireMission


class MissionOrchestratorNode(Node):
    def __init__(self):
        super().__init__('mission_orchestrator_node')
        self.cb_group = ReentrantCallbackGroup()
        self.base_done = False
        self.arm_threaded = False

        self.pub_base_active = self.create_publisher(Bool, '/base_wire_driver/active', 10)
        self.pub_base_speed = self.create_publisher(Float64, '/base_wire_driver/speed', 10)
        self.pub_base_avoid = self.create_publisher(Bool, '/base_wire_driver/avoid_obstacles', 10)
        self.create_subscription(Bool, '/base_wire_driver/done', self.base_done_cb, 10, callback_group=self.cb_group)
        self.create_subscription(Bool, '/wire_follow/threaded', self.threaded_cb, 10, callback_group=self.cb_group)

        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=self.cb_group)
        self.dock_client = ActionClient(self, VisualDock, 'visual_dock', callback_group=self.cb_group)
        self.wire_client = ActionClient(self, WireFollow, 'wire_follow', callback_group=self.cb_group)

        self._as = ActionServer(
            self, ExecuteWireMission, 'execute_wire_mission',
            execute_callback=self.execute_cb,
            goal_callback=self.goal_cb,
            cancel_callback=self.cancel_cb,
            callback_group=self.cb_group,
        )
        self.get_logger().info('MissionOrchestratorNode ready (action: /execute_wire_mission).')

    def base_done_cb(self, msg: Bool):
        if msg.data:
            self.base_done = True

    def threaded_cb(self, msg: Bool):
        if msg.data:
            self.arm_threaded = True

    def goal_cb(self, goal_request):
        return GoalResponse.ACCEPT

    def cancel_cb(self, goal_handle):
        return CancelResponse.ACCEPT

    def wait_future(self, fut, timeout_sec=60.0, goal_handle=None, sub_gh=None):
        t0 = time.monotonic()
        while rclpy.ok() and not fut.done():
            if goal_handle is not None and goal_handle.is_cancel_requested:
                if sub_gh is not None:
                    sub_gh.cancel_goal_async()
                return None
            if time.monotonic() - t0 > timeout_sec:
                return None
            time.sleep(0.05)
        return fut.result() if fut.done() else None

    def sim_now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_base(self, active: bool, speed: float = 0.08, avoid: bool = True):
        s = Float64()
        s.data = float(speed)
        self.pub_base_speed.publish(s)
        av = Bool()
        av.data = bool(avoid)
        self.pub_base_avoid.publish(av)
        ac = Bool()
        ac.data = bool(active)
        self.pub_base_active.publish(ac)

    def execute_cb(self, goal_handle):
        req = goal_handle.request
        base_speed = req.base_speed if req.base_speed > 0.01 else 0.08
        avoid = req.enable_obstacle_avoidance

        fb = ExecuteWireMission.Feedback()
        res = ExecuteWireMission.Result()

        def handle_cancel(sub_gh=None):
            self.set_base(False, base_speed, avoid)
            if sub_gh is not None:
                sub_gh.cancel_goal_async()
            res.completed = False
            res.total_contacts = 0
            goal_handle.canceled()
            self.get_logger().warn('Mission CANCELED by client.')
            return res

        # Phase 1: Nav2 NavigateToPose to approach point (-0.55, 0.0, yaw=0) where cyan dock_cue is clearly visible
        fb.current_phase = 'NAVIGATE_TO_START'
        fb.progress = 0.1
        goal_handle.publish_feedback(fb)
        self.get_logger().info('Phase 1: Navigating via Nav2 to approach zone (-0.55, 0.0)...')

        if self.nav_client.wait_for_server(timeout_sec=25.0):
            if goal_handle.is_cancel_requested:
                return handle_cancel()
            nav_goal = NavigateToPose.Goal()
            nav_goal.pose = PoseStamped()
            nav_goal.pose.header.frame_id = 'map'
            nav_goal.pose.header.stamp = self.get_clock().now().to_msg()
            nav_goal.pose.pose.position.x = -0.55
            nav_goal.pose.pose.position.y = 0.0
            nav_goal.pose.pose.orientation.w = 1.0

            gh = self.wait_future(self.nav_client.send_goal_async(nav_goal), 10.0, goal_handle)
            if goal_handle.is_cancel_requested:
                return handle_cancel(gh)
            if gh and gh.accepted:
                nav_res = self.wait_future(gh.get_result_async(), 90.0, goal_handle, gh)
                if goal_handle.is_cancel_requested:
                    return handle_cancel(gh)
                self.get_logger().info(f'Phase 1 complete (status={nav_res.status if nav_res else "timeout"}).')
            else:
                self.get_logger().warn('Nav2 goal rejected or timed out, proceeding to VisualDock.')
        else:
            self.get_logger().warn('Nav2 server not available, proceeding directly to VisualDock.')

        if goal_handle.is_cancel_requested:
            return handle_cancel()

        # Phase 2: VisualDock to align precisely at (-0.20, 0.0, yaw=0) so ring (x_des=0.68) starts at x=0.46m
        fb.current_phase = 'VISUAL_DOCK'
        fb.progress = 0.35
        goal_handle.publish_feedback(fb)
        self.get_logger().info('Phase 2: Visual Docking to start_station cyan cue...')

        if self.dock_client.wait_for_server(timeout_sec=10.0):
            dock_goal = VisualDock.Goal()
            dock_goal.target_color = 'cyan'
            dock_goal.target_distance = 0.70
            d_gh = self.wait_future(self.dock_client.send_goal_async(dock_goal), 10.0, goal_handle)
            if goal_handle.is_cancel_requested:
                return handle_cancel(d_gh)
            if d_gh and d_gh.accepted:
                d_res = self.wait_future(d_gh.get_result_async(), 120.0, goal_handle, d_gh)
                if goal_handle.is_cancel_requested:
                    return handle_cancel(d_gh)
                aligned = bool(d_res and d_res.result and d_res.result.aligned)
                self.get_logger().info(f'Phase 2 complete (aligned={aligned}).')
                if not aligned:
                    self.get_logger().error('VisualDock failed to align; aborting mission.')
                    res.completed = False
                    res.total_contacts = 0
                    goal_handle.abort()
                    return res

        if goal_handle.is_cancel_requested:
            return handle_cancel()

        # Phase 3: Arm threads wire FIRST, then cooperative traversal (iiwa Effort + BaseWireDriver)
        fb.current_phase = 'COOPERATIVE_WIRE_FOLLOW'
        fb.progress = 0.55
        goal_handle.publish_feedback(fb)
        self.get_logger().info('Phase 3: Positioning iiwa ring at wire start, then cooperative traversal...')

        self.base_done = False
        self.arm_threaded = False
        total_contacts = 0

        expected_sim_dur = max(35.0, (2.35 / base_speed) * 1.8)
        w_gh = None
        w_res_fut = None
        if self.wire_client.wait_for_server(timeout_sec=10.0):
            w_goal = WireFollow.Goal()
            w_goal.thread_first = True
            w_goal.duration_sec = float(expected_sim_dur)
            w_gh = self.wait_future(self.wire_client.send_goal_async(w_goal), 10.0, goal_handle)
            if goal_handle.is_cancel_requested:
                return handle_cancel(w_gh)
            if w_gh and w_gh.accepted:
                w_res_fut = w_gh.get_result_async()
                # Wait up to 8s sim time (or 45s wall) for arm to position ring cleanly at wire start tip
                t_sim0 = self.sim_now_sec()
                t_wall0 = time.monotonic()
                while rclpy.ok() and not self.arm_threaded:
                    if goal_handle.is_cancel_requested:
                        return handle_cancel(w_gh)
                    if (self.sim_now_sec() - t_sim0) >= 8.0 or (time.monotonic() - t_wall0) >= 45.0:
                        break
                    time.sleep(0.05)
                self.get_logger().info(f'Arm ready (threaded={self.arm_threaded}); activating BaseWireDriver!')

        self.set_base(True, base_speed, avoid)

        # Wait for base to complete the wire course (WireFollow also finishes upon /base_wire_driver/done)
        t_sim0 = self.sim_now_sec()
        t_wall0 = time.monotonic()
        max_wall_wait = max(120.0, expected_sim_dur * 4.0)
        while rclpy.ok() and not self.base_done:
            if goal_handle.is_cancel_requested:
                return handle_cancel(w_gh)
            if (self.sim_now_sec() - t_sim0) >= (expected_sim_dur + 10.0):
                break
            if (time.monotonic() - t_wall0) >= max_wall_wait:
                break
            if w_res_fut is not None and w_res_fut.done():
                break
            time.sleep(0.1)

        self.set_base(False, base_speed, avoid)

        if w_res_fut is not None:
            w_res = self.wait_future(w_res_fut, 15.0)
            if w_res and w_res.result:
                total_contacts = int(w_res.result.contact_count)

        fb.current_phase = 'COMPLETE'
        fb.progress = 1.0
        goal_handle.publish_feedback(fb)

        res.completed = bool(self.base_done)
        res.total_contacts = total_contacts
        if res.completed:
            goal_handle.succeed()
            self.get_logger().info(f'Mission COMPLETE! total_contacts={total_contacts}')
        else:
            goal_handle.abort()
            self.get_logger().error(f'Mission INCOMPLETE (base did not reach end). total_contacts={total_contacts}')
        return res


def main(args=None):
    rclpy.init(args=args)
    node = MissionOrchestratorNode()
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
