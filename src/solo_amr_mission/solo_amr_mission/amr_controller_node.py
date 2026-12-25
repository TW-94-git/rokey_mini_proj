"""ROS 2 AMR Controller Node: executes Undock, Nav2, Step-Search, Follow (+0.5s watchdog), and Dock."""

from typing import Optional, Tuple

from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String
from vision_msgs.msg import Detection3DArray

from solo_amr_mission.follow_controller import StepSearchController, compute_follow_cmd
from solo_amr_mission.state_machine import MissionState

try:
    from irobot_create_msgs.action import Dock as CreateDock
    from irobot_create_msgs.action import Undock as CreateUndock
    from irobot_create_msgs.msg import AudioNote, AudioNoteVector

    HAS_IROBOT_MSGS = True
except ImportError:
    CreateDock = None
    CreateUndock = None
    AudioNote = None
    AudioNoteVector = None
    HAS_IROBOT_MSGS = False


class AmrControllerNode(Node):
    """Translates /mission/state into Nav2 goals, Dock/Undock actions, and cmd_vel_nav."""

    def __init__(self) -> None:
        super().__init__('amr_controller_node')

        self.declare_parameter('robot_namespace', '/robot4')
        self.declare_parameter('sim_mode', False)
        self.declare_parameter('desired_distance_m', 0.80)
        self.declare_parameter('target_lost_stop_sec', 0.50)
        self.declare_parameter('step_angle_deg', 30.0)
        self.declare_parameter('spin_speed_rad_s', 0.60)
        self.declare_parameter('observe_sec', 0.80)

        ns = str(self.get_parameter('robot_namespace').value).strip().rstrip('/')
        if ns and not ns.startswith('/'):
            ns = '/' + ns
        self.ns = ns
        self.sim_mode = bool(self.get_parameter('sim_mode').value) or (not HAS_IROBOT_MSGS)

        self.desired_distance_m = float(self.get_parameter('desired_distance_m').value)
        self.target_lost_stop_sec = float(self.get_parameter('target_lost_stop_sec').value)
        self.search_ctrl = StepSearchController(
            step_angle_deg=float(self.get_parameter('step_angle_deg').value),
            spin_speed_rad_s=float(self.get_parameter('spin_speed_rad_s').value),
            observe_sec=float(self.get_parameter('observe_sec').value),
        )

        self.state: MissionState = MissionState.WAIT_WEBCAM
        self.latest_goal: Optional[PoseStamped] = None
        self._goal_dispatched_for_state: bool = False
        self.last_target_xyz: Optional[Tuple[float, float, float]] = None
        self.last_target_time_sec: Optional[float] = None
        self._active_nav_goal_handle = None
        self._pending_return_nav = False

        self.pub_cmd = self.create_publisher(TwistStamped, f'{self.ns}/cmd_vel_nav', 10)
        self.pub_result = self.create_publisher(String, '/mission/action_result', 10)
        self.pub_sim_dock = self.create_publisher(String, '/sim/dock_cmd', 10)
        self.pub_sim_nav = self.create_publisher(PoseStamped, '/sim/nav_goal', 10)

        if HAS_IROBOT_MSGS and not self.sim_mode:
            self.pub_audio = self.create_publisher(AudioNoteVector, f'{self.ns}/cmd_audio', 10)
            self.undock_client = ActionClient(self, CreateUndock, f'{self.ns}/undock')
            self.dock_client = ActionClient(self, CreateDock, f'{self.ns}/dock')
        else:
            self.pub_audio = None
            self.undock_client = None
            self.dock_client = None

        self.nav_client = ActionClient(self, NavigateToPose, f'{self.ns}/navigate_to_pose')

        self.create_subscription(String, '/mission/state', self._on_state, 10)
        self.create_subscription(PoseStamped, '/mission/goal', self._on_goal, 10)
        self.create_subscription(Detection3DArray, '/rc_car/detection_3d', self._on_det_3d, 10)
        self.create_subscription(String, '/sim/nav_status', self._on_sim_nav_status, 10)
        self.create_subscription(String, '/sim/dock_status', self._on_sim_dock_status, 10)

        self.control_dt = 0.05  # 20 Hz (> 10 Hz requirement)
        self.create_timer(self.control_dt, self._on_control_loop)
        self.get_logger().info(
            f'amr_controller_node ready (ns={self.ns}, sim_mode={self.sim_mode})'
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _emit_result(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.pub_result.publish(msg)

    def _publish_cmd_vel(self, linear_x: float, angular_z: float) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = max(0.0, float(linear_x))  # No reverse safety constraint
        msg.twist.angular.z = float(angular_z)
        self.pub_cmd.publish(msg)

    def _play_beep(self) -> None:
        if self.pub_audio is None or AudioNote is None or AudioNoteVector is None:
            return
        vec = AudioNoteVector()
        vec.append = False
        note = AudioNote()
        note.frequency = 880
        note.max_runtime.nanosec = 250_000_000
        vec.notes.append(note)
        self.pub_audio.publish(vec)

    def _on_state(self, msg: String) -> None:
        try:
            new_state = MissionState(msg.data.strip())
        except ValueError:
            return
        if new_state == self.state:
            return

        self.state = new_state
        self._goal_dispatched_for_state = False
        self.get_logger().info(f'Controller handling state: {self.state.value}')

        if self.state == MissionState.UNDOCK:
            self.latest_goal = None
            self._play_beep()
            self._start_undock()
        elif self.state == MissionState.NAV_TO_GOAL:
            if self.latest_goal is not None:
                self._goal_dispatched_for_state = True
                self._send_nav_goal(self.latest_goal)
        elif self.state == MissionState.SEARCH:
            self.latest_goal = None
            self.search_ctrl.reset()
            self._publish_cmd_vel(0.0, 0.0)
        elif self.state == MissionState.FOLLOW:
            self.latest_goal = None
            self._publish_cmd_vel(0.0, 0.0)
        elif self.state == MissionState.RETURN_AND_DOCK:
            self._publish_cmd_vel(0.0, 0.0)
            self._pending_return_nav = True
            if self.latest_goal is not None:
                self._goal_dispatched_for_state = True
                self._send_nav_goal(self.latest_goal)
        elif self.state in (MissionState.WAIT_WEBCAM, MissionState.STOP):
            self.latest_goal = None
            self._publish_cmd_vel(0.0, 0.0)

    def _on_goal(self, msg: PoseStamped) -> None:
        self.latest_goal = msg
        if (
            self.state in (MissionState.NAV_TO_GOAL, MissionState.RETURN_AND_DOCK)
            and not self._goal_dispatched_for_state
        ):
            self._goal_dispatched_for_state = True
            self._send_nav_goal(msg)

    def _on_det_3d(self, msg: Detection3DArray) -> None:
        if not msg.detections:
            return
        pos = msg.detections[0].bbox.center.position
        self.last_target_xyz = (float(pos.x), float(pos.y), float(pos.z))
        self.last_target_time_sec = self._now_sec()

    def _start_undock(self) -> None:
        if self.sim_mode:
            m = String()
            m.data = 'UNDOCK'
            self.pub_sim_dock.publish(m)
            return
        if self.undock_client is not None and self.undock_client.wait_for_server(timeout_sec=2.0):
            fut = self.undock_client.send_goal_async(CreateUndock.Goal())
            fut.add_done_callback(lambda f: self._handle_action_goal(f, 'UNDOCK'))
        else:
            self._emit_result('UNDOCK_FAIL')

    def _start_dock(self) -> None:
        if self.sim_mode:
            m = String()
            m.data = 'DOCK'
            self.pub_sim_dock.publish(m)
            return
        if self.dock_client is not None and self.dock_client.wait_for_server(timeout_sec=2.0):
            fut = self.dock_client.send_goal_async(CreateDock.Goal())
            fut.add_done_callback(lambda f: self._handle_action_goal(f, 'DOCK'))
        else:
            self._emit_result('DOCK_FAIL')

    def _send_nav_goal(self, pose: PoseStamped) -> None:
        if self.sim_mode:
            self.pub_sim_nav.publish(pose)
            return
        if self.nav_client.wait_for_server(timeout_sec=2.0):
            goal = NavigateToPose.Goal()
            goal.pose = pose
            fut = self.nav_client.send_goal_async(goal)
            fut.add_done_callback(lambda f: self._handle_action_goal(f, 'NAV'))
        else:
            self._emit_result('NAV_FAIL')

    def _handle_action_goal(self, future, prefix: str) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self._emit_result(f'{prefix}_FAIL')
            return
        res_fut = goal_handle.get_result_async()
        res_fut.add_done_callback(lambda _: self._on_real_action_done(prefix))

    def _on_real_action_done(self, prefix: str) -> None:
        if prefix == 'NAV' and self.state == MissionState.RETURN_AND_DOCK and self._pending_return_nav:
            self._pending_return_nav = False
            self._start_dock()
        else:
            self._emit_result(f'{prefix}_OK')

    def _on_sim_nav_status(self, msg: String) -> None:
        status = msg.data.strip().upper()
        if self.state == MissionState.RETURN_AND_DOCK and self._pending_return_nav:
            self._pending_return_nav = False
            if status == 'NAV_OK':
                self._start_dock()
            else:
                self._emit_result('DOCK_FAIL')
        elif self.state == MissionState.NAV_TO_GOAL:
            self._emit_result(status)

    def _on_sim_dock_status(self, msg: String) -> None:
        self._emit_result(msg.data.strip().upper())

    def _on_control_loop(self) -> None:
        if self.state == MissionState.SEARCH:
            ang_z, cycle_failed = self.search_ctrl.step(self.control_dt)
            self._publish_cmd_vel(0.0, ang_z)
            if cycle_failed:
                self._emit_result('SEARCH_CYCLE_FAIL')
        elif self.state == MissionState.FOLLOW:
            now = self._now_sec()
            if (
                self.last_target_xyz is None
                or self.last_target_time_sec is None
                or (now - self.last_target_time_sec) > self.target_lost_stop_sec
            ):
                # Safety stop watchdog: zero velocity immediately if detection stream pauses >= 0.5s
                self._publish_cmd_vel(0.0, 0.0)
                return
            tx, _, tz = self.last_target_xyz
            vx, wz = compute_follow_cmd(tx, tz, desired_distance_m=self.desired_distance_m)
            self._publish_cmd_vel(vx, wz)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AmrControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
