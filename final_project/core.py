import threading
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import BackUp, NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import Trigger


class Core(Node):

    def __init__(self):
        super().__init__(
            'core',
            allow_undeclared_parameters=True,
            automatically_declare_parameters_from_overrides=True
        )

        self.initial_pose_client = self.create_client(
            Trigger,
            '/set_initial_pose'
        )
        self.aruco_param_client = self.create_client(         # <--- 추가
            SetParameters,                                    # <--- 추가
            '/aruco_tracker/set_parameters'                   # <--- 추가
        )
        self.target_marker_pub = self.create_publisher(
            Int32,
            '/target_marker_id',
            10
        )
        self.manipulator_pub = self.create_publisher(
            String,
            '/manipulator_control',
            10
        )
        self.scenario_sub = self.create_subscription(
            String,
            '/scenario_selection',
            self.scenario_callback,
            10
        )
        self.is_parking_completed_sub = self.create_subscription(
            Bool,
            '/is_parking_completed',
            self.parking_callback,
            10
        )
        self.is_manipulator_completed_sub = self.create_subscription(
            Bool,
            '/is_manipulator_completed',
            self.manipulator_callback,
            10
        )

        self.selected_scenario = None
        self.scenario_running = False
        self.parking_event = threading.Event()
        self.manipulator_event = threading.Event()
        self.go_c_event = threading.Event()
        self.waiting_for_c = False
        self.backup_client = ActionClient(self, BackUp, '/backup')
        self.nav_action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def scenario_callback(self, msg: String):
        scenario, sep, _ = msg.data.strip().partition(':')

        if scenario == 'go_c':
            if self.waiting_for_c:
                self.get_logger().info('C-zone command received. Proceeding to C.')
                self.go_c_event.set()
            else:
                self.get_logger().info('Not waiting for C-zone command yet.')
            return

        if self.scenario_running:
            self.get_logger().info('A scenario is already running.')
            return

        self.selected_scenario = scenario

        if self.selected_scenario == 'room1':
            target = self.run_scenario1
        else:
            self.get_logger().warn(f'Invalid or unsupported scenario: {self.selected_scenario}')
            return

        self.scenario_running = True
        self.get_logger().info(f'Selected scenario: {self.selected_scenario}')

        thread = threading.Thread(target=target)
        thread.start()

    def set_aruco_tracker(self, enabled: bool):               # <--- 추가
        if not self.aruco_param_client.wait_for_service(timeout_sec=3.0):  # <--- 추가
            return                                            # <--- 추가
        req = SetParameters.Request()                         # <--- 추가
        req.parameters = [                                    # <--- 추가
            Parameter('enabled', Parameter.Type.BOOL, enabled).to_parameter_msg()  # <--- 추가
        ]                                                     # <--- 추가
        future = self.aruco_param_client.call_async(req)      # <--- 추가
        deadline = time.monotonic() + 5.0                     # <--- 추가
        while not future.done() and rclpy.ok() and time.monotonic() < deadline:    # <--- 추가
            time.sleep(0.05)    

    def set_initial_pose(self):
        if not self.initial_pose_client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error('Initial pose service unavailable!')
            return False

        future = self.initial_pose_client.call_async(Trigger.Request())
        deadline = time.monotonic() + 15.0

        while not future.done():
            if not rclpy.ok() or time.monotonic() >= deadline:
                return False
            time.sleep(0.1)

        try:
            return future.result().success
        except Exception:
            return False

    def parking_callback(self, msg: Bool):
        if msg.data:
            self.get_logger().info('Parking completed.')
            self.parking_event.set()

    def manipulator_callback(self, msg: Bool):
        if msg.data:
            self.get_logger().info('Manipulator task completed.')
            self.manipulator_event.set()

    def list_to_pose_stamped(self, pose_list: list) -> PoseStamped:
        pose_msg = PoseStamped()
        pose_msg.header.frame_id = 'map'
        pose_msg.pose.position.x = pose_list[0]
        pose_msg.pose.position.y = pose_list[1]
        pose_msg.pose.position.z = pose_list[2]
        pose_msg.pose.orientation.x = pose_list[3]
        pose_msg.pose.orientation.y = pose_list[4]
        pose_msg.pose.orientation.z = pose_list[5]
        pose_msg.pose.orientation.w = pose_list[6]
        return pose_msg

    def navigate_to_pose(self, pose_list: list, label: str, max_attempts: int = 3) -> bool:
        if not self.nav_action_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Navigation action server not available!')
            return False

        for attempt in range(1, max_attempts + 1):
            self.get_logger().info(f'Sending navigation goal to {label} (try {attempt}/{max_attempts})')
            goal_msg = NavigateToPose.Goal()
            goal_msg.pose = self.list_to_pose_stamped(pose_list)

            send_future = self.nav_action_client.send_goal_async(goal_msg)
            while rclpy.ok() and not send_future.done():
                time.sleep(0.1)
            if not rclpy.ok():
                return False

            goal_handle = send_future.result()
            if not goal_handle or not goal_handle.accepted:
                self.get_logger().warn(f'Navigation goal to {label} rejected; retrying...')
                time.sleep(1.0)
                continue

            result_future = goal_handle.get_result_async()
            while rclpy.ok() and not result_future.done():
                time.sleep(0.1)
            if not rclpy.ok():
                return False

            result = result_future.result()
            if result and result.status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info(f'Navigation to {label} completed.')
                return True

            self.get_logger().warn(f'Navigation to {label} failed (try {attempt}); retrying...')
            time.sleep(1.0)

        self.get_logger().error(f'Navigation to {label} failed after {max_attempts} attempts!')
        return False

    def safe_backup(self):
        def wait_future(future, timeout):
            deadline = time.monotonic() + timeout
            while not future.done():
                if not rclpy.ok() or time.monotonic() >= deadline:
                    raise RuntimeError('Backup timeout')
                time.sleep(0.1)
            return future.result()

        if not self.backup_client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('Backup server unavailable')

        goal = BackUp.Goal()
        goal.target.x = -0.40
        goal.speed = 0.10
        goal.time_allowance.sec = 12

        self.get_logger().info('Starting safe backup.')
        future = self.backup_client.send_goal_async(goal)

        try:
            handle = wait_future(future, 5.0)
        except RuntimeError:
            def cancel_late(f):
                h = f.result()
                if h and h.accepted:
                    h.cancel_goal_async()
            future.add_done_callback(cancel_late)
            raise

        if not handle.accepted:
            raise RuntimeError('Backup rejected')

        try:
            result = wait_future(handle.get_result_async(), 15.0)
        except RuntimeError:
            handle.cancel_goal_async()
            raise

        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError('Backup failed')

        self.get_logger().info('Safe backup completed.')

    def run_scenario1(self):
        self.scenario_running = True

        target_marker_id = 'scenario.' + self.selected_scenario + '.target_marker_id'
        object_name = 'scenario.' + self.selected_scenario + '.object_name'
        goal_marker_id = 'scenario.' + self.selected_scenario + '.goal_marker_id'
        goal_pose_list = 'scenario.' + self.selected_scenario + '.goal_pose'
        end_pose_list = 'scenario.' + self.selected_scenario + '.end_pose'

        target_marker_id = self.get_parameter(target_marker_id).get_parameter_value().integer_value
        object_name = self.get_parameter(object_name).get_parameter_value().string_value
        goal_marker_id = self.get_parameter(goal_marker_id).get_parameter_value().integer_value
        goal_pose_list = self.get_parameter(goal_pose_list).get_parameter_value().double_array_value
        end_pose_list = self.get_parameter(end_pose_list).get_parameter_value().double_array_value

        # 1. 초기 위치 설정
        if not self.set_initial_pose():
            self.get_logger().error('Failed to set initial pose.')
            self.scenario_running = False
            return
        time.sleep(1.0)

        # 2. A 지점 이동 (Nav2, 자동 재시도)
        if not self.navigate_to_pose(goal_pose_list, 'A'):
            self.scenario_running = False
            return

        # 3. Pick 마커 탐색 및 ArUco Parking
        self.set_aruco_tracker(True)
        marker_msg = Int32()
        marker_msg.data = target_marker_id

        self.parking_event.clear()
        self.target_marker_pub.publish(marker_msg)

        if not self.parking_event.wait(timeout=90.0):
            self.set_aruco_tracker(False)
            self.get_logger().error('Pick parking timeout.')
            self.scenario_running = False
            return
        self.set_aruco_tracker(False)

        # 4. Pick 수행
        pick_msg = String()
        pick_msg.data = f'pick_target:{object_name}'

        self.manipulator_event.clear()
        self.manipulator_pub.publish(pick_msg)

        if not self.manipulator_event.wait(timeout=30.0):
            self.get_logger().error('Pick timeout.')
            self.scenario_running = False
            return

        self.get_logger().info('Pick completed.')

        # 5. 안전 후진 (40 cm)
        try:
            self.safe_backup()
        except Exception as e:
            self.get_logger().error(str(e))
            self.get_logger().error('Check robot state before restarting Core.')
            self.scenario_running = False
            return

        # 5-2. C 구역 이동 명령 대기 (LLM 입력 대기)
        self.go_c_event.clear()
        self.waiting_for_c = True
        self.get_logger().info('Safe backup done. Waiting for C-zone command from LLM...')
        while rclpy.ok() and not self.go_c_event.wait(timeout=0.5):
            pass
        self.waiting_for_c = False
        if not rclpy.ok():
            self.scenario_running = False
            return

        # 6. C 지점 이동 (Nav2, 자동 재시도)
        if not self.navigate_to_pose(end_pose_list, 'C'):
            self.scenario_running = False
            return

        # 7. Place 마커 탐색 및 ArUco Parking
        self.set_aruco_tracker(True)
        goal_marker_msg = Int32()
        goal_marker_msg.data = goal_marker_id

        self.parking_event.clear()
        self.target_marker_pub.publish(goal_marker_msg)

        if not self.parking_event.wait(timeout=90.0):
            self.set_aruco_tracker(False)
            self.get_logger().error('Place parking timeout.')
            self.scenario_running = False
            return
        self.set_aruco_tracker(False)

        # 8. Place 수행
        place_msg = String()
        place_msg.data = f'place_target:{object_name}'

        self.manipulator_event.clear()
        self.manipulator_pub.publish(place_msg)

        if not self.manipulator_event.wait(timeout=30.0):
            self.get_logger().error('Place timeout.')
            self.scenario_running = False
            return

        self.get_logger().info('Place completed.')

        # 9. 시나리오 완료
        self.get_logger().info('Scenario 1 successfully completed.')
        self.scenario_running = False


def main(args=None):
    rclpy.init(args=args)
    node = Core()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()