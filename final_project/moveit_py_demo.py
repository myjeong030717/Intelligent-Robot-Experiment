import argparse
import copy
import math
import os
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.logging import get_logger
from rclpy.node import Node
from std_msgs.msg import String, Bool
from control_msgs.action import GripperCommand
from moveit.planning import MoveItPy
from moveit.core.robot_state import RobotState
from geometry_msgs.msg import Pose, PointStamped
from moveit_msgs.msg import Constraints, PositionConstraint, JointConstraint
from shape_msgs.msg import SolidPrimitive
from final_project import kit_moveit_config
from tf2_ros import Buffer, TransformListener
from rclpy.duration import Duration
import tf2_geometry_msgs

LOG = get_logger('moveit_py_demo')

HOME = [0.0, -1.501, 0.8029, 0.6981]
READY1 = [0.0698, 0.5934, -0.9076, 0.2967]
APPROACH1 = [0.0698, 0.5585, -0.4189, -0.1571]
LIFT = [0.0, -0.6632, 0.3665, 0.3316]
READY2 = [0.0, 0.5934, -0.9076, 0.2967]
APPROACH2 = [0.0, 0.5585, -0.4189, -0.1571]
FRAME = 'base_footprint'
EE = 'end_effector_link'


# ---------------------------------------------------------------- 공통 함수
def current(robot, group='arm'):
    with robot.get_planning_scene_monitor().read_only() as scene:
        return list(scene.current_state.get_joint_group_positions(group))


def fmt(q):
    return '[' + ', '.join(f'{v:+.3f}' for v in q) + ']'


def log_joints(robot, label):
    LOG.info(f'  [{label}] 현재 arm = {fmt(current(robot))}, gripper = {fmt(current(robot, "gripper"))}')


def plan_exec(robot, comp, label, execute=True, attempts=1):
    """계획 → (선택) 실행. 성공하면 계획 결과, 실패하면 예외 발생."""
    t0 = time.time()
    res = None
    for k in range(attempts):
        res = comp.plan()
        if res:
            break
    ok = bool(res)
    t_plan = time.time() - t0
    n = len(res.trajectory.get_robot_trajectory_msg().joint_trajectory.points) if ok else 0
    ex = robot.execute(comp.planning_group_name, res.trajectory, blocking=True).status if (ok and execute) else None
    LOG.info(f'[{label}] plan={"OK" if ok else "FAIL"} (try {k + 1}/{attempts}, plan {t_plan:.2f}s, {n} pts) '
             f'exec={ex if execute else "(계획만)"}')
    if not ok:
        raise RuntimeError(f'[{label}] 계획 실패')
    if execute and ex != 'SUCCEEDED':
        raise RuntimeError(f'[{label}] 실행 실패: {ex}')
    return res


def joint_state(model, q):
    """팔 관절값 q의 RobotState 생성."""
    s = RobotState(model)
    s.set_to_default_values()
    s.set_joint_group_positions('arm', q)
    s.update()
    return s


def _send_gripper_cmd(ctx, position: float, max_effort: float = 1.0) -> bool:
    """URDF -0.010 하한을 우회해 /gripper_controller/gripper_cmd로 직접 그리퍼를 닫는다."""
    g_node = ctx.get('gripper_node')
    g_client = ctx.get('gripper_client')
    if g_node is None or g_client is None:
        return False
    if not g_client.wait_for_server(timeout_sec=1.0):
        LOG.warn('  [/gripper_controller/gripper_cmd] 서버 미응답 -> MoveIt 기본 close 사용')
        return False

    goal = GripperCommand.Goal()
    goal.command.position = float(position)
    goal.command.max_effort = float(max_effort)

    send_future = g_client.send_goal_async(goal)
    rclpy.spin_until_future_complete(g_node, send_future, timeout_sec=2.0)
    if not send_future.done():
        return False
    goal_handle = send_future.result()
    if goal_handle is None or not goal_handle.accepted:
        return False

    res_future = goal_handle.get_result_async()
    rclpy.spin_until_future_complete(g_node, res_future, timeout_sec=3.0)
    if res_future.done() and res_future.result() is not None:
        r = res_future.result().result
        LOG.info(
            f'[gripper direct] cmd={position:+.4f} -> actual={r.position:+.4f}, '
            f'effort={r.effort:.2f}, stalled={r.stalled}, reached={r.reached_goal}'
        )
    else:
        LOG.info(f'[gripper direct] cmd={position:+.4f}, effort={max_effort:.2f} (timeout)')
    return True


def _build_position_constraints(x, y, z, radius=0.008, with_joint4=True):
    c = Constraints()
    pc = PositionConstraint()
    pc.header.frame_id = FRAME
    pc.link_name = EE
    pc.constraint_region.primitives.append(
        SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[radius])
    )
    pp = Pose()
    pp.position.x = x
    pp.position.y = y
    pp.position.z = z
    pp.orientation.w = 1.0
    pc.constraint_region.primitive_poses.append(pp)
    pc.weight = 1.0
    c.position_constraints.append(pc)

    if with_joint4:
        jc = JointConstraint()
        jc.joint_name = 'joint4'
        jc.position = math.radians(-22)
        jc.tolerance_above = math.radians(12)
        jc.tolerance_below = math.radians(12)
        jc.weight = 1.0
        c.joint_constraints.append(jc)
    return c


def _plan_position_with_fallback(robot, arm, label, x, y, z):
    """1차로 joint4 제약을 두고 계획하고, 작업 반경 끝단에서 실패하면 joint4 제약을 풀어 재시도한다."""
    LOG.info(f'  [{label}] goal = ({x:.3f}, {y:.3f}, {z:.3f})')
    try:
        c = _build_position_constraints(x, y, z, radius=0.008, with_joint4=True)
        arm.set_start_state_to_current_state()
        arm.set_goal_state(motion_plan_constraints=[c])
        plan_exec(robot, arm, f'{label} (joint4 constrained)', attempts=2)
    except RuntimeError:
        LOG.warn(f'  [{label}] joint4 제약 계획 실패 -> 손목 제약 해제 후 재시도')
        c = _build_position_constraints(x, y, z, radius=0.010, with_joint4=False)
        arm.set_start_state_to_current_state()
        arm.set_goal_state(motion_plan_constraints=[c])
        plan_exec(robot, arm, f'{label} (position-only fallback)', attempts=3)


# ---------------------------------------------------------------- 단계 동작
def home(ctx):
    robot, arm = ctx['robot'], ctx['arm']
    arm.set_start_state_to_current_state()
    arm.set_goal_state(robot_state=ctx['home_state'])
    plan_exec(robot, arm, 'home', attempts=2)
    log_joints(robot, 'home')


def ready1(ctx):
    robot, arm = ctx['robot'], ctx['arm']
    arm.set_start_state_to_current_state()
    arm.set_goal_state(robot_state=ctx['ready1_state'])
    plan_exec(robot, arm, 'ready1', attempts=2)
    log_joints(robot, 'ready1')


def approach1(ctx):
    robot, arm = ctx['robot'], ctx['arm']
    arm.set_start_state_to_current_state()
    arm.set_goal_state(robot_state=ctx['approach1_state'])
    plan_exec(robot, arm, 'joint approach1', attempts=2)
    log_joints(robot, 'joint approach1')


def ready2(ctx):
    robot, arm = ctx['robot'], ctx['arm']
    arm.set_start_state_to_current_state()
    arm.set_goal_state(robot_state=ctx['ready2_state'])
    plan_exec(robot, arm, 'ready2', attempts=2)
    log_joints(robot, 'ready2')


def lift(ctx):
    robot, arm = ctx['robot'], ctx['arm']
    arm.set_start_state_to_current_state()
    arm.set_goal_state(robot_state=ctx['lift_state'])
    plan_exec(robot, arm, 'lift', attempts=2)
    log_joints(robot, 'lift')


def approach2(ctx):
    robot, arm = ctx['robot'], ctx['arm']
    arm.set_start_state_to_current_state()
    arm.set_goal_state(robot_state=ctx['approach2_state'])
    plan_exec(robot, arm, 'joint approach2', attempts=2)
    log_joints(robot, 'joint approach2')


def gripper_open(ctx):
    robot, grip = ctx['robot'], ctx['grip']
    open_pos = ctx.get('gripper_open_pos', 0.015)
    if not _send_gripper_cmd(ctx, open_pos, max_effort=1.0):
        grip.set_start_state_to_current_state()
        grip.set_goal_state(configuration_name='open')
        plan_exec(robot, grip, 'gripper open', attempts=2)
    log_joints(robot, 'gripper open')


def _wait_gripper_settled(robot, timeout=2.5, settle_time=0.4):
    """그리퍼가 실제로 완전히 닫히거나 물체를 꽉 물고 멈출 때까지 대기한다."""
    t0 = time.monotonic()
    prev = current(robot, 'gripper')[0]
    stable_since = None
    while time.monotonic() - t0 < timeout:
        time.sleep(0.05)
        cur = current(robot, 'gripper')[0]
        if abs(cur - prev) < 0.0004:
            if stable_since is None:
                stable_since = time.monotonic()
            elif time.monotonic() - stable_since >= settle_time:
                break
        else:
            stable_since = None
            prev = cur


def gripper_close(ctx):
    robot, grip = ctx['robot'], ctx['grip']
    close_pos = ctx.get('gripper_close_pos', -0.020)
    if not _send_gripper_cmd(ctx, close_pos, max_effort=10.0):
        grip.set_start_state_to_current_state()
        grip.set_goal_state(configuration_name='close')
        plan_exec(robot, grip, 'gripper close', attempts=2)
    _wait_gripper_settled(robot, timeout=2.5, settle_time=0.4)
    log_joints(robot, 'gripper close')


def approach1_position(ctx):
    """Pick 위치 목표 역기구학 (실패 시 joint4 제약 자동 해제)."""
    robot, arm = ctx['robot'], ctx['arm']
    target = ctx.get('target_position')
    if target is None:
        raise RuntimeError('ArUco target position not received')

    x = target.point.x + ctx.get('pick_x_offset', 0.07)
    y = target.point.y
    z = target.point.z + ctx.get('pick_z_offset', 0.15)
    _plan_position_with_fallback(robot, arm, 'approach1', x, y, z)

    q = current(robot)
    LOG.info(f'  손목 각 j2+j3+j4 = {q[1] + q[2] + q[3]:+.3f} rad')
    log_joints(robot, 'approach1 position')


def approach2_position(ctx):
    """Place 위치 목표 역기구학 (실패 시 joint4 제약 자동 해제)."""
    robot, arm = ctx['robot'], ctx['arm']
    target = ctx.get('target_position')
    if target is None:
        raise RuntimeError('ArUco target position not received')

    x = target.point.x + ctx.get('place_x_offset', 0.07)
    y = target.point.y
    z = target.point.z + ctx.get('place_z_offset', 0.18)
    _plan_position_with_fallback(robot, arm, 'approach2', x, y, z)

    q = current(robot)
    LOG.info(f'  손목 각 j2+j3+j4 = {q[1] + q[2] + q[3]:+.3f} rad')
    log_joints(robot, 'approach2 position')


STEPS = {
    '1': home,
    '2': gripper_open,
    '3': approach1_position,
    '4': gripper_close,
    '5': home,
    '6': approach2_position,
    '7': gripper_open,
    '8': home
}


class ManipulatorControl(Node):

    def __init__(self, ctx):
        super().__init__('manipulator_control')
        self.ctx = ctx

        # aruco_parking.py의 추가 전진 거리(0.05 m)와 동기화
        self.declare_parameter('extra_distance', 0.05)
        self.declare_parameter('pick_x_offset', 0.07)
        self.declare_parameter('pick_z_offset', 0.15)
        self.declare_parameter('place_x_offset', 0.07)
        self.declare_parameter('place_z_offset', 0.18)
        # 그리퍼 열림/닫힘 목표값 (기존 SRDF close=-0.010 -> -0.015로 더 꽉 닫힘)
        self.declare_parameter('gripper_open_pos', 0.015)
        self.declare_parameter('gripper_close_pos', -0.020)

        self.default_extra_distance = float(self.get_parameter('extra_distance').value)
        self.ctx['pick_x_offset'] = float(self.get_parameter('pick_x_offset').value)
        self.ctx['pick_z_offset'] = float(self.get_parameter('pick_z_offset').value)
        self.ctx['place_x_offset'] = float(self.get_parameter('place_x_offset').value)
        self.ctx['place_z_offset'] = float(self.get_parameter('place_z_offset').value)
        self.ctx['gripper_open_pos'] = float(self.get_parameter('gripper_open_pos').value)
        self.ctx['gripper_close_pos'] = float(self.get_parameter('gripper_close_pos').value)
        self.offset_applied = False

        self.sub = self.create_subscription(
            String,
            '/manipulator_control',
            self.control_callback,
            10
        )

        self.pub = self.create_publisher(
            Bool,
            '/is_manipulator_completed',
            10
        )
        self.get_logger().info(
            f'Manipulator ready (extra_distance={self.default_extra_distance:.3f}m, '
            f'pick_offset=({self.ctx["pick_x_offset"]:+.3f}, {self.ctx["pick_z_offset"]:+.3f}), '
            f'gripper_close={self.ctx["gripper_close_pos"]:+.4f})'
        )

        self.marker_position = None
        self.marker_sub = self.create_subscription(
            PointStamped,
            '/aruco/target_position',
            self.marker_callback,
            10
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def _apply_x_offset_once(self, extra_x_moved: float):
        """추가 전진 거리만큼 target_position.point.x를 한 번만 차감합니다."""
        if self.offset_applied:
            return
        target = self.ctx.get('target_position')
        if target is None:
            raise RuntimeError('ArUco target position not received')
        adjusted = PointStamped()
        adjusted.header = copy.deepcopy(target.header)
        adjusted.point.x = target.point.x - float(extra_x_moved)
        adjusted.point.y = target.point.y
        adjusted.point.z = target.point.z
        self.ctx['target_position'] = adjusted
        self.offset_applied = True
        self.get_logger().info(
            f'Adjusted target x by -{float(extra_x_moved):.3f} m -> '
            f'x={adjusted.point.x:.3f}, y={adjusted.point.y:.3f}, z={adjusted.point.z:.3f}'
        )

    def control_callback(self, msg: String):
        parts = msg.data.split(':')
        command = parts[0]
        extra_x = self.default_extra_distance

        if command in ('pick_target', 'place_target'):
            object_name = parts[1] if len(parts) >= 2 and parts[1] else 'object1'
            if len(parts) >= 3 and parts[2]:
                try:
                    extra_x = float(parts[2])
                    if not math.isfinite(extra_x):
                        raise ValueError('Invalid extra distance')
                except ValueError as e:
                    self.get_logger().error(str(e))
                    self.pub.publish(Bool(data=False))
                    return
        else:
            self.get_logger().warn(f'Unknown command: {msg.data}')
            return

        self.ctx['object_name'] = object_name
        sequence = ['1', '2', '3', '4', '5'] if command == 'pick_target' else ['6', '7', '8']

        result = Bool()

        try:
            if abs(extra_x) > 1e-6:
                self._apply_x_offset_once(extra_x)
            for step in sequence:
                STEPS[step](self.ctx)
            result.data = True
        except Exception as e:
            self.get_logger().error(str(e))
            result.data = False
        self.pub.publish(result)

    def marker_callback(self, msg):
        try:
            if msg.header.frame_id == FRAME:
                target = copy.deepcopy(msg)
            else:
                target = self.tf_buffer.transform(
                    msg,
                    FRAME,
                    timeout=Duration(seconds=1.0)
                )
            self.marker_position = target
            self.ctx['target_position'] = target
            self.offset_applied = False

            self.get_logger().info(
                f'ArUco target ({FRAME}): '
                f'x={target.point.x:.3f} '
                f'y={target.point.y:.3f} '
                f'z={target.point.z:.3f}'
            )
        except Exception as e:
            self.get_logger().warn(f'ArUco TF transform failed: {e}')


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description='OpenManipulator-X 제어 노드')
    ap.add_argument('--serve', action='store_true')
    ap.add_argument('--step', default='all', choices=list(STEPS) + ['all'])
    args, _ = ap.parse_known_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    robot = MoveItPy(node_name='moveit_py_demo', config_dict=kit_moveit_config.build(use_sim_time=False))
    model = robot.get_robot_model()
    gripper_node = rclpy.create_node('gripper_cmd_client')
    gripper_client = ActionClient(gripper_node, GripperCommand, '/gripper_controller/gripper_cmd')
    ctx = {
        'robot': robot,
        'model': model,
        'arm': robot.get_planning_component('arm'),
        'grip': robot.get_planning_component('gripper'),
        'gripper_node': gripper_node,
        'gripper_client': gripper_client,
    }

    ctx['home_state'] = joint_state(model, HOME)
    ctx['ready1_state'] = joint_state(model, READY1)
    ctx['approach1_state'] = joint_state(model, APPROACH1)
    ctx['lift_state'] = joint_state(model, LIFT)
    ctx['ready2_state'] = joint_state(model, READY2)
    ctx['approach2_state'] = joint_state(model, APPROACH2)
    LOG.info(f'model frame = {model.model_frame}, pose 목표 frame = {FRAME}')
    time.sleep(1.0)

    code = 0

    try:
        if args.serve:
            node = ManipulatorControl(ctx)
            try:
                rclpy.spin(node)
            finally:
                node.destroy_node()
        else:
            for key in (
                STEPS if args.step == 'all'
                else [args.step]
            ):
                STEPS[key](ctx)
            LOG.info('모든 단계 완료')

    except KeyboardInterrupt:
        pass
    except Exception:
        import traceback
        traceback.print_exc()
        code = 1
    finally:
        gripper_node.destroy_node()
        robot.shutdown()
        rclpy.try_shutdown()
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(code)


if __name__ == '__main__':
    main()