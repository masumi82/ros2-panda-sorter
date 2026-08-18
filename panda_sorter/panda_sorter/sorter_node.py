"""シーン構築とキューブのピック&プレイスを実行するノード。"""
import time

import rclpy
import yaml
from pymoveit2 import GripperInterface, MoveIt2
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from panda_sorter import panda_config
from panda_sorter.sequencer import SortReport, cube_actions

CUBE_SIZE = 0.05
GRIPPER_WAIT_TIMEOUT_S = 15.0
# 目標位置への収束判定の許容誤差[rad]。GripperInterface自身が使う
# open/closed判定の許容誤差(open-closed差の10% = 0.004)を踏襲。
GRIPPER_POSITION_TOLERANCE = 0.004

# 注: バックグラウンドの MultiThreadedExecutor は使わない。
# pymoveit2 の MoveIt2.wait_until_executed() は内部で無条件に
# rclpy.spin_once(self._node, ...) を呼ぶが、これは executor 引数なしなので
# rclpy のグローバル(モジュール内シングルトン)executor を使う
# (rclpy.utilities.get_global_executor)。ここで別途 MultiThreadedExecutor を
# 同じノードに対して spin すると、同一ノードを2つの独立した executor が
# 同時に触ることになり、rcl の wait set 操作が競合して move_to_pose や
# gripper のアクション応答がまれに永久にハングする実害を確認した
# (close_attach 直後や grasp move 中など発生箇所は非決定的)。
# 対策として executor は一切生成せず、すべて rclpy.spin_once(self, ...)
# (=グローバルexecutor)経由に統一する。これにより MoveIt2 側の内部spinと
# 競合しなくなり、ハングは再現しなくなった。


class SorterNode(Node):
    def __init__(self):
        super().__init__('sorter_node')
        self.declare_parameter('scene_file', 'scene.yaml')
        self.declare_parameter('only_first_cube', False)
        with open(self.get_parameter('scene_file').value) as f:
            self.scene = yaml.safe_load(f)
        cb = ReentrantCallbackGroup()
        self.moveit2 = MoveIt2(
            node=self, joint_names=panda_config.JOINT_NAMES,
            base_link_name=panda_config.BASE_LINK,
            end_effector_name=panda_config.END_EFFECTOR,
            group_name=panda_config.MOVE_GROUP_ARM, callback_group=cb)
        self.gripper = GripperInterface(
            node=self, gripper_joint_names=panda_config.GRIPPER_JOINT_NAMES,
            open_gripper_joint_positions=panda_config.OPEN_GRIPPER,
            closed_gripper_joint_positions=panda_config.CLOSED_GRIPPER,
            gripper_group_name=panda_config.MOVE_GROUP_GRIPPER, callback_group=cb,
            # デフォルトのアクション名("gripper_action_controller/gripper_cmd")は
            # moveit_resources_panda_moveit_config のコントローラ名と一致せず、
            # GripperCommandアクションが見つからないままMoveIt2Gripper(衝突考慮の
            # プランニング)にフォールバックしてclose()が毎回FAILUREになっていた。
            # 実際のコントローラ名(panda_hand_controller)を明示して解消する。
            gripper_command_action_name=panda_config.GRIPPER_ACTION_NAME)

    def spin_briefly(self, seconds):
        deadline = time.time() + seconds
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)

    def wait_gripper(self, target_reached, timeout=GRIPPER_WAIT_TIMEOUT_S):
        deadline = time.time() + timeout
        while not target_reached():
            if time.time() > deadline:
                self.get_logger().warn('gripper wait timed out')
                return False
            rclpy.spin_once(self, timeout_sec=0.2)
        return True

    def gripper_reached(self, target_positions, tol=GRIPPER_POSITION_TOLERANCE):
        """/joint_states の実測値が目標(開/閉)位置に収束したかを判定する。

        GripperInterface.is_open/is_closed は使わない: is_closed は
        `not is_open` の実装で、指が「開位置から外れた瞬間」に真になり、
        閉じ動作の完了(目標位置への到達)を意味しない。close直後に
        attach_collision_objectへ進むと、実際には把持完了前に
        アタッチしてしまう恐れがあった(レビュー指摘2)。
        ここでは実際のjoint_states(panda_finger_joint1/2)の値を
        目標(OPEN_GRIPPER/CLOSED_GRIPPER)と比較し、両指とも許容誤差内に
        収まるまで待つことで、閉じ切り(または開き切り)を確実に待つ。
        """
        js = self.gripper.joint_state
        if js is None:
            return False
        try:
            indices = [js.name.index(n) for n in self.gripper.joint_names]
        except ValueError:
            return False
        return all(
            abs(js.position[i] - target) <= tol
            for i, target in zip(indices, target_positions)
        )

    def build_scene(self):
        t = self.scene['table']
        self.moveit2.add_collision_box('table', size=t['size'],
                                        position=t['center'], quat_xyzw=(0, 0, 0, 1))
        for c in self.scene['cubes']:
            self.moveit2.add_collision_box(c['name'], size=(CUBE_SIZE,) * 3,
                                            position=c['xyz'], quat_xyzw=(0, 0, 0, 1))
        self.spin_briefly(1.0)

    def do_move(self, target):
        pos, quat = target
        self.moveit2.move_to_pose(position=pos, quat_xyzw=quat)
        return self.moveit2.wait_until_executed()

    def run_cube(self, cube, tray_xyz):
        for act in cube_actions(cube['name'], tuple(cube['xyz']), tuple(tray_xyz)):
            self.get_logger().info(f'action: {act.kind} cube={act.cube}')
            if act.kind == 'open':
                self.gripper.open()
                if not self.wait_gripper(
                        lambda: self.gripper_reached(panda_config.OPEN_GRIPPER)):
                    self.get_logger().warn(f'gripper open timed out at {act.cube}')
                    return False
            elif act.kind == 'close_attach':
                self.gripper.close()
                if not self.wait_gripper(
                        lambda: self.gripper_reached(panda_config.CLOSED_GRIPPER)):
                    self.get_logger().warn(f'gripper close timed out at {act.cube}')
                    return False
                self.moveit2.attach_collision_object(
                    act.cube, touch_links=panda_config.TOUCH_LINKS, weight=0.0)
                self.spin_briefly(0.5)
            elif act.kind == 'detach_open':
                self.moveit2.detach_collision_object(act.cube)
                self.gripper.open()
                if not self.wait_gripper(
                        lambda: self.gripper_reached(panda_config.OPEN_GRIPPER)):
                    self.get_logger().warn(f'gripper open timed out at {act.cube}')
                    return False
                self.spin_briefly(0.5)
            else:  # move
                ok = self.do_move(act.target) or self.do_move(act.target)  # リトライ1回
                if not ok:
                    self.get_logger().warn(f'move failed twice at {act.cube}')
                    return False
        return True


def main(args=None):
    rclpy.init(args=args)
    node = SorterNode()
    node.spin_briefly(1.0)

    node.build_scene()

    only_first_cube = node.get_parameter('only_first_cube').value
    cubes = node.scene['cubes']
    if only_first_cube:
        cubes = cubes[:1]

    report = SortReport()
    for cube in cubes:
        tray_xyz = node.scene['trays'][cube['color']]
        ok = node.run_cube(cube, tray_xyz)
        report.record(cube['name'], ok)

    node.get_logger().info(f'sort summary: {report.summary()}')

    rclpy.shutdown()


if __name__ == '__main__':
    main()
