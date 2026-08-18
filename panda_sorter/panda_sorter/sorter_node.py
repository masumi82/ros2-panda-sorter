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
                self.wait_gripper(lambda: self.gripper.is_open)
            elif act.kind == 'close_attach':
                self.gripper.close()
                self.wait_gripper(lambda: self.gripper.is_closed)
                self.moveit2.attach_collision_object(
                    act.cube, touch_links=panda_config.TOUCH_LINKS, weight=0.0)
                self.spin_briefly(0.5)
            elif act.kind == 'detach_open':
                self.moveit2.detach_collision_object(act.cube)
                self.gripper.open()
                self.wait_gripper(lambda: self.gripper.is_open)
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
