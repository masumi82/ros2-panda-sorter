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
# moveのリトライ回数(初回失敗後に追加で試みる回数)。Task 5でOMPLの一過性
# プランニング失敗がリトライ1回(計2回試行)では3個連続実行時に吸収しきれない
# ことが実測されているため、Task 6で2(計3回試行)に増やした。
MOVE_RETRIES = 2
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

    def do_move(self, target, retries=MOVE_RETRIES, cartesian=False):
        # OMPL(RRTConnect)は同一姿勢でも一過性のプランニング失敗を起こすことが
        # Task 5の実機検証で複数回観測されており(退避move等)、リトライ1回では
        # 3個連続実行時に吸収しきれないケースがあったため、リトライ回数を
        # MOVE_RETRIES(既定2)にして呼び出し側で一元管理する。
        pos, quat = target
        if cartesian:
            # detach_open直後の退避move専用。実機検証(Task 6)で、開いた指が
            # 直前に設置したキューブのcollision boxとほぼ密着した姿勢
            # (`Found a contact between 'cube_X' and 'panda_rightfinger'`が
            # move_groupログに実際に出力される)から真上へ抜ける必要があり、
            # サンプリングベースのRRTConnectはこの細い通路をリトライを重ねても
            # 安定して見つけられない(3回リトライしても3/3失敗を実機で確認)ことが
            # 判明した。この区間だけは経路全体を直線移動で保証する
            # computeCartesianPath(cartesian=True, fraction_threshold=1.0)を
            # 先に試し、失敗した場合のみ通常のサンプリングベースmoveにフォール
            # バックする。
            self.moveit2.move_to_pose(position=pos, quat_xyzw=quat,
                                       cartesian=True, cartesian_fraction_threshold=1.0)
            if self.moveit2.wait_until_executed():
                return True
            self.get_logger().warn('cartesian retreat failed, falling back to sampling planner')
        for attempt in range(retries + 1):
            self.moveit2.move_to_pose(position=pos, quat_xyzw=quat)
            if self.moveit2.wait_until_executed():
                return True
        return False

    def cleanup_after_failure(self, cube_name):
        """run_cube失敗時のクリーンアップ: detach+グリッパー開+ホーム姿勢復帰。

        attach後のmove失敗でキューブがattachされたまま残ると、後続キューブの
        プランニングシーンを汚染し(ロボットに固着した衝突物体として扱われる)、
        複数キューブ連続実行時に後続の失敗を誘発する。失敗時は必ず
        「実際にattachされていたか」に関わらずdetachを試みる(detach_collision_object
        は未attach状態でも副作用のない no-op)。ベストエフォートであり、
        各手順の失敗はログに残すのみで後続手順は継続する。
        """
        self.get_logger().warn(f'cleanup after failure: cube={cube_name}')
        self.moveit2.detach_collision_object(cube_name)
        self.spin_briefly(0.5)
        self.gripper.open()
        if not self.wait_gripper(lambda: self.gripper_reached(panda_config.OPEN_GRIPPER)):
            self.get_logger().warn(f'cleanup: gripper open timed out at {cube_name}')
        # 失敗直後のアームは衝突ぎりぎりの姿勢にいることがあり(place直後の退避move
        # 失敗など)、home復帰1回だけだと同じ理由で失敗し、アームが不定姿勢のまま
        # 次のキューブ処理に入って連鎖的に失敗する(実測: cube_green失敗直後の
        # home復帰も同じINVALID_MOTION_PLANで失敗し、続くcube_blueの最初の
        # approach moveまで失敗した)。do_moveと同じ回数だけリトライする。
        home_ok = False
        for _ in range(MOVE_RETRIES + 1):
            self.moveit2.move_to_configuration(panda_config.HOME_JOINT_POSITIONS)
            if self.moveit2.wait_until_executed():
                home_ok = True
                break
        if not home_ok:
            self.get_logger().warn(f'cleanup: home move failed at {cube_name}')

    def run_cube(self, cube, tray_xyz):
        prev_kind = None
        for act in cube_actions(cube['name'], tuple(cube['xyz']), tuple(tray_xyz)):
            self.get_logger().info(f'action: {act.kind} cube={act.cube}')
            if act.kind == 'open':
                self.gripper.open()
                if not self.wait_gripper(
                        lambda: self.gripper_reached(panda_config.OPEN_GRIPPER)):
                    self.get_logger().warn(f'gripper open timed out at {act.cube}')
                    self.cleanup_after_failure(act.cube)
                    return False
            elif act.kind == 'close_attach':
                self.gripper.close()
                if not self.wait_gripper(
                        lambda: self.gripper_reached(panda_config.CLOSED_GRIPPER)):
                    self.get_logger().warn(f'gripper close timed out at {act.cube}')
                    self.cleanup_after_failure(act.cube)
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
                    self.cleanup_after_failure(act.cube)
                    return False
                self.spin_briefly(0.5)
            else:  # move
                # detach_openの直後のmove(退避move)だけはcartesian経路を使う。
                # 理由はdo_move()のコメント参照。
                is_retreat = prev_kind == 'detach_open'
                if not self.do_move(act.target, cartesian=is_retreat):
                    self.get_logger().warn(
                        f'move failed after {MOVE_RETRIES} retries at {act.cube}')
                    self.cleanup_after_failure(act.cube)
                    return False
            prev_kind = act.kind
        return True


def write_report(scene, summary, outdir='~/ros2_ws/sorter_report'):
    """`report.md`(sorted_count/skipped/各キューブ目標トレイ座標)を書き出す。

    attach/detach方式ではプランニングシーン上の最終キューブ座標=detach時の
    設置座標なので、「実行した設置座標が正解表どおりか」を記録する
    (move成功=設置座標到達の根拠は`wait_until_executed()`の成功、
    `run_cube`が`True`を返したキューブは`detach_open`まで完走している)。
    """
    import os
    outdir = os.path.expanduser(outdir)
    os.makedirs(outdir, exist_ok=True)
    lines = ['# 仕分けレポート', '',
             f"仕分け成功: {summary['sorted_count']}/{summary['total']}",
             f"スキップ: {summary['skipped'] or 'なし'}", '',
             '| キューブ | 色 | 目標トレイ座標 | 判定基準 |', '|---|---|---|---|']
    for c in scene['cubes']:
        tray = scene['trays'][c['color']]
        lines.append(f"| {c['name']} | {c['color']} | {tray} | ±{scene['tolerance_m']}m |")
    with open(os.path.join(outdir, 'report.md'), 'w') as f:
        f.write('\n'.join(lines) + '\n')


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

    summary = report.summary()
    node.get_logger().info(
        f"sorted {summary['sorted_count']}/{summary['total']} skipped={summary['skipped']}")
    write_report(node.scene, summary)

    rclpy.shutdown()
    raise SystemExit(0 if not summary['skipped'] else 1)


if __name__ == '__main__':
    main()
