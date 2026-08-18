# panda_sorter 実装計画

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** MoveIt 2 + Pandaで色付きキューブ3個を色別トレイへ自動仕分けする(RViz+モックハードウェア)。

**Architecture:** 公式`moveit_resources_panda_moveit_config`のデモ構成(move_group+ros2_controlモック+RViz)の上に、自作sorter_node(Python/pymoveit2)を載せる。姿勢計算(poses.py)と仕分け状態遷移(sequencer.py)は純粋PythonとしてpytestでTDD。物体はプランニングシーンの衝突オブジェクトで、把持=attach/設置=detach。

**Tech Stack:** ROS 2 Humble / MoveIt 2.5 / pymoveit2(ソースビルド) / ros2_control mock / pytest

## Global Constraints

- 設計書: `docs/specs/2026-08-18-panda-sorter-design.md`(本計画の正)
- リポジトリ: `~/persol_ws/ros/ros2-panda-sorter`。作業ブランチ `feature/sorter`(mainへはPR経由)
- 開発場所: リポジトリ内にパッケージを作成し `~/ros2_ws/src/` へシンボリックリンク(前プロジェクトの方式)
- **sudoはパスワード必須のため、apt install等はユーザーに `!` プレフィックスでコマンドを渡して実行してもらう**
- 判定基準: 3キューブ全てが正解トレイ座標±2cm / 通し実行スキップ0 / pytest全パス
- 撤退条件: Task 1でpymoveit2疎通が不可ならC++(MoveGroupInterface)へ転換し設計書を改訂
- pkillは `[x]`ブラケット+単独コマンド、長時間プロセスは`run_in_background`(前プロジェクトの教訓)
- コミットメッセージ末尾: `Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>`

---

### Task 1: 環境構築とPanda疎通確認

**Files:**
- Create: `docs/setup.md`(導入手順の記録)

**Interfaces:**
- Produces: MoveIt 2デモ環境(`ros2 launch moveit_resources_panda_moveit_config demo.launch.py`で
  RVizにPandaが出る)、`~/ros2_ws/src/pymoveit2`(ビルド済み)。以降の全タスクの土台

- [ ] **Step 1: ユーザーにapt installを依頼**(sudo必要。`!`で実行してもらう)

```bash
sudo apt install -y ros-humble-moveit ros-humble-moveit-resources-panda-moveit-config \
  ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-controller-manager
```

- [ ] **Step 2: pymoveit2をソース導入してビルド**

```bash
git clone https://github.com/AndrejOrsula/pymoveit2.git ~/ros2_ws/src/pymoveit2
cd ~/ros2_ws && source /opt/ros/humble/setup.bash
colcon build --packages-select pymoveit2 --symlink-install
```
注: Humble対応タグがある場合はそれをcheckout(README記載を確認)。

- [ ] **Step 3: MoveItデモ起動確認**

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/ros2_ws/fastdds_wsl.xml
ros2 launch moveit_resources_panda_moveit_config demo.launch.py   # run_in_background
```
Expected: RVizが開きPandaアームが表示される(スクリーンキャプチャで確認)

- [ ] **Step 4: pymoveit2疎通(1姿勢動かす)**

pymoveit2同梱の`examples/ex_joint_goal.py`を実行し、RViz上でアームが動くこと:
```bash
ros2 run pymoveit2 ex_joint_goal.py --ros-args -p joint_positions:="[0.0, -0.5, 0.0, -1.5, 0.0, 1.5, 0.7]"
```
Expected: アームが指定姿勢へ滑らかに移動。**不可ならここで停止し、C++転換をユーザーに相談**(撤退条件)

- [ ] **Step 5: 手順をdocs/setup.mdに記録してコミット**(`docs: record environment setup and connectivity check`)

---

### Task 2: パッケージ骨格とシーン定義

**Files:**
- Create: `panda_sorter/package.xml`, `panda_sorter/setup.py`, `panda_sorter/setup.cfg`,
  `panda_sorter/resource/panda_sorter`, `panda_sorter/panda_sorter/__init__.py`, `panda_sorter/test/`
- Create: `config/scene.yaml`

**Interfaces:**
- Produces: ament_pythonパッケージ`panda_sorter`、シーン定義`config/scene.yaml`(以降の正解表)

- [ ] **Step 1: ブランチ作成** — `git switch -c feature/sorter`

- [ ] **Step 2: ament_python骨格を作成**(前プロジェクトobject_patrolと同形式。
  setup.py の entry_points は後続タスクで追記)

- [ ] **Step 3: scene.yamlを定義**

```yaml
# 単位[m]。Pandaベースリンク(panda_link0)原点基準。テーブル面 z=0(アームと同じ台の上)
table:
  center: [0.5, 0.0, -0.05]   # 天板の箱の中心(厚み0.1の箱を面がz=0になるよう配置)
  size:   [0.6, 1.2, 0.1]
cubes:                        # 5cm角。テーブル面上(中心z=0.025)
  - {name: cube_red,   color: red,   xyz: [0.45,  0.15, 0.025]}
  - {name: cube_green, color: green, xyz: [0.50,  0.00, 0.025]}
  - {name: cube_blue,  color: blue,  xyz: [0.45, -0.15, 0.025]}
trays:                        # 各色の設置目標(キューブ中心の最終位置)
  red:   [0.30,  0.45, 0.025]
  green: [0.40,  0.45, 0.025]
  blue:  [0.50,  0.45, 0.025]
tolerance_m: 0.02
```
注: 座標はPandaの可到達域(半径~0.85m)内。統合実行で届かない場合はこのファイルだけ調整する。

- [ ] **Step 4: symlink+ビルド確認**

```bash
ln -s ~/persol_ws/ros/ros2-panda-sorter/panda_sorter ~/ros2_ws/src/panda_sorter
cd ~/ros2_ws && colcon build --packages-select panda_sorter --symlink-install
```

- [ ] **Step 5: コミット**(`feat: add panda_sorter package skeleton and scene definition`)

---

### Task 3: poses.py — 姿勢計算(TDD)

**Files:**
- Create: `panda_sorter/panda_sorter/poses.py`
- Test: `panda_sorter/test/test_poses.py`

**Interfaces:**
- Produces:
  - `QUAT_DOWN = (1.0, 0.0, 0.0, 0.0)`(xyzw。グリッパー真下向き)
  - `grasp_pose(xyz) -> ((x,y,z+GRASP_Z), QUAT_DOWN)`(GRASP_Z=0.10: panda_hand TCPオフセット。統合実行で実測調整可)
  - `approach_pose(xyz) -> ((x,y,z+GRASP_Z+0.10), QUAT_DOWN)`(グラスプの10cm上空)
  - `place_pose(xyz)` / `place_approach_pose(xyz)`: トレイ座標に対し同形(設置は+1cm浮かせる)
  - すべて `(position_tuple, quat_xyzw_tuple)` を返す

- [ ] **Step 1: 失敗するテストを書く**

```python
import pytest
from panda_sorter.poses import (QUAT_DOWN, GRASP_Z, approach_pose, grasp_pose,
                                place_approach_pose, place_pose)

CUBE = (0.45, 0.15, 0.025)

def test_grasp_is_above_cube_center_by_grasp_z():
    pos, quat = grasp_pose(CUBE)
    assert pos == pytest.approx((0.45, 0.15, 0.025 + GRASP_Z))
    assert quat == QUAT_DOWN

def test_approach_is_10cm_above_grasp():
    gpos, _ = grasp_pose(CUBE)
    apos, _ = approach_pose(CUBE)
    assert apos[2] - gpos[2] == pytest.approx(0.10)
    assert apos[:2] == gpos[:2]

def test_place_adds_1cm_clearance():
    ppos, _ = place_pose(CUBE)
    gpos, _ = grasp_pose(CUBE)
    assert ppos[2] - gpos[2] == pytest.approx(0.01)

def test_place_approach_is_10cm_above_place():
    ppos, _ = place_pose(CUBE)
    papos, _ = place_approach_pose(CUBE)
    assert papos[2] - ppos[2] == pytest.approx(0.10)
```

- [ ] **Step 2: 失敗確認** — `cd panda_sorter && PYTHONPATH=. python3 -m pytest test/test_poses.py -v` → ImportError
- [ ] **Step 3: 実装**

```python
"""グラスプ・設置姿勢の計算(純粋関数)。座標系: panda_link0基準、単位m。"""
QUAT_DOWN = (1.0, 0.0, 0.0, 0.0)   # xyzw: グリッパーが真下を向く姿勢
GRASP_Z = 0.10   # キューブ中心からpanda_hand(TCP)までの高さ。統合実行で実測調整する
_APPROACH = 0.10
_PLACE_CLEAR = 0.01


def grasp_pose(xyz):
    return (xyz[0], xyz[1], xyz[2] + GRASP_Z), QUAT_DOWN


def approach_pose(xyz):
    return (xyz[0], xyz[1], xyz[2] + GRASP_Z + _APPROACH), QUAT_DOWN


def place_pose(xyz):
    return (xyz[0], xyz[1], xyz[2] + GRASP_Z + _PLACE_CLEAR), QUAT_DOWN


def place_approach_pose(xyz):
    return (xyz[0], xyz[1], xyz[2] + GRASP_Z + _PLACE_CLEAR + _APPROACH), QUAT_DOWN
```

- [ ] **Step 4: パス確認** — 4 passed
- [ ] **Step 5: コミット**(`feat: add grasp/place pose math with tests`)

---

### Task 4: sequencer.py — 仕分け状態遷移(TDD)

**Files:**
- Create: `panda_sorter/panda_sorter/sequencer.py`
- Test: `panda_sorter/test/test_sequencer.py`

**Interfaces:**
- Produces:
  - `Action`(NamedTuple): `kind`(str: 'open'/'move'/'close_attach'/'detach_open')、
    `target`(move時は(pos,quat)、それ以外None)、`cube`(対象キューブ名)
  - `cube_actions(cube_name, cube_xyz, tray_xyz) -> list[Action]`:
    open → move(approach) → move(grasp) → close_attach → move(approach=持ち上げ) →
    move(place_approach) → move(place) → detach_open → move(place_approach=退避) の9アクション
  - `SortReport`クラス: `record(cube, success)`、`summary() -> dict`
    (sorted_count, skipped, total)

- [ ] **Step 1: 失敗するテストを書く**

```python
from panda_sorter.poses import approach_pose, grasp_pose
from panda_sorter.sequencer import SortReport, cube_actions

CUBE, TRAY = (0.45, 0.15, 0.025), (0.30, 0.45, 0.025)

def test_sequence_is_9_actions_in_order():
    acts = cube_actions('cube_red', CUBE, TRAY)
    assert [a.kind for a in acts] == ['open', 'move', 'move', 'close_attach',
                                     'move', 'move', 'move', 'detach_open', 'move']
    assert all(a.cube == 'cube_red' for a in acts)

def test_first_move_is_approach_second_is_grasp():
    acts = cube_actions('cube_red', CUBE, TRAY)
    assert acts[1].target == approach_pose(CUBE)
    assert acts[2].target == grasp_pose(CUBE)

def test_lift_returns_to_approach_pose():
    acts = cube_actions('cube_red', CUBE, TRAY)
    assert acts[4].target == approach_pose(CUBE)

def test_report_counts_success_and_skip():
    r = SortReport()
    r.record('cube_red', True)
    r.record('cube_green', False)
    r.record('cube_blue', True)
    assert r.summary() == {'sorted_count': 2, 'skipped': ['cube_green'], 'total': 3}
```

- [ ] **Step 2: 失敗確認** → ImportError
- [ ] **Step 3: 実装**

```python
"""仕分けシーケンスの生成と結果集計(純粋ロジック)。"""
from typing import NamedTuple, Optional

from panda_sorter.poses import (approach_pose, grasp_pose, place_approach_pose,
                                place_pose)


class Action(NamedTuple):
    kind: str                 # 'open' | 'move' | 'close_attach' | 'detach_open'
    target: Optional[tuple]   # move時のみ (position, quat_xyzw)
    cube: str


def cube_actions(cube_name, cube_xyz, tray_xyz):
    return [
        Action('open', None, cube_name),
        Action('move', approach_pose(cube_xyz), cube_name),
        Action('move', grasp_pose(cube_xyz), cube_name),
        Action('close_attach', None, cube_name),
        Action('move', approach_pose(cube_xyz), cube_name),          # 持ち上げ
        Action('move', place_approach_pose(tray_xyz), cube_name),
        Action('move', place_pose(tray_xyz), cube_name),
        Action('detach_open', None, cube_name),
        Action('move', place_approach_pose(tray_xyz), cube_name),    # 退避
    ]


class SortReport:
    def __init__(self):
        self._results = []

    def record(self, cube, success):
        self._results.append((cube, success))

    def summary(self):
        return {
            'sorted_count': sum(1 for _, ok in self._results if ok),
            'skipped': [c for c, ok in self._results if not ok],
            'total': len(self._results),
        }
```

- [ ] **Step 4: パス確認** — 4 passed
- [ ] **Step 5: コミット**(`feat: add sorting sequencer with tests`)

---

### Task 5: sorter_node — シーン構築と1個のピック&プレイス

**Files:**
- Create: `panda_sorter/panda_sorter/sorter_node.py`、setup.py entry_points追記
  (`'sorter_node = panda_sorter.sorter_node:main'`)、package.xml depend追記

**Interfaces:**
- Consumes: pymoveit2の`MoveIt2`(move_to_pose / add_collision_box / attach / detach)、
  `GripperInterface`(open/close)、Task 3-4の全関数
- Produces: `sorter_node`(パラメータ`scene_file`、`only_first_cube`(bool、Task 5検証用))
- パラメータ: グループ名等はpymoveit2の`panda`定義
  (`from pymoveit2.robots import panda`)を使用

- [ ] **Step 1: 実装**(要点コード)

```python
import time

import rclpy
import yaml
from pymoveit2 import GripperInterface, MoveIt2
from pymoveit2.robots import panda
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from panda_sorter.sequencer import SortReport, cube_actions

CUBE_SIZE = 0.05


class SorterNode(Node):
    def __init__(self):
        super().__init__('sorter_node')
        self.declare_parameter('scene_file', 'scene.yaml')
        self.declare_parameter('only_first_cube', False)
        with open(self.get_parameter('scene_file').value) as f:
            self.scene = yaml.safe_load(f)
        cb = ReentrantCallbackGroup()
        self.moveit2 = MoveIt2(
            node=self, joint_names=panda.joint_names(),
            base_link_name=panda.base_link_name(),
            end_effector_name=panda.end_effector_name(),
            group_name=panda.MOVE_GROUP_ARM, callback_group=cb)
        self.gripper = GripperInterface(
            node=self, gripper_joint_names=panda.gripper_joint_names(),
            open_gripper_joint_positions=panda.OPEN_GRIPPER_JOINT_POSITIONS,
            closed_gripper_joint_positions=panda.CLOSED_GRIPPER_JOINT_POSITIONS,
            gripper_group_name=panda.MOVE_GROUP_GRIPPER, callback_group=cb)

    def build_scene(self):
        t = self.scene['table']
        self.moveit2.add_collision_box('table', size=t['size'],
                                       position=t['center'], quat_xyzw=(0, 0, 0, 1))
        for c in self.scene['cubes']:
            self.moveit2.add_collision_box(c['name'], size=(CUBE_SIZE,) * 3,
                                           position=c['xyz'], quat_xyzw=(0, 0, 0, 1))
        time.sleep(1.0)

    def do_move(self, target):
        pos, quat = target
        self.moveit2.move_to_pose(position=pos, quat_xyzw=quat)
        return self.moveit2.wait_until_executed()

    def run_cube(self, cube, tray_xyz):
        for act in cube_actions(cube['name'], tuple(cube['xyz']), tuple(tray_xyz)):
            if act.kind == 'open':
                self.gripper.open(); self.gripper.wait_until_executed()
            elif act.kind == 'close_attach':
                self.gripper.close(); self.gripper.wait_until_executed()
                self.moveit2.attach_collision_object(act.cube, weight=0.0)
                time.sleep(0.5)
            elif act.kind == 'detach_open':
                self.moveit2.detach_collision_object(act.cube)
                self.gripper.open(); self.gripper.wait_until_executed()
                time.sleep(0.5)
            else:  # move
                ok = self.do_move(act.target) or self.do_move(act.target)  # リトライ1回
                if not ok:
                    self.get_logger().warn(f'move failed twice at {act.cube}')
                    return False
        return True
```
注: pymoveit2のattach/detach APIが上記シグネチャと異なる場合は同ライブラリの
`examples/ex_collision_*.py`を読んで合わせる(存在しない場合の代替:
`remove_collision_object`+設置位置で`add_collision_box`し直す=見た目は同等)。

- [ ] **Step 2: 単体検証(1個モード)** — Task 1のデモ環境を起動した状態で:

```bash
ros2 run panda_sorter sorter_node --ros-args -p scene_file:=$HOME/persol_ws/ros/ros2-panda-sorter/config/scene.yaml -p only_first_cube:=true
```
Expected: RVizでテーブル+キューブ3個が出現し、赤キューブ1個が「開→接近→降下→attach(キューブがグリッパーに付いて動く)→トレイ→detach」の1サイクル完走

- [ ] **Step 3: コミット**(`feat: add sorter_node with scene build and single-cube pick&place`)

---

### Task 6: 3個仕分け+レポート+統合起動

**Files:**
- Modify: `panda_sorter/panda_sorter/sorter_node.py`(main: 全キューブループ+レポート出力)
- Create: `scripts/run_sorter.sh`(デモ環境起動→sorter_node実行の一発スクリプト)

**Interfaces:**
- Produces: `~/ros2_ws/sorter_report/report.md`(sorted_count/skipped/各キューブ最終座標)、
  終了コード(全成功=0)

- [ ] **Step 1: mainループ実装**

```python
def main():
    rclpy.init()
    node = SorterNode()
    # spin用スレッド(pymoveit2はexecutorが回っている前提)
    import threading
    from rclpy.executors import MultiThreadedExecutor
    ex = MultiThreadedExecutor(2)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    time.sleep(2.0)

    node.build_scene()
    report = SortReport()
    cubes = node.scene['cubes'][:1] if node.get_parameter('only_first_cube').value \
        else node.scene['cubes']
    for cube in cubes:
        tray = node.scene['trays'][cube['color']]
        report.record(cube['name'], node.run_cube(cube, tray))
    s = report.summary()
    node.get_logger().info(f"sorted {s['sorted_count']}/{s['total']} skipped={s['skipped']}")
    write_report(node.scene, s)
    rclpy.shutdown()
    raise SystemExit(0 if not s['skipped'] else 1)


def write_report(scene, summary, outdir='~/ros2_ws/sorter_report'):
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
```
注: attach/detach方式ではプランニングシーン上の最終キューブ座標=detach時の設置座標なので、
レポートは「実行した設置座標が正解表どおりか」を記録する(move成功=設置座標到達の根拠は
`wait_until_executed()`の成功)。

- [ ] **Step 2: run_sorter.sh**(FASTRTPS export→demo.launch.py background→ready待ち→sorter_node)
- [ ] **Step 3: 通し実行** — Expected: 3キューブが順に各色トレイへ。`sorted 3/3 skipped=[]`、
  report.md生成。RVizの最終シーンでキューブ3個がトレイ位置に並ぶ
- [ ] **Step 4: コミット**(`feat: add full 3-cube sorting run with report`)

---

### Task 7: 検証・エビデンス・ドキュメント

**Files:**
- Create: `docs/sorter_result.md`(判定結果)、`docs/images/`(スクショ・動画)、`README.md`

- [ ] **Step 1: 判定** — report.mdの最終座標をscene.yamlのトレイ座標と突き合わせ(±2cm)。
  スキップ0の確認。未達なら原因分析(GRASP_Z調整・座標調整)して再実行
- [ ] **Step 2: エビデンス** — RVizの仕分け動作を録画(前プロジェクト確立のウィンドウ矩形キャプチャ
  →ffmpeg方式。**私的画面の写り込み対策: ウィンドウ前面化+矩形のみ+内側クロップ+全フレーム目視**)。
  最終シーンのスクリーンショット
- [ ] **Step 3: README・結果ドキュメント作成、コミット**
  (`docs: add verification results, evidence and README`)
- [ ] **Step 4: push+PR作成**(main向け。**エビデンスはユーザーの目視OK後にpush**)

---

### Task 8(挑戦枠・タイムボックス半日): Gazebo物理把持

- panda用のGazebo Classic + ros2_control(gazebo_ros2_control)構成を調査し、
  キューブ1個の物理把持を試す。**半日で成否に関わらず打ち切り**、結果と学びを
  `docs/gazebo_challenge.md` に記録(失敗した場合は「なぜ難しいか」の分析が成果物)
- 着手前にユーザーへ「挑戦枠に入るか、ここで完了とするか」を確認する

---

## 実行メモ

- 毎シェルで `export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/ros2_ws/fastdds_wsl.xml` +
  `source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash`
- pytest実行は `PYTHONPATH=. python3 -m pytest test/ -v`(rtkフック対策で環境変数明示)
- RViz/デモは`run_in_background`起動でログをscratchpadへ
