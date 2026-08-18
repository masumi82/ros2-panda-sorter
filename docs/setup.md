# 環境構築とPanda疎通確認

## 必須シェル設定(全ターミナルで最初に実行)

```bash
export ROS_DOMAIN_ID=42
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/ros2_ws/fastdds_wsl.xml
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
```

**`ROS_DOMAIN_ID=42` は必須。** デフォルトの domain 0 のままだと、
`fastdds_wsl.xml` が initial peer として設定しているラズパイ(192.168.40.229、
ros2-auto-mapper プロジェクトのモバイルロボット)が同一ドメイン上に
`/robot_description` トピックを流し込み、`controller_manager` が
「本来の(ros2_control タグ入りの)Panda 用 URDF」ではなく先に届いた
ラズパイ側の URDF(caster/imu/base_scan などのフレームを持つ、
ros2_control タグなし)を掴んでしまう。結果として
`controller_manager: ... no ros2_control tag` エラーが出て、
`joint_state_broadcaster` 等の spawner が `/controller_manager/list_controllers`
に永久に接続できず demo が固まる。domain を分離することで解消した。
このエクスポートを忘れると、後続タスクは「demo が死んでいる」ように見えるので注意。

## Step 1: apt install(実施済み)

以下はユーザーが事前に実行済み(`/opt/ros/humble/share/` に moveit 系
28パッケージを確認済み)。

```bash
sudo apt install -y ros-humble-moveit ros-humble-moveit-resources-panda-moveit-config \
  ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-controller-manager
```

## Step 2: pymoveit2 のソース導入とビルド

```bash
git clone https://github.com/AndrejOrsula/pymoveit2.git ~/ros2_ws/src/pymoveit2
cd ~/ros2_ws && source /opt/ros/humble/setup.bash
colcon build --packages-select pymoveit2 --symlink-install
```

- `main` ブランチ(README記載どおり Galactic/Humble/Iron 対応)をそのまま使用。
  tag は 1.0.0〜4.2.0 まであるが、後述のロボット定義の問題は全タグ共通のため
  タグ切り替えでは解決しない(Humble非対応のAPIエラーではなかった)。
- `package.xml` の依存はすべて標準の ROS 2 メッセージパッケージのみで
  rosdep 不要(このマシンには rosdep 自体が未インストールだが問題にならない)。
- colcon build 実行時、ワークスペース内の無関係な `yolo_venv/`
  (別プロジェクトの Python venv)を colcon がパッケージとして誤スキャンし
  大量の `distutils` エラーログを吐くが、`pymoveit2` のビルド自体には
  影響しない(`Finished <<< pymoveit2` で成功)。

### pymoveit2 のロボット定義パッチ(重要)

`~/ros2_ws/src/pymoveit2/pymoveit2/robots/panda.py` の既定値は
franka_ros2 系の Panda MoveIt config(グループ名 `arm`/`gripper`、
エンドエフェクタフレーム `panda_hand_tcp`)を前提としており、
今回導入した `moveit_resources_panda_moveit_config` の SRDF
(グループ名 `panda_arm`/`hand`、エンドエフェクタ親リンク `panda_link8`、
`hand_tcp` フレームなし)とは一致しない。そのまま実行すると
`ex_joint_goal.py` が `Planning failed! Error code: FAILURE` で即失敗する。

このリポジトリの外部依存(`~/ros2_ws/src/pymoveit2`、panda_sorter リポジトリの
管理外)を以下のように修正し、再ビルドして解消した:

```python
# pymoveit2/robots/panda.py
MOVE_GROUP_ARM: str = "panda_arm"   # was "arm"
MOVE_GROUP_GRIPPER: str = "hand"    # was "gripper"

def end_effector_name(prefix: str = "panda_") -> str:
    return prefix + "link8"         # was prefix + "hand_tcp"
```

## Step 3: MoveIt デモ起動確認

```bash
export ROS_DOMAIN_ID=42
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/ros2_ws/fastdds_wsl.xml
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch moveit_resources_panda_moveit_config demo.launch.py   # バックグラウンド起動
```

このマシンは `ros2` CLI デーモンが不安定な既知問題があるため、
`ros2 node list` 等でハングする場合がある。確認は `ros2 topic echo` ではなく
rclpy の直接購読スクリプトで実施した(`/joint_states` を購読し、
`get_node_names_and_namespaces()` でノード一覧も取得)。

確認結果: `/joint_states` が配信され、`move_group` / `controller_manager` /
`joint_state_broadcaster` / `panda_arm_controller` / `panda_hand_controller`
などのノードが起動していることを確認した(`Configured and activated` ログ、
および rclpy 購読でのノード一覧に `move_group` を含む全ノードが表示された)。

## Step 4: pymoveit2 疎通確認(1姿勢動かす)

```bash
ros2 run pymoveit2 ex_joint_goal.py --ros-args -p joint_positions:="[0.0, -0.5, 0.0, -1.5, 0.0, 1.5, 0.7]"
```

実行後、`/joint_states` を rclpy で直接購読し、目標値への収束を数値で確認した:

| joint | 目標値 | 実測値 |
|---|---|---|
| panda_joint1 | 0.0  | -0.0009 |
| panda_joint2 | -0.5 | -0.5005 |
| panda_joint3 | 0.0  | -0.0010 |
| panda_joint4 | -1.5 | -1.5006 |
| panda_joint5 | 0.0  | 0.0003  |
| panda_joint6 | 1.5  | 1.4998  |
| panda_joint7 | 0.7  | 0.7001  |

いずれも誤差 0.001 rad 未満で収束しており、疎通確認は成功。

## デモの継続稼働について

後続タスクが利用するため、`demo.launch.py` は起動したままにしてある
(`ROS_DOMAIN_ID=42` で起動)。以降のタスクでこのデモに接続する際は、
本ドキュメント冒頭の必須シェル設定(特に `ROS_DOMAIN_ID=42`)を必ず
同じ値で使用すること。
