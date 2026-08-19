#!/bin/bash
# Panda sorter bringup: reset -> demo.launch.py(MoveIt+fake hardware) -> ready待ち -> sorter_node実行(3個仕分け).
# Run as a file so kill patterns never match the invoking command line.
LOG=${LOG:-/tmp/panda_sorter_logs}
mkdir -p "$LOG"
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/ros2_ws/fastdds_wsl.xml

SCENE_FILE=${SCENE_FILE:-$HOME/persol_ws/ros/ros2-panda-sorter/config/scene.yaml}

step() { echo "== $1 =="; }

step "0. 既存demo停止"
pkill -9 -f "demo.launch.p[y]"
pkill -9 -f "move_grou[p]"
pkill -9 -f "ros2_control_nod[e]"
pkill -9 -f "robot_state_publishe[r]"
pkill -9 -f "static_transform_publishe[r]"
pkill -9 -f "controller_manager/spawne[r]"
pkill -9 -f "rviz[2]"
sleep 4

step "1. demo.launch.py起動"
setsid ros2 launch moveit_resources_panda_moveit_config demo.launch.py \
  > "$LOG/demo.log" 2>&1 < /dev/null &

step "2. /joint_states配信待ち(ros2 CLIは不安定なためrclpy購読で確認)"
python3 - <<'PYEOF'
import sys
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

rclpy.init()
node = Node('sorter_wait_ready')
got = {'flag': False}


def cb(msg):
    got['flag'] = True


node.create_subscription(JointState, '/joint_states', cb, 10)
deadline = time.time() + 90
while time.time() < deadline and not got['flag']:
    rclpy.spin_once(node, timeout_sec=0.5)
node.destroy_node()
rclpy.shutdown()
if not got['flag']:
    print('ERROR: /joint_states did not start within timeout', file=sys.stderr)
    sys.exit(1)
print('READY: /joint_states flowing')
PYEOF
if [ $? -ne 0 ]; then
  echo "ERROR: demo.launch.py failed to become ready; aborting" >&2
  exit 1
fi

step "3. sorter_node実行(3個仕分け)"
ros2 run panda_sorter sorter_node --ros-args -p scene_file:="$SCENE_FILE" \
  2>&1 | tee "$LOG/sorter.log"
SORTER_RC=${PIPESTATUS[0]}

step "完了 (exit=$SORTER_RC, demoは稼働継続)"
exit $SORTER_RC
