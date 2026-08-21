"""Panda用のロボット定数。

pymoveit2.robots.panda は upstream (franka_ros2 の "arm"/"gripper"、
"panda_hand_tcp") 向けの定義だが、moveit_resources_panda_moveit_config
(Humble) のSRDFは "panda_arm"/"hand" グループ名、エンドエフェクタは
panda_link8 を使う。以前は ~/ros2_ws/src/pymoveit2 に管理外パッチを当てて
吸収していたが、本パッケージ側でこれらの定数を自前で持つことでその依存を解消する。
"""
from typing import List

MOVE_GROUP_ARM: str = "panda_arm"
MOVE_GROUP_GRIPPER: str = "hand"

BASE_LINK: str = "panda_link0"
END_EFFECTOR: str = "panda_link8"

JOINT_NAMES: List[str] = [
    "panda_joint1",
    "panda_joint2",
    "panda_joint3",
    "panda_joint4",
    "panda_joint5",
    "panda_joint6",
    "panda_joint7",
]

GRIPPER_JOINT_NAMES: List[str] = [
    "panda_finger_joint1",
    "panda_finger_joint2",
]

OPEN_GRIPPER: List[float] = [0.04, 0.04]
CLOSED_GRIPPER: List[float] = [0.0, 0.0]

# moveit_resources_panda_moveit_config の ros2_controllers.yaml が
# 定義するコントローラ名。GripperInterface のデフォルト
# ("gripper_action_controller/gripper_cmd") とは一致しないため明示する。
GRIPPER_ACTION_NAME: str = "panda_hand_controller/gripper_cmd"

# アタッチ時にグリッパーとの自己衝突を許可するリンク(URDF上のハンド/指)。
TOUCH_LINKS: List[str] = ["panda_hand", "panda_leftfinger", "panda_rightfinger"]

# moveit_resources_panda_moveit_config のSRDFが定義する"ready"姿勢
# (group_state group="panda_arm" name="ready")。run_cube失敗時のクリーンアップで
# アームをキューブ列から退避させるためのホーム姿勢として使う。
HOME_JOINT_POSITIONS: List[float] = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
