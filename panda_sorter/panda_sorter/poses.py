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
