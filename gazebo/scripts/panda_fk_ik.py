#!/usr/bin/env python3
"""Panda(URDF記載の関節オフセットそのまま)の簡易FK/IKヘルパー。

MoveIt2(move_group)をGazebo側に構築する時間が無いため(挑戦枠のタイムボックス制約)、
joint1=joint3=joint5=0に固定してXZ平面内の平面3リンク問題に単純化し、
joint2,4,6の3変数を数値最適化(scipy.optimize.minimize / Nelder-Mead)でtarget位置+
真下向き姿勢に合わせる。joint7は位置に影響しない(回転軸と並進軸が一致するため)。

これは正式なIKソルバーではなく、このタスク限定の割り切った近似。
"""
import sys
import numpy as np
from scipy.optimize import minimize

# (xyz, rpy) for each joint origin, from gazebo/urdf/panda_gazebo.urdf.xacro
JOINT_ORIGINS = [
    ((0, 0, 0.333), (0, 0, 0)),           # j1
    ((0, 0, 0), (-1.57079632679, 0, 0)),  # j2
    ((0, -0.316, 0), (1.57079632679, 0, 0)),  # j3
    ((0.0825, 0, 0), (1.57079632679, 0, 0)),  # j4
    ((-0.0825, 0.384, 0), (-1.57079632679, 0, 0)),  # j5
    ((0, 0, 0), (1.57079632679, 0, 0)),   # j6
    ((0.088, 0, 0), (1.57079632679, 0, 0)),  # j7
]
J8_OFFSET = (0, 0, 0.107)
HAND_RPY_Z = -0.785398163397
# フィンガー先端までのオフセット(hand原点からローカルz方向、概算)
FINGERTIP_OFFSET_Z = 0.1034


def rot_x(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def transform(xyz, rpy):
    T = np.eye(4)
    r, p, y = rpy
    # rpy = (roll, 0, 0) or (0,0,yaw) のみ使用(このURDFの範囲で十分)
    R = rot_x(r) @ rot_z(y)
    T[:3, :3] = R
    T[:3, 3] = xyz
    return T


def fk_hand(joint_angles):
    """joint_angles: 7要素。panda_hand原点のworld(=link0)座標と回転行列を返す。"""
    T = np.eye(4)
    for i, (xyz, rpy) in enumerate(JOINT_ORIGINS):
        T = T @ transform(xyz, rpy)
        Rz = np.eye(4)
        Rz[:3, :3] = rot_z(joint_angles[i])
        T = T @ Rz
    T = T @ transform(J8_OFFSET, (0, 0, 0))
    T = T @ transform((0, 0, 0), (0, 0, HAND_RPY_Z))
    return T


def fingertip_pos(joint_angles):
    T = fk_hand(joint_angles)
    local = np.array([0, 0, FINGERTIP_OFFSET_Z, 1.0])
    world = T @ local
    return world[:3]


def solve_j2_j4_j6(target_x, target_z, j1=0.0, j3=0.0, j5=0.0, j7=0.785398163397,
                    init=(-0.785, -2.356, 1.571)):
    """joint2,4,6を数値最適化(Nelder-Mead。勾配降下は収束せず切替)でtarget(x,z)に近づける。
    目標: 手先(hand原点)がtarget_x, target_zに来て、かつ真下(-z)を向く。
    """
    theta = np.array(init, dtype=float)

    def cost(th):
        angles = [j1, th[0], j3, th[1], j5, th[2], j7]
        T = fk_hand(angles)
        pos = T[:3, 3]
        z_axis = T[:3, 2]  # hand local z軸のworld方向
        pos_err = (pos[0] - target_x) ** 2 + (pos[2] - target_z) ** 2 + pos[1] ** 2
        # 真下(-z)を向いてほしい: z_axisが(0,0,-1)に近いほど良い
        orient_err = (z_axis[2] - (-1.0)) ** 2 + z_axis[0] ** 2 + z_axis[1] ** 2
        return pos_err + orient_err

    res = minimize(cost, theta, method='Nelder-Mead',
                    options={'xatol': 1e-8, 'fatol': 1e-10, 'maxiter': 20000, 'maxfev': 20000})
    theta = res.x
    return theta, cost(theta)


def main():
    target_x = float(sys.argv[1])
    target_z = float(sys.argv[2])
    theta, final_cost = solve_j2_j4_j6(target_x, target_z)
    angles = [0.0, theta[0], 0.0, theta[1], 0.0, theta[2], 0.785398163397]
    T = fk_hand(angles)
    ft = fingertip_pos(angles)
    print(f"cost={final_cost:.6f}")
    print(f"joint2={theta[0]:.4f} joint4={theta[1]:.4f} joint6={theta[2]:.4f}")
    print(f"hand_pos={T[:3,3]}")
    print(f"fingertip_pos={ft}")
    print("angles_for_send_arm_goal:",
          f"0.0 {theta[0]:.4f} 0.0 {theta[1]:.4f} 0.0 {theta[2]:.4f} 0.785398163397")


if __name__ == '__main__':
    main()
