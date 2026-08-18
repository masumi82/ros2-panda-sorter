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
