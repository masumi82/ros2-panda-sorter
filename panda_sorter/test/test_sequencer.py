"""仕分けシーケンサーのテスト(TDD)。"""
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
