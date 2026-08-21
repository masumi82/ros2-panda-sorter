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
