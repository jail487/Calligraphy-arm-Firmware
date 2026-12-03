import math

import pytest

from doghead_motion.kinematics import DogheadKinematics
from robot_constants import AXIS_HEIGHT_ABOVE_BASE_MM, LINK_R1_M, LINK_R2_M
from writing_height_guard import check_approach, check_tip_joints, check_tip_z_m


def test_floor_is_100_mm_above_base_including_equality():
    floor = (100.0 - AXIS_HEIGHT_ABOVE_BASE_MM) / 1000.0
    assert check_tip_z_m(floor) == pytest.approx(100.0)
    with pytest.raises(ValueError, match='最低限制'):
        check_tip_z_m(floor - 0.0001)
    with pytest.raises(ValueError):
        check_tip_z_m(math.nan)


def test_joint_check_uses_current_tip_offset():
    short = DogheadKinematics([LINK_R1_M, LINK_R2_M, 0.05, 0.0453])
    long = DogheadKinematics([LINK_R1_M, LINK_R2_M, 0.06, 0.0453])
    assert check_tip_joints(short, [0, 0, 0]) == pytest.approx(108.55)
    with pytest.raises(ValueError, match='最低限制'):
        check_tip_joints(long, [0, 0, 0])


def test_approach_rejects_unsafe_intermediate_joint_pose():
    class Kin:
        def forward_kinematics(self, q1, q2, q3):
            return True, (0, 0, -0.07 if 0.4 < q1 < 0.6 else 0), 'OK'
    class Generator:
        def compute_motion_time(self, start, target): return 1.0
        def sample_trajectory_at_time(self, start, target, t): return ([t, 0, 0], None, None)
    with pytest.raises(ValueError, match='起始移動'):
        check_approach(Generator(), Kin(), [0, 0, 0], [1, 0, 0])
