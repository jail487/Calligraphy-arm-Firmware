import math
import pytest
from doghead_motion.kinematics import DogheadKinematics


def test_forward_and_inverse_kinematics_roundtrip():
    kin = DogheadKinematics(limits={
        "q1_min": 0.0, "q1_max": math.pi,
        "q2_min": 0.0, "q2_max": math.pi,
        "q3_min": -math.pi, "q3_max": math.pi,
    })

    # Test joint angles using the current configured geometry.
    test_joints = [
        (math.radians(60.0), math.radians(150.0), 0.0),
        (math.radians(45.0), math.radians(135.0), math.radians(15.0)),
        (math.radians(90.0), math.radians(170.0), math.radians(-20.0)),
    ]

    for q1_in, q2_in, q3_in in test_joints:
        ok_fk, (x, y, z), msg_fk = kin.forward_kinematics(q1_in, q2_in, q3_in)
        assert ok_fk is True, f"FK failed: {msg_fk}"

        ok_ik, (q1_out, q2_out, q3_out), msg_ik = kin.inverse_kinematics(x, y, z)
        assert ok_ik is True, f"IK failed: {msg_ik}"

        assert math.isclose(q1_in, q1_out, abs_tol=1e-3)
        assert math.isclose(q2_in, q2_out, abs_tol=1e-3)
        assert math.isclose(q3_in, q3_out, abs_tol=1e-3)

    # Reachable target positions for the configured geometry.
    test_positions = [
        (0.15, 0.0, 0.04),
        (0.12, 0.03, 0.01),
        (0.16, -0.02, 0.02),
    ]

    for x_in, y_in, z_in in test_positions:
        ok_ik, (q1, q2, q3), msg_ik = kin.inverse_kinematics(x_in, y_in, z_in)
        assert ok_ik is True, f"IK failed for target ({x_in}, {y_in}, {z_in}): {msg_ik}"

        ok_fk, (x_out, y_out, z_out), msg_fk = kin.forward_kinematics(q1, q2, q3)
        assert ok_fk is True, f"FK failed: {msg_fk}"

        assert math.isclose(x_in, x_out, abs_tol=1e-3)
        assert math.isclose(y_in, y_out, abs_tol=1e-3)
        assert math.isclose(z_in, z_out, abs_tol=1e-3)


def test_unreachable_target():
    kin = DogheadKinematics()
    # Beyond the configured maximum reach.
    ok_ik, (q1, q2, q3), msg = kin.inverse_kinematics(1.0, 0.0, 0.0)
    assert ok_ik is False
    assert "Unreachable" in msg


def test_non_finite_inputs():
    kin = DogheadKinematics()
    assert kin.forward_kinematics(float('nan'), 0.0, 0.0)[0] is False
    assert kin.inverse_kinematics(0.15, float('inf'), 0.0)[0] is False


def test_inverse_kinematics_handles_j3_above_180_degrees():
    kin = DogheadKinematics()
    expected = (math.radians(60), math.radians(150), math.radians(210))
    ok, xyz, _ = kin.forward_kinematics(*expected)
    assert ok
    ok, actual, reason = kin.inverse_kinematics(*xyz)
    assert ok, reason
    assert actual == pytest.approx(expected)


def test_default_dimensions_match_robot_constants():
    from robot_constants import LINK_R1_M, LINK_R2_M, LINK_R3_M, TOOL_OFFSET_FWD_M
    kin = DogheadKinematics()
    assert (kin.R1, kin.R2, kin.R3, kin.R_tool_fwd) == (
        LINK_R1_M, LINK_R2_M, LINK_R3_M, TOOL_OFFSET_FWD_M
    )
    ok, xyz, _ = kin.forward_kinematics(0.0, 0.0, 0.0)
    assert ok
    assert xyz == pytest.approx((TOOL_OFFSET_FWD_M, 0.0, -LINK_R3_M))
