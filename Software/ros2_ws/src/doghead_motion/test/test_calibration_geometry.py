import ast
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from doghead_motion.kinematics import DogheadKinematics
from robot_constants import LINK_R1_M, LINK_R2_M, LINK_R3_M, TOOL_OFFSET_FWD_M


def test_calibration_fk_and_ik_use_same_geometry():
    # Extract the pure geometry methods without starting a ROS node or motors.
    source = Path(__file__).resolve().parents[3] / "arm_calibration_tuner.py"
    tree = ast.parse(source.read_text(encoding="utf-8"))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "TriAxisCalibrationTuner")
    methods = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in ("calculate_3d_fk", "calculate_3d_ik")]
    module = ast.fix_missing_locations(ast.Module(body=methods, type_ignores=[]))
    namespace = {"math": math}
    exec(compile(module, str(source), "exec"), namespace)
    tuner = SimpleNamespace(R1=LINK_R1_M, R2=LINK_R2_M, R3=LINK_R3_M,
                            tool_offset_fwd=TOOL_OFFSET_FWD_M,
                            j1_offset_deg=0.0, j2_offset_deg=0.0, j3_offset_deg=0.0)
    joints = tuple(map(math.radians, (60, 150, 20)))
    xyz_cm = namespace["calculate_3d_fk"](tuner, *joints)
    ok, xyz_m, _ = DogheadKinematics().forward_kinematics(*joints)
    assert ok and xyz_cm == pytest.approx(tuple(x * 100 for x in xyz_m))
    ok, q1, q2, q3, _ = namespace["calculate_3d_ik"](tuner, *xyz_cm)
    assert ok and (q1, q2, q3) == pytest.approx(joints)
