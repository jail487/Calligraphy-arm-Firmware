import math
import ast
import json
import os
from pathlib import Path
from types import SimpleNamespace

import pytest

from calligraphy_path import v2_physical_path
from trajectory_planner import TrajectoryPlanner


def example():
    return {
        'schema_version': 'bbsmg.v2',
        'strokes': [
            {'order': 0, 'points': [
                {'x': 100, 'y': 200, 'h': 300, 'alpha': 99, 'beta': 88},
                {'x': 110, 'y': 220, 'h': 310},
            ]},
            {'order': 1, 'points': [{'x': 120, 'y': 230, 'h': 305}]},
        ],
    }


def test_v2_maps_mm_coordinates_and_lifts_between_strokes():
    points = v2_physical_path(example(), [100, 200, 300], [150, 70, -100], 10)
    assert [p['type'] for p in points] == ['travel', 'write', 'write', 'travel', 'travel', 'write', 'travel']
    assert [(p['x_cm'], p['y_cm'], p['z_cm']) for p in points] == pytest.approx([
        (15, 7, -8), (15, 7, -10), (16, 9, -9), (16, 9, -8),
        (17, 10, -8), (17, 10, -9.5), (17, 10, -8),
    ])


def test_single_stroke_and_required_anchors():
    assert len(v2_physical_path(example(), [100, 200, 300], [150, 70, -100], 10, True)) == 4
    direct = v2_physical_path(example(), None, None, 10)
    assert (direct[1]['x_cm'], direct[1]['y_cm'], direct[1]['z_cm']) == (10, 20, 30)
    with pytest.raises(ValueError, match='anchor'):
        v2_physical_path(example(), None, [150, 70, -100], 10)


def test_invalid_values_or_order_are_rejected():
    data = example()
    data['strokes'][0]['points'][0]['h'] = math.nan
    with pytest.raises(ValueError, match='finite'):
        v2_physical_path(data, [0, 0, 0], [0, 0, 0], 10)
    data = example()
    data['strokes'][1]['order'] = 0
    with pytest.raises(ValueError, match='order'):
        v2_physical_path(data, [0, 0, 0], [0, 0, 0], 10)


def test_planner_strict_mode_does_not_skip_unreachable_points():
    class Unreachable:
        def inverse_kinematics(self, x, y, z):
            return False, (0, 0, 0), 'outside limits'

    points = [dict(type='write', x_cm=1, y_cm=1, z_cm=1),
              dict(type='write', x_cm=2, y_cm=1, z_cm=1)]
    with pytest.raises(ValueError, match='outside limits'):
        TrajectoryPlanner().plan_full_trajectory(points, Unreachable(), strict=True)


def test_drawing_entry_uses_v2_and_strict_planner(tmp_path):
    source = Path(__file__).resolve().parents[3] / 'draw_calligraphy_yong.py'
    tree = ast.parse(source.read_text(encoding='utf-8'))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'CalligraphyYongDrawer')
    method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'build_yong_trajectory')
    module = ast.fix_missing_locations(ast.Module(body=[method], type_ignores=[]))
    from robot_constants import DEFAULT_PAPER_Z_CM
    from writing_height_guard import check_tip_z_m, check_tip_joints
    namespace = dict(os=os, json=json, math=math, v2_physical_path=v2_physical_path,
                     DEFAULT_PAPER_Z_CM=DEFAULT_PAPER_Z_CM,
                     check_tip_z_m=check_tip_z_m, check_tip_joints=check_tip_joints)
    exec(compile(module, str(source), 'exec'), namespace)

    class Kin:
        def inverse_kinematics(self, x, y, z):
            return True, (0, 0, 0), 'OK'
        def forward_kinematics(self, *q):
            return True, (0, 0, 0), 'OK'

    class Planner:
        def plan_full_trajectory(self, points, **kwargs):
            assert kwargs['strict'] is True
            return [dict(p, z=p['z_cm'], q1=0, q2=0, q3=0) for p in points]

    path = tmp_path / 'waypoints.json'
    path.write_text(json.dumps(example()), encoding='utf-8')
    drawer = SimpleNamespace(kin=Kin(), planner=Planner())
    result = namespace['build_yong_trajectory'](
        drawer, str(path), json_anchor_mm=[100, 200, 300], arm_anchor_mm=[150, 70, -50])
    assert len(result) == 7
    assert result[1]['z_cm'] == -5


def test_state_callback_does_not_arm_during_trajectory_preparation():
    source = Path(__file__).resolve().parents[3] / 'draw_calligraphy_yong.py'
    tree = ast.parse(source.read_text(encoding='utf-8'))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'CalligraphyYongDrawer')
    assert any(isinstance(base, ast.Name) and base.id == 'FineAdjustment' for base in cls.bases)
    assert not any(isinstance(n, ast.Constant) and n.value in (
        '/doghead/mcu/session_control', '/doghead/mcu/joint_setpoint') for n in ast.walk(cls))
