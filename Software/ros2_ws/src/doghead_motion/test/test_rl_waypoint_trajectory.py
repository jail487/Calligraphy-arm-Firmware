import csv
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from rl_waypoint_trajectory import DT, load_strokes, plan, retime_legacy
from kinematics import DogheadKinematics


def write_csv(path, rows):
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(['step', 'stroke', 'x_mm', 'y_mm', 'z_mm', 'contact_s_after'])
        writer.writerows(rows)


def test_load_and_plan_separate_strokes_and_ignore_contact(tmp_path):
    path = tmp_path / 'input.csv'
    write_csv(path, [[0, 1, 34.56, 34.56, -1, 999],
                     [1, 1, 35.56, 34.56, -1, 0],
                     [2, 2, 40.56, 34.56, -1, 999],
                     [3, 2, 41.56, 34.56, -1, 0]])
    strokes = load_strokes(path)
    trajectory = plan(strokes, DogheadKinematics())
    assert [len(s) for s in strokes] == [2, 2]
    assert all(math.isclose(p['t'], i * DT) for i, p in enumerate(trajectory))
    assert {p['stroke'] for p in trajectory if p['seg_type'] == 'write'} == {1, 2}
    travel = [p for p in trajectory if p['seg_type'] == 'travel']
    assert any(math.isclose(p['z'], -2.3) and p['stroke'] == 2 for p in travel)
    assert math.isclose(trajectory[0]['x'], 0.0, abs_tol=1e-8)
    assert math.isclose(trajectory[0]['y'], 20.0, abs_tol=1e-8)
    waypoints = [p for p in trajectory if p['waypoint_step'] is not None]
    assert [p['waypoint_step'] for p in waypoints] == [0, 1, 2, 3]
    assert math.isclose(waypoints[1]['t'] - waypoints[0]['t'], .05)
    assert math.isclose(waypoints[3]['t'] - waypoints[2]['t'], .05)
    assert [round(p['x']*10, 6) for p in waypoints] == [0, 1, 6, 7]


def test_analysis_known_error(tmp_path):
    from analyze_writing_log import summarize
    path = tmp_path / 'log.csv'
    with path.open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['stroke','phase','target_x_cm','target_y_cm','target_z_cm',
                         'measured_model_x_cm','measured_model_y_cm','measured_model_z_cm'])
        writer.writerow([1,'write',0,0,0,.3,.4,-.2])
        writer.writerow([1,'travel',0,0,0,99,99,99])
    result = summarize(path)
    assert result['write']['xy_mm']['rms'] == 5
    assert result['write']['z_mm']['mean'] == -2


def test_constant_zero_depth_preserves_xy_and_waypoint_times(tmp_path):
    path = tmp_path / 'depth.csv'
    write_csv(path, [[0,1,34.56,34.56,-2,0], [1,1,35.56,34.56,-5,0]])
    trajectory = plan(load_strokes(path), DogheadKinematics(), constant_depth_mm=0)
    waypoints = [p for p in trajectory if p['waypoint_step'] is not None]
    assert len(waypoints) == 2
    assert all(math.isclose(p['z'] * 10, -33) for p in waypoints)
    assert math.isclose(waypoints[1]['t'] - waypoints[0]['t'], .05)
    assert math.isclose(waypoints[1]['x'] * 10, 1)
    assert all(math.isclose(p['z']*10, -33) for p in trajectory if p['seg_type']=='write')


def test_legacy_retiming_preserves_geometry_and_transfers(tmp_path):
    path = tmp_path / 'legacy.csv'
    write_csv(path, [[0,1,34.56,34.56,-2,0], [1,1,35.56,34.56,-5,0],
                     [2,2,38.56,34.56,-1,0], [3,2,39.56,34.56,-3,0]])
    strokes=load_strokes(path)
    source=plan(strokes,DogheadKinematics(),constant_depth_mm=0)
    legacy,info=retime_legacy(strokes,source,DogheadKinematics(),speed_mm_s=5)
    xyz=lambda points: [(p['x'],p['y'],p['z']) for p in points
                        if p['seg_type']=='travel' and p['waypoint_step'] is None]
    assert xyz(source)==xyz(legacy)
    assert all(math.isclose(p['t'],i*DT) for i,p in enumerate(legacy))
    assert all(math.isclose(p['z'],-3.3) for p in legacy if p['seg_type']=='write')
    assert info['original_step_timing_used'] is False
    assert info['legacy_write_duration_s'] != info['source_write_duration_s']
    for s in (1,2):
        points=[p for p in legacy if p['stroke']==s and p['seg_type']=='write']
        assert all(min(points[0]['x'],points[-1]['x'])-1e-9 <= p['x'] <= max(points[0]['x'],points[-1]['x'])+1e-9 for p in points)


def test_reject_invalid_order_and_unsafe_depth(tmp_path):
    path = tmp_path / 'input.csv'
    write_csv(path, [[0, 1, 34.56, 34.56, 0, 0], [2, 1, 34.56, 34.56, 0, 0]])
    with pytest.raises(ValueError, match='Nonconsecutive'):
        load_strokes(path)
    write_csv(path, [[0, 1, 34.56, 34.56, -30, 0]])
    with pytest.raises(ValueError):
        plan(load_strokes(path), DogheadKinematics())
