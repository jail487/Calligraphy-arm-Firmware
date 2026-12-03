import math

import pytest

from trajectory_mapper import TrajectoryMapper
from doghead_motion.kinematics import DogheadKinematics
from robot_constants import DEFAULT_PAPER_Z_CM


def test_simulation_mapping_uses_current_kinematics_and_clearance():
    data = {'schema_version': 'bbsmg.v2', 'strokes': [
        {'order': 0, 'points': [{'x': 428, 'y': 76, 'h': 500},
                                 {'x': 450, 'y': 100, 'h': 1500}]},
        {'order': 1, 'points': [{'x': 600, 'y': 500, 'h': 300}]},
    ]}
    kin = DogheadKinematics()
    pts = TrajectoryMapper.map_bbsmg_simulation(data, kin)
    assert [p['type'] for p in pts] == ['travel', 'write', 'write', 'travel', 'travel', 'write', 'travel']
    assert pts[0]['z_cm'] == pts[3]['z_cm'] == pts[4]['z_cm'] == pts[-1]['z_cm']
    assert pts[0]['z_cm'] >= max(p['z_cm'] for p in pts if p['type'] == 'write') + 1.0 - 1e-9
    for p in pts:
        ok, q, _ = kin.inverse_kinematics(p['x_cm']/100, p['y_cm']/100, p['z_cm']/100)
        assert ok
        assert all(kin.limits[f'q{i+1}_min'] <= angle <= kin.limits[f'q{i+1}_max'] for i, angle in enumerate(q))
    data['strokes'][0]['points'][0]['h'] = 99999
    assert TrajectoryMapper.map_bbsmg_simulation(data, kin) == pts


def test_mapping_fails_closed_for_invalid_or_unreachable_input():
    data = {'schema_version': 'bbsmg.v2', 'strokes': [{'order': 0, 'points': [{'x': 500, 'y': 500, 'h': 1}]}]}
    with pytest.raises(ValueError, match='workspace'):
        TrajectoryMapper.map_bbsmg_simulation(data, DogheadKinematics(), center_radius_cm=100)
    data['strokes'][0]['points'][0]['h'] = math.nan
    with pytest.raises(ValueError, match='Non-finite'):
        TrajectoryMapper.map_bbsmg_simulation(data, DogheadKinematics())


def test_default_canvas_preserves_xy_ratio_and_has_no_height_compensation():
    data = {'schema_version': 'bbsmg.v2', 'strokes': [{'order': 0, 'points': [
        {'x': 400, 'y': 400, 'h': 100}, {'x': 500, 'y': 500, 'h': 9999}]}]}
    points = TrajectoryMapper.map_bbsmg_simulation(data, DogheadKinematics())
    a, b = [p for p in points if p['type'] == 'write']
    # J3=90 rotates the two paper axes but keeps their scale identical.
    assert abs(b['x_cm'] - a['x_cm']) == pytest.approx(100 * 6 / 1024)
    assert abs(b['y_cm'] - a['y_cm']) == pytest.approx(100 * 6 / 1024)
    assert a['z_cm'] == b['z_cm'] == DEFAULT_PAPER_Z_CM
    assert b['x_cm'] > a['x_cm']  # image right -> physical right
    assert b['y_cm'] < a['y_cm']  # image down -> toward the base


def test_experimental_h_mapping_limits_depth_and_preserves_paper_clearance():
    data = {'schema_version': 'bbsmg.v2', 'strokes': [{'order': 0, 'points': [
        {'x': 400, 'y': 400, 'h': -100}, {'x': 500, 'y': 500, 'h': 800},
        {'x': 600, 'y': 600, 'h': 1800}]}]}
    points = TrajectoryMapper.map_bbsmg_simulation(
        data, DogheadKinematics(), h_depth_range_mm=(0.5, 1.5))
    writes = [p['z_cm'] for p in points if p['type'] == 'write']
    assert writes == pytest.approx([DEFAULT_PAPER_Z_CM - .05,
                                    DEFAULT_PAPER_Z_CM - .10,
                                    DEFAULT_PAPER_Z_CM - .15])
    assert all(p['z_cm'] == pytest.approx(DEFAULT_PAPER_Z_CM + 1.0)
               for p in points if p['type'] == 'travel')


@pytest.mark.parametrize('depths', [(-1, 1), (2, 1), (0, float('nan'))])
def test_h_mapping_rejects_invalid_depth_range(depths):
    data = {'schema_version': 'bbsmg.v2', 'strokes': [{'order': 0, 'points': [
        {'x': 500, 'y': 500, 'h': 800}]}]}
    with pytest.raises(ValueError, match='mapping range'):
        TrajectoryMapper.map_bbsmg_simulation(data, DogheadKinematics(), h_depth_range_mm=depths)


@pytest.mark.parametrize('offset', [-7.0, 7.0])
def test_horizontal_character_shift_preserves_shape_and_height(offset):
    data = {'schema_version': 'bbsmg.v2', 'strokes': [{'order': 0, 'points': [
        {'x': 400, 'y': 400, 'h': 100}, {'x': 500, 'y': 500, 'h': 100}]}]}
    kin = DogheadKinematics()
    center = TrajectoryMapper.map_bbsmg_simulation(data, kin)
    shifted = TrajectoryMapper.map_bbsmg_simulation(data, kin, horizontal_offset_cm=offset)
    assert len(center) == len(shifted)
    for original, moved in zip(center, shifted):
        assert moved['x_cm'] == pytest.approx(original['x_cm'] + offset)
        assert moved['y_cm'] == original['y_cm']
        assert moved['z_cm'] == original['z_cm']
        assert moved['type'] == original['type']


def test_horizontal_offset_rejects_unreachable_character():
    data = {'schema_version': 'bbsmg.v2', 'strokes': [{'order': 0, 'points': [
        {'x': 500, 'y': 500, 'h': 100}]}]}
    with pytest.raises(ValueError, match='workspace'):
        TrajectoryMapper.map_bbsmg_simulation(data, DogheadKinematics(), horizontal_offset_cm=100)
