import pytest

from paper_plane import fit_paper_plane, paper_height_cm
from trajectory_mapper import TrajectoryMapper
from doghead_motion.kinematics import DogheadKinematics


def test_fit_predicts_measured_plane_at_unsampled_location():
    xy = [(-30, 175), (30, 175), (-30, 225), (30, 225), (0, 200)]
    points = [(x, y, .05*x - .1*y - 170) for x, y in xy]
    plane = fit_paper_plane(points)
    assert paper_height_cm(plane, 1.5, 21) == pytest.approx(-19.025)
    assert plane['max_residual_mm'] < 1e-9


def test_calibration_rejects_collinear_points_and_nonplanar_contacts():
    with pytest.raises(ValueError, match='two directions'):
        fit_paper_plane([(0, 0, 0), (10, 0, 0), (20, 0, 0)])
    with pytest.raises(ValueError, match='residual'):
        fit_paper_plane([(-30, 175, -190), (30, 175, -190),
                         (-30, 225, -190), (30, 225, -190), (0, 200, -180)])


def test_mapping_is_planar_and_calibration_overrides_legacy_tilt():
    data = {'schema_version': 'bbsmg.v2', 'strokes': [{'order': 0, 'points': [
        {'x': 100, 'y': 400, 'h': 100}, {'x': 900, 'y': 400, 'h': 200}]}]}
    kin = DogheadKinematics()
    default = TrajectoryMapper.map_bbsmg_simulation(data, kin, paper_z_cm=-19.23, tilt_diff_cm=4.29)
    writes = [p for p in default if p['type'] == 'write']
    assert writes[0]['z_cm'] == pytest.approx(writes[1]['z_cm'])
    plane = fit_paper_plane([(-30, 175, -192.3), (30, 175, -192.3),
                             (-30, 225, -192.3), (30, 225, -192.3), (0, 200, -192.3)])
    mapped = TrajectoryMapper.map_bbsmg_simulation(data, kin, paper_plane=plane)
    for p in mapped:
        assert p['z_cm'] == pytest.approx(-18.23 if p['type'] == 'travel' else -19.23)
