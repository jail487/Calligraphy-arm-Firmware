import math

import pytest

from draw_calibration_square import square_canvas_data
from trajectory_mapper import TrajectoryMapper
from doghead_motion.kinematics import DogheadKinematics


def test_square_has_four_five_cm_edges_and_lifts_at_corners():
    points = TrajectoryMapper.map_bbsmg_simulation(
        square_canvas_data(), DogheadKinematics(), radial_size_cm=5, tangential_size_cm=5)
    assert len(points) == 16
    edges = []
    for i in range(4):
        lifted_start, start, end, lifted_end = points[4*i:4*i+4]
        assert [p['type'] for p in (lifted_start, start, end, lifted_end)] == ['travel', 'write', 'write', 'travel']
        delta = (end['x_cm']-start['x_cm'], end['y_cm']-start['y_cm'])
        assert math.hypot(*delta) == pytest.approx(5)
        assert start['z_cm'] == end['z_cm']
        assert lifted_start['z_cm'] == pytest.approx(start['z_cm']+1)
        assert lifted_end['z_cm'] == lifted_start['z_cm']
        edges.append(delta)
    for first, second in zip(edges, edges[1:] + edges[:1]):
        assert sum(a*b for a, b in zip(first, second)) == pytest.approx(0, abs=1e-10)
    assert points[1]['x_cm'] == points[-2]['x_cm']
    assert points[1]['y_cm'] == points[-2]['y_cm']
