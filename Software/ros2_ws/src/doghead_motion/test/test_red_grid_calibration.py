import csv
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from doghead_motion.kinematics import DogheadKinematics
from red_grid_calibration import (
    ALLOWED_DEPTHS_MM,
    DEFAULT_PAPER_Z_MM,
    LINE_LENGTH_MM,
    SHEETS,
    generate_all,
)
from rl_waypoint_trajectory import load_strokes, plan, retime_legacy


def test_latin_square_balance_for_sheet_a_and_b():
    for name in ('sheet_A_latin_H', 'sheet_B_latin_V'):
        rows, lines = SHEETS[name]()
        dots = [l for l in lines if l['role'] == 'static_fiducial_dot']
        strokes = [l for l in lines if l['role'] != 'static_fiducial_dot']
        assert len(dots) == 4
        assert len(strokes) == 9
        assert all(line['depth_mm'] in ALLOWED_DEPTHS_MM for line in lines)
        # Every row and every column must contain depths {0, 1, 2} exactly once
        by_row = {}
        by_col = {}
        for line in strokes:
            cx, cy = line['center_paper_mm']
            by_row.setdefault(cy, []).append(line['depth_mm'])
            by_col.setdefault(cx, []).append(line['depth_mm'])
        assert len(by_row) == 3 and len(by_col) == 3
        for depths in by_row.values():
            assert sorted(depths) == [0, 1, 2]
        for depths in by_col.values():
            assert sorted(depths) == [0, 1, 2]


def test_sheet_c_has_opposite_pairs_and_heldout_diagonals():
    _, lines = SHEETS['sheet_C_validation']()
    dots = [l for l in lines if l['role'] == 'static_fiducial_dot']
    strokes = [l for l in lines if l['role'] != 'static_fiducial_dot']
    assert len(dots) == 4
    assert len(strokes) == 10
    assert all(line['depth_mm'] in ALLOWED_DEPTHS_MM for line in lines)
    diags = [l for l in strokes if l['direction'].startswith('DIAG_')]
    assert len(diags) == 2
    for d in diags:
        assert math.isclose(math.hypot(*d['delta_paper_mm']), LINE_LENGTH_MM, abs_tol=1e-6)


def test_all_red_grid_sheets_pass_offline_preflight(tmp_path):
    generated = generate_all(tmp_path)
    kin = DogheadKinematics()
    for name, info in generated.items():
        strokes = load_strokes(info['csv'])
        source = plan(strokes, kin, paper_z_mm=DEFAULT_PAPER_Z_MM)
        legacy, _ = retime_legacy(strokes, source, kin, speed_mm_s=8.0, accel_mm_s2=80.0)
        assert legacy, f'{name} returned empty trajectory'
        # Verify bounds stay well within 120 x 120 mm around (0, 200) and Z in [-31, -19] mm
        for pt in legacy:
            x_mm, y_mm, z_mm = pt['x'] * 10.0, pt['y'] * 10.0, pt['z'] * 10.0
            assert -60.0 <= x_mm <= 60.0
            assert 140.0 <= y_mm <= 260.0
            assert -31.0 - 1e-6 <= z_mm <= -19.0 + 1e-6


def test_j3_aerial_preload_eliminates_touchdown_reversal(tmp_path):
    generated = generate_all(tmp_path)
    kin = DogheadKinematics()
    strokes = load_strokes(generated['sheet_D_backlash_verify']['csv'])
    source = plan(strokes, kin, paper_z_mm=DEFAULT_PAPER_Z_MM, preload_j3_deg=2.0)
    legacy, _ = retime_legacy(strokes, source, kin, speed_mm_s=8.0, accel_mm_s2=80.0)
    # For every horizontal stroke (1..4), the final aerial approach before descent must move J3 in same direction as writing
    for s_id in (1, 2, 3, 4):
        w_pts = [p for p in legacy if p['stroke'] == s_id and p['seg_type'] == 'write']
        t_pts = [p for p in legacy if p['stroke'] == s_id and p['seg_type'] == 'travel' and p['t'] < w_pts[0]['t']]
        # Last aerial segment moving in XY (z == -1.9 cm)
        xy_travel = [p for p in t_pts if math.isclose(p['z'], -1.9, abs_tol=1e-4)]
        assert len(xy_travel) >= 2
        dq_write = w_pts[-1]['q3'] - w_pts[0]['q3']
        # Look at last 10 samples of XY aerial approach
        dq_approach = xy_travel[-1]['q3'] - xy_travel[max(0, len(xy_travel) - 10)]['q3']
        assert dq_write * dq_approach > 0.0, f'Stroke {s_id} still reverses J3 at touchdown'
