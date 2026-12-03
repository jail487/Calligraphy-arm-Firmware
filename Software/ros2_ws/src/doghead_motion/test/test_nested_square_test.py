import sys
from pathlib import Path
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
from nested_square_test import generate, SIDES_MM, DEPTHS_MM


def test_depth_layout_closed_squares_and_matched_baseline():
    depth=generate(); baseline=generate(True)
    assert len(depth)==len(baseline)
    assert [r['step'] for r in depth]==list(range(len(depth)))
    for a,b in zip(depth,baseline):
        assert (a['x_mm'],a['y_mm'],a['stroke'])==(b['x_mm'],b['y_mm'],b['stroke'])
        assert b['z_mm']==0
    for ring,(side,d) in enumerate(zip(SIDES_MM,DEPTHS_MM),1):
        points=[r for r in depth if r['ring']==ring]
        assert (points[0]['x_mm'],points[0]['y_mm'])==(points[-1]['x_mm'],points[-1]['y_mm'])
        assert max(r['x_mm'] for r in points)-min(r['x_mm'] for r in points)==pytest.approx(side)
        assert {r['z_mm'] for r in points}=={-d}


def test_edge_analysis_known_outward_error(tmp_path):
    import csv
    from analyze_nested_squares import summarize_edges
    path=tmp_path/'trace.csv'
    with path.open('w',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(['stroke','phase','target_x_cm','target_y_cm',
                         'measured_model_x_cm','measured_model_y_cm'])
        for y in (18,19,20,21,22):
            writer.writerow([1,'write',5,y,5.1,y])
    right=summarize_edges(path)['rings']['1']['edges']['right']
    assert right['mean_outward_error_mm']==pytest.approx(1)
    assert right['error_slope_mm_per_mm']==pytest.approx(0)
