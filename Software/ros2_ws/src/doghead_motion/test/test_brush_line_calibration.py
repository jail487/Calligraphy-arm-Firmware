import sys
from pathlib import Path
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
from brush_line_calibration import generate


@pytest.mark.parametrize('baseline,depth',[('H0','HD'),('V0','VD')])
def test_matched_geometry_and_depths(baseline,depth):
    a,b=generate(baseline),generate(depth)
    assert len(a)==len(b)==760
    assert [r['step'] for r in a]==list(range(760))
    for x,y in zip(a,b):
        assert (x['x_mm'],x['y_mm'],x['direction'],x['stroke'])==(y['x_mm'],y['y_mm'],y['direction'],y['stroke'])
        assert x['z_mm']==0
        assert abs(x['robot_x_mm'])<=40.00001 and abs(x['robot_y_mm']-200)<=40.00001
    assert {r['depth_mm'] for r in b}=={0,1,2,4,6}
    for stroke in range(1,11):
        rows=[r for r in a if r['stroke']==stroke]
        assert ((rows[-1]['x_mm']-rows[0]['x_mm'])**2+(rows[-1]['y_mm']-rows[0]['y_mm'])**2)**.5==pytest.approx(30)
