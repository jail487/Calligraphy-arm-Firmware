import csv
import hashlib
from collections import Counter

import pytest

import dab_csv_compact_test as dab
from doghead_motion.kinematics import DogheadKinematics


def test_single_dab_retains_hold_depth_and_contact_timing():
    item = {'sheet': 'M1', 'order': 1, 'block': 'main', 'x_mm': 0., 'y_mm': 200.,
            'z_mm': -37., 'depth_mm': 4., 'hold_s': .5, 'contact_time_s': 2.1,
            'reink_before': 1}
    points = dab.build_trajectory([item], DogheadKinematics())
    phases = Counter(point['seg_type'] for point in points)
    assert phases['press'] == 40 and phases['release'] == 40
    assert phases['hold'] == 25
    assert all(p['z'] == pytest.approx(-3.7) for p in points if p['seg_type'] == 'hold')
    assert points[0]['z'] == pytest.approx(-2.3) and points[-1]['z'] == pytest.approx(-2.3)
    assert all(p['sheet'] == 'M1' and p['order'] == 1 and p['reink_before'] == 1 for p in points)


def test_source_hash_order_and_compact_mapping_are_checked(tmp_path, monkeypatch):
    fields = ['sheet','order','block','x_mm','y_mm','z_mm','depth_mm','hold_s',
              'contact_time_s','reink_before','phi_deg','psi_deg']
    path = tmp_path / 'plan.csv'
    with path.open('w', encoding='utf8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields); writer.writeheader()
        for sheet, count in zip(dab.SHEETS, dab.COUNTS):
            for order in range(1, count + 1):
                writer.writerow(dict(sheet=sheet, order=order, block='test',
                                     x_mm=7.5+15*((order-1)%8), y_mm=7.5+15*((order-1)//8),
                                     z_mm=-4, depth_mm=4, hold_s=.5, contact_time_s=2.1,
                                     reink_before=0, phi_deg=0, psi_deg=0))
    monkeypatch.setattr(dab, 'EXPECTED_SHA256', hashlib.sha256(path.read_bytes()).hexdigest())
    plan = dab.load_plan(path, layout='compact')
    assert len(plan) == 174
    assert [sum(p['sheet'] == s for p in plan) for s in dab.SHEETS] == list(dab.COUNTS)
    assert plan[0]['x_mm'] == pytest.approx(-56.25)
    assert plan[0]['y_mm'] == pytest.approx(255.0)
    assert plan[0]['z_mm'] == pytest.approx(-37.0)
    sheets_plan = dab.load_plan(path, layout='sheets')
    assert sheets_plan[0]['x_mm'] == pytest.approx(-52.5)
    assert sheets_plan[0]['y_mm'] == pytest.approx(252.5)
    assert sheets_plan[1]['x_mm'] - sheets_plan[0]['x_mm'] == pytest.approx(15.0)
    assert sheets_plan[30]['x_mm'] == pytest.approx(sheets_plan[0]['x_mm'])
    path.write_text(path.read_text(encoding='utf8') + '\n', encoding='utf8')
    with pytest.raises(ValueError, match='differs'):
        dab.load_plan(path)
