#!/usr/bin/env python3
"""Prepare or execute the reviewed five-sheet dab plan; preflight never moves hardware."""
import argparse
import csv
from datetime import datetime, timezone
import hashlib
import math
import os
from pathlib import Path
import sys
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parent / 'src' / 'doghead_motion'))
from doghead_motion.kinematics import DogheadKinematics
from robot_constants import PAPER_CONTACT_Z_MM, SOFTWARE_SAFE_VEL_RAD_S, SOFTWARE_SAFE_ACCEL_RAD_S2
from writing_height_guard import check_tip_z_m, check_tip_joints

DT = 0.02
SHEETS = ('R', 'M1', 'M2', 'M3', 'M4')
COUNTS = (30, 36, 36, 36, 36)
OFFSETS = {'R': (-30., 40.), 'M1': (30., 40.), 'M2': (-30., 0.),
           'M3': (30., 0.), 'M4': (-30., -40.)}
EXPECTED_SHA256 = '817b03362c877d5b7a30aa15db746ad1bc1322a92e4be37ea18d899c58a757fc'


def load_plan(path, layout='sheets'):
    path = Path(path)
    if hashlib.sha256(path.read_bytes()).hexdigest() != EXPECTED_SHA256:
        raise ValueError('CSV differs from the reviewed source; regenerate and review the plan')
    with path.open(encoding='utf-8-sig', newline='') as stream:
        rows = list(csv.DictReader(stream))
    if len(rows) != sum(COUNTS):
        raise ValueError('Unexpected number of CSV rows')
    if layout not in ('sheets', 'compact'):
        raise ValueError('Unsupported layout')
    plan = []
    index = 0
    for sheet, count in zip(SHEETS, COUNTS):
        ox, oy = OFFSETS[sheet]
        for order in range(1, count + 1):
            row = rows[index]; index += 1
            if row['sheet'] != sheet or int(row['order']) != order:
                raise ValueError('Unexpected sheet/order sequence')
            x, y, z, depth, hold, contact = (float(row[key]) for key in
                ('x_mm', 'y_mm', 'z_mm', 'depth_mm', 'hold_s', 'contact_time_s'))
            if not all(math.isfinite(v) for v in (x, y, z, depth, hold, contact)):
                raise ValueError('Nonfinite CSV value')
            if not (0 <= x <= 120 and 0 <= y <= 120 and 0 <= depth <= 8 and hold > 0):
                raise ValueError('CSV point outside reviewed range')
            if abs(z + depth) > 1e-6 or abs(contact - (hold + 0.4 * depth)) > 1e-6:
                raise ValueError('Unexpected Z/depth/contact-time relation')
            if row['reink_before'] not in ('0', '1'):
                raise ValueError('Invalid reink flag')
            if float(row['phi_deg']) != 0 or float(row['psi_deg']) != 0:
                raise ValueError('Nonzero pen angles are not supported')
            mapped_x = ox + (x - 60) * .5 if layout == 'compact' else x - 60
            mapped_y = 200 + oy + (37.5 - y) * .5 if layout == 'compact' else 260 - y
            plan.append({'sheet': sheet, 'order': order, 'block': row['block'],
                         'x_mm': mapped_x, 'y_mm': mapped_y,
                         'z_mm': PAPER_CONTACT_Z_MM - depth,
                         'depth_mm': depth, 'hold_s': hold,
                         'contact_time_s': contact, 'reink_before': int(row['reink_before'])})
    return plan


def build_trajectory(plan, kin):
    """Sample all travel, contact, hold and lift at 50 Hz and validate IK."""
    if not plan:
        raise ValueError('Empty plan')
    lift = PAPER_CONTACT_Z_MM + 10.0
    points = []

    def emit(x, y, z, item, phase):
        check_tip_z_m(z / 1000., f"{item['sheet']}-{item['order']} {phase}")
        ok, q, reason = kin.inverse_kinematics(x / 1000., y / 1000., z / 1000.)
        if not ok or any(not kin.limits[f'q{i+1}_min'] <= q[i] <= kin.limits[f'q{i+1}_max'] for i in range(3)):
            raise ValueError(f"{item['sheet']}-{item['order']} {phase}: {reason}")
        check_tip_joints(kin, q, f"{item['sheet']}-{item['order']} {phase}")
        points.append({'t': len(points) * DT, 'x': x / 10., 'y': y / 10., 'z': z / 10.,
                       'q1': q[0], 'q2': q[1], 'q3': q[2], 'seg_type': phase,
                       'sheet': item['sheet'], 'order': item['order'],
                       'depth_mm': item['depth_mm'], 'hold_s': item['hold_s'],
                       'contact_time_s': item['contact_time_s'], 'block': item['block'],
                       'reink_before': item['reink_before']})

    def segment(a, b, seconds, item, phase):
        steps = max(1, int(math.ceil(seconds / DT)))
        for i in range(1, steps + 1):
            u = i / steps
            s = 10*u**3 - 15*u**4 + 6*u**5
            emit(*(a[j] + (b[j] - a[j]) * s for j in range(3)), item, phase)

    first = plan[0]
    prev = (first['x_mm'], first['y_mm'], lift)
    emit(*prev, first, 'travel')
    for item in plan:
        x, y, z, depth = item['x_mm'], item['y_mm'], item['z_mm'], item['depth_mm']
        above = (x, y, lift); surface = (x, y, PAPER_CONTACT_Z_MM); bottom = (x, y, z)
        distance = math.hypot(above[0] - prev[0], above[1] - prev[1])
        if distance:
            segment(prev, above, max(.5, 1.875 * distance / 20.), item, 'travel')
        segment(above, surface, 2., item, 'approach')
        if depth:
            segment(surface, bottom, depth / 5., item, 'press')
        for _ in range(round(item['hold_s'] / DT)):
            emit(*bottom, item, 'hold')
        if depth:
            segment(bottom, surface, depth / 5., item, 'release')
        segment(surface, above, 2., item, 'lift')
        prev = above
    for i, point in enumerate(points):
        for axis in ('q1', 'q2', 'q3'):
            point['v_' + axis] = 0. if i == 0 else (point[axis] - points[i-1][axis]) / DT
            point['a_' + axis] = 0. if i == 0 else (point['v_' + axis] - points[i-1]['v_' + axis]) / DT
            if abs(point['v_' + axis]) > SOFTWARE_SAFE_VEL_RAD_S or abs(point['a_' + axis]) > SOFTWARE_SAFE_ACCEL_RAD_S2:
                raise ValueError(f"{point['sheet']}-{point['order']}: joint velocity/acceleration limit")
    return points


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--csv', required=True, help='Original reviewed dab_plan_v1.csv')
    parser.add_argument('--sheet', choices=SHEETS, help='One sheet; required for hardware execution')
    parser.add_argument('--layout', choices=('sheets', 'compact'), default='sheets')
    parser.add_argument('--execute', action='store_true', help='Move hardware; omit for offline preflight')
    args = parser.parse_args()
    if args.execute and (args.layout != 'sheets' or args.sheet is None):
        parser.error('實機執行必須選擇單一 --sheet，並使用 sheets 配置')
    full_plan = load_plan(args.csv, layout=args.layout)
    plan = [item for item in full_plan if args.sheet is None or item['sheet'] == args.sheet]
    if args.sheet is None and args.layout == 'sheets':
        # Five separate preflights, not an automatic run across sheets.
        for sheet in SHEETS:
            sheet_plan = [item for item in plan if item['sheet'] == sheet]
            checked = build_trajectory(sheet_plan, DogheadKinematics())
            print(f'{sheet}: {len(sheet_plan)} 點、{len(checked)} 取樣、約 {len(checked)*DT/60:.1f} 分鐘', flush=True)
        print(f'全部 {len(plan)} 點預檢完成；各組需換紙、重新對位。', flush=True)
        return
    trajectory = build_trajectory(plan, DogheadKinematics())
    print(f'預檢完成：{len(plan)} 點、{len(trajectory)} 取樣、預計 {len(trajectory)*DT/60:.1f} 分鐘；'
          f'基準 Z={PAPER_CONTACT_Z_MM:g} mm，補墨標記只記錄、不暫停。', flush=True)
    if not args.execute:
        print('未連接或啟動手臂。', flush=True)
        return

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from draw_calligraphy_yong import CalligraphyYongDrawer
    from fine_adjust_test import make_position_generator
    rclpy.init()
    drawer = CalligraphyYongDrawer()
    drawer.position_speed_deg_s = 5.0
    drawer.generator = make_position_generator(5.0)
    def spin():
        try:
            rclpy.spin(drawer)
        except ExternalShutdownException:
            pass
    thread = threading.Thread(target=spin, daemon=True); thread.start()
    directory = Path(__file__).resolve().parents[2] / 'tmp' / 'dab_logs'
    directory.mkdir(parents=True, exist_ok=True)
    logpath = directory / ('dab_' + args.sheet + '_' + datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ') + '.csv')
    try:
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline and (drawer.state is None or drawer.session is None):
            time.sleep(.05)
        drawer.feedback()
        drawer.execute_calligraphy(trajectory)
    finally:
        with logpath.open('x', encoding='utf-8', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['sheet','order','phase','depth_mm','hold_s','contact_time_s','reink_before',
                             'time_s','target_x_cm','target_y_cm','target_z_cm','measured_model_x_cm',
                             'measured_model_y_cm','measured_model_z_cm','target_j1_rad','target_j2_rad',
                             'target_j3_rad','measured_j1_rad','measured_j2_rad','measured_j3_rad'])
            for planned, recorded in zip(trajectory, drawer.recordings):
                writer.writerow([planned[k] for k in ('sheet','order','seg_type','depth_mm','hold_s',
                                                        'contact_time_s','reink_before')] +
                                [recorded['t'], *recorded['target_xyz'], *recorded['meas_xyz'],
                                 *recorded['target_q'], *recorded['meas_q']])
        print(f'回授紀錄: {logpath}', flush=True)
        drawer.stop(); drawer.recorder.close(); rclpy.try_shutdown(); thread.join(timeout=2); drawer.destroy_node()


if __name__ == '__main__':
    main()
