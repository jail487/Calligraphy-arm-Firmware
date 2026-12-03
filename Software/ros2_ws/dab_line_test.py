#!/usr/bin/env python3
"""Single, operator-supervised dab from a four-point calibration line."""
import argparse
import csv
from datetime import datetime, timezone
import math
import os
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException

from draw_calligraphy_yong import CalligraphyYongDrawer
from fine_adjust_test import make_position_generator
from robot_constants import PAPER_CONTACT_Z_MM, SOFTWARE_SAFE_VEL_RAD_S, SOFTWARE_SAFE_ACCEL_RAD_S2
from writing_height_guard import check_tip_z_m, check_tip_joints

DEPTHS_MM = (1.0, 3.0, 5.0, 7.0)
X_MM = (-22.5, -7.5, 7.5, 22.5)
Y_MM = 200.0
DT = 0.02


def plan_one(kin, number, hold_s=0.5):
    if number not in range(1, 5):
        raise ValueError('點號必須是 1 至 4')
    x = X_MM[number - 1] / 1000.0
    y = Y_MM / 1000.0
    target_z = (PAPER_CONTACT_Z_MM - DEPTHS_MM[number - 1]) / 1000.0
    lift_z = (PAPER_CONTACT_Z_MM + 10.0) / 1000.0
    # Slow 4-second descent and ascent; 50 Hz and a stationary bottom dwell.
    phases = [(lift_z, target_z, 4.0), (target_z, target_z, hold_s),
              (target_z, lift_z, 4.0)]
    xyz = []
    for start, end, duration in phases:
        n = int(round(duration / DT))
        for i in range(n):
            u = i / n
            smooth = 10*u**3 - 15*u**4 + 6*u**5
            xyz.append((x, y, start + (end - start) * smooth))
    xyz.append((x, y, lift_z))
    result = []
    for i, (px, py, pz) in enumerate(xyz):
        check_tip_z_m(pz, f'點 {number} 預規劃筆尖')
        ok, q, reason = kin.inverse_kinematics(px, py, pz)
        if not ok or any(not kin.limits[f'q{j+1}_min'] <= q[j] <= kin.limits[f'q{j+1}_max'] for j in range(3)):
            raise ValueError(f'點 {number} 無法到達: {reason}')
        check_tip_joints(kin, q, f'點 {number} 關節筆尖')
        result.append({'t': i * DT, 'x': px * 100, 'y': py * 100, 'z': pz * 100,
                       'q1': q[0], 'q2': q[1], 'q3': q[2], 'seg_type': f'dab_{number}'})
    for i, point in enumerate(result):
        for axis in ('q1', 'q2', 'q3'):
            point['v_'+axis] = 0.0 if i == 0 else (point[axis] - result[i-1][axis]) / DT
            point['a_'+axis] = 0.0 if i == 0 else (point['v_'+axis] - result[i-1]['v_'+axis]) / DT
            if abs(point['v_'+axis]) > SOFTWARE_SAFE_VEL_RAD_S or abs(point['a_'+axis]) > SOFTWARE_SAFE_ACCEL_RAD_S2:
                raise ValueError(f'點 {number} 軌跡超過關節速度或加速度限制')
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--point', type=int, required=True, choices=range(1, 5))
    parser.add_argument('--execute', action='store_true')
    args = parser.parse_args()
    rclpy.init()
    drawer = CalligraphyYongDrawer()
    drawer.position_speed_deg_s = 5.0
    drawer.generator = make_position_generator(5.0)
    def spin():
        try:
            rclpy.spin(drawer)
        except ExternalShutdownException:
            pass
    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    logpath = None
    try:
        points = plan_one(drawer.kin, args.point)
        print(f'點 {args.point}: X={X_MM[args.point-1]:.1f}, Y={Y_MM:.1f}, '
              f'接觸 Z={PAPER_CONTACT_Z_MM:.1f}, 下壓={DEPTHS_MM[args.point-1]:.1f} mm, '
              '最低點停留 0.5 秒，執行前先至接觸面上方 10 mm。', flush=True)
        if not args.execute:
            print(f'離線規劃完成：{len(points)} 個取樣點；未發出運動命令。', flush=True)
            return
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            if drawer.state is not None and drawer.session is not None:
                break
            time.sleep(0.05)
        drawer.feedback()
        directory = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', 'tmp', 'dab_logs'))
        os.makedirs(directory, exist_ok=True)
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
        logpath = os.path.join(directory, f'dab_{stamp}_point{args.point}.csv')
        try:
            drawer.execute_calligraphy(points)
        finally:
            with open(logpath, 'x', newline='', encoding='utf-8') as stream:
                writer = csv.writer(stream)
                writer.writerow(['point', 'depth_mm', 'paper_contact_z_mm', 'time_s', 'target_x_cm',
                                 'target_y_cm', 'target_z_cm', 'measured_model_x_cm', 'measured_model_y_cm',
                                 'measured_model_z_cm', 'target_j1_rad', 'target_j2_rad', 'target_j3_rad',
                                 'measured_j1_rad', 'measured_j2_rad', 'measured_j3_rad'])
                for row in drawer.recordings:
                    writer.writerow([args.point, DEPTHS_MM[args.point-1], PAPER_CONTACT_Z_MM, row['t'],
                                     *row['target_xyz'], *row['meas_xyz'], *row['target_q'], *row['meas_q']])
            print(f'點位回授紀錄: {logpath}', flush=True)
    finally:
        drawer.stop()
        drawer.recorder.close()
        rclpy.try_shutdown()
        thread.join(timeout=2.0)
        drawer.destroy_node()


if __name__ == '__main__':
    main()
