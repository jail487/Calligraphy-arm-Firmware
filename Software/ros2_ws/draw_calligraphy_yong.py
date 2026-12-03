#!/usr/bin/env python3
"""
Doghead Arm - 撖阡?蝝?偶???豢??啣神?單 (Draw Calligraphy '瘞? / Yong)
=============================================================================
?詨??寞改?
1. 摰?偶摮瘜?霈??robot_path.json 銝剔? 5 憭抒???暺帖???扎????綽?嚗 47 ?敺萇?暺?2. 50Hz ???撟單? PVA 閬?嚗????蝑楚??(travel) ??蝑撖?(write)嚗? Hanning 瞈暹郭瘨??????3. 撖阡??暹?蝝 3D 蝛粹?鋆?嚗窒?冽迤?孵耦撖行葫璅????Ｗ像?Ｘ蝔? (touch_z=-12.73, tilt=4.29, travel_z=-10.43)??4. 撟曆?瘥?鋆?嚗?撠?22簞 ???45簞 ?蔣?脰??瑕祝鋆?嚗Ⅱ靽蝝銝鼓?箇垢甇?? 60mm x 60mm ?偶????5. 憭芋撘?湛?
   - 璅∪? [1] ?? 摰?偶???詨神 (5 蝑???疵摰?嚗? 25 蝘?
   - 璅∪? [2] ? ?神蝚砌?蝑???敹恍?霅蝑?摨西?憓冽偌?箏◢)
"""

import sys
import os
import json
import math
import time
import argparse
import threading
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy

script_dir = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, script_dir)
sys.path.insert(0, os.path.join(script_dir, 'src', 'doghead_motion', 'doghead_motion'))

from doghead_interfaces.msg import (
    McuJointSetpoint,
    McuSessionControl,
    McuState,
    McuDiagnostics
)
from robot_constants import (
    PAPER_CENTER_DIRECTION_DEG,
    DEFAULT_PAPER_Z_CM,
    ENABLE_MASK_ALL_JOINTS,
    SOFTWARE_SAFE_VEL_RAD_S,
    SOFTWARE_SAFE_ACCEL_RAD_S2,
    SAFETY_STATE_MAP,
    ROBOT_STATE_READY
)
from kinematics import DogheadKinematics
from trajectory_planner import TrajectoryPlanner
from calligraphy_path import v2_physical_path
from trajectory_mapper import TrajectoryMapper
from writing_height_guard import check_tip_z_m, check_tip_joints
from fine_adjust_test import (FineAdjustment, check_motion_feedback, record_event,
                              recovery_directions, SESSION_TIMEOUT_S, make_position_generator)

import matplotlib
if not os.environ.get('DISPLAY'):
    matplotlib.use('Agg')
import matplotlib.pyplot as plt


class CalligraphyYongDrawer(FineAdjustment):
    def __init__(self):
        super().__init__()
        self.position_speed_deg_s = 15.0
        self.generator = make_position_generator(self.position_speed_deg_s)
        self.planner = TrajectoryPlanner(dt=0.02)
        self.recordings = []

    def build_yong_trajectory(self, json_path, z_touch_cm=DEFAULT_PAPER_Z_CM, z_travel_cm=None,
                              r_center_cm=20.0, size_radial_cm=6.0, size_tangential_cm=6.0,
                              tilt_diff_cm=0.0, min_press_mm=0.0, max_press_mm=0.0,
                              v_write=5.0, v_travel=7.0, a_write=20.0, a_travel=25.0,
                              single_stroke=False, json_anchor_mm=None, arm_anchor_mm=None,
                              lift_mm=10.0, paper_plane=None, horizontal_offsets_cm=(0.0,),
                              h_depth_range_mm=None, h_input_range=(0.0, 1600.0)):
        """讀取 JSON 筆劃並建構乾淨、無拖尾的 50Hz 3D 空間書法軌跡"""
        if z_travel_cm is None:
            z_travel_cm = z_touch_cm + 2.3
        if not os.path.exists(json_path):
            print(f"書法路徑檔案不存在: {json_path}")
            return None

        with open(json_path, 'r', encoding='utf-8') as f:
            data = json.load(f)

        if not horizontal_offsets_cm or not all(math.isfinite(x) for x in horizontal_offsets_cm):
            raise ValueError('Horizontal offsets must be non-empty and finite')
        shifted_layout = tuple(horizontal_offsets_cm) != (0.0,)
        if shifted_layout and (data.get('schema_version') != 'bbsmg.v2' or
                               json_anchor_mm is not None or arm_anchor_mm is not None):
            raise ValueError('Multi-position writing requires simulation bbsmg.v2 without XYZ anchors')

        if data.get('schema_version') == 'bbsmg.v2':
            if any(not math.isfinite(value) or value <= 0 for value in
                   (v_write, v_travel, a_write, a_travel)):
                raise ValueError('Speed and acceleration must be positive and finite')
            if json_anchor_mm is not None or arm_anchor_mm is not None:
                if h_depth_range_mm is not None:
                    raise ValueError('Experimental h depth mapping only supports simulation canvas mapping')
                if paper_plane is not None:
                    raise ValueError('Paper calibration cannot be combined with direct XYZ anchors')
                physical_pts = v2_physical_path(
                    data, json_anchor_mm, arm_anchor_mm, lift_mm, single_stroke)
            else:
                physical_pts = []
                for offset_cm in horizontal_offsets_cm:
                    physical_pts.extend(TrajectoryMapper.map_bbsmg_simulation(
                        data, self.kin, r_center_cm, size_radial_cm, size_tangential_cm,
                        z_touch_cm, tilt_diff_cm, lift_mm / 10.0, single_stroke, paper_plane,
                        horizontal_offset_cm=offset_cm, h_depth_range_mm=h_depth_range_mm,
                        h_input_range=h_input_range))
                # All transfers, including between characters, remain above
                # every writing point and are checked again before execution.
                clearance = max(p['z_cm'] for p in physical_pts if p['type'] == 'travel')
                for point in physical_pts:
                    if point['type'] == 'travel':
                        point['z_cm'] = clearance
                print('Simulation canvas mapped to paper; h depth mapping is experimental.' if h_depth_range_mm is not None
                      else 'Simulation canvas mapped to paper; h is not calibrated and is not used for pen pressure.')
            for index, pt in enumerate(physical_pts):
                check_tip_z_m(pt['z_cm'] / 100.0, f'路徑點 {index} 筆尖')
                try:
                    ok, _, reason = self.kin.inverse_kinematics(
                        pt['x_cm'] / 100.0, pt['y_cm'] / 100.0, pt['z_cm'] / 100.0)
                except (ValueError, ZeroDivisionError) as exc:
                    raise ValueError(f'Point {index} cannot be solved: {exc}') from exc
                if not ok:
                    raise ValueError(f'Point {index} is unreachable: {reason}')
            trajectory = self.planner.plan_full_trajectory(
                physical_pts, kin_solver=self.kin, v_write=v_write, v_travel=v_travel,
                a_write=a_write, a_travel=a_travel, strict=True)
            for index, sample in enumerate(trajectory):
                check_tip_z_m(sample['z'] / 100.0, f'軌跡點 {index} 筆尖')
                check_tip_joints(self.kin, [sample[f'q{axis}'] for axis in range(1, 4)],
                                 f'軌跡點 {index} 關節計算筆尖')
            if json_anchor_mm is None and arm_anchor_mm is None:
                for index, sample in enumerate(trajectory):
                    for axis in range(1, 4):
                        if not self.kin.limits[f'q{axis}_min'] <= sample[f'q{axis}'] <= self.kin.limits[f'q{axis}_max']:
                            raise ValueError(f'Trajectory sample {index} exceeds joint {axis} limit')
            return trajectory

        if h_depth_range_mm is not None:
            raise ValueError('Experimental h depth mapping requires bbsmg.v2')
        raw_wps = data.get('waypoints', [])
        if not raw_wps:
            return None

        # 乾淨解析成獨立的筆劃 (Strokes)
        strokes = []
        curr_stroke = []
        for wp in raw_wps:
            if wp['type'] == 'travel':
                if curr_stroke:
                    strokes.append(curr_stroke)
                    curr_stroke = []
            else:
                curr_stroke.append(wp)
        if curr_stroke:
            strokes.append(curr_stroke)

        if single_stroke and strokes:
            strokes = [strokes[0]]

        standby_rad = math.radians(PAPER_CENTER_DIRECTION_DEG)
        cos_t = math.cos(standby_rad)
        sin_t = math.sin(standby_rad)
        cx = r_center_cm * cos_t
        cy = r_center_cm * sin_t

        r_span = 6.0 * math.sqrt(2.0)
        tilt_slope = (tilt_diff_cm / r_span) if r_span > 0 else 0.0
        travel_h_cm = z_travel_cm - z_touch_cm

        def map_coord(px, py, z_json):
            u_norm = 0.5 - (py / 1024.0)
            v_norm = 0.5 - (px / 1024.0)
            u = u_norm * size_radial_cm
            v = v_norm * size_tangential_cm
            wx = cx + u * cos_t - v * sin_t
            wy = cy + u * sin_t + v * cos_t
            z_paper = z_touch_cm + tilt_slope * u
            if paper_plane is not None:
                from paper_plane import paper_height_cm
                z_paper = paper_height_cm(paper_plane, wx, wy)
            press_ratio = max(0.0, min(1.0, (abs(z_json) - 1.0) / 3.0))
            press_depth_cm = (min_press_mm + press_ratio * (max_press_mm - min_press_mm)) / 10.0
            wz = z_paper - press_depth_cm
            return wx, wy, wz, z_paper + travel_h_cm

        physical_pts = []
        for s_idx, stroke in enumerate(strokes):
            if not stroke:
                continue

            # 1. 筆劃起點
            s_start = stroke[0]
            sx, sy, sz_write, sz_air = map_coord(s_start['x'], s_start['y'], s_start['z'])

            # [空中移動] 移動到該筆起點的正上方 (空中高度)
            physical_pts.append({'type': 'travel', 'x_cm': sx, 'y_cm': sy, 'z_cm': sz_air})
            # [空中停頓] 確保到達起點正上方時速度完全歸零
            physical_pts.append({'type': 'travel', 'x_cm': sx, 'y_cm': sy, 'z_cm': sz_air})

            # [垂直下筆] 原地垂直插進紙面至指定落筆深度 (不帶水平位移)
            physical_pts.append({'type': 'write', 'x_cm': sx, 'y_cm': sy, 'z_cm': sz_write})

            # 2. [沿紙書寫] 依序走完該筆中間各點
            for wp in stroke[1:]:
                wx, wy, wz_write, _ = map_coord(wp['x'], wp['y'], wp['z'])
                physical_pts.append({'type': 'write', 'x_cm': wx, 'y_cm': wy, 'z_cm': wz_write})

            # 3. 筆劃結尾
            s_end = stroke[-1]
            ex, ey, ez_end_write, ez_air = map_coord(s_end['x'], s_end['y'], s_end['z'])

            # [垂直提筆] 在收尾點原地垂直拔高到空中高度 (徹底脫離紙面，絕不帶水平速度起飛)
            physical_pts.append({'type': 'travel', 'x_cm': ex, 'y_cm': ey, 'z_cm': ez_air})
            # [空中靜止停頓] 停留一個點確保毛筆筆尖完全彈起離開紙面，絕不牽絲
            physical_pts.append({'type': 'travel', 'x_cm': ex, 'y_cm': ey, 'z_cm': ez_air})

        print(f"生成的嚴格離散起落筆物理點數: {len(physical_pts)}")
        for index, pt in enumerate(physical_pts):
            check_tip_z_m(pt['z_cm'] / 100.0, f'路徑點 {index} 筆尖')
        pva_50hz = self.planner.plan_full_trajectory(
            physical_pts,
            kin_solver=self.kin,
            v_write=v_write,
            v_travel=v_travel,
            a_write=a_write,
            a_travel=a_travel,
            strict=True
        )
        for index, sample in enumerate(pva_50hz):
            check_tip_z_m(sample['z'] / 100.0, f'軌跡點 {index} 筆尖')
            check_tip_joints(self.kin, [sample[f'q{axis}'] for axis in range(1, 4)],
                             f'軌跡點 {index} 關節計算筆尖')
            for axis in range(1, 4):
                if not self.kin.limits[f'q{axis}_min'] <= sample[f'q{axis}'] <= self.kin.limits[f'q{axis}_max']:
                    raise ValueError(f'Trajectory sample {index} exceeds joint {axis} limit')
        return pva_50hz

    def execute_calligraphy(self, pva_50hz, sample_period_s=0.02, on_sample=None):
        if sample_period_s not in (0.01, 0.02):
            raise ValueError('Supported command periods: 0.01 or 0.02 seconds')
        if sample_period_s == 0.01 and any(not math.isclose(float(p['t']), i * sample_period_s, abs_tol=1e-7)
               for i, p in enumerate(pva_50hz)):
            raise ValueError('Trajectory times do not match command period')
        if not pva_50hz:
            raise ValueError('軌跡為空')
        first = pva_50hz[0]
        print('正在移往第一筆起點上方。', flush=True)
        for index, pt in enumerate(pva_50hz):
            check_tip_joints(self.kin, [pt[f'q{j}'] for j in (1, 2, 3)], f'執行前軌跡點 {index} 筆尖')
        self.execute([first['q1'], first['q2'], first['q3']], writing_height_guard=True)
        state = self.feedback()
        check_tip_joints(self.kin, state.measured_position_rad, '寫字開始回授筆尖')
        if max(abs(math.degrees(float(first[f'q{i+1}']) - float(state.measured_position_rad[i])))
               for i in range(3)) > 2.0:
            raise ValueError('尚未到達第一筆起點（誤差超過 2 度），已停止')
        if any(recovery_directions(state.measured_position_rad)):
            raise ValueError('關節回授超出範圍')
        baseline_boot = int(state.boot_id)
        baseline_rejects = int(state.rejected_command_total)
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            session = self.session
            if session is not None and time.monotonic() - self.session_at <= SESSION_TIMEOUT_S and not session.armed:
                break
            time.sleep(0.02)
        else:
            raise ValueError('driver 未回報已停止或狀態逾時')
        self.recordings = []
        try:
            session_id = self._arm()
            sequence = 1
            record_event(self, 'calligraphy_start', session_id=session_id, samples=len(pva_50hz))
            start_time = time.monotonic()
            last_ack = int(state.last_accepted_command_sequence)
            ack_progress_at = start_time
            for i, pt in enumerate(pva_50hz):
                due = start_time + i * sample_period_s
                delay = due - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                if time.monotonic() - due > 0.1:
                    raise ValueError('Command scheduler more than 100 ms late')
                state = self._check_active(session_id, baseline_boot, baseline_rejects)
                feedback_at = getattr(self, 'state_at', time.monotonic())
                ack = int(state.last_accepted_command_sequence)
                if ack != last_ack:
                    last_ack, ack_progress_at = ack, time.monotonic()
                elif time.monotonic() - ack_progress_at > 0.8:
                    raise ValueError('MCU 未確認新軌跡命令，已停止')
                positions = [float(pt[f'q{j}']) for j in (1, 2, 3)]
                check_motion_feedback(state, positions)
                check_tip_joints(self.kin, state.measured_position_rad, '寫字回授筆尖')
                check_tip_joints(self.kin, positions, '寫字命令筆尖')
                msg = McuJointSetpoint()
                msg.protocol_version = 1
                msg.session_id = session_id
                msg.sequence = sequence
                msg.valid_for_ms = 150
                msg.enable_mask = ENABLE_MASK_ALL_JOINTS
                msg.position_rad = positions
                msg.velocity_rad_s = [float(pt[f'v_q{j}']) for j in (1, 2, 3)]
                msg.acceleration_rad_s2 = [float(pt[f'a_q{j}']) for j in (1, 2, 3)]
                self.publisher.publish(msg)
                sent_at = time.monotonic()
                if i % 10 == 0 or i == len(pva_50hz) - 1:
                    record_event(self, 'calligraphy_command', sequence=sequence,
                                 sample=i, position_rad=positions)
                sequence = (sequence + 1) & 0xffffffff
                measured = [float(x) for x in state.measured_position_rad]
                _, xyz, _ = self.kin.forward_kinematics(*measured)
                self.recordings.append({'t': pt['t'], 'target_xyz': (pt['x'], pt['y'], pt['z']),
                                        'meas_xyz': tuple(v * 100 for v in xyz),
                                        'target_q': tuple(positions), 'meas_q': measured,
                                        'seg_type': pt.get('seg_type', 'write'),
                                        'sent_monotonic_s': sent_at,
                                        'actual_elapsed_s': sent_at - start_time,
                                        'send_lateness_ms': (sent_at - due) * 1000,
                                        'feedback_age_ms': (sent_at - feedback_at) * 1000,
                                        'boot_id': int(state.boot_id),
                                        'state_sequence': int(getattr(state, 'state_sequence', 0)),
                                        'feedback_uptime_ms': int(getattr(state, 'uptime_ms', 0)),
                                        'ack_sequence': int(state.last_accepted_command_sequence)})
                if on_sample is not None:
                    on_sample(pt, self.recordings[-1])
                deadline = start_time + (i + 1) * sample_period_s
                delay = deadline - time.monotonic()
                if delay < -0.1:
                    raise ValueError('??????????')
                if delay > 0:
                    time.sleep(delay)
            state = self._check_active(session_id, baseline_boot, baseline_rejects)
            check_tip_joints(self.kin, state.measured_position_rad, '寫字最終回授筆尖')
            record_event(self, 'calligraphy_sent', accepted_sequence=int(state.last_accepted_command_sequence),
                         final_rad=[float(v) for v in state.measured_position_rad])
            print('????????????????????')
        except Exception as exc:
            record_event(self, 'calligraphy_error', error=str(exc))
            raise
        finally:
            self.stop()
        self.plot_calligraphy_overlay()

    def plot_calligraphy_overlay(self):
        if not self.recordings:
            return

        t = [r['t'] for r in self.recordings]
        t_x = [r['target_xyz'][0] for r in self.recordings]
        m_x = [r['meas_xyz'][0] for r in self.recordings]
        t_y = [r['target_xyz'][1] for r in self.recordings]
        m_y = [r['meas_xyz'][1] for r in self.recordings]
        t_z = [r['target_xyz'][2] for r in self.recordings]
        m_z = [r['meas_xyz'][2] for r in self.recordings]

        fig, axs = plt.subplots(3, 2, figsize=(15, 12))
        fig.suptitle("Calligraphy 'Yong' Execution & Flatness Inspection (50Hz PVA)", fontsize=16)

        # 1. 2D 頠楚
        axs[0, 0].plot(t_x, t_y, 'r--', label='Target Contour', linewidth=2)
        axs[0, 0].plot(m_x, m_y, 'b-', label='Measured Contour', linewidth=1.5)
        axs[0, 0].set_title("2D Cartesian (X-Y) Trajectory Contour")
        axs[0, 0].set_xlabel("X (cm)")
        axs[0, 0].set_ylabel("Y (cm)")
        axs[0, 0].grid(True)
        axs[0, 0].legend()
        axs[0, 0].axis('equal')

        # 2. Z 擃漲餈質馱
        axs[0, 1].plot(t, t_z, 'r--', label='Target Z', linewidth=2)
        axs[0, 1].plot(t, m_z, 'b-', label='Measured Z', linewidth=1.5)
        axs[0, 1].set_title("Z Height vs Time (Pen Lift & Press)")
        axs[0, 1].set_xlabel("Time (s)")
        axs[0, 1].set_ylabel("Z (cm)")
        axs[0, 1].grid(True)
        axs[0, 1].legend()

        # 3. 銝遘??閫漲
        for j_idx, ax_name in enumerate(['J1 (Shoulder)', 'J2 (Elbow)', 'J3 (Base)']):
            row = 1 + (j_idx // 2)
            col = j_idx % 2
            ax = axs[row, col]
            t_q = [math.degrees(r['target_q'][j_idx]) for r in self.recordings]
            m_q = [math.degrees(r['meas_q'][j_idx]) for r in self.recordings]
            ax.plot(t, t_q, 'r--', label=f'Target {ax_name}', linewidth=2)
            ax.plot(t, m_q, 'b-', label=f'Measured {ax_name}', linewidth=1.5)
            ax.set_title(f"{ax_name} Position (deg)")
            ax.set_xlabel("Time (s)")
            ax.set_ylabel("Angle (deg)")
            ax.grid(True)
            ax.legend()

        # 4. 銝?隤文榆
        z_errors = [(r['meas_xyz'][2] - r['target_xyz'][2]) * 10.0 for r in self.recordings]
        axs[2, 1].plot(t, z_errors, 'm-', label='Z Tracking Error (mm)', linewidth=1.5)
        axs[2, 1].axhline(0, color='gray', linestyle='--')
        axs[2, 1].set_title("Z Axis Flatness Error (mm)")
        axs[2, 1].set_xlabel("Time (s)")
        axs[2, 1].set_ylabel("Error (mm)")
        axs[2, 1].grid(True)
        axs[2, 1].legend()

        plt.tight_layout()
        save_path = os.path.join(os.path.dirname(__file__), 'calligraphy_stroke_overlay.png')
        plt.savefig(save_path, dpi=120)
        print(f"\n?? ?葫餈質馱???歇?脣??? {save_path}")


def main():
    parser = argparse.ArgumentParser(description="Doghead Arm Calligraphy 'Yong' Drawer")
    parser.add_argument('--json', type=str, default=os.path.join(os.path.dirname(__file__), 'robot_path.json'), help="Path to character trajectory JSON")
    parser.add_argument('--json-anchor-mm', type=float, nargs=3, metavar=('X', 'Y', 'H'),
                        help='bbsmg.v2 source reference point in mm')
    parser.add_argument('--arm-anchor-mm', type=float, nargs=3, metavar=('X', 'Y', 'Z'),
                        help='matching arm reference point in mm')
    parser.add_argument('--lift-mm', type=float, default=10.0,
                        help='bbsmg.v2 travel clearance above the highest point in mm')
    parser.add_argument('--touch_z', type=float, default=DEFAULT_PAPER_Z_CM, help="Paper touch surface baseline Z in cm")
    parser.add_argument('--travel_z', type=float, default=None, help="Legacy pen lift height in cm (default: 2.3 cm above touch)")
    parser.add_argument('--tilt', type=float, default=0.0, help="Front-to-back paper height difference in cm (horizontal table: 0)")
    parser.add_argument('--radius', type=float, default=20.0, help="Distance from base center in cm (default: 20.0)")
    parser.add_argument('--size_r', type=float, default=6.0, help="Radial canvas size in cm; default uses equal XY scale")
    parser.add_argument('--size_t', type=float, default=6.0, help="Tangential canvas size in cm; default uses equal XY scale")
    parser.add_argument('--min_press', type=float, default=0.0, help="Legacy minimum press depth in mm; disabled by default")
    parser.add_argument('--max_press', type=float, default=0.0, help="Legacy maximum press depth in mm; disabled by default")
    parser.add_argument('--speed', type=float, default=5.0, help="Movement velocity in cm/s (default: 5.0)")
    parser.add_argument('--travel-speed', type=float, default=7.0, help='Travel speed in cm/s')
    parser.add_argument('--approach-speed', type=float, default=15.0, help='Initial joint approach speed in degrees/s')
    parser.add_argument('--map-h-depth-mm', type=float, nargs=2, metavar=('MIN', 'MAX'),
                        help='Experimental h-to-depth mapping in mm; larger h means deeper')
    parser.add_argument('--h-input-range', type=float, nargs=2, default=(0.0, 1600.0),
                        metavar=('MIN', 'MAX'), help='h values mapped to min/max depth, clipped outside range')
    parser.add_argument('--spacing-cm', type=float, default=7.0, help='Center-to-center horizontal spacing')
    parser.add_argument('--single-position', action='store_true', help='Write only at the original position')
    parser.add_argument('--accel', type=float, default=20.0, help="Movement acceleration in cm/s^2 (default: 20.0)")
    parser.add_argument('--single_stroke', action='store_true', default=False, help="Only test stroke 1 ('Dot') for safety verification")
    parser.add_argument('--auto_start', action='store_true', default=False, help="Directly execute without interactive prompt")
    parser.add_argument('--dry-run', action='store_true', help='Plan only; never arm or send motion commands')
    parser.add_argument('--paper-plane', help='Measured paper plane JSON; overrides touch_z and tilt')
    args = parser.parse_args()

    rclpy.init()
    drawer = CalligraphyYongDrawer()
    try:
        drawer.generator = make_position_generator(args.approach_speed)
        drawer.position_speed_deg_s = args.approach_speed
    except ValueError as exc:
        drawer.get_logger().error(str(exc))
        drawer.recorder.close()
        drawer.destroy_node()
        rclpy.try_shutdown()
        return 1

    def spin():
        try:
            rclpy.spin(drawer)
        except ExternalShutdownException:
            pass
    spin_thread = threading.Thread(target=spin, daemon=True)
    spin_thread.start()

    print("\n" + "=" * 76)
    print("  ??儭? Doghead Arm - 撖阡?蝝?偶???豢??啣神撌亙")
    print("=" * 76)
    print("甇?蝑? STM32 MCU ?葫?? (50Hz)...")

    for _ in range(100):
        if (drawer.state is not None and time.monotonic() - drawer.state_at <= 0.5 and
                (args.dry_run or (drawer.session is not None and
                                  time.monotonic() - drawer.session_at <= SESSION_TIMEOUT_S))):
            break
        time.sleep(0.1)

    if drawer.state is None or time.monotonic() - drawer.state_at > 0.5:
        pass
        try:
            rclpy.shutdown()
        except Exception:
            pass
        return 1

    print(f"? ????? STM32嚗???函??? {SAFETY_STATE_MAP.get(drawer.state.safety_state, '?芰')}")

    try:
        plane = None
        if args.paper_plane:
            with open(args.paper_plane, encoding='utf-8') as stream:
                plane = json.load(stream)
            expected_geometry = [drawer.kin.R1, drawer.kin.R2, drawer.kin.R3, drawer.kin.R_tool_fwd]
            if plane.get('link_lengths_m') != expected_geometry:
                raise ValueError('Paper calibration geometry differs; recalibrate with the current mechanism')
            print('Using measured paper plane; fixed height and tilt defaults are overridden.')
        if not math.isfinite(args.spacing_cm) or args.spacing_cm <= 0:
            raise ValueError('Character spacing must be positive and finite')
        offsets = [0.0] if args.single_position else [0.0, args.spacing_cm, -args.spacing_cm]
        pva_50hz = drawer.build_yong_trajectory(
            json_path=args.json,
            z_touch_cm=args.touch_z,
            z_travel_cm=args.travel_z,
            r_center_cm=args.radius,
            size_radial_cm=args.size_r,
            size_tangential_cm=args.size_t,
            tilt_diff_cm=args.tilt,
            min_press_mm=args.min_press,
            max_press_mm=args.max_press,
            v_write=args.speed,
            v_travel=args.travel_speed,
            a_write=args.accel,
            a_travel=25.0,
            single_stroke=args.single_stroke,
            json_anchor_mm=args.json_anchor_mm,
            arm_anchor_mm=args.arm_anchor_mm,
            lift_mm=args.lift_mm,
            paper_plane=plane,
            horizontal_offsets_cm=offsets,
            h_depth_range_mm=args.map_h_depth_mm,
            h_input_range=args.h_input_range,
        )
    except (ValueError, ZeroDivisionError) as exc:
        drawer.get_logger().error(f'Cannot prepare trajectory: {exc}')
        drawer.destroy_node()
        rclpy.try_shutdown()
        return 1

    if not pva_50hz:
        pass
        try:
            rclpy.shutdown()
        except Exception:
            pass
        return 1

    planned_z_mm = [float(point['z']) * 10.0 for point in pva_50hz]
    height_mode = ('paper_plane' if plane is not None else
                   'xyz_anchors' if args.json_anchor_mm is not None or args.arm_anchor_mm is not None
                   else 'fixed_paper')
    print(f'Height mode: {height_mode}; touch Z setting: {args.touch_z * 10.0:.2f} mm; '
          f'planned Z range: {min(planned_z_mm):.2f} to {max(planned_z_mm):.2f} mm; '
          f'write speed limit: {args.speed:.2f} cm/s', flush=True)
    record_event(drawer, 'calligraphy_plan', json_path=args.json, height_mode=height_mode,
                 touch_z_setting_mm=args.touch_z * 10.0,
                 planned_z_min_mm=min(planned_z_mm), planned_z_max_mm=max(planned_z_mm),
                 write_speed_cm_s=args.speed, write_accel_cm_s2=args.accel,
                 travel_speed_cm_s=args.travel_speed, travel_accel_cm_s2=25.0,
                 approach_speed_deg_s=drawer.position_speed_deg_s,
                 horizontal_offsets_cm=offsets,
                 h_depth_range_mm=args.map_h_depth_mm, h_input_range=args.h_input_range,
                 samples=len(pva_50hz), dry_run=args.dry_run)
    print(f'Character horizontal offsets (cm), in execution order: {offsets}', flush=True)
    print(f'Approach speed limit: {drawer.position_speed_deg_s:g} deg/s; '
          f'write acceleration: {args.accel:g} cm/s^2; '
          f'planned writing duration: {len(pva_50hz) * 0.02:.2f} s', flush=True)

    try:
        if args.dry_run:
            print(f'離線規劃完成：{len(pva_50hz)} 個軌跡點；未啟用馬達。')
        elif args.auto_start:
            drawer.execute_calligraphy(pva_50hz)
        else:
            confirm = input('\n輸入 yes 開始移動，其他輸入取消: ').strip().lower()
            if confirm != 'yes':
                return
            else:
                drawer.execute_calligraphy(pva_50hz)
    except KeyboardInterrupt:
        print("\n雿輻?葉?瑕銵?..")
    finally:
        drawer.stop()
        drawer.recorder.close()
        rclpy.try_shutdown()
        spin_thread.join(timeout=2.0)
        drawer.destroy_node()


if __name__ == '__main__':
    sys.exit(main())



