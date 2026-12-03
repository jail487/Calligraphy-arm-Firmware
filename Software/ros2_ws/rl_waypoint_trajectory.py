#!/usr/bin/env python3
"""Plan timed RL CSV strokes; planning is offline unless --execute is supplied."""
import argparse
import bisect
import csv
from datetime import datetime, timezone
import math
from pathlib import Path
import sys
import time
import threading
import hashlib
import json
from asynchronous_trace import AsyncTrace

sys.path.insert(0, str(Path(__file__).resolve().parent / 'src' / 'doghead_motion' / 'doghead_motion'))
from kinematics import DogheadKinematics
from robot_constants import (PAPER_CONTACT_Z_MM, SOFTWARE_SAFE_VEL_RAD_S,
                             SOFTWARE_SAFE_ACCEL_RAD_S2)
from writing_height_guard import check_tip_z_m, check_tip_joints

DT = 0.01
STEP_S = 0.05
SOURCE_CENTER_MM = 34.56  # 1024 px * 0.0675 mm/px / 2; no XY scaling


def load_strokes(path):
    with Path(path).open(encoding='utf-8-sig', newline='') as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError('CSV contains no waypoints')
    strokes = []
    previous_step = None
    previous_stroke = None
    for row in rows:
        try:
            step, stroke = int(row['step']), int(row['stroke'])
            xyz = tuple(float(row[k]) for k in ('x_mm', 'y_mm', 'z_mm'))
        except (KeyError, ValueError, TypeError) as exc:
            raise ValueError('CSV requires integer step/stroke and numeric x_mm/y_mm/z_mm') from exc
        if not all(math.isfinite(v) for v in xyz) or xyz[2] > 1e-9:
            raise ValueError(f'Invalid coordinates at step {step}')
        if previous_step is not None and step != previous_step + 1:
            raise ValueError(f'Nonconsecutive step {step}')
        if previous_stroke is None or stroke != previous_stroke:
            if previous_stroke is not None and stroke <= previous_stroke:
                raise ValueError(f'Stroke order is not increasing at step {step}')
            strokes.append([])
        strokes[-1].append({'step': step, 'stroke': stroke, 'xyz': xyz})
        previous_step, previous_stroke = step, stroke
    return strokes


def plan(strokes, kin, center_x_mm=0.0, center_y_mm=200.0,
         source_center_mm=SOURCE_CENTER_MM, paper_z_mm=PAPER_CONTACT_Z_MM,
         lift_mm=10.0, travel_speed_mm_s=10.0, constant_depth_mm=None,
         preload_j3_deg=0.0):
    params = (center_x_mm, center_y_mm, source_center_mm, paper_z_mm, lift_mm, travel_speed_mm_s, preload_j3_deg)
    if not all(math.isfinite(v) for v in params) or lift_mm <= 0 or travel_speed_mm_s <= 0:
        raise ValueError('Invalid mapping or travel parameters')
    if not 0.0 <= preload_j3_deg <= 3.0:
        raise ValueError('preload_j3_deg must be bounded within 0..3 deg')
    if not strokes or any(not s for s in strokes):
        raise ValueError('No strokes to plan')
    if constant_depth_mm is not None and (not math.isfinite(constant_depth_mm) or constant_depth_mm < 0):
        raise ValueError('Constant depth must be finite and nonnegative')
    def map_point(p):
        x, y, z = p['xyz']
        return (center_x_mm + x - source_center_mm,
                center_y_mm + source_center_mm - y,
                paper_z_mm + z if constant_depth_mm is None else paper_z_mm - constant_depth_mm)
    mapped = [[map_point(p) for p in s] for s in strokes]
    for stroke, points in zip(strokes, mapped):
        for point, xyz in zip(stroke, points):
            check_tip_z_m(xyz[2] / 1000, f'waypoint {point["step"]}')
            ok, q, reason = kin.inverse_kinematics(*(v / 1000 for v in xyz))
            if not ok or any(not kin.limits[f'q{n+1}_min'] <= q[n] <= kin.limits[f'q{n+1}_max'] for n in range(3)):
                raise ValueError(f'Waypoint {point["step"]} unreachable: {reason}')
            check_tip_joints(kin, q, f'waypoint {point["step"]}')
    clearance = paper_z_mm + lift_mm
    # Quantize only transitions to 0.05 s, so every stroke begins on the
    # source clock and every original waypoint coincides with a command.
    events = []
    ends = []
    now = 0.0
    waypoint_times = {}
    def segment(a, b, duration, kind, stroke, step=None):
        nonlocal now
        if duration <= 0:
            return
        events.append((now, now + duration, a, b, kind, stroke, step))
        now += duration
        ends.append(now)
    def travel(a, b, stroke):
        distance = math.dist(a, b)
        if distance > 1e-12:
            # Quintic max speed is 1.875 * distance / duration.
            duration = math.ceil(max(0.4, 1.875 * distance / travel_speed_mm_s) / STEP_S - 1e-9) * STEP_S
            segment(a, b, duration, 'travel', stroke)
    first = mapped[0][0]
    initial = (first[0], first[1], clearance)
    current = initial
    for stroke, points in zip(strokes, mapped):
        above = (points[0][0], points[0][1], clearance)
        if preload_j3_deg > 0.0 and len(points) >= 2:
            # Find initial J3 heading from the first point >= 1 mm away (or last point)
            q3_0 = math.atan2(points[0][1], points[0][0])
            ref_pt = next((p for p in points[1:] if math.hypot(p[0] - points[0][0], p[1] - points[0][1]) >= 1.0), points[-1])
            dq3 = math.atan2(ref_pt[1], ref_pt[0]) - q3_0
            if abs(dq3) > 1e-4:
                r0 = math.hypot(points[0][0], points[0][1])
                theta_pre = q3_0 - math.copysign(math.radians(preload_j3_deg), dq3)
                preload_above = (r0 * math.cos(theta_pre), r0 * math.sin(theta_pre), clearance)
                travel(current, preload_above, stroke[0]['stroke'])
                travel(preload_above, above, stroke[0]['stroke'])
            else:
                travel(current, above, stroke[0]['stroke'])
        else:
            travel(current, above, stroke[0]['stroke'])
        travel(above, points[0], stroke[0]['stroke'])
        for index, point in enumerate(stroke):
            waypoint_times[round((now + index * STEP_S) / DT)] = point['step']
        for index in range(len(points) - 1):
            segment(points[index], points[index + 1], STEP_S, 'write',
                    stroke[index]['stroke'], stroke[index]['step'])
        # Single point strokes still get a short stationary sample.
        if len(points) == 1:
            segment(points[0], points[0], STEP_S, 'write', stroke[0]['stroke'], stroke[0]['step'])
        end = points[-1]
        current = (end[0], end[1], clearance)
        travel(end, current, stroke[0]['stroke'])
    if not events:
        raise ValueError('Empty trajectory')
    count = round(now / DT)
    result = []
    for i in range(count + 1):
        t = i * DT
        j = min(bisect.bisect_right(ends, t), len(events) - 1)
        start, end, a, b, kind, stroke, step = events[j]
        u = min(1.0, max(0.0, (t - start) / (end - start)))
        blend = u if kind == 'write' else u**3 * (10 + u * (-15 + 6*u))
        xyz = tuple(a[n] + (b[n] - a[n]) * blend for n in range(3))
        check_tip_z_m(xyz[2] / 1000, f'sample {i}')
        ok, q, reason = kin.inverse_kinematics(*(v / 1000 for v in xyz))
        if not ok or any(not kin.limits[f'q{n+1}_min'] <= q[n] <= kin.limits[f'q{n+1}_max'] for n in range(3)):
            raise ValueError(f'Sample {i}, stroke {stroke}: unreachable: {reason}')
        check_tip_joints(kin, q, f'sample {i}')
        result.append({'t': t, 'x': xyz[0]/10, 'y': xyz[1]/10, 'z': xyz[2]/10,
                       'q1': q[0], 'q2': q[1], 'q3': q[2], 'seg_type': kind,
                       'stroke': stroke, 'source_step': step})
        result[-1]['waypoint_step'] = waypoint_times.get(i)
        # Use the exact source coordinates at waypoint instants, including
        # final points whose next event is the upward transition.
        if i in waypoint_times:
            source = next((p for s in strokes for p in s if p['step'] == waypoint_times[i]))
            exact = map_point(source)
            if math.dist(exact, xyz) > 1e-6:
                raise ValueError('Waypoint clock alignment failed')
    # Check the actual sampled finite-difference dynamics; never hide violations
    # by clipping velocities or accelerations.
    for i, sample in enumerate(result):
        for axis in (1, 2, 3):
            vel = 0.0 if i == 0 else (sample[f'q{axis}'] - result[i-1][f'q{axis}']) / DT
            acc = 0.0 if i == 0 else (vel - result[i-1][f'v_q{axis}']) / DT
            if abs(vel) > SOFTWARE_SAFE_VEL_RAD_S + 1e-9 or abs(acc) > SOFTWARE_SAFE_ACCEL_RAD_S2 + 1e-9:
                raise ValueError(f'Sample {i}, joint {axis}: speed/acceleration limit exceeded; do not execute')
            sample[f'v_q{axis}'] = vel
            sample[f'a_q{axis}'] = acc
    return result


def retime_legacy(strokes, source_plan, kin, speed_mm_s=None, accel_mm_s2=80.0):
    """Retain source geometry and quintic transfers; retime only writing.

    Uses the existing TrajectoryPlanner's arc-length trapezoid and Hanning
    feedforward smoothing. Original 0.05 s waypoint timing is intentionally
    replaced. This adapter does not modify the original planner or source CSV.
    """
    from trajectory_planner import TrajectoryPlanner
    if not math.isfinite(accel_mm_s2) or accel_mm_s2 <= 0:
        raise ValueError('Legacy acceleration must be positive and finite')
    exact = {p['waypoint_step']: (i, p) for i,p in enumerate(source_plan)
             if p['waypoint_step'] is not None}
    lengths = []
    for stroke in strokes:
        xyz = [tuple(exact[p['step']][1][a] for a in 'xyz') for p in stroke]
        lengths.append(sum(math.dist(a,b)*10 for a,b in zip(xyz,xyz[1:])))
    source_duration = sum(max(0,len(s)-1)*STEP_S for s in strokes)
    if speed_mm_s is None:
        speed_mm_s = sum(lengths)/source_duration if source_duration > 0 else 1.0
    if not math.isfinite(speed_mm_s) or speed_mm_s <= 0:
        raise ValueError('Legacy speed must be positive and finite')
    planner = TrajectoryPlanner(dt=DT)
    result = []
    cursor = 0
    writing_samples = 0
    for stroke, length_mm in zip(strokes, lengths):
        start = exact[stroke[0]['step']][0]
        end = exact[stroke[-1]['step']][0]
        result.extend(dict(p) for p in source_plan[cursor:start])
        points = [dict(type='write', **{a+'_cm': exact[p['step']][1][a] for a in 'xyz'}) for p in stroke]
        if length_mm <= 1e-12:
            segment = [dict(source_plan[start]), dict(source_plan[end])]
        else:
            # Supply peak speed for triangular profiles too. The old helper
            # otherwise uses vmax in deceleration even if the path is short.
            vmax_cm_s = min(speed_mm_s/10, math.sqrt(length_mm/10 * accel_mm_s2/10))
            segment = planner.plan_segment(points, vmax_cm_s, accel_mm_s2/10, kin, strict=True)
            segment = planner._smooth_pva_trajectory(segment, window_len=5)
        if not segment:
            raise ValueError('Legacy planner returned an empty stroke')
        # The old profile rounds duration up to DT; its final parabolic
        # sample can fall slightly short. Restore the exact endpoint rather
        # than preserving that numerical tail retreat. Revalidate below.
        for endpoint, original in ((segment[0], source_plan[start]), (segment[-1], source_plan[end])):
            for key in ('x','y','z','q1','q2','q3'):
                endpoint[key] = original[key]
            for axis in (1,2,3):
                endpoint[f'v_q{axis}'] = 0.0
                endpoint[f'a_q{axis}'] = 0.0
        for p in segment:
            p.update(stroke=stroke[0]['stroke'], seg_type='write', source_step=None, waypoint_step=None)
        segment[0]['waypoint_step'] = stroke[0]['step']
        segment[-1]['waypoint_step'] = stroke[-1]['step']
        result.extend(segment)
        writing_samples += len(segment)
        cursor = end+1
    result.extend(dict(p) for p in source_plan[cursor:])
    for i,p in enumerate(result):
        p['t'] = i*DT
        q = [p[f'q{axis}'] for axis in (1,2,3)]
        check_tip_z_m(p['z']/100, f'legacy sample {i}')
        check_tip_joints(kin, q, f'legacy sample {i}')
        for axis in (1,2,3):
            key = f'q{axis}'
            if not kin.limits[key+'_min'] <= p[key] <= kin.limits[key+'_max']:
                raise ValueError('Legacy joint limit exceeded')
            v = 0 if i==0 else (p[key]-result[i-1][key])/DT
            old_v = 0 if i<2 else (result[i-1][key]-result[i-2][key])/DT
            a = (v-old_v)/DT
            if (abs(v)>SOFTWARE_SAFE_VEL_RAD_S or abs(a)>SOFTWARE_SAFE_ACCEL_RAD_S2 or
                    abs(p['v_'+key])>SOFTWARE_SAFE_VEL_RAD_S or abs(p['a_'+key])>SOFTWARE_SAFE_ACCEL_RAD_S2):
                raise ValueError(f'Legacy sampled dynamics exceed limits at {i}; lower speed')
    return result, dict(max_write_speed_mm_s=speed_mm_s, write_accel_mm_s2=accel_mm_s2,
                        source_write_duration_s=source_duration,
                        legacy_write_samples=writing_samples,
                        legacy_write_duration_s=(writing_samples-len(strokes))*DT,
                        transfers='same source-plan quintic samples', original_step_timing_used=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--csv', required=True)
    parser.add_argument('--center-x-mm', type=float, default=0.0)
    parser.add_argument('--center-y-mm', type=float, default=200.0)
    parser.add_argument('--source-center-mm', type=float, default=SOURCE_CENTER_MM)
    parser.add_argument('--paper-z-mm', type=float, default=PAPER_CONTACT_Z_MM)
    parser.add_argument('--lift-mm', type=float, default=10.0)
    parser.add_argument('--travel-speed-mm-s', type=float, default=10.0)
    parser.add_argument('--single-stroke', action='store_true')
    parser.add_argument('--constant-depth-mm', type=float,
                        help='Override source depths; 0 means paper contact baseline for all writing points')
    parser.add_argument('--timing-mode', choices=('source', 'legacy'), default='source')
    parser.add_argument('--legacy-write-speed-mm-s', type=float,
                        help='Legacy maximum write speed; default fits total source writing time approximately')
    parser.add_argument('--legacy-write-accel-mm-s2', type=float, default=80.0)
    parser.add_argument('--preload-j3-deg', type=float, default=0.0,
                        help='Optional bounded aerial J3 approach preload (0..3 deg) to take up J3 backlash before touchdown')
    parser.add_argument('--execute', action='store_true', help='Move the physical arm; otherwise offline only')
    parser.add_argument('--guard-j3', action='store_true', help='Log-only J3 diagnostic thresholds; independent MCU safety still applies')
    args = parser.parse_args()
    strokes = load_strokes(args.csv)
    if args.single_stroke:
        strokes = strokes[:1]
    trajectory = plan(strokes, DogheadKinematics(), args.center_x_mm, args.center_y_mm,
                      args.source_center_mm, args.paper_z_mm, args.lift_mm, args.travel_speed_mm_s,
                      constant_depth_mm=args.constant_depth_mm,
                      preload_j3_deg=args.preload_j3_deg)
    legacy_info = None
    if args.timing_mode == 'legacy':
        trajectory, legacy_info = retime_legacy(strokes, trajectory, DogheadKinematics(),
                                 args.legacy_write_speed_mm_s, args.legacy_write_accel_mm_s2)
    zs = [p['z'] * 10 for p in trajectory]
    print(f'Offline preflight OK: {len(strokes)} strokes, {sum(map(len, strokes))} waypoints, '
          f'{len(trajectory)} samples, {trajectory[-1]["t"]:.2f}s, Z {min(zs):.3f}..{max(zs):.3f} mm', flush=True)
    if args.timing_mode == 'source':
        print('Writing: 0.05 s per original step; 100 Hz; all source waypoints included; contact_s_after ignored.', flush=True)
    else:
        print(f'Legacy trapezoidal write timing + Hanning PVA; 100 Hz; {legacy_info}', flush=True)
    if args.constant_depth_mm is not None:
        print(f'Constant writing depth: {args.constant_depth_mm:g} mm (source z_mm overridden).', flush=True)
    if not args.execute:
        print('Offline only; no arm connection or movement.', flush=True)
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
    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    directory = Path(__file__).resolve().parents[2] / 'tmp' / 'rl_waypoint_logs'
    directory.mkdir(parents=True, exist_ok=True)
    logpath = directory / ('rl_' + datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ') + '.csv')
    metadata = dict(vars(args), command_period_s=DT,
                    source_step_s=STEP_S if args.timing_mode == 'source' else None,
                    legacy_info=legacy_info,
                    utc_started=datetime.now(timezone.utc).isoformat(),
                    runner_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                    executor_sha256=hashlib.sha256(Path(__file__).with_name('draw_calligraphy_yong.py').read_bytes()).hexdigest(),
                    geometry_m=[drawer.kin.R1, drawer.kin.R2, drawer.kin.R3, drawer.kin.R_tool_fwd],
                    source_sha256=hashlib.sha256(Path(args.csv).read_bytes()).hexdigest(),
                    planned_samples=len(trajectory), status='started',
                    measurement='joint-encoder FK; feedback captured before current command publication')
    meta_path = logpath.with_suffix('.json')
    meta_path.write_text(json.dumps(metadata, indent=2), encoding='utf-8')
    monitor_keys = ['sent_monotonic_s','actual_elapsed_s','send_lateness_ms','feedback_age_ms',
                    'boot_id','state_sequence','ack_sequence','feedback_uptime_ms']
    fields = ['stroke','source_step','waypoint_step','phase','time_s','target_x_cm','target_y_cm','target_z_cm',
              'measured_model_x_cm','measured_model_y_cm','measured_model_z_cm',
              'target_j1_rad','target_j2_rad','target_j3_rad','measured_j1_rad','measured_j2_rad','measured_j3_rad'] + monitor_keys
    # File I/O happens only on the trace worker, never on the command or ROS callback threads.
    trace = AsyncTrace(logpath, fields, bool(args.guard_j3))
    from doghead_interfaces.msg import McuState
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    def telemetry(msg):
        trace.put('feedback', [time.monotonic(), msg.boot_id, msg.state_sequence, msg.uptime_ms,
                  msg.last_accepted_command_sequence, msg.fault_code, msg.physical_enable_mask,
                  *msg.measured_position_rad, msg.rejected_command_total])
    subscription = drawer.create_subscription(McuState, '/doghead/mcu/state', telemetry,
                          QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT))
    from j3_tracking_monitor import J3TrackingMonitor
    j3_guard = J3TrackingMonitor(log_only=True) if args.guard_j3 else None
    metadata['j3_diagnostic_mode'] = 'log_only' if args.guard_j3 else 'disabled'
    def monitor(planned, recorded):
        trace.put('sample', [planned['stroke'], planned['source_step'], planned['waypoint_step'],
                  planned['seg_type'], recorded['t'], *recorded['target_xyz'],
                  *recorded['meas_xyz'], *recorded['target_q'], *recorded['meas_q']] +
                  [recorded[k] for k in monitor_keys])
        if j3_guard is not None:
            for event in j3_guard.update(recorded):
                event.update(time_s=recorded['t'], stroke=planned['stroke'], phase=planned['seg_type'],
                             boot_id=recorded['boot_id'], state_sequence=recorded['state_sequence'],
                             feedback_uptime_ms=recorded['feedback_uptime_ms'])
                trace.put('event', event)
    try:
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline and (drawer.state is None or drawer.session is None):
            time.sleep(.05)
        drawer.feedback()
        drawer.execute_calligraphy(trajectory, sample_period_s=DT, on_sample=monitor)
        metadata['status'] = 'completed'
    except BaseException as exc:
        now_fail = time.monotonic()
        last_state = getattr(drawer, 'state', None)
        last_session = getattr(drawer, 'session', None)
        metadata['status'] = 'interrupted_or_failed'
        metadata['error'] = repr(exc)
        metadata['failure_snapshot'] = {
            'monotonic_s': now_fail,
            'feedback_age_ms': (now_fail - drawer.state_at) * 1000.0 if getattr(drawer, 'state_at', 0.0) else None,
            'state_sequence': int(last_state.state_sequence) if last_state is not None else None,
            'uptime_ms': int(last_state.uptime_ms) if last_state is not None else None,
            'boot_id': int(last_state.boot_id) if last_state is not None else None,
            'safety_state': int(last_state.safety_state) if last_state is not None else None,
            'fault_code': int(last_state.fault_code) if last_state is not None else None,
            'ack_sequence': int(last_state.last_accepted_command_sequence) if last_state is not None else None,
            'rejected_command_total': int(last_state.rejected_command_total) if last_state is not None else None,
            'session_age_ms': (now_fail - drawer.session_at) * 1000.0 if getattr(drawer, 'session_at', 0.0) else None,
            'session_armed': bool(last_session.armed) if last_session is not None else None,
            'session_agent_connected': bool(last_session.agent_connected) if last_session is not None else None,
            'session_reason': str(last_session.disarm_reason) if last_session is not None else None,
        }
        raise
    finally:
        drawer.stop()
        drawer.recorder.close()
        rclpy.try_shutdown()
        thread.join(timeout=2)
        drawer.destroy_node()
        trace.close()
        metadata['trace_dropped'] = trace.dropped
        metadata['trace_error'] = trace.error
        metadata['trace_worker_alive'] = trace.thread.is_alive()
        metadata['recorded_samples'] = len(drawer.recordings)
        meta_path.write_text(json.dumps(metadata, indent=2), encoding='utf-8')
        print(f'Feedback log: {logpath}; dropped={trace.dropped}; trace_error={trace.error}', flush=True)
        from analyze_writing_log import summarize
        if not trace.thread.is_alive() and not trace.error:
            logpath.with_suffix('.summary.json').write_text(json.dumps(summarize(logpath), indent=2), encoding='utf-8')


if __name__ == '__main__':
    main()
