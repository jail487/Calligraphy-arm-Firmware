#!/usr/bin/env python3
"""Interactive joint-angle and tool-tip XYZ test through the ROS driver."""
import math
import json
import os
import queue
import select
import sys
import threading
import time
from datetime import datetime, timezone

sys.path.insert(0, os.path.join(os.path.dirname(__file__), 'src', 'doghead_motion'))

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from std_srvs.srv import Trigger

from doghead_interfaces.msg import DriverSessionState, McuDiagnostics, McuJointSetpoint, McuMotorTestCommand, McuState
from doghead_motion.kinematics import DogheadKinematics
from doghead_motion.trajectory_generator import JointPvaTrajectoryGenerator
from robot_constants import (
    JOINT1_MIN_DEG, JOINT1_MAX_DEG, JOINT2_MIN_DEG, JOINT2_MAX_DEG,
    JOINT3_MIN_DEG, JOINT3_MAX_DEG, is_joint_target_valid,
    ROBOT_STATE_READY, ROBOT_STATE_RUNNING, GEAR_RATIO,
    AXIS_HEIGHT_ABOVE_BASE_MM,
)

FEEDBACK_TIMEOUT_S = 0.5
# Session is a periodic ROS status stream. Observed local DDS delivery can
# pause for about 3 s even while fresh MCU telemetry continues at 50 Hz.
SESSION_TIMEOUT_S = 5.0
MAX_SPEED_RAD_S = math.radians(5.0)
MAX_ACCEL_RAD_S2 = math.radians(10.0)
MIN_POSITION_SPEED_DEG_S = 0.1
MAX_POSITION_SPEED_DEG_S = 30.0
# Temporary host-side trip thresholds; physical output still needs MCU protection.
MAX_TRACKING_ERROR_DEG = 10.0
MAX_FEEDBACK_SPEED_DEG_S = 60.0
# A transmitted trajectory is not complete when feedback never reached target.
MAX_FINAL_POSITION_ERROR_DEG = 0.5
ANGLE_ROUNDING_TOLERANCE_DEG = 0.001
# MCU accepts 0.005 rad (~0.286 deg) around the joint envelope for home-switch
# and encoder rounding. Keep the feedback allowance slightly smaller; emitted
# setpoints remain inside the strict driver limits.
FEEDBACK_BOUNDARY_TOLERANCE_DEG = 0.25
RECOVERY_RPM = 1.0  # Output-shaft RPM; firmware motor-test mode uses integer RPM.
RECOVERY_STALL_S = 3.0
MAX_VELOCITY_TEST_JOINT_RPM = 2
MAX_VELOCITY_TEST_SECONDS = 10.0
# Keep serialized float32 values just inside the driver's position envelope.
COMMAND_BOUNDARY_MARGIN_RAD = 1e-6
JOINT_LIMITS_RAD = tuple((math.radians(lo), math.radians(hi)) for lo, hi in (
    (JOINT1_MIN_DEG, JOINT1_MAX_DEG), (JOINT2_MIN_DEG, JOINT2_MAX_DEG),
    (JOINT3_MIN_DEG, JOINT3_MAX_DEG)))


class DiagnosticRecorder:
    """Write bounded, sampled diagnostics away from the ROS callback thread."""
    def __init__(self):
        directory = os.path.join(os.path.dirname(__file__), '..', '..', 'tmp', 'fine_adjust_logs')
        os.makedirs(directory, exist_ok=True)
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
        self.path = os.path.abspath(os.path.join(directory, f'fine_adjust_{stamp}.jsonl'))
        self.file = open(self.path, 'x', encoding='utf-8', buffering=1)
        self.pending = queue.Queue(maxsize=2048)
        self.dropped = 0
        self.failed = False
        self.thread = threading.Thread(target=self._write, daemon=True)
        self.thread.start()

    def record(self, event, **fields):
        item = {'event': event, 'utc': datetime.now(timezone.utc).isoformat(),
                'monotonic_s': time.monotonic(), **fields}
        try:
            self.pending.put_nowait(item)
        except queue.Full:
            self.dropped += 1

    def _write(self):
        while True:
            item = self.pending.get()
            if item is None:
                break
            try:
                self.file.write(json.dumps(item, ensure_ascii=False, allow_nan=False) + '\n')
            except (OSError, ValueError, TypeError) as exc:
                if not self.failed:
                    print(f'診斷紀錄寫入失敗: {exc}', file=sys.stderr, flush=True)
                    self.failed = True
        self.file.close()

    def close(self):
        self.record('log_end', dropped_records=self.dropped)
        self.pending.put(None)
        self.thread.join(timeout=5.0)


def record_event(node, event, **fields):
    recorder = getattr(node, 'recorder', None)
    if recorder is not None:
        recorder.record(event, **fields)


def command_positions(values):
    """Move boundary values inside the driver's float32-safe envelope."""
    return [min(max(float(value), lo + COMMAND_BOUNDARY_MARGIN_RAD),
                hi - COMMAND_BOUNDARY_MARGIN_RAD)
            for value, (lo, hi) in zip(values, JOINT_LIMITS_RAD)]


def checked_feedback_positions(values):
    values = [float(value) for value in values]
    if len(values) != 3 or not all(math.isfinite(value) for value in values):
        raise ValueError('回授角度必須為三個有限數值')
    return command_positions(values)


def recovery_directions(values):
    """Return the direction toward the envelope for every out-of-range joint."""
    if len(values) != 3 or not all(math.isfinite(float(v)) for v in values):
        raise ValueError('回授角度必須為三個有限數值')
    tolerance = math.radians(FEEDBACK_BOUNDARY_TOLERANCE_DEG)
    return [1 if float(v) < lo - tolerance else -1 if float(v) > hi + tolerance else 0
            for v, (lo, hi) in zip(values, JOINT_LIMITS_RAD)]


def velocity_points_inward_or_within(axis, angle_rad, rpm):
    """At or beyond a limit, only a command toward the allowed range is valid."""
    lo, hi = JOINT_LIMITS_RAD[axis]
    return not ((angle_rad <= lo and rpm < 0) or (angle_rad >= hi and rpm > 0))


def make_position_generator(speed_deg_s):
    speed_deg_s = float(speed_deg_s)
    if not math.isfinite(speed_deg_s) or not MIN_POSITION_SPEED_DEG_S <= speed_deg_s <= MAX_POSITION_SPEED_DEG_S:
        raise ValueError(f'位置速度須介於 {MIN_POSITION_SPEED_DEG_S:g} 到 {MAX_POSITION_SPEED_DEG_S:g} 度/秒')
    return JointPvaTrajectoryGenerator(max_velocity=[math.radians(speed_deg_s)] * 3,
                                       max_acceleration=[MAX_ACCEL_RAD_S2] * 3)


def check_motion_feedback(state, expected):
    positions = [float(x) for x in state.measured_position_rad]
    velocities = [float(x) for x in state.measured_velocity_rad_s]
    if len(positions) != 3 or len(velocities) != 3 or not all(
            math.isfinite(x) for x in positions + velocities):
        raise ValueError('運動回授位置或速度無效，已要求停止')
    for axis in range(3):
        speed = abs(math.degrees(velocities[axis]))
        error = abs(math.degrees(float(expected[axis]) - positions[axis]))
        if speed > MAX_FEEDBACK_SPEED_DEG_S:
            raise ValueError(f'J{axis + 1} 回授速度 {speed:.1f} 度/秒超過保護上限，已要求停止')
        if error > MAX_TRACKING_ERROR_DEG:
            raise ValueError(f'J{axis + 1} 追蹤誤差 {error:.1f} 度超過保護上限，已要求停止')


class FineAdjustment(Node):
    def __init__(self):
        super().__init__('fine_adjust_test')
        self.kin = DogheadKinematics()
        self.position_speed_deg_s = math.degrees(MAX_SPEED_RAD_S)
        self.generator = make_position_generator(self.position_speed_deg_s)
        self.state = None
        self.state_at = 0.0
        self.last_seq = None
        self.last_boot = None
        self.session = None
        self.session_at = 0.0
        self.session_stamp_ns = None
        self.owns_session = False
        self.recorder = DiagnosticRecorder()
        self.last_recorded_state = 0.0
        self.last_recorded_session = 0.0
        print(f'診斷紀錄: {self.recorder.path}', flush=True)
        self.publisher = self.create_publisher(McuJointSetpoint, '/doghead/command/joint_setpoint', 10)
        self.recovery_pub = self.create_publisher(McuMotorTestCommand, '/doghead/command/motor_test', 10)
        qos = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(McuState, '/doghead/mcu/state', self._state, qos)
        self.create_subscription(McuDiagnostics, '/doghead/mcu/diagnostics', self._diagnostics, 10)
        # A reliable publisher is compatible with this Best-Effort reader.
        # Periodic state updates should not queue behind a missing DDS packet.
        self.create_subscription(DriverSessionState, '/doghead/driver/session_state', self._session, qos)
        self.arm_client = self.create_client(Trigger, '/doghead/driver/arm')
        self.stop_client = self.create_client(Trigger, '/doghead/driver/stop')

    def _state(self, msg):
        if (msg.protocol_version != 1 or not msg.agent_connected or not msg.boot_id or
                len(msg.measured_position_rad) != 3 or
                not all(math.isfinite(float(x)) for x in msg.measured_position_rad)):
            self.state_at = 0.0
            return
        if self.last_boot == msg.boot_id and self.last_seq is not None:
            diff = (int(msg.state_sequence) - self.last_seq) & 0xffffffff
            if not 0 < diff < 0x80000000:
                return
        self.last_boot = int(msg.boot_id)
        self.last_seq = int(msg.state_sequence)
        self.state = msg
        self.state_at = time.monotonic()
        if self.state_at - self.last_recorded_state >= 0.2:
            self.last_recorded_state = self.state_at
            record_event(self, 'mcu_state', boot_id=int(msg.boot_id), sequence=int(msg.state_sequence),
                         uptime_ms=int(msg.uptime_ms), safety_state=int(msg.safety_state),
                         fault_code=int(msg.fault_code), requested_enable_mask=int(msg.requested_enable_mask),
                         enable_mask=int(msg.enable_mask), physical_enable_mask=int(msg.physical_enable_mask),
                         target_rad=[float(x) for x in msg.target_position_rad],
                         applied_rad=[float(x) for x in msg.applied_position_rad],
                         measured_rad=[float(x) for x in msg.measured_position_rad],
                         velocity_rad_s=[float(x) for x in msg.measured_velocity_rad_s],
                         motor_rpm=[float(x) for x in msg.commanded_motor_rpm],
                         motor_rpm_unit='joint_rpm_requested_before_motor_driver',
                         encoder_count=[int(x) for x in msg.encoder_count],
                         pwm_hz=[int(x) for x in msg.pwm_frequency_hz], pwm_hz_is_estimate=True,
                         command_age_ms=int(msg.command_age_ms),
                         accepted_sequence=int(msg.last_accepted_command_sequence),
                         rejected_total=int(msg.rejected_command_total))

    def _diagnostics(self, msg):
        record_event(self, 'mcu_diagnostics', **{
            name: int(getattr(msg, name)) for name in msg.get_fields_and_field_types()
        })

    def _session(self, msg):
        stamp = int(msg.header.stamp.sec) * 1000000000 + int(msg.header.stamp.nanosec)
        if stamp <= 0 or (self.session_stamp_ns is not None and stamp <= self.session_stamp_ns):
            return
        self.session_stamp_ns = stamp
        self.session = msg
        self.session_at = time.monotonic()
        if self.session_at - getattr(self, 'last_recorded_session', 0.0) >= 0.2:
            self.last_recorded_session = self.session_at
            record_event(self, 'driver_session', session_id=int(msg.session_id), armed=bool(msg.armed),
                         agent_connected=bool(msg.agent_connected), shadow_mode=bool(msg.shadow_mode),
                         actuator_enabled=bool(msg.actuator_enabled), reason=msg.disarm_reason)

    def feedback(self):
        state = self.state
        if state is None or time.monotonic() - self.state_at > FEEDBACK_TIMEOUT_S:
            raise ValueError('沒有即時 MCU 回授，請檢查連線')
        if state.fault_code or state.safety_state not in (ROBOT_STATE_READY, ROBOT_STATE_RUNNING):
            raise ValueError(f'MCU 尚未就緒或有故障 (state={state.safety_state}, fault={state.fault_code})')
        return state

    def call_service(self, client, timeout=3.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise ValueError('找不到 driver 服務，請確認 driver 已啟動')
        future = client.call_async(Trigger.Request())
        event = threading.Event()
        future.add_done_callback(lambda _: event.set())
        if not event.wait(timeout):
            raise ValueError('driver 服務逾時')
        response = future.result()
        if response is None or not response.success:
            raise ValueError(response.message if response else 'driver 服務失敗')
        return response

    def stop(self):
        if not self.owns_session:
            return
        try:
            self.call_service(self.stop_client, timeout=1.0)
            self.owns_session = False
            record_event(self, 'stop_confirmed')
        except Exception as exc:
            record_event(self, 'stop_unconfirmed', error=str(exc))
            print(f'停止服務未確認: {exc}')

    def _arm(self, previous_session_id=0):
        self.owns_session = True
        self.call_service(self.arm_client)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            session = self.session
            if (session and session.armed and session.agent_connected and
                    session.protocol_version == 1 and session.session_id and
                    int(session.session_id) != previous_session_id and
                    time.monotonic() - self.session_at <= SESSION_TIMEOUT_S):
                if session.shadow_mode or not session.actuator_enabled:
                    raise ValueError('driver 目前是 shadow mode 或禁止 actuator 輸出')
                return int(session.session_id)
            time.sleep(0.02)
        raise ValueError('未收到已啟用的 driver session')

    def _check_active(self, session_id, baseline_boot, baseline_rejects):
        state = self.feedback()
        session = self.session
        if int(state.boot_id) != baseline_boot:
            raise ValueError(f'MCU 已重啟（boot {baseline_boot} → {state.boot_id}），已停止')
        if state.rejected_command_total != baseline_rejects:
            raise ValueError(f'MCU 拒絕命令次數增加（{baseline_rejects} → {state.rejected_command_total}），已停止；請查看 diagnostics')
        if session is None or time.monotonic() - self.session_at > SESSION_TIMEOUT_S:
            raise ValueError('driver session 狀態逾時，已停止')
        if not session.armed or not session.agent_connected:
            raise ValueError(f'driver 已解除啟用或斷線：{session.disarm_reason}')
        if session.shadow_mode or not session.actuator_enabled:
            raise ValueError('driver 為 shadow mode 或禁止輸出，已停止')
        if int(session.session_id) != session_id:
            raise ValueError(f'driver session 改變（{session_id} → {session.session_id}），已停止')
        return state

    def _recover_to_envelope(self, session_id, baseline_boot, baseline_rejects):
        """Move one out-of-range axis at a time toward its own limit, never outward."""
        sequence = 1
        for axis in range(3):
            state = self._check_active(session_id, baseline_boot, baseline_rejects)
            initial = float(state.measured_position_rad[axis])
            direction = recovery_directions(state.measured_position_rad)[axis]
            if direction == 0:
                continue
            lo, hi = JOINT_LIMITS_RAD[axis]
            boundary = lo if direction > 0 else hi
            best_distance = abs(initial - boundary)
            progress_at = time.monotonic()
            # Bound runtime even if feedback drifts slowly without reaching the limit.
            deadline = progress_at + min(120.0, 10.0 + math.degrees(best_distance) / 3.0)
            print(f'J{axis + 1} 超出範圍，先以 {RECOVERY_RPM:.0f} RPM 朝範圍內恢復。')
            while True:
                state = self._check_active(session_id, baseline_boot, baseline_rejects)
                current = float(state.measured_position_rad[axis])
                new_direction = recovery_directions(state.measured_position_rad)[axis]
                if new_direction == 0:
                    break
                if new_direction != direction:
                    raise ValueError(f'J{axis + 1} 越過另一側限制，已停止')
                distance = abs(current - boundary)
                if distance < best_distance - math.radians(0.03):
                    best_distance = distance
                    progress_at = time.monotonic()
                elif distance > best_distance + math.radians(0.3):
                    raise ValueError(f'J{axis + 1} 朝遠離限制的方向移動，已停止')
                if time.monotonic() - progress_at > RECOVERY_STALL_S or time.monotonic() > deadline:
                    raise ValueError(f'J{axis + 1} 未能回到範圍，已停止')
                msg = McuMotorTestCommand()
                msg.protocol_version = 1
                msg.session_id = session_id
                msg.sequence = sequence
                msg.valid_for_ms = 150
                msg.axis = axis
                msg.target_motor_rpm = direction * RECOVERY_RPM
                msg.requested_accel_rpm_s = 0.0
                msg.requested_jerk_rpm_s2 = 0.0
                msg.enable = True
                self.recovery_pub.publish(msg)
                sequence = (sequence + 1) & 0xffffffff
                time.sleep(0.05)
            # Explicitly stop before selecting another axis.
            disable = McuMotorTestCommand()
            disable.protocol_version = 1
            disable.session_id = session_id
            disable.sequence = sequence
            disable.axis = axis
            disable.enable = False
            self.recovery_pub.publish(disable)
            time.sleep(0.1)

    def velocity_test(self, axis, joint_rpm, duration_s):
        """Timed, single-axis joint RPM test; telemetry remains encoder-derived."""
        if axis not in (0, 1, 2):
            raise ValueError('軸必須為 1、2 或 3')
        if (not math.isfinite(joint_rpm) or joint_rpm != int(joint_rpm) or
                not 1 <= abs(joint_rpm) <= MAX_VELOCITY_TEST_JOINT_RPM):
            raise ValueError('速度必須是 -2、-1、1 或 2 關節 RPM')
        if not math.isfinite(duration_s) or not 0 < duration_s <= MAX_VELOCITY_TEST_SECONDS:
            raise ValueError('測試時間必須大於 0 秒且不超過 10 秒')
        state = self.feedback()
        if not velocity_points_inward_or_within(axis, float(state.measured_position_rad[axis]), joint_rpm):
            raise ValueError('回授已到達或超出邊界，只允許朝範圍內轉動')
        baseline_boot = int(state.boot_id)
        baseline_rejects = int(state.rejected_command_total)
        session = self.session
        if session is None or time.monotonic() - self.session_at > SESSION_TIMEOUT_S:
            raise ValueError('沒有即時 driver 狀態')
        if session.armed:
            raise ValueError('driver 已被啟用；請先停止其他控制程式')
        try:
            session_id = self._arm()
            started = time.monotonic()
            last_report = 0.0
            sequence = 1
            while True:
                state = self._check_active(session_id, baseline_boot, baseline_rejects)
                pos = float(state.measured_position_rad[axis])
                velocities = state.measured_velocity_rad_s
                if len(velocities) != 3 or not all(math.isfinite(float(x)) for x in velocities):
                    raise ValueError('編碼器速度回授無效')
                if not velocity_points_inward_or_within(axis, pos, joint_rpm):
                    raise ValueError('已達關節邊界，停止朝外方向')
                elapsed = time.monotonic() - started
                if elapsed >= duration_s:
                    break
                msg = McuMotorTestCommand()
                msg.protocol_version = 1
                msg.session_id = session_id
                msg.sequence = sequence
                msg.valid_for_ms = 150
                msg.axis = axis
                msg.target_motor_rpm = float(joint_rpm)
                msg.requested_accel_rpm_s = 0.0
                msg.requested_jerk_rpm_s2 = 0.0
                msg.enable = True
                self.recovery_pub.publish(msg)
                sequence = (sequence + 1) & 0xffffffff
                if elapsed - last_report >= 0.2 or sequence == 2:
                    measured_rpm = float(velocities[axis]) * 60.0 / (2.0 * math.pi)
                    print(f'J{axis + 1} t={elapsed:.1f}s  角度={math.degrees(pos):.2f}°  '
                          f'命令={joint_rpm:+.0f} 關節RPM  回授={measured_rpm:+.2f} 關節RPM  '
                          f'推算馬達軸={measured_rpm * GEAR_RATIO:+.1f} RPM', flush=True)
                    last_report = elapsed
                time.sleep(0.05)
            print('速度測試時間結束，正在停止。')
        finally:
            self.stop()

    def execute(self, target, progress=None, writing_height_guard=False):
        state = self.feedback()
        if any(recovery_directions(state.measured_position_rad)):
            raise ValueError('關節回授超出範圍；自動速度恢復已停用，請先停止並檢查歸零與機構')
        start = checked_feedback_positions(state.measured_position_rad)
        target = [float(x) for x in target]
        if not all(math.isfinite(v) for v in start + target):
            raise ValueError('角度必須為有限數值')
        if not is_joint_target_valid(*(math.degrees(v) for v in target), tolerance=ANGLE_ROUNDING_TOLERANCE_DEG):
            raise ValueError('目標角度超出設定的關節範圍')
        target = command_positions(target)
        if writing_height_guard:
            from writing_height_guard import check_approach, check_tip_joints
            check_tip_joints(self.kin, state.measured_position_rad, '起始回授筆尖')
            check_approach(self.generator, self.kin, start, target)
        record_event(self, 'move_requested', start_rad=start, target_rad=target)
        baseline_boot = int(state.boot_id)
        baseline_rejects = int(state.rejected_command_total)
        session = self.session
        if session is None or time.monotonic() - self.session_at > SESSION_TIMEOUT_S:
            raise ValueError('沒有即時 driver 狀態')
        if session.armed:
            raise ValueError('driver 已被啟用；請先停止其他控制程式')
        try:
            session_id = self._arm()
            state = self._check_active(session_id, baseline_boot, baseline_rejects)
            if writing_height_guard:
                check_tip_joints(self.kin, state.measured_position_rad, '起始移動回授筆尖')
            if any(recovery_directions(state.measured_position_rad)):
                raise ValueError('關節回授超出範圍；自動速度恢復已停用')
            duration = self.generator.compute_motion_time(start, target)
            record_event(self, 'trajectory_start', session_id=session_id, duration_s=float(duration))
            start_time = time.monotonic()
            sequence = 1
            last_recorded_command = -1.0
            last_display = -1.0
            while True:
                state = self._check_active(session_id, baseline_boot, baseline_rejects)
                elapsed = time.monotonic() - start_time
                if progress is not None and elapsed - last_display >= 0.2:
                    progress(state)
                    last_display = elapsed
                pos, vel, acc = self.generator.sample_trajectory_at_time(start, target, elapsed)
                check_motion_feedback(state, pos)
                if writing_height_guard:
                    check_tip_joints(self.kin, state.measured_position_rad, '起始移動回授筆尖')
                    check_tip_joints(self.kin, pos, '起始移動命令筆尖')
                msg = McuJointSetpoint()
                msg.protocol_version = 1
                msg.session_id = session_id
                msg.sequence = sequence
                msg.valid_for_ms = 150
                msg.enable_mask = 7
                msg.position_rad = [float(x) for x in pos]
                msg.velocity_rad_s = [float(x) for x in vel]
                msg.acceleration_rad_s2 = [float(x) for x in acc]
                self.publisher.publish(msg)
                if elapsed - last_recorded_command >= 0.2 or elapsed >= duration:
                    record_event(self, 'trajectory_command', sequence=sequence, elapsed_s=elapsed,
                                 position_rad=[float(x) for x in pos],
                                 velocity_rad_s=[float(x) for x in vel], enable_mask=int(msg.enable_mask))
                    last_recorded_command = elapsed
                sequence = (sequence + 1) & 0xffffffff
                if elapsed >= duration:
                    break
                time.sleep(0.02)
            final_state = self.feedback()
            if writing_height_guard:
                check_tip_joints(self.kin, final_state.measured_position_rad, '起始移動最終回授筆尖')
            final_rad = [float(x) for x in final_state.measured_position_rad]
            errors_deg = [math.degrees(target[i] - final_rad[i]) for i in range(3)]
            record_event(self, 'trajectory_sent', final_rad=final_rad, error_deg=errors_deg)
            if any(abs(value) > MAX_FINAL_POSITION_ERROR_DEG for value in errors_deg):
                raise ValueError('軌跡已送出但回授未到達目標，誤差 (度): ' +
                                 ', '.join(f'{value:.2f}' for value in errors_deg))
            print('軌跡已送出；結束時目標與回授誤差 (度): ' +
                  ', '.join(f'{value:.2f}' for value in errors_deg) + '。請確認實際位置。')
        except Exception as exc:
            record_event(self, 'trajectory_error', error=str(exc))
            raise
        finally:
            self.stop()


def read_numbers(prompt, count):
    values = [float(x) for x in input(prompt).replace(',', ' ').split()]
    if len(values) != count or not all(math.isfinite(x) for x in values):
        raise ValueError(f'請輸入 {count} 個有限數值')
    return values


def one_degree_target(angles, axis, direction):
    if axis not in (0, 1, 2) or direction not in (-1, 1):
        raise ValueError('無效的關節或步進方向')
    if any(recovery_directions(angles)):
        raise ValueError('有關節回授超出範圍；先檢查位置並使用既有恢復流程')
    target = checked_feedback_positions(angles)
    target[axis] = float(angles[axis]) + direction * math.radians(1.0)
    if not is_joint_target_valid(*(math.degrees(v) for v in target), tolerance=0.0):
        raise ValueError('步進目標超出關節限制，未移動')
    return target


def step_feedback_text(node, axis):
    try:
        state = node.feedback()
        values = [math.degrees(float(value)) for value in state.measured_position_rad]
        ok, xyz, _ = node.kin.forward_kinematics(*state.measured_position_rad)
        height = f' | 筆尖距底座(推算) {xyz[2] * 1000 + AXIS_HEIGHT_ABOVE_BASE_MM:.2f} mm' if ok else ' | 筆尖高度無法計算'
        return (f'J{axis + 1} 回授 {values[axis]:.2f}° | '
                f'三軸 {values[0]:.2f}, {values[1]:.2f}, {values[2]:.2f}°{height}')
    except ValueError as exc:
        return str(exc)


def one_degree_mode(node, axis):
    print('每次輸入 + 或 - 再按 Enter，會從最新回授移動 1°；q 返回。')
    print('每次步進會啟用位置控制並送出三軸位置目標；其他軸以當前回授為目標。')
    while rclpy.ok():
        if sys.stdin.isatty():
            while True:
                print('\r\x1b[2K' + step_feedback_text(node, axis) + ' | + / - / q: ', end='', flush=True)
                ready, _, _ = select.select([sys.stdin], [], [], 0.5)
                if ready:
                    choice = sys.stdin.readline()
                    if not choice:
                        raise EOFError
                    choice = choice.strip().lower()
                    break
        else:
            print(step_feedback_text(node, axis))
            choice = input('+ / - / q: ').strip().lower()
        if choice == 'q':
            print('已離開一度微調。')
            return
        if choice not in ('+', '-'):
            print('請輸入 +、- 或 q。')
            continue
        try:
            state = node.feedback()
            target = one_degree_target(state.measured_position_rad, axis, 1 if choice == '+' else -1)
            print(f'J{axis + 1} 步進目標 {math.degrees(target[axis]):.2f}°')
            record_event(node, 'one_degree_step', axis=axis + 1, direction=choice,
                         start_rad=float(state.measured_position_rad[axis]), target_rad=target[axis])
            node.execute(target, progress=lambda _: print('\r\x1b[2K' + step_feedback_text(node, axis), end='', flush=True))
            print(step_feedback_text(node, axis))
        except ValueError as exc:
            record_event(node, 'operation_error', error=str(exc))
            print(f'無法執行: {exc}')


def main():
    rclpy.init()
    node = FineAdjustment()
    def spin():
        try:
            rclpy.spin(node)
        except ExternalShutdownException:
            pass
    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    try:
        while rclpy.ok():
            print('\n[1] 單一關節角度  [2] 三關節角度  [3] 筆尖 XYZ  [4] 速度測試  [5] 設定位置速度  [6] 一度微調  [q] 離開')
            print(f'位置軌跡速度上限: {node.position_speed_deg_s:g} 度/秒')
            try:
                state = node.feedback()
                angles = [math.degrees(float(x)) for x in state.measured_position_rad]
                ok, xyz, _ = node.kin.forward_kinematics(*state.measured_position_rad)
                print('回授關節角度 (度):', ', '.join(f'{x:.2f}' for x in angles))
                if ok:
                    print('推算筆尖 XYZ（軸心座標，mm）:', ', '.join(f'{x * 1000:.2f}' for x in xyz))
                    print(f'推算筆尖距底座高度 (mm): {xyz[2] * 1000 + AXIS_HEIGHT_ABOVE_BASE_MM:.2f}')
                print(f'MCU state={state.safety_state}, fault={state.fault_code}, physical_enable_mask={state.physical_enable_mask}')
            except ValueError as exc:
                print(exc)
            choice = input('選擇: ').strip().lower()
            if choice == 'q':
                break
            try:
                if choice == '5':
                    speed = read_numbers(f'位置速度上限 ({MIN_POSITION_SPEED_DEG_S:g}–{MAX_POSITION_SPEED_DEG_S:g} 度/秒): ', 1)[0]
                    generator = make_position_generator(speed)
                    node.generator = generator
                    node.position_speed_deg_s = speed
                    record_event(node, 'position_speed_changed', speed_deg_s=speed)
                    print(f'位置軌跡速度上限已設為 {speed:g} 度/秒。')
                    continue
                if choice == '6':
                    axis_text = input('選擇關節 1/2/3: ').strip()
                    if axis_text not in ('1', '2', '3'):
                        raise ValueError('請選擇 1、2 或 3')
                    one_degree_mode(node, int(axis_text) - 1)
                    continue
                if choice == '4':
                    raise ValueError('連續速度測試因安全問題已停用；請使用位置微調')
                state = node.feedback()
                initial_angles = [float(x) for x in state.measured_position_rad]
                if choice == '1':
                    axis_text = input('選擇關節 1/2/3: ').strip()
                    if axis_text not in ('1', '2', '3'):
                        raise ValueError('請選擇 1、2 或 3')
                    angle = read_numbers('目標絕對關節角度 (度): ', 1)[0]
                    target = checked_feedback_positions(state.measured_position_rad)
                    target[int(axis_text) - 1] = math.radians(angle)
                elif choice == '2':
                    target = [math.radians(x) for x in read_numbers('輸入 J1 J2 J3 絕對角度 (度): ', 3)]
                elif choice == '3':
                    xyz_mm = read_numbers('輸入筆尖 X Y Z（軸心座標，mm）: ', 3)
                    ok, target, reason = node.kin.inverse_kinematics(*(x / 1000.0 for x in xyz_mm))
                    if not ok:
                        raise ValueError(reason)
                else:
                    print('未知選項')
                    continue
                if not is_joint_target_valid(*(math.degrees(x) for x in target), tolerance=ANGLE_ROUNDING_TOLERANCE_DEG):
                    raise ValueError('目標角度超出設定的關節範圍')
                print('目標關節角度 (度):', ', '.join(f'{math.degrees(x):.2f}' for x in target))
                estimated = node.generator.compute_motion_time(checked_feedback_positions(state.measured_position_rad), command_positions(target))
                print(f'位置軌跡速度上限: {node.position_speed_deg_s:g} 度/秒，預估軌跡時間: {estimated:.1f} 秒（不含邊界恢復）。')
                _, xyz, _ = node.kin.forward_kinematics(*target)
                print('目標筆尖 XYZ（軸心座標，mm）:', ', '.join(f'{x * 1000:.2f}' for x in xyz))
                print(f'目標筆尖距底座高度 (mm): {xyz[2] * 1000 + AXIS_HEIGHT_ABOVE_BASE_MM:.2f}')
                recovery = recovery_directions(state.measured_position_rad)
                if any(recovery):
                    raise ValueError('關節回授超出範圍；自動速度恢復已停用，請先停止並檢查歸零與機構')
                if input('確認移動？輸入 yes 執行: ').strip().lower() == 'yes':
                    current = node.feedback().measured_position_rad
                    if any(abs(float(current[i]) - initial_angles[i]) > math.radians(0.5) for i in range(3)):
                        raise ValueError('確認期間回授角度已改變，請重新輸入目標')
                    node.execute(target)
            except (ValueError, ZeroDivisionError) as exc:
                record_event(node, 'operation_error', error=str(exc))
                print(f'無法執行: {exc}')
    except (KeyboardInterrupt, EOFError):
        print('\n結束測試')
    finally:
        node.stop()
        rclpy.try_shutdown()
        thread.join(timeout=2.0)
        node.destroy_node()
        node.recorder.close()


if __name__ == '__main__':
    main()
