import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('doghead_interfaces.msg')

path = Path(__file__).resolve().parents[3] / 'fine_adjust_test.py'
spec = importlib.util.spec_from_file_location('fine_adjust_test', path)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def test_step_display_reports_tip_height_above_base():
    state = SimpleNamespace(measured_position_rad=[0.0, 0.0, 0.0])
    kin = SimpleNamespace(forward_kinematics=lambda *_: (True, (0.0, 0.0, 0.06331), 'OK'))
    node = SimpleNamespace(feedback=lambda: state, kin=kin)
    assert '筆尖距底座(推算) 221.86 mm' in module.step_feedback_text(node, 2)


def test_feedback_rejects_stale_or_faulted_state():
    dummy = SimpleNamespace(state=None, state_at=0.0)
    with pytest.raises(ValueError, match='回授'):
        module.FineAdjustment.feedback(dummy)
    dummy.state = SimpleNamespace(fault_code=1, safety_state=module.ROBOT_STATE_READY)
    dummy.state_at = module.time.monotonic()
    with pytest.raises(ValueError, match='故障'):
        module.FineAdjustment.feedback(dummy)


def test_diagnostic_recorder_writes_events_and_flushes_on_close(tmp_path, monkeypatch):
    import json
    monkeypatch.setattr(module, '__file__', str(tmp_path / 'Software' / 'ros2_ws' / 'fine_adjust_test.py'))
    recorder = module.DiagnosticRecorder()
    recorder.record('trajectory_command', sequence=2, position_rad=[1.0, 2.0, 3.0])
    recorder.close()
    events = [json.loads(line) for line in Path(recorder.path).read_text(encoding='utf-8').splitlines()]
    assert events[0]['event'] == 'trajectory_command'
    assert events[0]['position_rad'] == [1.0, 2.0, 3.0]
    assert events[-1]['event'] == 'log_end' and events[-1]['dropped_records'] == 0


def test_rejected_command_reports_counter_instead_of_generic_error():
    state = SimpleNamespace(boot_id=7, rejected_command_total=1)
    dummy = SimpleNamespace(feedback=lambda: state, session=None)
    with pytest.raises(ValueError, match='拒絕命令次數增加'):
        module.FineAdjustment._check_active(dummy, 123, 7, 0)


def test_session_timeout_remains_fail_closed_after_transient_delay(monkeypatch):
    now = [104.9]
    monkeypatch.setattr(module, 'time', SimpleNamespace(monotonic=lambda: now[0]))
    state = SimpleNamespace(boot_id=7, rejected_command_total=0)
    session = SimpleNamespace(armed=True, agent_connected=True, shadow_mode=False,
                              actuator_enabled=True, session_id=123, disarm_reason='')
    dummy = SimpleNamespace(feedback=lambda: state, session=session, session_at=100.0)
    assert module.FineAdjustment._check_active(dummy, 123, 7, 0) is state
    now[0] = 105.01
    with pytest.raises(ValueError, match='session 狀態逾時'):
        module.FineAdjustment._check_active(dummy, 123, 7, 0)


def test_session_updates_ignore_replayed_or_older_stamps(monkeypatch):
    from doghead_interfaces.msg import DriverSessionState
    now = [10.0]
    monkeypatch.setattr(module, 'time', SimpleNamespace(monotonic=lambda: now[0]))
    dummy = SimpleNamespace(session=None, session_at=0.0, session_stamp_ns=None)
    newest = DriverSessionState()
    newest.header.stamp.sec = 10
    newest.armed = True
    module.FineAdjustment._session(dummy, newest)
    assert dummy.session is newest and dummy.session_at == 10.0
    older = DriverSessionState()
    older.header.stamp.sec = 9
    older.armed = False
    now[0] = 11.0
    module.FineAdjustment._session(dummy, older)
    assert dummy.session is newest and dummy.session_at == 10.0
    module.FineAdjustment._session(dummy, newest)
    assert dummy.session_at == 10.0
    newer = DriverSessionState()
    newer.header.stamp.sec = 11
    module.FineAdjustment._session(dummy, newer)
    assert dummy.session is newer and dummy.session_at == 11.0


def test_out_of_range_feedback_is_recovered_only_inward():
    angles = [math.radians(-5), math.radians(200), math.radians(45)]
    assert module.recovery_directions(angles) == [1, -1, 0]
    start = module.checked_feedback_positions(angles)
    assert module.is_joint_target_valid(*(math.degrees(x) for x in start), tolerance=0.0)


def test_recovery_sends_only_inward_velocity_then_disable(monkeypatch):
    readings = iter([135.5, 135.5, 135.1])
    current = [135.1]
    sent = []
    def active(*_):
        current[0] = next(readings, current[0])
        return SimpleNamespace(measured_position_rad=[math.radians(current[0]), math.radians(150), math.radians(90)])
    dummy = SimpleNamespace(_check_active=active, recovery_pub=SimpleNamespace(publish=sent.append))
    monkeypatch.setattr(module.time, 'sleep', lambda _: None)
    module.FineAdjustment._recover_to_envelope(dummy, 123, 1, 0)
    assert len(sent) == 2
    assert sent[0].axis == 0 and sent[0].enable and sent[0].target_motor_rpm == -1.0
    assert sent[1].axis == 0 and not sent[1].enable


def test_recovery_stops_if_feedback_moves_outward(monkeypatch):
    readings = iter([135.5, 136.0])
    def active(*_):
        return SimpleNamespace(measured_position_rad=[math.radians(next(readings)), math.radians(150), math.radians(90)])
    dummy = SimpleNamespace(_check_active=active, recovery_pub=SimpleNamespace(publish=lambda _: None))
    monkeypatch.setattr(module.time, 'sleep', lambda _: None)
    with pytest.raises(ValueError, match='遠離'):
        module.FineAdjustment._recover_to_envelope(dummy, 123, 1, 0)


def test_recovery_stops_if_position_does_not_improve(monkeypatch):
    now = [0.0]
    fake_time = SimpleNamespace(monotonic=lambda: now[0], sleep=lambda seconds: now.__setitem__(0, now[0] + seconds))
    monkeypatch.setattr(module, 'time', fake_time)
    state = SimpleNamespace(measured_position_rad=[math.radians(140), math.radians(150), math.radians(90)])
    sent = []
    dummy = SimpleNamespace(_check_active=lambda *_: state, recovery_pub=SimpleNamespace(publish=sent.append))
    with pytest.raises(ValueError, match='未能回到'):
        module.FineAdjustment._recover_to_envelope(dummy, 123, 1, 0)
    assert sent and all(msg.target_motor_rpm == -1.0 for msg in sent)


def test_recovery_speed_commands_are_blocked_by_default():
    from doghead_driver.safety_validator import DriverSafetyState
    driver = DriverSafetyState()
    driver.armed = True
    driver.session_id = 123
    for sequence, rpm in enumerate((-1.0, 1.0), 1):
        ok, reason = driver.validate_motor_test_command(1, 123, sequence, 150, 0, rpm, 0.0, 0.0, True)
        assert not ok and 'disabled' in reason


def test_velocity_test_reports_feedback_and_stops(monkeypatch, capsys):
    now = [1.0]
    fake_time = SimpleNamespace(monotonic=lambda: now[0], sleep=lambda seconds: now.__setitem__(0, now[0] + seconds))
    monkeypatch.setattr(module, 'time', fake_time)
    state = SimpleNamespace(measured_position_rad=[math.radians(90), math.radians(150), math.radians(90)],
                            measured_velocity_rad_s=[0.0, 2.0 * math.pi / 60.0, 0.0],
                            boot_id=1, rejected_command_total=0)
    sent, stopped = [], []
    dummy = SimpleNamespace(feedback=lambda: state, session=SimpleNamespace(armed=False), session_at=1.0,
                            _arm=lambda: 123, _check_active=lambda *_: state,
                            recovery_pub=SimpleNamespace(publish=sent.append), stop=lambda: stopped.append(True))
    module.FineAdjustment.velocity_test(dummy, 1, 1.0, 0.3)
    assert sent and all(msg.axis == 1 and msg.target_motor_rpm == 1.0 for msg in sent)
    assert stopped == [True]
    output = capsys.readouterr().out
    assert '回授=+1.00 關節RPM' in output and '推算馬達軸=+114.0 RPM' in output


def test_velocity_test_refuses_outward_limit_and_invalid_speed():
    state = SimpleNamespace(measured_position_rad=[math.radians(136), math.radians(150), math.radians(90)])
    dummy = SimpleNamespace(feedback=lambda: state)
    with pytest.raises(ValueError, match='只允許朝範圍內'):
        module.FineAdjustment.velocity_test(dummy, 0, 1.0, 1.0)
    with pytest.raises(ValueError, match='速度必須'):
        module.FineAdjustment.velocity_test(dummy, 0, 0.1, 1.0)


def test_target_and_trajectory_limits():
    state = SimpleNamespace(measured_position_rad=[math.radians(80), math.radians(150), math.radians(45)])
    dummy = SimpleNamespace(feedback=lambda: state)
    with pytest.raises(ValueError, match='目標角度'):
        module.FineAdjustment.execute(dummy, [math.radians(80), math.radians(195), math.radians(45)])
    generator = module.JointPvaTrajectoryGenerator(
        max_velocity=[module.MAX_SPEED_RAD_S] * 3,
        max_acceleration=[module.MAX_ACCEL_RAD_S2] * 3)
    start, end = [0.0] * 3, [math.radians(20)] * 3
    for _, velocity, acceleration in generator.sample_stream(start, end, 50):
        assert max(map(abs, velocity)) <= module.MAX_SPEED_RAD_S + 1e-9
        assert max(map(abs, acceleration)) <= module.MAX_ACCEL_RAD_S2 + 1e-9


def test_singular_xyz_is_rejected_without_dividing_by_zero():
    kin = module.DogheadKinematics()
    assert not kin.inverse_kinematics(kin.R_tool_fwd, 0, -kin.R3)[0]


def test_boundary_feedback_and_float32_setpoints_pass_driver_validation():
    from doghead_driver.safety_validator import DriverSafetyState, validate_limits
    from doghead_interfaces.msg import McuJointSetpoint
    feedback = [math.radians(135.24), math.radians(189.83), math.radians(225.008)]
    start = module.checked_feedback_positions(feedback)
    end = module.command_positions([math.radians(90)] * 3)
    driver = DriverSafetyState(limits=validate_limits({
        'pos_min_rad': [0.0, 1.3962634, 0.7853982],
        'pos_max_rad': [2.3561945, 3.3161256, 3.9269908],
        'vel_max_rad_s': [4.593] * 3,
        'accel_max_rad_s2': [15.0] * 3,
    }))
    driver.armed = True
    driver.session_id = 123
    generator = module.JointPvaTrajectoryGenerator(
        max_velocity=[module.MAX_SPEED_RAD_S] * 3,
        max_acceleration=[module.MAX_ACCEL_RAD_S2] * 3)
    for sequence, (pos, vel, acc) in enumerate(generator.sample_stream(start, end, 50), 1):
        msg = McuJointSetpoint()
        msg.position_rad = pos
        msg.velocity_rad_s = vel
        msg.acceleration_rad_s2 = acc
        ok, reason = driver.validate_joint_setpoint(
            1, 123, sequence, 150, 7, list(msg.position_rad),
            list(msg.velocity_rad_s), list(msg.acceleration_rad_s2))
        assert ok, reason
    assert module.recovery_directions([feedback[0], feedback[1], math.radians(225.26)]) == [0, 0, -1]


def test_joint_boundaries():
    assert module.is_joint_target_valid(90, 90, 90, tolerance=0.0)
    assert module.is_joint_target_valid(90, 80, 90, tolerance=0.0)
    assert not module.is_joint_target_valid(90, 79.99, 90, tolerance=0.0)
    assert module.is_joint_target_valid(90, 150, 90, tolerance=0.0)
    assert module.is_joint_target_valid(90, 150, 225, tolerance=0.0)
    assert not module.is_joint_target_valid(90, 150, 225.01, tolerance=0.0)


@pytest.mark.parametrize('speed', [0, -1, 30.01, float('nan'), float('inf')])
def test_position_speed_rejects_invalid_values(speed):
    with pytest.raises(ValueError):
        module.make_position_generator(speed)


def test_position_speed_changes_trajectory_duration_and_limits():
    start = [0.0, 0.0, 0.0]
    target = [math.radians(60), 0.0, 0.0]
    slow = module.make_position_generator(2.0)
    fast = module.make_position_generator(30.0)
    assert slow.compute_motion_time(start, target) > fast.compute_motion_time(start, target)
    for generator, speed in ((slow, 2.0), (fast, 30.0)):
        for _, velocity, acceleration in generator.sample_stream(start, target, 50):
            assert max(map(abs, velocity)) <= math.radians(speed) + 1e-9
            assert max(map(abs, acceleration)) <= module.MAX_ACCEL_RAD_S2 + 1e-9


def test_one_degree_target_uses_feedback_and_respects_limits():
    current = [math.radians(90.2), math.radians(150), math.radians(90)]
    target = module.one_degree_target(current, 0, -1)
    assert math.degrees(target[0]) == pytest.approx(89.2)
    assert target[1:] == pytest.approx(current[1:])
    with pytest.raises(ValueError, match='超出關節限制'):
        module.one_degree_target([math.radians(134.5), current[1], current[2]], 0, 1)
    with pytest.raises(ValueError, match='回授超出範圍'):
        module.one_degree_target([math.radians(136), current[1], current[2]], 0, -1)


def test_one_degree_mode_executes_single_feedback_based_step(monkeypatch):
    angles = [math.radians(90.2), math.radians(150), math.radians(45)]
    moves = []
    node = SimpleNamespace(feedback=lambda: SimpleNamespace(measured_position_rad=angles),
                           kin=module.DogheadKinematics(),
                           execute=lambda target, progress: moves.append(target))
    inputs = iter(['+', 'q'])
    monkeypatch.setattr('builtins.input', lambda _: next(inputs))
    monkeypatch.setattr(module.sys.stdin, 'isatty', lambda: False)
    monkeypatch.setattr(module.rclpy, 'ok', lambda: True)
    module.one_degree_mode(node, 0)
    assert len(moves) == 1
    assert math.degrees(moves[0][0]) == pytest.approx(91.2)


def test_tracking_monitor_stops_on_oscillation_or_stalled_tracking():
    expected = [math.radians(90), math.radians(134), math.radians(90)]
    state = SimpleNamespace(measured_position_rad=list(expected), measured_velocity_rad_s=[0.0] * 3)
    module.check_motion_feedback(state, expected)
    state.measured_position_rad[1] = math.radians(126.62)
    state.measured_velocity_rad_s[1] = math.radians(-188.1)
    with pytest.raises(ValueError, match='回授速度'):
        module.check_motion_feedback(state, expected)
    state.measured_velocity_rad_s[1] = 0.0
    state.measured_position_rad[1] = math.radians(88.5)
    with pytest.raises(ValueError, match='追蹤誤差'):
        module.check_motion_feedback(state, expected)


def test_ros_and_firmware_joint_limits_match_constants():
    import re
    import yaml

    root = Path(__file__).resolve().parents[5]
    config = yaml.safe_load((root / 'Software/ros2_ws/src/doghead_bringup/config/safety_limits.yaml').read_text(encoding='utf-8'))
    driver = config['doghead_driver_node']['ros__parameters']['limits']
    motion = config['doghead_motion_node']['ros__parameters']['limits']
    firmware = (root / 'Firmware/doghead_arm/Application/Inc/robot_config.h').read_text(encoding='utf-8')
    for index, (lo, hi) in enumerate(module.JOINT_LIMITS_RAD, 1):
        assert driver['pos_min_rad'][index - 1] == pytest.approx(lo, abs=1e-6)
        assert driver['pos_max_rad'][index - 1] == pytest.approx(hi, abs=1e-6)
        assert motion[f'q{index}_min'] == pytest.approx(lo, abs=1e-6)
        assert motion[f'q{index}_max'] == pytest.approx(hi, abs=1e-6)
        for suffix, value in (('MIN', lo), ('MAX', hi)):
            match = re.search(rf'^#define JOINT{index}_{suffix}_DEG\s+([0-9.]+)f', firmware, re.MULTILINE)
            assert match and float(match.group(1)) == pytest.approx(math.degrees(value))


def test_motion_sends_validated_session_then_stops():
    angles = [math.radians(80), math.radians(150), math.radians(45)]
    state = SimpleNamespace(measured_position_rad=angles, measured_velocity_rad_s=[0.0] * 3,
                            boot_id=7, rejected_command_total=0)
    session = SimpleNamespace(armed=False, agent_connected=True, protocol_version=1,
                              session_id=123, shadow_mode=False, actuator_enabled=True)
    sent = []
    stopped = []
    generator = SimpleNamespace(compute_motion_time=lambda *_: 0.0,
                                sample_trajectory_at_time=lambda start, target, elapsed:
                                (target, [0.0]*3, [0.0]*3))
    dummy = SimpleNamespace(feedback=lambda: state, session=session, session_at=module.time.monotonic(),
                            arm_client=object(), owns_session=False, generator=generator,
                            publisher=SimpleNamespace(publish=sent.append), stop=lambda: stopped.append(True))
    dummy._arm = lambda **_: (setattr(session, 'armed', True) or 123)
    dummy._check_active = lambda *_: state
    module.FineAdjustment.execute(dummy, angles)
    assert len(sent) == 1 and sent[0].session_id == 123 and sent[0].enable_mask == 7
    assert stopped == [True]


def test_motion_requests_stop_when_feedback_speed_is_excessive():
    angles = [math.radians(90), math.radians(150), math.radians(45)]
    initial = SimpleNamespace(measured_position_rad=angles, measured_velocity_rad_s=[0.0] * 3,
                              boot_id=7, rejected_command_total=0)
    unstable = SimpleNamespace(measured_position_rad=angles, measured_velocity_rad_s=[0.0, math.radians(188), 0.0])
    session = SimpleNamespace(armed=False)
    stopped = []
    generator = SimpleNamespace(compute_motion_time=lambda *_: 1.0,
                                sample_trajectory_at_time=lambda *args: (angles, [0.0] * 3, [0.0] * 3))
    dummy = SimpleNamespace(feedback=lambda: initial, session=session, session_at=module.time.monotonic(),
                            generator=generator, publisher=SimpleNamespace(publish=lambda _: pytest.fail('sent command')),
                            stop=lambda: stopped.append(True), _arm=lambda: 123,
                            _check_active=lambda *_: unstable)
    with pytest.raises(ValueError, match='回授速度'):
        module.FineAdjustment.execute(dummy, angles)
    assert stopped == [True]


def test_motion_reports_failure_when_joint_never_reaches_target():
    angles = [math.radians(90), math.radians(150), math.radians(90)]
    target = [angles[0], angles[1] - math.radians(1), angles[2]]
    state = SimpleNamespace(measured_position_rad=angles, measured_velocity_rad_s=[0.0] * 3,
                            boot_id=7, rejected_command_total=0)
    session = SimpleNamespace(armed=False)
    stopped = []
    generator = SimpleNamespace(compute_motion_time=lambda *_: 0.0,
                                sample_trajectory_at_time=lambda *_: (target, [0.0]*3, [0.0]*3))
    dummy = SimpleNamespace(feedback=lambda: state, session=session, session_at=module.time.monotonic(),
                            generator=generator, publisher=SimpleNamespace(publish=lambda _: None),
                            stop=lambda: stopped.append(True), _arm=lambda: 123,
                            _check_active=lambda *_: state)
    with pytest.raises(ValueError, match='回授未到達目標'):
        module.FineAdjustment.execute(dummy, target)
    assert stopped == [True]


def test_motion_refuses_out_of_bounds_feedback_before_arming():
    state = SimpleNamespace(measured_position_rad=[math.radians(136), math.radians(150), math.radians(45)])
    dummy = SimpleNamespace(feedback=lambda: state, _arm=lambda: pytest.fail('must not arm'))
    with pytest.raises(ValueError, match='自動速度恢復已停用'):
        module.FineAdjustment.execute(dummy, [math.radians(90), math.radians(150), math.radians(45)])
