import ast
import math
from pathlib import Path
from types import SimpleNamespace

import pytest


def load_execute(height_check=None):
    path = Path(__file__).resolve().parents[3] / 'draw_calligraphy_yong.py'
    tree = ast.parse(path.read_text(encoding='utf-8'))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'CalligraphyYongDrawer')
    method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'execute_calligraphy')
    module = ast.fix_missing_locations(ast.Module(body=[method], type_ignores=[]))
    now = SimpleNamespace(monotonic=lambda: 10.0, sleep=lambda _: None)
    namespace = {'time': now, 'math': math, 'SESSION_TIMEOUT_S': 5.0,
                 'recovery_directions': lambda _: (0, 0, 0),
                 'check_motion_feedback': lambda *_: None,
                 'check_tip_joints': height_check or (lambda *_: None),
                 'record_event': lambda *a, **kw: None,
                 'McuJointSetpoint': SimpleNamespace, 'ENABLE_MASK_ALL_JOINTS': 7}
    exec(compile(module, str(path), 'exec'), namespace)
    return namespace['execute_calligraphy']


def test_100hz_rejects_wrong_clock_before_any_motion():
    execute = load_execute()
    sample = {'t': 0.0}
    with pytest.raises(ValueError, match='times do not match'):
        execute(object(), [sample, {'t': .02}], sample_period_s=.01)


def test_rejected_trajectory_stops_and_does_not_continue():
    execute = load_execute()
    state = SimpleNamespace(measured_position_rad=[1., 1., 1.], boot_id=1,
                            rejected_command_total=0, last_accepted_command_sequence=0)
    class Fake:
        session = SimpleNamespace(armed=False)
        session_at = 10.0
        publisher = SimpleNamespace(publish=lambda _: None)
        kin = SimpleNamespace(forward_kinematics=lambda *_: (True, (0., 0., 0.), 'OK'))
        calls = 0
        stopped = False
        def execute(self, target, **kwargs): pass
        def feedback(self): return state
        def _arm(self): return 123
        def _check_active(self, *args):
            self.calls += 1
            if self.calls == 2:
                raise ValueError('MCU 拒絕命令')
            return state
        def stop(self): self.stopped = True
    sample = {'q1': 1., 'q2': 1., 'q3': 1., 'v_q1': 0., 'v_q2': 0., 'v_q3': 0.,
              'a_q1': 0., 'a_q2': 0., 'a_q3': 0., 't': 0., 'x': 0., 'y': 0., 'z': 0.}
    node = Fake()
    with pytest.raises(ValueError, match='拒絕'):
        execute(node, [sample, sample])
    assert node.stopped and node.calls == 2


def test_measured_tip_below_floor_stops_without_publishing():
    from writing_height_guard import check_tip_joints
    execute = load_execute(check_tip_joints)
    safe = SimpleNamespace(measured_position_rad=[1., 1., 1.], boot_id=1,
                           rejected_command_total=0, last_accepted_command_sequence=0)
    low = SimpleNamespace(measured_position_rad=[0., 1., 1.], boot_id=1,
                          rejected_command_total=0, last_accepted_command_sequence=0)
    class Fake:
        session = SimpleNamespace(armed=False)
        session_at = 10.0
        kin = SimpleNamespace(forward_kinematics=lambda q1, *_: (True, (0., 0., 0. if q1 else -0.07), 'OK'))
        stopped = False
        published = []
        publisher = SimpleNamespace(publish=lambda msg: Fake.published.append(msg))
        def execute(self, target, **kwargs): pass
        def feedback(self): return safe
        def _arm(self): return 123
        def _check_active(self, *args): return low
        def stop(self): self.stopped = True
    sample = {'q1': 1., 'q2': 1., 'q3': 1.}
    node = Fake()
    with pytest.raises(ValueError, match='寫字回授筆尖'):
        execute(node, [sample])
    assert node.stopped and not node.published
