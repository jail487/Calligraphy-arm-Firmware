import math
import sys
from pathlib import Path
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
from j3_tracking_monitor import J3TrackingMonitor


def sample(tick, measured, target):
    return dict(boot_id=1,feedback_uptime_ms=tick,
                meas_q=[0,0,math.radians(measured)],target_q=[0,0,math.radians(target)])


def test_reused_feedback_and_slow_motion_pass():
    guard=J3TrackingMonitor()
    guard.update(sample(100,90,90.1));guard.update(sample(100,90,90.11))
    guard.update(sample(120,90.02,90.12))


def test_abrupt_feedback_and_accumulating_error_stop():
    guard=J3TrackingMonitor();guard.update(sample(100,90,90))
    with pytest.raises(ValueError,match='instantaneous speed'):
        guard.update(sample(120,90.5,90.5))
    with pytest.raises(ValueError,match='error'):
        J3TrackingMonitor().update(sample(100,90,91))


def test_sustained_excess_and_single_short_interval():
    guard=J3TrackingMonitor()
    guard.update(sample(0,90,90));guard.update(sample(20,90.02,90.02))
    guard.update(sample(33,90.107,90.107)) # 6.69 deg/s over 13ms
    guard.update(sample(120,90.25,90.25))  # 100ms average remains below 5
    guard=J3TrackingMonitor()
    for tick in (0,20,40,60,80):guard.update(sample(tick,90+tick*.006,90+tick*.006))
    with pytest.raises(ValueError,match='window speed'):
        guard.update(sample(100,90.6,90.6))


def test_log_only_reports_without_raising_and_continues():
    guard=J3TrackingMonitor(log_only=True)
    assert guard.update(sample(100,90,90))==[]
    events=guard.update(sample(120,90.5,91.5))
    assert {e['kind'] for e in events}=={'error','instantaneous speed'}
    assert events[0]['value'] > events[0]['limit']
    assert guard.update(sample(140,90.5,90.5)) == []
