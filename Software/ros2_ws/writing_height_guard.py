"""Host-side writing guard; all Z values are relative to the joint axis."""
import math

from robot_constants import AXIS_HEIGHT_ABOVE_BASE_MM, MIN_WRITING_TIP_HEIGHT_ABOVE_BASE_MM


def check_tip_z_m(z_m, context='筆尖'):
    z_m = float(z_m)
    height_mm = z_m * 1000.0 + AXIS_HEIGHT_ABOVE_BASE_MM
    if not math.isfinite(height_mm) or height_mm < MIN_WRITING_TIP_HEIGHT_ABOVE_BASE_MM - 1e-9:
        raise ValueError(f'{context}高度 {height_mm:.3f} mm 低於底座上方最低限制 '
                         f'{MIN_WRITING_TIP_HEIGHT_ABOVE_BASE_MM:.3f} mm，已拒絕或要求停止')
    return height_mm


def check_tip_joints(kin, joints, context='筆尖'):
    if len(joints) != 3 or not all(math.isfinite(float(v)) for v in joints):
        raise ValueError(f'{context}關節值無效')
    ok, xyz, reason = kin.forward_kinematics(*[float(v) for v in joints])
    if not ok or len(xyz) != 3:
        raise ValueError(f'{context}正向運動學失敗: {reason}')
    return check_tip_z_m(xyz[2], context)


def check_approach(generator, kin, start, target, step_s=0.01):
    """Preflight the complete sampled joint-space approach before arming."""
    duration = generator.compute_motion_time(start, target)
    if not math.isfinite(duration) or duration < 0:
        raise ValueError('起始移動時間無效')
    count = max(1, math.ceil(duration / step_s))
    for i in range(count + 1):
        pos, _, _ = generator.sample_trajectory_at_time(start, target, duration * i / count)
        check_tip_joints(kin, pos, '起始移動規劃筆尖')
