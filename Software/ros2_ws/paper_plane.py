"""Fit a physical paper plane from model TCP coordinates at light contact."""
import math


def fit_paper_plane(points_mm, max_residual_mm=1.0):
    import numpy as np
    points = np.asarray(points_mm, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3 or len(points) < 3 or not np.isfinite(points).all():
        raise ValueError('At least three finite XYZ contact points are required')
    if not math.isfinite(max_residual_mm) or max_residual_mm <= 0:
        raise ValueError('Residual limit must be positive')
    center = points[:, :2].mean(axis=0)
    xy = points[:, :2] - center
    design = np.column_stack((xy, np.ones(len(points))))
    slopes, _, rank, _ = np.linalg.lstsq(design, points[:, 2], rcond=None)
    if rank != 3 or np.linalg.svd(xy, compute_uv=False)[-1] < 5.0:
        raise ValueError('Contact points must span the paper in two directions, not a line')
    errors = design @ slopes - points[:, 2]
    worst = float(np.max(np.abs(errors)))
    if worst > max_residual_mm:
        raise ValueError(f'Paper is not consistent with a plane: residual {worst:.2f} mm; recheck contact, geometry or flex')
    a, b, c = map(float, slopes)
    return {'schema_version': 'doghead.paper_plane.v1',
            'coefficients_mm': [a, b, c - a * float(center[0]) - b * float(center[1])],
            'points_mm': points.tolist(), 'max_residual_mm': worst,
            'rms_residual_mm': float(np.sqrt(np.mean(errors ** 2)))}


def paper_height_cm(plane, x_cm, y_cm):
    if plane.get('schema_version') != 'doghead.paper_plane.v1':
        raise ValueError('Unsupported paper plane schema')
    values = plane.get('coefficients_mm', [])
    if len(values) != 3 or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values):
        raise ValueError('Invalid paper plane coefficients')
    a, b, c = values
    return (a * x_cm * 10 + b * y_cm * 10 + c) / 10
