"""Load and transform bbsmg.v2 strokes without requiring ROS."""

import math
from numbers import Real


def _finite(value, description):
    if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value):
        raise ValueError(f"{description} must be a finite number")
    return float(value)


def _vector(values, description):
    if values is None or len(values) != 3:
        raise ValueError(f"{description} must have three values in mm")
    return tuple(_finite(value, description) for value in values)


def v2_physical_path(data, json_anchor_mm, arm_anchor_mm, lift_mm, single_stroke=False):
    """Map mm coordinates using explicit matching anchors; return planner points in cm.

    Axes are assumed parallel and equally scaled: x->X, y->Y, h->Z.
    Travel uses one global clearance plane above every selected writing point.
    """
    if data.get('schema_version') != 'bbsmg.v2':
        raise ValueError('expected schema_version bbsmg.v2')
    if (json_anchor_mm is None) != (arm_anchor_mm is None):
        raise ValueError('JSON anchor and arm anchor must be provided together')
    source_anchor = _vector(json_anchor_mm if json_anchor_mm is not None else (0, 0, 0), 'JSON anchor')
    target_anchor = _vector(arm_anchor_mm if arm_anchor_mm is not None else (0, 0, 0), 'arm anchor')
    lift = _finite(lift_mm, 'lift distance')
    if lift <= 0:
        raise ValueError('lift distance must be positive')
    strokes = data.get('strokes')
    if not isinstance(strokes, list) or not strokes:
        raise ValueError('strokes must be a non-empty list')
    converted = []
    previous_order = None
    for index, stroke in enumerate(strokes):
        if not isinstance(stroke, dict) or type(stroke.get('order')) is not int:
            raise ValueError(f'stroke {index}: order must be an integer')
        order = stroke['order']
        if previous_order is not None and order <= previous_order:
            raise ValueError('stroke order must be strictly increasing')
        previous_order = order
        points = stroke.get('points')
        if not isinstance(points, list) or not points:
            raise ValueError(f'stroke {order}: points must be a non-empty list')
        converted_stroke = []
        for point_index, point in enumerate(points):
            if not isinstance(point, dict):
                raise ValueError(f'stroke {order}, point {point_index}: expected an object')
            xyz = [_finite(point.get(key), f'stroke {order}, point {point_index}, {key}')
                   for key in ('x', 'y', 'h')]
            converted_stroke.append(tuple((xyz[i] - source_anchor[i] + target_anchor[i]) / 10.0
                                          for i in range(3)))
        converted.append(converted_stroke)
    if single_stroke:
        converted = converted[:1]
    clearance_z_cm = max(point[2] for stroke in converted for point in stroke) + lift / 10.0
    result = []
    def append(kind, x, y, z):
        result.append({'type': kind, 'x_cm': x, 'y_cm': y, 'z_cm': z})
    for stroke in converted:
        x, y, z = stroke[0]
        append('travel', x, y, clearance_z_cm)
        append('write', x, y, z)
        for x, y, z in stroke[1:]:
            append('write', x, y, z)
        x, y, _ = stroke[-1]
        append('travel', x, y, clearance_z_cm)
    return result
