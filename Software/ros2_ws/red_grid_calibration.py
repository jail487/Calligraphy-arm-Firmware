#!/usr/bin/env python3
"""Generate printer-free, red-grid-paper de-confounded low-depth calibration CSVs.

Offline generator only: never connects to ROS or moves the physical arm.
All sheets use contact baseline Z=-29 mm (axis frame), depths in {0, 1, 2} mm,
writing speed 8 mm/s, acceleration 80 mm/s^2, and stay well inside 120 x 120 mm
centred at robot (X=0, Y=200 mm).
"""
import argparse
import csv
import json
import math
from pathlib import Path

SOURCE_CENTER_MM = 34.56
PAPER_CENTER_ROBOT_MM = (0.0, 200.0)
DEFAULT_PAPER_Z_MM = -29.0
LINE_LENGTH_MM = 20.0
SAMPLES_PER_LINE = 51  # 0.4 mm spacing over 20 mm
ALLOWED_DEPTHS_MM = (0, 1, 2)
CORNER_FIDUCIALS_PAPER_MM = (
    (-50.0, -45.0),  # Top-left (far from base)
    (50.0, -45.0),   # Top-right (far from base)
    (50.0, 45.0),    # Bottom-right (near base)
    (-50.0, 45.0),   # Bottom-left (near base)
)


def _append_fiducial_dots(rows, manifest_lines):
    """Append 4 non-overlapping 0 mm static touch dots outside the line grid."""
    for idx, (cx, cy) in enumerate(CORNER_FIDUCIALS_PAPER_MM, 1):
        stroke = len(manifest_lines) + 1
        manifest_lines.append({
            'stroke': stroke,
            'depth_mm': 0,
            'direction': f'DOT_{idx}',
            'role': 'static_fiducial_dot',
            'center_paper_mm': [cx, cy],
            'delta_paper_mm': [0.0, 0.0],
            'start_robot_mm': [cx, PAPER_CENTER_ROBOT_MM[1] - cy],
            'end_robot_mm': [cx, PAPER_CENTER_ROBOT_MM[1] - cy],
        })
        rows.append({
            'step': len(rows),
            'stroke': stroke,
            'x_mm': round(SOURCE_CENTER_MM + cx, 6),
            'y_mm': round(SOURCE_CENTER_MM + cy, 6),
            'z_mm': 0,
        })


def _append_line(rows, manifest_lines, stroke, depth_mm, direction,
                 center_paper_mm, delta_paper_mm, role):
    if depth_mm not in ALLOWED_DEPTHS_MM:
        raise ValueError(f'Unsafe depth {depth_mm} mm; allowed: {ALLOWED_DEPTHS_MM}')
    cx, cy = center_paper_mm
    dx, dy = delta_paper_mm
    manifest_lines.append({
        'stroke': stroke,
        'depth_mm': depth_mm,
        'direction': direction,
        'role': role,
        'center_paper_mm': [cx, cy],
        'delta_paper_mm': [dx, dy],
        'start_robot_mm': [cx - dx / 2.0, PAPER_CENTER_ROBOT_MM[1] - (cy - dy / 2.0)],
        'end_robot_mm': [cx + dx / 2.0, PAPER_CENTER_ROBOT_MM[1] - (cy + dy / 2.0)],
    })
    for i in range(SAMPLES_PER_LINE):
        u = i / (SAMPLES_PER_LINE - 1) - 0.5
        px = cx + u * dx
        py = cy + u * dy
        rows.append({
            'step': len(rows),
            'stroke': stroke,
            'x_mm': round(SOURCE_CENTER_MM + px, 6),
            'y_mm': round(SOURCE_CENTER_MM + py, 6),
            'z_mm': -depth_mm,
        })


def build_sheet_a_latin_h():
    """9 horizontal lines in a 3x3 Latin square of depths (0, 1, 2 mm).

    Paper coords: X right (-35, 0, +35 mm), Y down (-30, 0, +30 mm).
    Depths are balanced across every row and every column, and execution order
    interleaves depths so ink depletion is not monotonic with depth.
    """
    xs = (-35.0, 0.0, 35.0)
    ys = (-30.0, 0.0, 30.0)
    # 3x3 Latin square: depth[row][col]
    grid = [
        [(0, 'H+'), (1, 'H-'), (2, 'H+')],
        [(1, 'H-'), (2, 'H+'), (0, 'H-')],
        [(2, 'H+'), (0, 'H-'), (1, 'H+')],
    ]
    rows, lines = [], []
    _append_fiducial_dots(rows, lines)
    stroke = len(lines) + 1
    for r, y in enumerate(ys):
        for c, x in enumerate(xs):
            depth, direction = grid[r][c]
            dx = LINE_LENGTH_MM if direction == 'H+' else -LINE_LENGTH_MM
            _append_line(rows, lines, stroke, depth, direction, (x, y), (dx, 0.0), 'fit_latin_H')
            stroke += 1
    return rows, lines


def build_sheet_b_latin_v():
    """9 vertical lines in a 3x3 Latin square of depths (0, 1, 2 mm).

    V+ moves down on paper (toward robot base, robot Y decreases).
    V- moves up on paper (away from robot base, robot Y increases).
    """
    xs = (-35.0, 0.0, 35.0)
    ys = (-30.0, 0.0, 30.0)
    grid = [
        [(2, 'V+'), (0, 'V-'), (1, 'V+')],
        [(0, 'V-'), (1, 'V+'), (2, 'V-')],
        [(1, 'V+'), (2, 'V-'), (0, 'V+')],
    ]
    rows, lines = [], []
    _append_fiducial_dots(rows, lines)
    stroke = len(lines) + 1
    for r, y in enumerate(ys):
        for c, x in enumerate(xs):
            depth, direction = grid[r][c]
            dy = LINE_LENGTH_MM if direction == 'V+' else -LINE_LENGTH_MM
            _append_line(rows, lines, stroke, depth, direction, (x, y), (0.0, dy), 'fit_latin_V')
            stroke += 1
    return rows, lines


def build_sheet_c_validation():
    """10 strokes: 4 co-located opposite-direction pairs (4 mm parallel offset)
    plus 2 held-out 45-degree diagonal strokes (pie / na directions) at 1 & 2 mm.

    Co-located pairs separate direction-dependent lag/bend from static position/
    geometry offset at held-out locations; diagonals test generalization.
    """
    rows, lines = [], []
    _append_fiducial_dots(rows, lines)
    stroke = len(lines) + 1
    # 4 co-located opposite-direction pairs at held-out quadrants (+/-22, +/-18 mm)
    specs = [
        # Pair 1: Horizontal, 1 mm, upper-left quadrant
        (1, 'H+', (-22.0, -20.0), (LINE_LENGTH_MM, 0.0), 'pair_H_1mm'),
        (1, 'H-', (-22.0, -16.0), (-LINE_LENGTH_MM, 0.0), 'pair_H_1mm'),
        # Pair 2: Horizontal, 2 mm, upper-right quadrant
        (2, 'H+', (22.0, -20.0), (LINE_LENGTH_MM, 0.0), 'pair_H_2mm'),
        (2, 'H-', (22.0, -16.0), (-LINE_LENGTH_MM, 0.0), 'pair_H_2mm'),
        # Pair 3: Vertical, 1 mm, lower-left quadrant
        (1, 'V+', (-24.0, 18.0), (0.0, LINE_LENGTH_MM), 'pair_V_1mm'),
        (1, 'V-', (-20.0, 18.0), (0.0, -LINE_LENGTH_MM), 'pair_V_1mm'),
        # Pair 4: Vertical, 2 mm, lower-right quadrant
        (2, 'V+', (20.0, 18.0), (0.0, LINE_LENGTH_MM), 'pair_V_2mm'),
        (2, 'V-', (24.0, 18.0), (0.0, -LINE_LENGTH_MM), 'pair_V_2mm'),
        # Held-out diagonals near center (pie: down-left, na: down-right)
        (1, 'DIAG_PIE', (-12.0, 0.0), (-LINE_LENGTH_MM / math.sqrt(2.0), LINE_LENGTH_MM / math.sqrt(2.0)), 'heldout_diag_1mm'),
        (2, 'DIAG_NA', (12.0, 0.0), (LINE_LENGTH_MM / math.sqrt(2.0), LINE_LENGTH_MM / math.sqrt(2.0)), 'heldout_diag_2mm'),
    ]
    for depth, direction, center, delta, role in specs:
        _append_line(rows, lines, stroke, depth, direction, center, delta, role)
        stroke += 1
    return rows, lines


def build_sheet_d_backlash_verify():
    """Compact 6-stroke verification sheet (~75 s) to test aerial J3 backlash preload
    (matching Sheet C horizontal pairs at 1 & 2 mm) plus 2 V- strokes (to check brush
    rotation 180 deg hypothesis).
    """
    rows, lines = [], []
    specs = [
        (1, 'H+', (-22.0, -20.0), (LINE_LENGTH_MM, 0.0), 'verify_H_1mm'),
        (1, 'H-', (-22.0, -16.0), (-LINE_LENGTH_MM, 0.0), 'verify_H_1mm'),
        (2, 'H+', (22.0, -20.0), (LINE_LENGTH_MM, 0.0), 'verify_H_2mm'),
        (2, 'H-', (22.0, -16.0), (-LINE_LENGTH_MM, 0.0), 'verify_H_2mm'),
        (1, 'V-', (-20.0, 18.0), (0.0, -LINE_LENGTH_MM), 'verify_Vminus_1mm'),
        (2, 'V-', (20.0, 18.0), (0.0, -LINE_LENGTH_MM), 'verify_Vminus_2mm'),
    ]
    for stroke, (depth, direction, center, delta, role) in enumerate(specs, 1):
        _append_line(rows, lines, stroke, depth, direction, center, delta, role)
    return rows, lines


SHEETS = {
    'sheet_A_latin_H': build_sheet_a_latin_h,
    'sheet_B_latin_V': build_sheet_b_latin_v,
    'sheet_C_validation': build_sheet_c_validation,
    'sheet_D_backlash_verify': build_sheet_d_backlash_verify,
}


def generate_all(output_dir):
    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=True)
    generated = {}
    for name, builder in SHEETS.items():
        rows, lines = builder()
        csv_path = out / f'{name}.csv'
        with csv_path.open('w', encoding='utf-8', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=['step', 'stroke', 'x_mm', 'y_mm', 'z_mm'])
            writer.writeheader()
            writer.writerows(rows)
        manifest = {
            'sheet': name,
            'paper_type': 'red_grid_paper_no_printer',
            'paper_center_robot_mm': list(PAPER_CENTER_ROBOT_MM),
            'paper_contact_axis_z_mm': DEFAULT_PAPER_Z_MM,
            'allowed_depths_mm': list(ALLOWED_DEPTHS_MM),
            'line_length_mm': LINE_LENGTH_MM,
            'write_speed_mm_s': 8.0,
            'write_accel_mm_s2': 80.0,
            'lift_mm': 10.0,
            'independent_registration_note': (
                'Measure red-grid spacing with a ruler and record at least 3 static '
                'paper-to-robot reference points (e.g. (0,200), (0,240), (+40,200)) '
                'before inking. Never fit paper-to-robot alignment from drawn ink.'
            ),
            'lines': lines,
        }
        json_path = out / f'{name}.json'
        json_path.write_text(json.dumps(manifest, indent=2), encoding='utf-8')
        generated[name] = {'csv': str(csv_path), 'json': str(json_path), 'strokes': len(lines)}
    return generated


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--output-dir',
        default=str(Path(__file__).resolve().parents[2] / 'outputs' / 'brush_calibration_20261123'),
    )
    args = parser.parse_args()
    result = generate_all(args.output_dir)
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
