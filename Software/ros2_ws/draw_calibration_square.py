#!/usr/bin/env python3
"""Draw a measured square using the current calligraphy driver and geometry."""
import argparse
import inspect
import json
import sys
import tempfile
from pathlib import Path


def square_canvas_data():
    # Each straight edge is a separate stroke: stop and lift at every corner.
    corners = [(0, 0), (1024, 0), (1024, 1024), (0, 1024), (0, 0)]
    return {'schema_version': 'bbsmg.v2', 'strokes': [
        {'order': i, 'points': [dict(x=x, y=y, h=0) for x, y in corners[i:i+2]]}
        for i in range(4)]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=['paper', 'air'], default='paper')
    parser.add_argument('--size', type=float, default=5.0, help='Side length in cm')
    parser.add_argument('--speed', type=float, default=5.0, help='Writing speed limit in cm/s')
    parser.add_argument('--spacing-cm', type=float, default=7.0, help='Horizontal center spacing in cm')
    parser.add_argument('--single-position', action='store_true', help='Draw only the central square')
    parser.add_argument('--touch_z', type=float, help='Paper Z in cm; defaults to current writing height')
    parser.add_argument('--air_z', type=float, help='Air-test Z in cm; defaults to 1 cm above writing height')
    parser.add_argument('--auto_start', action='store_true')
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    from draw_calligraphy_yong import CalligraphyYongDrawer, main as draw_main
    default_z = inspect.signature(CalligraphyYongDrawer.build_yong_trajectory).parameters['z_touch_cm'].default
    touch_z = default_z if args.touch_z is None else args.touch_z
    z = touch_z if args.mode == 'paper' else (touch_z + 1.0 if args.air_z is None else args.air_z)
    print(f'Square: {args.size:g} x {args.size:g} cm; Z={z:g} cm; four separate straight edges.', flush=True)
    original_argv = sys.argv
    with tempfile.TemporaryDirectory(prefix='doghead-square-') as directory:
        path = Path(directory) / 'square.json'
        path.write_text(json.dumps(square_canvas_data()), encoding='utf-8')
        sys.argv = [original_argv[0], '--json', str(path), '--spacing-cm', str(args.spacing_cm),
                    '--size_r', str(args.size), '--size_t', str(args.size),
                    '--touch_z', str(z), '--speed', str(args.speed)]
        if args.single_position:
            sys.argv.append('--single-position')
        if args.auto_start:
            sys.argv.append('--auto_start')
        if args.dry_run:
            sys.argv.append('--dry-run')
        try:
            return draw_main()
        finally:
            sys.argv = original_argv


if __name__ == '__main__':
    sys.exit(main())
