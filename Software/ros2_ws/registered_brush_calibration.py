#!/usr/bin/env python3
"""Generate a printable reference and 12 low-depth diagnostic strokes. Offline only."""
import csv
import html
import json
from pathlib import Path

OUT = Path(__file__).resolve().parents[2] / 'outputs' / 'brush_calibration_20261123'
CENTER = 34.56


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows, lines = [], []
    directions = [('H+', 16, 0), ('H-', -16, 0), ('V+', 0, 16), ('V-', 0, -16)]
    for row, depth in enumerate((0, 1, 2)):
        for col, (label, dx, dy) in enumerate(directions):
            stroke = row * 4 + col + 1
            x, y = (-42, -14, 14, 42)[col], (-30, 0, 30)[row]
            lines.append(dict(stroke=stroke, depth_mm=depth, direction=label,
                              center_paper_mm=[x,y], delta_paper_mm=[dx,dy]))
            for i in range(41):
                u = i / 40 - .5
                px, py = x + u * dx, y + u * dy
                rows.append(dict(step=len(rows), stroke=stroke, x_mm=CENTER+px,
                                 y_mm=CENTER+py, z_mm=-depth))
    path = OUT / 'registered_lines.csv'
    with path.open('w', encoding='utf-8', newline='') as f:
        writer=csv.DictWriter(f, fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    (OUT/'registered_lines.json').write_text(json.dumps(dict(
        paper_center_robot_mm=[0,200], paper_contact_axis_z_mm=-29,
        paper_x='robot X increases to right', paper_y='robot Y decreases downward',
        caveat='Printed position is a reference only if paper origin and orientation are independently aligned and measured; do not fit landmarks to ink.',
        lines=lines),indent=2),encoding='utf-8')
    # Physical page is A4, design centred at (105, 145) mm. Print at 100%.
    parts=['<svg xmlns="http://www.w3.org/2000/svg" width="210mm" height="297mm" viewBox="0 0 210 297">',
           '<rect x="45" y="85" width="120" height="120" fill="none" stroke="#607080" stroke-width="0.25"/>',
           '<text x="45" y="75" font-size="3.4">REGISTERED BRUSH TEST | 100% print scale | FAR FROM ARM IS UP</text>',
           '<text x="45" y="80" font-size="3">Center cross = X 0, Y 200 mm | page 120 x 120 mm boundary</text>']
    for x,y in ((45,85),(165,85),(45,205),(165,205),(105,145)):
        parts.append(f'<path d="M {x-2} {y} h 4 M {x} {y-2} v 4" stroke="#e45b44" stroke-width="0.25"/>')
    for line in lines:
        x,y=line['center_paper_mm'];dx,dy=line['delta_paper_mm'];x+=105;y+=145
        parts.append(f'<line x1="{x-dx/2}" y1="{y-dy/2}" x2="{x+dx/2}" y2="{y+dy/2}" stroke="#70a3bb" stroke-width="0.20" stroke-dasharray="1 1"/>')
        parts.append(f'<text x="{x-10}" y="{y-10}" fill="#355468" font-size="2.4">{line["stroke"]:02} {html.escape(line["direction"])} {line["depth_mm"]}mm</text>')
    parts += ['<path d="M 55 218 h 100 M 55 216 v 4 M 155 216 v 4" stroke="#333" stroke-width="0.3"/>',
              '<text x="90" y="224" font-size="3">CHECK: exactly 100 mm</text>', '</svg>']
    (OUT/'registered_lines_template.svg').write_text('\n'.join(parts),encoding='utf-8')
    print(f'Generated {len(lines)} strokes in {path}; no motion.')


if __name__ == '__main__':
    main()
