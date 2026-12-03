#!/usr/bin/env python3
"""Four separate, matched brush-line sheets; each execution runs ONE sheet."""
import argparse
import csv
import json
from pathlib import Path
import subprocess
import sys
import math
from robot_constants import PAPER_CONTACT_Z_MM

DEPTHS = (0,1,2,4,6)
SHEETS = ('H0','HD','V0','VD')


def generate(sheet):
    if sheet not in SHEETS:
        raise ValueError('Unknown sheet')
    rows=[]
    order=0
    for index,depth in enumerate(DEPTHS):
        depth=depth if sheet.endswith('D') else 0
        for direction in (0,1):
            stroke=index*2+direction+1
            if sheet.startswith('H'):
                # 2 columns, 5 rows. Image Y down; row 1 is far from base.
                center=(-25 if direction==0 else 25, -40+20*index)
                delta=(30 if direction==0 else -30,0)
                heading='right' if direction==0 else 'left'
            else:
                # 5 columns, 2 rows, to keep 30 mm vertical lines separated.
                center=(-40+20*index, -25 if direction==0 else 25)
                delta=(0,30 if direction==0 else -30)
                heading='toward_base' if direction==0 else 'away_from_base'
            for sample in range(76):
                u=sample/75-.5
                x=center[0]+u*delta[0]
                y=center[1]+u*delta[1]
                rows.append(dict(step=order,stroke=stroke,x_mm=34.56+x,
                                 y_mm=34.56+y,z_mm=-depth,sheet=sheet,
                                 line_id=f'{sheet}-{stroke:02}',depth_mm=depth,
                                 direction=heading,progress_mm=sample*.4,
                                 robot_x_mm=x,robot_y_mm=200-y))
                order+=1
    return rows


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sheet',choices=SHEETS,required=True)
    parser.add_argument('--execute',action='store_true')
    parser.add_argument('--guard-j3',action='store_true')
    parser.add_argument('--paper-z-mm',type=float,default=PAPER_CONTACT_Z_MM)
    parser.add_argument('--max-depth-mm',type=float,
                        help='Diagnostic depth sheets only: omit lines deeper than this limit; preserve remaining XY')
    args=parser.parse_args()
    if args.max_depth_mm is not None and (not args.sheet.endswith('D') or
            not math.isfinite(args.max_depth_mm) or not 0<=args.max_depth_mm<=6):
        parser.error('Depth limit requires HD/VD and a finite value in 0..6 mm')
    directory=Path(__file__).resolve().parents[2]/'tmp/brush_line_calibration'
    directory.mkdir(parents=True,exist_ok=True)
    name=args.sheet if args.max_depth_mm is None else f'{args.sheet}_upto{args.max_depth_mm:g}mm'
    path=directory/(name+'.csv'); rows=generate(args.sheet)
    if args.max_depth_mm is not None:
        rows=[r for r in rows if r['depth_mm']<=args.max_depth_mm]
    with path.open('w',encoding='utf-8',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    lines=[rows[i] for i in range(0,len(rows),76)]
    manifest=dict(sheet=name,depth_limit_mm=args.max_depth_mm,
                  diagnostic_only=args.max_depth_mm is not None,
                  paper_center_robot_mm=[0,200],paper_contact_z_mm=args.paper_z_mm,
                  line_length_mm=30,write_speed_mm_s=8,write_acceleration_mm_s2=80,
                  note='One sheet only. Photograph/register actual ink; model FK does not independently verify ink position.',
                  lines=[{k:r[k] for k in ('line_id','stroke','direction','depth_mm')} for r in lines])
    path.with_suffix('.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
    print(json.dumps(manifest),flush=True)
    cmd=[sys.executable,str(Path(__file__).with_name('rl_waypoint_trajectory.py')),
         '--csv',str(path),'--timing-mode','legacy','--legacy-write-speed-mm-s','8',
         '--legacy-write-accel-mm-s2','80']
    cmd.extend(['--paper-z-mm',str(args.paper_z_mm)])
    if args.execute:cmd.append('--execute')
    if args.guard_j3:cmd.append('--guard-j3')
    subprocess.run(cmd,check=True)


if __name__=='__main__':main()
