#!/usr/bin/env python3
"""Generate registered nested-square depth tests, then use the reviewed RL executor.

Default: offline only. Baseline and depth sheets must be separate physical papers.
"""
import argparse
import csv
import json
from pathlib import Path
import subprocess
import sys

SIDES_MM = (100,80,60,40,20)
DEPTHS_MM = (0,2,4,6,8)
SOURCE_CENTER_MM = 34.56


def generate(baseline=False):
    rows=[]
    step=0
    # Image/paper XY, top is far from the base. Same start corner, same
    # clockwise direction for all rings. Repeated endpoint closes each ring.
    for ring,(side,depth) in enumerate(zip(SIDES_MM,DEPTHS_MM),1):
        depth=0 if baseline else depth
        h=side/2
        corners=[(-h,-h),(h,-h),(h,h),(-h,h),(-h,-h)]
        count=round(side/.4)
        for edge,(a,b) in enumerate(zip(corners,corners[1:]),1):
            for i in range(count):
                u=i/count
                x=a[0]+u*(b[0]-a[0]); y=a[1]+u*(b[1]-a[1])
                rows.append(dict(step=step,stroke=ring,x_mm=SOURCE_CENTER_MM+x,
                                 y_mm=SOURCE_CENTER_MM+y,z_mm=-depth,
                                 ring=ring,side_mm=side,depth_mm=depth,edge=edge,
                                 edge_name=('far','right','near','left')[edge-1]))
                step+=1
        rows.append(dict(step=step,stroke=ring,x_mm=SOURCE_CENTER_MM-h,
                         y_mm=SOURCE_CENTER_MM-h,z_mm=-depth,ring=ring,
                         side_mm=side,depth_mm=depth,edge=4,edge_name='closure'))
        step+=1
    return rows


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline',action='store_true',help='Same XY, all depths zero, on a new paper')
    parser.add_argument('--execute',action='store_true')
    args=parser.parse_args()
    directory=Path(__file__).resolve().parents[2]/'tmp/nested_square_test'
    directory.mkdir(parents=True,exist_ok=True)
    path=directory/('baseline_zero.csv' if args.baseline else 'varying_depth.csv')
    rows=generate(args.baseline)
    with path.open('w',encoding='utf-8',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
    manifest=dict(layout='five concentric squares, outside to inside, clockwise, far-left start',
                  source_csv=str(path),center_robot_mm=[0,200],sides_mm=SIDES_MM,
                  depths_mm=[0]*5 if args.baseline else DEPTHS_MM,
                  paper_contact_z_mm=-33,write_speed_mm_s=8,acceleration_mm_s2=80,
                  counterpart_requires_new_paper=True,
                  caveat='Size/location/depth are confounded on one sheet. Compare identical XY baseline sheet before fitting depth correction.')
    path.with_suffix('.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
    print(json.dumps(manifest),flush=True)
    runner=Path(__file__).with_name('rl_waypoint_trajectory.py')
    command=[sys.executable,str(runner),'--csv',str(path),'--timing-mode','legacy',
             '--legacy-write-speed-mm-s','8','--legacy-write-accel-mm-s2','80']
    if args.execute:
        command.append('--execute')
    subprocess.run(command,check=True)


if __name__=='__main__':
    main()
