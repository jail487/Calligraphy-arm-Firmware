"""Per-edge encoder/FK diagnostics for nested squares; not ink calibration."""
import argparse
import csv
import json
from pathlib import Path
import statistics

from nested_square_test import SIDES_MM, DEPTHS_MM


def summarize_edges(path, baseline=False):
    rows=list(csv.DictReader(Path(path).open(encoding='utf-8-sig',newline='')))
    result={}
    for ring,(side,depth) in enumerate(zip(SIDES_MM,DEPTHS_MM),1):
        h=side/2; edges={key:[] for key in ('far','right','near','left')}
        for r in rows:
            if r['phase']!='write' or int(r['stroke'])!=ring:
                continue
            x,y=[float(r[f'target_{a}_cm'])*10 for a in 'xy']
            mx,my=[float(r[f'measured_model_{a}_cm'])*10 for a in 'xy']
            options={'far':abs(y-(200+h)), 'right':abs(x-h),
                     'near':abs(y-(200-h)), 'left':abs(x+h)}
            edge=min(options,key=options.get)
            along=x if edge in ('far','near') else y-200
            if options[edge]>.05 or abs(along)>h-5:
                continue
            error={'far':my-y,'right':mx-x,'near':y-my,'left':x-mx}[edge]
            edges[edge].append((along,error))
        stats={}
        for edge,data in edges.items():
            if len(data)<3:
                stats[edge]=None; continue
            s,e=zip(*data); sm,em=statistics.mean(s),statistics.mean(e)
            denom=sum((v-sm)**2 for v in s)
            slope=sum((a-sm)*(b-em) for a,b in data)/denom if denom else 0
            stats[edge]={'samples':len(data),'mean_outward_error_mm':em,
                         'rms_cross_track_mm':statistics.mean(v*v for v in e)**.5,
                         'max_abs_cross_track_mm':max(map(abs,e)),
                         'error_slope_mm_per_mm':slope}
        result[str(ring)]={'side_mm':side,'depth_mm':0 if baseline else depth,'edges':stats}
    return {'measurement':'Pre-publication joint-encoder/FK snapshot. Not an external pen/ink position measurement.',
            'corner_exclusion_mm':5,'rings':result}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log'); parser.add_argument('--baseline',action='store_true')
    args=parser.parse_args()
    path=Path(args.log).with_suffix('.edges.json')
    path.write_text(json.dumps(summarize_edges(args.log,args.baseline),indent=2),encoding='utf-8')
    print(path)


if __name__=='__main__':
    main()
