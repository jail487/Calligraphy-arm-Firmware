"""Compare encoder/FK tracking logs, with explicit timing-quality indicators."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics
import bisect
import sys


def stats(values):
    if not values:
        return None
    ordered = sorted(values)
    return {'count': len(values), 'mean': statistics.mean(values),
            'rms': math.sqrt(statistics.mean(x*x for x in values)),
            'p95_abs': sorted(abs(x) for x in values)[math.ceil(.95*len(values))-1],
            'max_abs': max(abs(x) for x in values)}


def summarize(path):
    with Path(path).open(encoding='utf-8-sig', newline='') as f:
        rows = list(csv.DictReader(f))
    def errors(group):
        axes = [[10 * (float(r[f'measured_model_{a}_cm']) - float(r[f'target_{a}_cm']))
                 for r in group] for a in 'xyz']
        return dict(x_mm=stats(axes[0]), y_mm=stats(axes[1]), z_mm=stats(axes[2]),
                    xy_mm=stats([math.hypot(x,y) for x,y in zip(*axes[:2])]))
    write = [r for r in rows if r['phase'] == 'write']
    result = {'file': str(Path(path).resolve()), 'samples': len(rows),
              'measurement': 'pre-publication encoder/FK snapshot vs planned target; includes telemetry age and lag, not ink error',
              'write': errors(write),
              'by_stroke': {s: errors([r for r in write if r['stroke'] == s])
                            for s in sorted({r['stroke'] for r in write}, key=int)}}
    for field in ('send_lateness_ms','feedback_age_ms'):
        result[field] = stats([float(r[field]) for r in rows if r.get(field)])
    if rows and 'state_sequence' in rows[0]:
        result['unique_feedback_states_in_commands'] = len({(r['boot_id'],r['state_sequence']) for r in rows})
        result['note'] = '100 Hz commands can reuse 50 Hz feedback; repeated snapshots are not independent measurements.'
        feedback_path = Path(path).with_suffix('.feedback.csv')
        if feedback_path.exists():
            sys.path.insert(0, str(Path(__file__).resolve().parent / 'src/doghead_motion/doghead_motion'))
            from kinematics import DogheadKinematics
            kin = DogheadKinematics()
            epoch = float(rows[0]['sent_monotonic_s']) - float(rows[0]['actual_elapsed_s'])
            times = [float(r['time_s']) for r in rows]
            aligned = []
            seen = set()
            with feedback_path.open(newline='') as stream:
                feedback = list(csv.DictReader(stream))
            arrivals = [float(r['received_monotonic_s']) for r in feedback]
            result['feedback_receive_gap_ms'] = stats([(b-a)*1000 for a,b in zip(arrivals, arrivals[1:])])
            result['feedback_boot_ids'] = sorted({r['boot_id'] for r in feedback})
            result['feedback_fault_codes'] = sorted({r['fault_code'] for r in feedback})
            rejects = [int(r['rejected_command_total']) for r in feedback if r.get('rejected_command_total')]
            result['rejected_command_increase'] = max(rejects)-min(rejects) if rejects else None
            for fb in feedback:
                key = (fb['boot_id'], fb['state_sequence'])
                t = float(fb['received_monotonic_s']) - epoch
                if key in seen or not times[0] <= t <= times[-1]:
                    continue
                seen.add(key)
                i = min(max(0, bisect.bisect_right(times, t)-1), len(rows)-2)
                a, b = rows[i:i+2]
                if a['phase'] != 'write' or b['phase'] != 'write' or a['stroke'] != b['stroke']:
                    continue
                u = (t-times[i])/(times[i+1]-times[i])
                ok, xyz, _ = kin.forward_kinematics(*[float(fb[f'j{n}_rad']) for n in (1,2,3)])
                if not ok:
                    continue
                r = {'stroke': a['stroke']}
                for n, axis in enumerate('xyz'):
                    r[f'target_{axis}_cm'] = float(a[f'target_{axis}_cm']) + u * (float(b[f'target_{axis}_cm'])-float(a[f'target_{axis}_cm']))
                    r[f'measured_model_{axis}_cm'] = xyz[n]*100
                aligned.append(r)
            result['unique_feedback_host_arrival_aligned_write'] = errors(aligned)
            result['alignment_note'] = 'Independent feedback vs planned clock at host receive time; transport delay remains included. Not a measurement of actual ink.'
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', nargs='+')
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    result = {'comparison_limit': 'Only matched source trajectory, mapping, depth, pen/paper and speed isolate planner effects. Different runs are descriptive, not causal.',
              'runs': [summarize(p) for p in args.logs]}
    Path(args.output).write_text(json.dumps(result, indent=2), encoding='utf-8')
    for run in result['runs']:
        print(Path(run['file']).name, 'write XY:', run['write']['xy_mm'], 'Z:',run['write']['z_mm'])


if __name__ == '__main__':
    main()
