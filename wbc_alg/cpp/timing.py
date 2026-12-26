"""Analyze wall-clock wbc_replay logs. Do not use --fixed logs to assess timing."""
import argparse
import csv
from pathlib import Path
from statistics import mean


def inspect(path):
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    steps = [float(r['step_ms']) for r in rows if int(r['flags']) != 8]
    sent = [float(r['sent_s']) for r in rows]
    if not steps or len(sent)<2:
        print(f'{path}: no control samples')
        return
    gaps = [(b-a)*1000 for a,b in zip(sent,sent[1:])]
    print(f'{path.name}: mean/max step {mean(steps):.3f}/{max(steps):.3f} ms, '
          f'max gap {max(gaps):.3f} ms, >=10 ms gaps {sum(x>=10 for x in gaps)}')
    late = [i for i,r in enumerate(rows) if float(r['late_ms'])>=5]
    for i in late:
        row = rows[i]
        print(f"  sample {i}, time {float(row['time_s']):.3f} s, step {float(row['step_ms']):.3f} ms, "
              f"late before wait {float(row['ready_late_ms']):.3f} ms, "
              f"late on wake {float(row['late_ms']):.3f} ms")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', nargs='+', type=Path)
    for filename in parser.parse_args().logs:
        inspect(filename)
