"""Summarise ~/omni_ws/results/missions.csv: one row per mode, ready for the README.

  python3 summarize_results.py            # prints a table and writes results/summary.md
  python3 summarize_results.py other.csv

A trip that started on its own goal (path < 0.5 m) is ignored: it measures nothing.
"""
import csv
import math
import os
import statistics
import sys

path = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser('~/omni_ws/results/missions.csv')
if not os.path.exists(path):
    sys.exit(f'No results file at {path} - run: ros2 run omni_robot mission deliver')


def num(text):
    try:
        v = float(text)
        return None if math.isnan(v) else v
    except (TypeError, ValueError):
        return None


groups = {}
for row in csv.DictReader(open(path)):
    if (num(row['path_m']) or 0.0) < 0.5:
        continue
    groups.setdefault(row['mode'], []).append(row)


def mean(rows, key):
    vals = [num(r[key]) for r in rows if r['status'] == 'succeeded' and num(r[key]) is not None]
    return statistics.mean(vals) if vals else float('nan')


header = ['Mode', 'Trips', 'Succeeded', 'Time (s)', 'Path (m)', 'Turning (deg)',
          'Position error (cm)', 'Heading error (deg)']
table = [header]
for mode, rows in groups.items():
    ok = sum(1 for r in rows if r['status'] == 'succeeded')
    table.append([mode, str(len(rows)), f'{ok}/{len(rows)}',
                  f"{mean(rows, 'time_s'):.1f}", f"{mean(rows, 'path_m'):.2f}",
                  f"{mean(rows, 'rotation_deg'):.0f}",
                  f"{mean(rows, 'pos_error_cm'):.1f}", f"{mean(rows, 'yaw_error_deg'):.1f}"])

widths = [max(len(r[i]) for r in table) for i in range(len(header))]
for i, r in enumerate(table):
    print('  '.join(c.ljust(widths[j]) for j, c in enumerate(r)))
    if i == 0:
        print('  '.join('-' * w for w in widths))

out = os.path.join(os.path.dirname(path), 'summary.md')
with open(out, 'w') as f:
    f.write('| ' + ' | '.join(header) + ' |\n')
    f.write('|' + '|'.join(['---'] * len(header)) + '|\n')
    for r in table[1:]:
        f.write('| ' + ' | '.join(r) + ' |\n')
print(f'\nSaved {out}  (averages cover successful trips only)')
