#!/usr/bin/env python3
"""Development-only offline sweep for C++ secondary-track suppression."""

import argparse
import csv
import itertools
import json
from pathlib import Path
import subprocess

from evaluate_run import evaluate, parse_log, truth_from_file


def values(text, convert):
    """Parse a comma-separated parameter list."""
    return [convert(value) for value in text.split(',')]


def main():
    """Replay every configuration and score terminal reports against offline truth."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('replay', type=Path)
    parser.add_argument('--recording', nargs=3, action='append', required=True,
                        metavar=('NAME', 'OBSERVATIONS', 'TRUTH'))
    parser.add_argument('--radii', default='.7,.8,.85,.9')
    parser.add_argument('--established', default='20')
    parser.add_argument('--nearby', default='12,15,18')
    parser.add_argument('--ratios', default='.15,.2,.25')
    parser.add_argument('--bearing-degrees', default='35')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    grid = itertools.product(
        values(args.radii, float), values(args.established, int),
        values(args.nearby, int), values(args.ratios, float),
        values(args.bearing_degrees, float))
    rows = []
    for radius, established, nearby, ratio, bearing in grid:
        for name, observations, truth in args.recording:
            command = [str(args.replay), observations, 'suppression', '5', 'uniform', '2',
                       '--surface-to-center', '.31', '--revisable-fragments', '5',
                       '--single-view-max-depth', '8', '--suppression-radius', str(radius),
                       '--established-support', str(established), '--nearby-support', str(nearby),
                       '--support-ratio', str(ratio), '--distinct-frames', '2',
                       '--independent-bearings', '2', '--bearing-separation-deg', str(bearing)]
            completed = subprocess.run(command, check=True, text=True, capture_output=True)
            parsed = parse_log(completed.stdout)
            scored = evaluate(parsed, truth_from_file(Path(truth)), .5)
            rows.append({
                'recording': name, 'radius_m': radius, 'established_support': established,
                'nearby_support': nearby, 'support_ratio': ratio,
                'bearing_separation_deg': bearing,
                'confirmed': scored['confirmed_track_count'], 'true_positives': scored['true_positives'],
                'false_positives': scored['false_positives'],
                'duplicates': scored['duplicate_track_count'],
                'missed': scored['missed_people_count'], 'precision': scored['precision'],
                'recall': scored['recall'], 'f1': scored['f1_score'],
                'mean_xy_m': scored['localization_error_m']['mean'],
                'rmse_xy_m': scored['localization_error_m']['rmse'],
                'max_xy_m': scored['localization_error_m']['maximum'],
                'suppressed': scored['suppressed_track_count'],
                'promoted': scored['promoted_track_count'], 'demoted': scored['demoted_track_count'],
                'command': command,
            })
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(rows, indent=2) + '\n')
    with args.output.with_suffix('.csv').open('w', newline='') as output:
        fields = [key for key in rows[0] if key != 'command']
        writer = csv.DictWriter(output, fieldnames=fields)
        writer.writeheader()
        writer.writerows({key: value for key, value in row.items() if key != 'command'} for row in rows)


if __name__ == '__main__':
    main()
