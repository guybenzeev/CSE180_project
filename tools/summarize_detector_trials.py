#!/usr/bin/env python3
"""Score captured detector frames against reviewed image-space target boxes."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np


def iou(box, truth):
    """Intersection over union for two image-space xyxy boxes."""
    left, top = np.maximum(box[:2], truth[:2])
    right, bottom = np.minimum(box[2:], truth[2:])
    intersection = max(0., right - left) * max(0., bottom - top)
    box_area = (box[2] - box[0]) * (box[3] - box[1])
    truth_area = (truth[2] - truth[0]) * (truth[3] - truth[1])
    return intersection / (box_area + truth_area - intersection)


def summarize(trial, label, thresholds):
    """Measure rate over the full run and score each threshold on the same frames."""
    frames = trial['frames']
    inference = [r['inference_ms'] for r in frames]
    wall_span = frames[-1]['wall_receive_s'] - frames[0]['wall_receive_s']
    if wall_span <= 0 or any(a['stamp_ns'] >= b['stamp_ns'] for a, b in zip(frames, frames[1:])):
        raise ValueError(f'{trial["trial"]} has invalid timestamps')
    if len({(r['input_size'], r['confidence_threshold']) for r in frames}) != 1:
        raise ValueError(f'{trial["trial"]} has mixed detector settings')
    if min(thresholds) < frames[0]['confidence_threshold']:
        raise ValueError(f'{trial["trial"]} was recorded above a requested threshold')
    for row in frames:
        w, h = row['source_wh']
        for box in row['detections']:
            x1, y1, x2, y2 = box['xyxy']
            if (not box['header_matches'] or box['class'] != 'person'
                    or not 0 <= x1 < x2 <= w or not 0 <= y1 < y2 <= h):
                raise ValueError(f'Invalid box or header: {trial["trial"]} {box}')

    def percentile(key, percentage):
        values = [r[key] for r in frames if key in r]
        return float(np.percentile(values, percentage)) if values else None

    reviewed = [(r, label.get('per_frame', {}).get(str(i), label.get('roi')))
                for i, r in enumerate(frames) if i not in label.get('exclude', [])]
    positives = sum(truth is not None for _, truth in reviewed)
    world = trial.get('gazebo_reference')
    shared = {
        'trial': trial['trial'], 'target': trial['target'], 'view': trial['view'],
        'input_size': int(frames[0]['input_size']), 'frames': len(frames),
        'reviewed_frames': len(reviewed), 'visible_target_frames': positives,
        'range_median_m': percentile('horizontal_range_m', 50),
        'range_min_m': percentile('horizontal_range_m', 0),
        'range_max_m': percentile('horizontal_range_m', 100),
        'optical_z_median_m': percentile('optical_z_to_origin_m', 50),
        'bearing_median_deg': percentile('bearing_deg', 50),
        'gazebo_range_m': world['horizontal_range_m'] if world else None,
        'gazebo_optical_z_m': world['optical_z_to_origin_m'] if world else None,
        'gazebo_bearing_deg': world['bearing_deg'] if world else None,
        'inference_mean_ms': float(np.mean(inference)),
        'inference_median_ms': float(np.median(inference)),
        'inference_p95_ms': float(np.percentile(inference, 95)),
        'receive_age_sim_p95_ms': percentile('receive_age_sim_ms', 95),
        'output_hz_wall': (frames[-1]['processed'] - frames[0]['processed']) / wall_span,
        'joined_hz_wall': (len(frames) - 1) / wall_span,
        'input_hz_wall': (frames[-1]['camera_frames_received'] -
                          frames[0]['camera_frames_received']) / wall_span,
        'sim_seconds_per_wall_second': (frames[-1]['stamp_ns'] -
                                        frames[0]['stamp_ns']) / (wall_span * 1e9),
    }
    for threshold in thresholds:
        scores = []
        false_boxes = 0
        for row, truth in reviewed:
            accepted = [box for box in row['detections'] if box['score'] >= threshold]
            matches = [box['score'] for box in accepted
                       if truth is not None and iou(box['xyxy'], truth) >= .30]
            if matches:
                scores.append(max(matches))
            false_boxes += len(accepted) - bool(matches)
        yield {
            **shared, 'threshold': threshold, 'true_detection_frames': len(scores),
            'success_pct': 100 * len(scores) / positives if positives else None,
            'false_positive_boxes': false_boxes,
            'confidence_min': min(scores) if scores else None,
            'confidence_median': float(np.median(scores)) if scores else None,
            'confidence_max': max(scores) if scores else None,
        }


def plot(rows, threshold, path):
    """Plot centered range trials and the latency and throughput tradeoff."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    chosen = [r for r in rows if r['threshold'] == threshold]
    centered = [r for r in chosen if r['view'] == 'centered' and r['success_pct'] is not None]
    targets = sorted({r['target'] for r in centered})
    sizes = sorted({r['input_size'] for r in chosen})
    fig, axes = plt.subplots(1, len(targets) + 1, figsize=(4.2 * (len(targets) + 1), 4.4),
                             layout='constrained', squeeze=False)
    axes = axes[0]
    fig.suptitle(f'Detector evaluation · score ≥ {threshold:g}', fontsize=14)

    def range_m(row):
        return row['gazebo_range_m'] or row['range_median_m']

    for ax, target in zip(axes, targets):
        for size in sizes:
            data = [r for r in centered if r['target'] == target and r['input_size'] == size]
            if not data:
                continue
            style = {'marker': 's', 's': 84, 'facecolors': 'none', 'edgecolors': '#28628d'}
            if size != sizes[0]:
                style = {'marker': 'o', 's': 29, 'color': '#bf5a27'}
            ax.scatter([range_m(r) for r in data], [r['success_pct'] for r in data],
                       label=f'{size} px', **style)
        ax.axhline(90, color='#444444', ls='--', lw=1, label='90% criterion')
        ax.set(xlabel='Horizontal range (m)', ylabel='Successful frames (%)',
               title=f'{target.title()} · stationary centered', ylim=(-5, 108),
               xlim=(min(map(range_m, centered)) - .3, max(map(range_m, centered)) + .3))
        ax.legend(fontsize=8, loc='center right')
    for size in sizes:
        data = [r for r in chosen if r['input_size'] == size and r['view'] != 'cap-check']
        axes[-1].scatter([r['inference_median_ms'] for r in data], [r['output_hz_wall'] for r in data],
                         s=32, alpha=.8, label=f'{size} px')
    axes[-1].set(xlabel='Median prediction wall time (ms)', ylabel='Processed frames / wall second',
                title='Throughput with the 3 Hz cap')
    axes[-1].legend(title='Input size', fontsize=8)
    for ax in axes:
        ax.grid(alpha=.2)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=170)
    plt.close(fig)


def main():
    """Write one CSV row for every trial and tested threshold."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trials', required=True, type=Path)
    parser.add_argument('--labels', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--thresholds', nargs='+', type=float, default=[.25, .35, .5, .6])
    parser.add_argument('--plot', type=Path)
    parser.add_argument('--plot-threshold', type=float, default=.5)
    args = parser.parse_args()
    labels = json.loads(args.labels.read_text())
    rows = []
    for path in sorted(args.trials.glob('*.json')):
        trial = json.loads(path.read_text())
        rows.extend(summarize(trial, labels[trial['trial']], args.thresholds))
    if not rows:
        parser.error('No trial data found')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('w', newline='') as out:
        writer = csv.DictWriter(out, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    if args.plot:
        if args.plot_threshold not in args.thresholds:
            parser.error('The plot threshold must be one of the analyzed thresholds')
        plot(rows, args.plot_threshold, args.plot)


if __name__ == '__main__':
    main()
