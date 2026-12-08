#!/usr/bin/env python3
"""Benchmark the original YOLO weights on labeled Gazebo RGB captures."""

import argparse
import json
from pathlib import Path
import time

import cv2
import numpy as np
import torch
from ultralytics import YOLO


def iou(a, b):
    x = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    y = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    intersection = x * y
    return intersection / ((a[2] - a[0]) * (a[3] - a[1]) +
                           (b[2] - b[0]) * (b[3] - b[1]) - intersection)


def score(outputs, labels):
    groups, matches, extra = {}, [], 0
    for detections, targets in zip(outputs, labels):
        used = set()
        for target in targets:
            group = groups.setdefault(target["group"], [0, 0])
            group[1] += 1
            overlap, index = max(
                ((iou(target["box"], row), i) for i, row in enumerate(detections) if i not in used),
                default=(0., -1))
            if overlap >= .5:
                used.add(index)
                group[0] += 1
                matches.append((overlap, float(detections[index][4])))
        extra += len(detections) - len(used)
    return {
        "hits_total_by_group": groups, "unmatched_boxes": extra,
        "median_iou": float(np.median([item[0] for item in matches])) if matches else None,
        "median_confidence": float(np.median([item[1] for item in matches])) if matches else None,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("weights", type=Path)
    parser.add_argument("labels", type=Path, help="list of images and manually marked person boxes")
    parser.add_argument("images", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--repeat", type=int, default=3)
    parser.add_argument("--threads", type=int, nargs="+", default=[1, 2, 4])
    args = parser.parse_args()
    rows = json.loads(args.labels.read_text())
    images = [cv2.imread(str(args.images / row["file"])) for row in rows]
    if not images or any(image is None for image in images) or args.repeat < 1:
        parser.error("need labeled, readable images and a positive repeat count")
    for row, image in zip(rows, images):
        if "occluder" in row:
            left, top, right, bottom = row["occluder"]
            x, y = row["texture_origin"]
            image[top:bottom, left:right] = image[y:y + bottom - top, x:x + right - left].copy()
    model = YOLO(str(args.weights), task="detect")
    person = next(index for index, label in model.names.items() if label == "person")
    results = []
    for threads in args.threads:
        torch.set_num_threads(threads)
        for size in (320, 416, 480, 640):
            def predict(image):
                return model.predict(image, imgsz=size, classes=[person], conf=.5,
                                     device="cpu", verbose=False)[0].boxes.data.cpu().numpy()

            predict(images[0])
            latencies, outputs = [], []
            for _ in range(args.repeat):
                for index, image in enumerate(images):
                    start = time.monotonic()
                    prediction = predict(image)
                    latencies.append(time.monotonic() - start)
                    if len(outputs) == index:
                        outputs.append(prediction)
            row = {"size": size, "threads": threads, "frames": len(latencies),
                   "median_ms": float(1000 * np.median(latencies)),
                   "p95_ms": float(1000 * np.percentile(latencies, 95)),
                   "uncapped_fps": len(latencies) / sum(latencies),
                   **score(outputs, [item["people"] for item in rows])}
            results.append(row)
            print(row, flush=True)
    with args.output.open("x") as output:
        json.dump(results, output, indent=2)


if __name__ == "__main__":
    main()
