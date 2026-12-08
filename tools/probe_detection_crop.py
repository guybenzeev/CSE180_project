#!/usr/bin/env python3
"""Check detector responses to controlled reframing of a labeled RGB object."""

import argparse
import json
from pathlib import Path

import cv2
import torch
from ultralytics import YOLO


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("weights", type=Path)
    parser.add_argument("image", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--center", type=float, nargs=2, action="append", required=True,
                        metavar=("PIXEL_X", "PIXEL_Y"), help="center of a visually identified object")
    args = parser.parse_args()
    image = cv2.imread(str(args.image))
    if image is None:
        parser.error("cannot read the RGB input")
    args.output.mkdir(parents=True)
    torch.set_num_threads(2)
    model = YOLO(str(args.weights), task="detect")
    person = next(i for i, label in model.names.items() if label == "person")
    height, width = image.shape[:2]
    results = []
    for index, center in enumerate(args.center):
        for scale in (1., 1.5, 2., 3.):
            for angle in (0., -12., 12.):
                if scale == 1. and angle == 0.:
                    raster = image
                    target = center
                else:
                    matrix = cv2.getRotationMatrix2D(tuple(center), angle, scale)
                    target = (width / 2, height / 2)
                    matrix[:, 2] += (target[0] - center[0], target[1] - center[1])
                    raster = cv2.warpAffine(image, matrix, (width, height),
                                            borderMode=cv2.BORDER_REPLICATE)
                result = model.predict(raster, imgsz=640, classes=[person], conf=.10,
                                       device="cpu", verbose=False)[0]
                local = []
                for row in result.boxes.data.cpu().numpy():
                    if row[0] <= target[0] <= row[2] and row[1] <= target[1] <= row[3]:
                        local.append(row[:5].tolist())
                if local:
                    best = max(item[4] for item in local)
                    results.append({"object": index, "scale": scale, "rotation_deg": angle,
                                    "max_person_confidence": best, "boxes": local})
                    if best >= .5:
                        cv2.imwrite(str(args.output / f"object-{index}-{scale}-{angle}.png"),
                                    result.plot())
    (args.output / "results.json").write_text(json.dumps(results, indent=2) + "\n")
    print(f"Recorded {len(results)} object responses, "
          f"{sum(row['max_person_confidence'] >= .5 for row in results)} at the live cutoff")


if __name__ == "__main__":
    main()
