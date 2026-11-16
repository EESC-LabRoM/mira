#!/usr/bin/env python3
import argparse
import os

import cv2
import numpy as np
from ament_index_python.packages import get_package_share_directory

from imav_bt.muggled_sam3p1 import MuggledSam3p1
from imav_bt.sam3 import Sam3, TorchSam3


def paint(image, detections):
    out = image.copy()
    for index, detection in enumerate(detections):
        color = np.array(((37 * index + 40) % 255, (97 * index + 80) % 255, (173 * index + 120) % 255), dtype=np.uint8)
        mask = detection.mask.astype(bool)
        out[mask] = (out[mask].astype(np.uint16) + color.astype(np.uint16)) // 2
        x0, y0, x1, y1 = (int(v) for v in detection.box)
        cv2.rectangle(out, (x0, y0), (x1, y1), tuple(int(v) for v in color), 2)
        cv2.putText(out, f"{detection.prompt} {detection.score:.3f}", (x0, max(16, y0 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, tuple(int(v) for v in color), 1)
    return out


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("engine")
    parser.add_argument("images", nargs="+")
    parser.add_argument("--prompt", action="append", dest="prompts", default=[])
    parser.add_argument("--output-dir", default="sam3-check")
    parser.add_argument("--sam31", action="store_true")
    parser.add_argument("--device", default="cuda")
    args = parser.parse_args()
    prompts = args.prompts or ["brown circles", "circles"]
    frames = [cv2.imread(path) for path in args.images]
    if any(frame is None for frame in frames):
        missing = [path for path, frame in zip(args.images, frames) if frame is None]
        parser.error(f"cannot read: {missing}")
    os.makedirs(args.output_dir, exist_ok=True)
    if args.sam31:
        timeline = MuggledSam3p1(args.engine, device=args.device).track(frames, prompts)
        batches = [list(found.values()) for found in timeline]
    else:
        model = TorchSam3(args.engine, device=args.device) if args.engine.endswith((".pt", ".safetensors")) else Sam3.from_files(args.engine, os.path.join(get_package_share_directory("imav_bt"), "config", "sam3_prompts.json"))
        batches = [model.detect(frame[:, :, ::-1].copy(), prompts) for frame in frames]
    for path, frame, detections in zip(args.images, frames, batches):
        output = os.path.join(args.output_dir, os.path.basename(path))
        cv2.imwrite(output, paint(frame, detections))
        print(f"{path}: {len(detections)} detection(s) -> {output}")
        for detection in detections:
            pixels = int(np.count_nonzero(detection.mask))
            print(f"  {detection.prompt!r} score={detection.score:.3f} box={tuple(round(v, 1) for v in detection.box)} mask={pixels}px")


if __name__ == "__main__":
    main()
