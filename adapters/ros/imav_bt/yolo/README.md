# Arena pose models

One five-class YOLO-pose network for every object the arena course contains,
trained on the four capture sets in `yolo/`.

| id | class | keypoints |
|---|---|---|
| 0 | `blue_window` | 4 corners |
| 1 | `red_window` | 4 corners |
| 2 | `red_bar` | 2 endpoints |
| 3 | `blue_bar` | none — the capture set carries boxes only |
| 4 | `tubes` | 4 corners |

Every instance is padded to `kpt_shape: [4, 3]`; padded slots carry visibility 0.

## Files

| file | input | ONNX output |
|---|---|---|
| `arena_pose_yolov8n.pt` / `.onnx` | 320x320 | `(1, 21, 2100)` — raw head, needs NMS |
| `arena_pose_3cls_trained.pt` / `.onnx` | 320x320 | `(1, 19, 2100)` — raw head, needs NMS |
| `arena_pose_yolo26n.pt` / `.onnx` | 320x320 | `(1, 300, 18)` — end-to-end, already NMS-free |

ONNX is opset 12, static batch, `simplify=True`.

## Running these

`window_detector` loads the ONNX through onnxruntime. There is no rosdep key for
it, so install by hand:

```bash
pip install onnxruntime-gpu nvidia-cudnn-cu12 nvidia-cublas-cu12
```

CPU-only machines want plain `onnxruntime` instead. The node logs which
execution provider it got; `CPUExecutionProvider` costs about 5x the inference
time, so check that line before trusting a latency measurement.

**The detector defaults to `arena_pose_3cls_trained.onnx`.** The original
`arena_pose_yolov8n` export remains available for comparison.

**Prefer `arena_pose_yolov8n` when comparing the five-class models.** The two are indistinguishable on the held-out
split (0.99 box mAP50-95 both) and separated on the drone's own camera, where
v8n holds 7 to 27 points more recall per class at matched precision.

## Two things to know before loading these

**Keypoint order.** The capture sets order a window's corners BL, BR, TR, TL.
`imav_perception.window_geometry.corners_model()` orders them TL, TR, BR, BL —
the exact reverse. `solve_translation()` feeds `solvePnP` the corners_model
order, so it must be given the reversed keypoints or it returns a plausible,
wrong pose without raising.

**Class count.** The decoder derives the class count from the ONNX output.
Class ids 0 and 1 still mean blue and red window.

## Reproducing

```bash
python3 yolo/_tools/build_merged.py
bash    yolo/_tools/train_both.sh
```
