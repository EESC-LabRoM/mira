# Arena pose model

`arena_pose_3cls_trained.onnx`: a YOLO-pose network for the arena course,
320x320 input, raw head `(1, 19, 2100)` that needs NMS. ONNX opset 12, static
batch. Class ids 0 and 1 are the blue and red window; the decoder derives the
class count from the ONNX output.

`window_detector` loads it through onnxruntime. There is no rosdep key for it:

```bash
pip install onnxruntime
```

The node logs which execution provider it got; `CPUExecutionProvider` costs
about 5x the inference time of the GPU build (`onnxruntime-gpu`).

**Keypoint order.** The capture sets order a window's corners BL, BR, TR, TL.
`solve_translation()` expects TL, TR, BR, BL, so it must be given the reversed
keypoints or it returns a plausible, wrong pose without raising.
