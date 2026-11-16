import os

import cv2
import numpy as np
import onnxruntime as ort
import yaml

def _default_config_dir():
    try:
        from ament_index_python.packages import get_package_share_directory

        return os.path.join(get_package_share_directory("imav_bt"), "config")
    except Exception:
        return os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config"
        )


def load_config(config_dir=None):
    """Read window_detector.yaml into the knobs session()/infer()/
    solve_translation() take as arguments. Caller (the node) loads this once
    and passes the pieces down explicitly - same load_config(config_dir)
    shape as imav_bt.bt_engine, so it can be pointed at an override
    directory too."""
    path = os.path.join(config_dir or _default_config_dir(), "window_detector.yaml")
    with open(path) as handle:
        raw = yaml.safe_load(handle) or {}
    return {
        "input_size": int(raw.get("input_size", 320)),
        "trt_cache_dir": os.path.expanduser(
            raw.get("trt_cache_dir", "~/.cache/raptor/trt_engines")
        ),
        "window_sizes": {
            int(class_id): tuple(size)
            for class_id, size in (raw.get("window_sizes") or {}).items()
        },
    }


def session(model, cache_dir):
    ort.preload_dlls()
    available = ort.get_available_providers()
    os.makedirs(cache_dir, exist_ok=True)
    providers = []
    if "TensorrtExecutionProvider" in available:
        providers.append(
            (
                "TensorrtExecutionProvider",
                {
                    "trt_fp16_enable": True,
                    "trt_engine_cache_enable": True,
                    "trt_engine_cache_path": cache_dir,
                },
            )
        )
    if "CUDAExecutionProvider" in available:
        providers.append("CUDAExecutionProvider")
    providers.append("CPUExecutionProvider")
    return ort.InferenceSession(model, providers=providers)


def infer(net, image, input_size, confidence=0.5, iou=0.45):
    height, width = image.shape[:2]
    scale = min(input_size / width, input_size / height)
    resized = cv2.resize(image, (round(width * scale), round(height * scale)))
    canvas = np.full((input_size, input_size, 3), 114, dtype=np.uint8)
    top = (input_size - resized.shape[0]) // 2
    left = (input_size - resized.shape[1]) // 2
    canvas[top : top + resized.shape[0], left : left + resized.shape[1]] = resized
    blob = cv2.dnn.blobFromImage(canvas, 1.0 / 255.0, swapRB=True)
    rows = net.run(None, {net.get_inputs()[0].name: blob})[0][0].T
    num_classes = rows.shape[1] - 4 - 12
    classes = np.argmax(rows[:, 4 : 4 + num_classes], axis=1)
    scores = rows[np.arange(len(rows)), classes + 4]
    keep = scores >= confidence
    rows, classes, scores = rows[keep], classes[keep], scores[keep]
    boxes = np.column_stack(
        (
            rows[:, 0] - rows[:, 2] / 2,
            rows[:, 1] - rows[:, 3] / 2,
            rows[:, 2],
            rows[:, 3],
        )
    )
    indices = cv2.dnn.NMSBoxes(boxes.tolist(), scores.tolist(), confidence, iou)
    detections = []
    for index in indices:
        keypoints = rows[index, 4 + num_classes :].reshape(4, 3)
        keypoints[:, 0] = (keypoints[:, 0] - left) / scale
        keypoints[:, 1] = (keypoints[:, 1] - top) / scale
        detections.append((int(classes[index]), float(scores[index]), keypoints))
    return detections



def solve_translation(class_id, keypoints, camera_matrix, distortion, window_sizes):
    width, height = window_sizes[class_id]
    model = np.array(
        [
            [-width / 2, -height / 2, 0.0],
            [width / 2, -height / 2, 0.0],
            [width / 2, height / 2, 0.0],
            [-width / 2, height / 2, 0.0],
        ],
        dtype=np.float32,
    )
    image = np.asarray(keypoints, dtype=np.float32)[::-1]
    ok, _, translation = cv2.solvePnP(
        model,
        image,
        np.asarray(camera_matrix, dtype=np.float64).reshape(3, 3),
        np.asarray(distortion, dtype=np.float64),
        flags=cv2.SOLVEPNP_IPPE,
    )
    return translation.reshape(3) if ok and translation[2] > 0 else None
