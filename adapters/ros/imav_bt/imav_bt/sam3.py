"""Text-prompted masks from SAM3.

Shared by Phase 3 and Phase 4: the caller supplies image and prompt. Two
backends answer with the same `Detection` list: the Embedl INT8 TensorRT
engine on the Jetson (prompts pre-tokenized with CLIP BPE, context 32, in a
JSON table, so the runtime needs only numpy, cv2 and JetPack's tensorrt --
see jetson_kit/README.md), and Meta's reference PyTorch model off-Jetson,
which takes the prompt as text and needs the `sam3` package.
"""
from __future__ import annotations

import ctypes
import json
from pathlib import Path
from typing import Dict, List, NamedTuple, Sequence

import numpy as np

THRESHOLD = 0.30
NMS_IOU = 0.70


class Detection(NamedTuple):
    prompt: str
    score: float
    box: tuple
    mask: np.ndarray


def load_prompts(path) -> Dict[str, np.ndarray]:
    table = json.loads(Path(path).read_text())
    return {k: np.asarray(v, dtype=np.int64).reshape(1, -1) for k, v in table.items()}


def sigmoid(x: np.ndarray) -> np.ndarray:
    return 1.0 / (1.0 + np.exp(-np.clip(x, -50, 50)))


def preprocess(rgb: np.ndarray, side: int) -> np.ndarray:
    """SAM3 normalization: mean=0.5, std=0.5, RGB, square resize."""
    import cv2

    x = cv2.resize(rgb, (side, side), interpolation=cv2.INTER_LINEAR)
    x = (x.astype(np.float32) / 255.0 - 0.5) / 0.5
    return x.transpose(2, 0, 1)[None]


def decode(out: dict, prompt: str, width: int, height: int, threshold: float) -> List[Detection]:
    import cv2

    scores = sigmoid(out["pred_logits"][0, :, 0])
    if "presence_logit_dec" in out:
        scores = scores * sigmoid(out["presence_logit_dec"][0])
    keep = scores > threshold
    cx, cy, bw, bh = out["pred_boxes"][0][keep].T
    boxes = np.stack([cx - bw / 2, cy - bh / 2, cx + bw / 2, cy + bh / 2], axis=1)
    boxes = boxes * np.array([width, height, width, height], dtype=np.float32)
    return [
        Detection(
            prompt,
            float(score),
            tuple(float(v) for v in box),
            sigmoid(cv2.resize(mask, (width, height), interpolation=cv2.INTER_LINEAR)) > 0.5,
        )
        for score, box, mask in zip(scores[keep], boxes, out["pred_masks"][0][keep])
    ]


def nms(detections: Sequence[Detection], iou_max: float) -> List[Detection]:
    """Class-agnostic NMS, so the same disc found by two prompts counts once."""
    boxes = np.asarray([d.box for d in detections], dtype=np.float32).reshape(-1, 4)
    area = np.maximum(0, boxes[:, 2] - boxes[:, 0]) * np.maximum(0, boxes[:, 3] - boxes[:, 1])
    order = np.asarray([d.score for d in detections], dtype=np.float32).argsort()[::-1]
    keep = []
    while len(order):
        i, rest = int(order[0]), order[1:]
        keep.append(i)
        lo = np.maximum(boxes[i, :2], boxes[rest, :2])
        hi = np.minimum(boxes[i, 2:], boxes[rest, 2:])
        inter = np.prod(np.maximum(0.0, hi - lo), axis=1)
        order = rest[inter / (area[i] + area[rest] - inter + 1e-6) <= iou_max]
    return [detections[i] for i in keep]


class TrtEngine:
    """Fixed-shape engine: buffers allocated once, every input bound per call."""

    def __init__(self, path):
        import tensorrt as trt

        self.trt = trt
        self.cudart = ctypes.CDLL("libcudart.so")
        with open(path, "rb") as handle, trt.Runtime(trt.Logger(trt.Logger.WARNING)) as runtime:
            self.engine = runtime.deserialize_cuda_engine(handle.read())
        self.context = self.engine.create_execution_context()
        self.stream = ctypes.c_void_p()
        self._check(self.cudart.cudaStreamCreate(ctypes.byref(self.stream)), "cudaStreamCreate")
        self.device: Dict[str, int] = {}
        self.host: Dict[str, np.ndarray] = {}
        self.inputs: List[str] = []
        for i in range(self.engine.num_io_tensors):
            name = self.engine.get_tensor_name(i)
            is_input = self.engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT
            shape = tuple(
                self.engine.get_tensor_shape(name)
                if is_input
                else self.context.get_tensor_shape(name)
            )
            dtype = np.dtype(trt.nptype(self.engine.get_tensor_dtype(name)))
            buffer = np.empty(shape, dtype=dtype)
            pointer = ctypes.c_void_p()
            self._check(
                self.cudart.cudaMalloc(ctypes.byref(pointer), buffer.nbytes),
                f"cudaMalloc {name}",
            )
            self.context.set_tensor_address(name, pointer.value)
            self.device[name] = pointer.value
            if is_input:
                self.inputs.append(name)
            else:
                self.host[name] = buffer

    def _check(self, status, what):
        if status != 0:
            raise RuntimeError(f"{what} failed with CUDA status {status}")

    @property
    def input_size(self) -> int:
        return int(self.engine.get_tensor_shape("image")[2])

    def infer(self, feeds: Dict[str, np.ndarray]) -> Dict[str, np.ndarray]:
        missing = set(self.inputs) - set(feeds)
        if missing:
            raise ValueError(f"unbound engine inputs: {sorted(missing)}")
        for name, value in feeds.items():
            array = np.ascontiguousarray(
                value, dtype=np.dtype(self.trt.nptype(self.engine.get_tensor_dtype(name)))
            )
            self._check(
                self.cudart.cudaMemcpy(
                    ctypes.c_void_p(self.device[name]),
                    array.ctypes.data_as(ctypes.c_void_p),
                    array.nbytes,
                    ctypes.c_int(1),
                ),
                f"H2D {name}",
            )
        if not self.context.execute_async_v3(self.stream.value):
            raise RuntimeError("TensorRT execute_async_v3 failed")
        self._check(self.cudart.cudaStreamSynchronize(self.stream), "cudaStreamSynchronize")
        for name, buffer in self.host.items():
            self._check(
                self.cudart.cudaMemcpy(
                    buffer.ctypes.data_as(ctypes.c_void_p),
                    ctypes.c_void_p(self.device[name]),
                    buffer.nbytes,
                    ctypes.c_int(2),
                ),
                f"D2H {name}",
            )
        return self.host

    def close(self):
        for pointer in self.device.values():
            self.cudart.cudaFree(ctypes.c_void_p(pointer))
        self.cudart.cudaStreamDestroy(self.stream)


class Sam3:
    """Prompt -> masks. `engine` is any object with `input_size` and `infer`."""

    def __init__(self, engine, prompts, threshold=THRESHOLD, nms_iou=NMS_IOU):
        self.engine = engine
        self.prompts = prompts
        self.threshold = float(threshold)
        self.nms_iou = float(nms_iou)

    @classmethod
    def from_files(cls, engine_path, prompts_path, **kwargs):
        return cls(TrtEngine(engine_path), load_prompts(prompts_path), **kwargs)

    def detect(self, rgb: np.ndarray, prompts: Sequence[str]) -> List[Detection]:
        height, width = rgb.shape[:2]
        image = preprocess(rgb, self.engine.input_size)
        found: List[Detection] = []
        for prompt in prompts:
            out = self.engine.infer({"image": image, "tokenized_text": self.prompts[prompt]})
            found += decode(out, prompt, width, height, self.threshold)
        return nms(found, self.nms_iou) if found else []


class TorchSam3:
    """Meta's reference model, for machines with torch and no Jetson engine."""

    def __init__(self, checkpoint, device="cuda", threshold=THRESHOLD, nms_iou=NMS_IOU):
        import torch
        from sam3.model.sam3_image_processor import Sam3Processor
        from sam3.model_builder import build_sam3_image_model

        self.torch = torch
        self.nms_iou = float(nms_iou)
        model = build_sam3_image_model(load_from_HF=False, device=device)
        missing, _ = model.load_state_dict(self._detector_weights(checkpoint), strict=False)
        if missing:
            raise RuntimeError(f"{checkpoint}: {len(missing)} detector weights missing, first {missing[:5]}")
        self.processor = Sam3Processor(model, device=device, confidence_threshold=float(threshold))

    def _detector_weights(self, checkpoint):
        if str(checkpoint).endswith(".safetensors"):
            from safetensors.torch import load_file

            state = load_file(checkpoint)
        else:
            state = self.torch.load(checkpoint, map_location="cpu", weights_only=True)
            state = state.get("model", state)
        return {k.replace("detector.", ""): v for k, v in state.items() if "detector" in k}

    def detect(self, rgb: np.ndarray, prompts: Sequence[str]) -> List[Detection]:
        found: List[Detection] = []
        with self.torch.autocast("cuda", dtype=self.torch.bfloat16):
            state = self.processor.set_image(self.torch.from_numpy(rgb).permute(2, 0, 1))
            for prompt in prompts:
                out = self.processor.set_text_prompt(state=state, prompt=prompt)
                found += [
                    Detection(prompt, float(score), tuple(float(v) for v in box), mask[0].cpu().numpy())
                    for score, box, mask in zip(out["scores"], out["boxes"], out["masks"])
                ]
        return nms(found, self.nms_iou) if found else []
