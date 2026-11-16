import json
import os

import cv2
import numpy as np

SAM3_SIDE = 924


def paint_count(count):
    """Bold green for a nonzero count, bold red for zero. Same convention as
    imav_bt's mission announcements. Set NO_COLOR=1 for plain text."""
    text = f"{count} dolls"
    if os.environ.get("NO_COLOR"):
        return text
    color = "\033[1;32m" if count else "\033[1;31m"
    return f"{color}{text}\033[0m"


def decode(data, height, width, encoding):
    """Image message to contiguous RGB, without cv_bridge's numpy ABI coupling."""
    frame = np.frombuffer(data, np.uint8).reshape(height, width, -1)
    return np.ascontiguousarray(
        frame[:, :, :3] if encoding.startswith("rgb") else frame[:, :, 2::-1]
    )


def sigmoid(x):
    return 1.0 / (1.0 + np.exp(-np.clip(x.astype(np.float32), -50.0, 50.0)))


def iou(box, boxes):
    if not len(boxes):
        return np.zeros(0, np.float32)
    lo = np.maximum(box[:2], boxes[:, :2])
    hi = np.minimum(box[2:], boxes[:, 2:])
    inter = np.prod(np.maximum(0.0, hi - lo), axis=1)
    area = np.prod(np.maximum(0.0, box[2:] - box[:2]))
    areas = np.prod(np.maximum(0.0, boxes[:, 2:] - boxes[:, :2]), axis=1)
    return inter / (area + areas - inter + 1e-6)


def associate(tracks, boxes, scores, iou_min):
    """Fold one frame's detections into running tracks, highest score first.

    Identity for the detector-only backends, which see each frame alone.
    """
    matched = set()
    for index in np.argsort(scores)[::-1]:
        box = np.asarray(boxes[index], np.float32)
        overlap = iou(box, np.asarray([t["box"] for t in tracks], np.float32).reshape(-1, 4))
        for slot in matched:
            overlap[slot] = -1.0
        best = int(np.argmax(overlap)) if len(overlap) and overlap.max() >= iou_min else -1
        if best < 0:
            tracks.append({"box": box, "score": float(scores[index]), "hits": 1})
            matched.add(len(tracks) - 1)
            continue
        track = tracks[best]
        track["box"] = box
        track["hits"] += 1
        track["score"] = max(track["score"], float(scores[index]))
        matched.add(best)
    return tracks


def tally(tracks, min_hits):
    """Tracks to (count, confidence). A track seen once is noise, not a doll."""
    kept = [t for t in tracks if t["hits"] >= min_hits]
    return len(kept), min([t["score"] for t in kept], default=0.0)


class Sam3Video:
    """SAM 3 with the tracker: identity is the model's persistent object id."""

    def __init__(self, model_id, device, dtype="bfloat16", det=0.5, new_track=0.7):
        import torch
        from transformers import Sam3VideoModel, Sam3VideoProcessor

        self.torch = torch
        self.dtype = getattr(torch, dtype)
        self.device = device
        self.processor = Sam3VideoProcessor.from_pretrained(model_id)
        # These gates, not score_min, decide what becomes a track: no id is
        # emitted below them, so postprocessed scores arrive already filtered.
        self.model = (
            Sam3VideoModel.from_pretrained(
                model_id,
                dtype=self.dtype,
                score_threshold_detection=det,
                new_det_thresh=new_track,
            )
            .to(device)
            .eval()
        )

    def tracks(self, frames, prompt, score_min, _iou_min):
        session = self.processor.init_video_session(
            video=frames, inference_device=self.device, dtype=self.dtype
        )
        self.processor.add_text_prompt(session, prompt)
        seen = {}
        self.detections = []
        with self.torch.inference_mode():
            for out in self.model.propagate_in_video_iterator(session):
                result = self.processor.postprocess_outputs(session, out)
                ids = result["object_ids"].tolist()
                scores = result["scores"].tolist()
                self.detections.append(
                    [
                        (box, score)
                        for box, score in zip(result["boxes"].float().cpu().tolist(), scores)
                        if score >= score_min
                    ]
                )
                for object_id, score in zip(ids, scores):
                    if score < score_min:
                        continue
                    track = seen.setdefault(object_id, {"hits": 0, "score": 0.0})
                    track["hits"] += 1
                    track["score"] = max(track["score"], float(score))
        return list(seen.values())


class Sam3Trt:
    """Embedl INT8 SAM 3 detector, one frame at a time.

    Detector only: no tracker, so identity comes from `associate`.
    """

    def __init__(self, engine, tokens):
        import ctypes

        import tensorrt as trt

        self.trt = trt
        self.cudart = ctypes.CDLL("libcudart.so")
        self.ctypes = ctypes
        with open(engine, "rb") as fh, trt.Runtime(trt.Logger(trt.Logger.WARNING)) as rt:
            self.engine = rt.deserialize_cuda_engine(fh.read())
        self.context = self.engine.create_execution_context()
        self.tokens = {
            prompt: np.asarray(value, np.int64)
            for prompt, value in json.loads(open(tokens).read()).items()
        }
        self.side = int(self.engine.get_tensor_shape("image")[2])
        self.buffers = {}
        self.host = {}
        to_numpy = {
            trt.float32: np.float32,
            trt.float16: np.float16,
            trt.int32: np.int32,
            trt.int64: np.int64,
            trt.int8: np.int8,
            trt.bool: np.bool_,
        }
        for index in range(self.engine.num_io_tensors):
            name = self.engine.get_tensor_name(index)
            shape = tuple(self.context.get_tensor_shape(name))
            dtype = to_numpy[self.engine.get_tensor_dtype(name)]
            pointer = ctypes.c_void_p()
            nbytes = int(np.prod(shape)) * np.dtype(dtype).itemsize
            self.cudart.cudaMalloc(ctypes.byref(pointer), nbytes)
            self.context.set_tensor_address(name, pointer.value)
            self.buffers[name] = (pointer.value, dtype)
            if self.engine.get_tensor_mode(name) != trt.TensorIOMode.INPUT:
                self.host[name] = np.empty(shape, dtype)

    def _preprocess(self, frame):
        resized = cv2.resize(frame, (self.side, self.side), interpolation=cv2.INTER_LINEAR)
        scaled = (resized.astype(np.float32) / 255.0 - 0.5) / 0.5
        return scaled.transpose(2, 0, 1)[None]

    def _infer(self, feeds):
        for name, value in feeds.items():
            pointer, dtype = self.buffers[name]
            array = np.ascontiguousarray(value, dtype)
            self.cudart.cudaMemcpy(
                self.ctypes.c_void_p(pointer),
                array.ctypes.data_as(self.ctypes.c_void_p),
                array.nbytes,
                self.ctypes.c_int(1),
            )
        self.context.execute_async_v3(0)
        self.cudart.cudaStreamSynchronize(self.ctypes.c_void_p(0))
        for name, array in self.host.items():
            pointer, _ = self.buffers[name]
            self.cudart.cudaMemcpy(
                array.ctypes.data_as(self.ctypes.c_void_p),
                self.ctypes.c_void_p(pointer),
                array.nbytes,
                self.ctypes.c_int(2),
            )
        return self.host

    def detect(self, frame, prompt, score_min):
        out = self._infer({"image": self._preprocess(frame), "tokenized_text": self.tokens[prompt]})
        # float32 before the exponential: a half-precision output overflows it.
        scores = sigmoid(out["pred_logits"][0, :, 0])
        if "presence_logit_dec" in out:
            scores = scores * sigmoid(out["presence_logit_dec"][0])
        keep = scores > score_min
        boxes = out["pred_boxes"][0][keep].astype(np.float32)
        if not len(boxes):
            return np.zeros((0, 4), np.float32), np.zeros(0, np.float32)
        cx, cy, bw, bh = boxes.T
        height, width = frame.shape[:2]
        corners = np.stack([cx - bw / 2, cy - bh / 2, cx + bw / 2, cy + bh / 2], 1)
        return corners * np.array([width, height, width, height], np.float32), scores[keep]

    def tracks(self, frames, prompt, score_min, iou_min):
        tracks = []
        self.detections = []
        for frame in frames:
            boxes, scores = self.detect(frame, prompt, score_min)
            self.detections.append(list(zip(boxes.tolist(), scores.tolist())))
            associate(tracks, boxes, scores, iou_min)
        return tracks


class Sam3Muggled:
    """SAM 3.1 multiplex checkpoint through MuggledSAM, identity from its tracker."""

    def __init__(self, checkpoint, device, threshold):
        from imav_bt.muggled_sam3p1 import MuggledSam3p1

        self.model = MuggledSam3p1(checkpoint, device, threshold=threshold)

    def tracks(self, frames, prompt, score_min, _iou_min):
        timeline = self.model.track([f[:, :, ::-1] for f in frames], [prompt])
        seen = {}
        self.detections = []
        for step in timeline:
            self.detections.append([(d.box, d.score) for d in step.values()])
            for key, d in step.items():
                track = seen.setdefault(key, {"hits": 0, "score": 0.0})
                track["hits"] += 1
                track["score"] = max(track["score"], float(d.score))
        return list(seen.values())


def backend(name, params):
    if name == "tensorrt":
        return Sam3Trt(params["engine"], params["tokens"])
    if name == "muggled":
        return Sam3Muggled(params["engine"], params["device"], params["det_threshold"])
    return Sam3Video(
        params["model_id"],
        params["device"],
        params["dtype"],
        params["det_threshold"],
        params["new_track_threshold"],
    )
