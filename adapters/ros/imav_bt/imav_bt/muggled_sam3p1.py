"""Text-prompted detection plus tracking over a short frame sequence.

For Phase 2 (dark room, count the dolls): SAM 3.1 through MuggledSAM, which
takes the `sam3.1_multiplex.pt` checkpoint straight from the SAM3 release and
runs in plain torch, no TensorRT (the Jetson INT8 engine in `imav_bt.sam3`
stays Phase 3/4). Same `Detection` schema as `imav_bt.sam3`, keyed by track id
so an object seen across frames counts once.

Not wired to anything yet. `track(frames, prompts)` takes BGR uint8 frames
already in memory -- a couple of seconds of video, tens of frames, the length
of a room sweep -- and returns one `{track_id: Detection}` per frame.

Assumptions, all overridable: cuda/bfloat16, detection at 1008 px square and
tracking at 504 px, a detection pass every 10th frame (and on any frame with
nothing tracked), detections kept above score 0.5, a detection overlapping a
tracked box by more than 0.25 IoU is that same object, and a track survives 5
frames of negative object score before it is dropped.

Tracking steps one object per model call, not SAM 3.1's multiplexed path, so
frame cost grows with the number of dolls in view.
"""
from __future__ import annotations

from collections import defaultdict
from typing import Dict, List, Sequence

import numpy as np

from imav_bt.sam3 import Detection

DETECT_EVERY = 10
THRESHOLD = 0.5
KNOWN_IOU = 0.25
MISSES = 5
DETECT_SIDE = 1008
TRACK_SIDE = 504


def box_of(mask: np.ndarray) -> tuple:
    ys, xs = np.nonzero(mask)
    return (float(xs.min()), float(ys.min()), float(xs.max()), float(ys.max())) if len(xs) else (0.0, 0.0, 0.0, 0.0)


def iou(a: Sequence[float], b: Sequence[float]) -> float:
    dx = min(a[2], b[2]) - max(a[0], b[0])
    dy = min(a[3], b[3]) - max(a[1], b[1])
    if dx <= 0 or dy <= 0:
        return 0.0
    overlap = dx * dy
    areas = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1])
    return float(overlap / (areas - overlap))


def weights(checkpoint):
    """Path, state dict, or .safetensors export of the release checkpoint."""
    if str(checkpoint).endswith(".safetensors"):
        from safetensors.torch import load_file

        return load_file(checkpoint)
    return checkpoint


class MuggledSam3p1:
    """Prompt -> tracked masks. `checkpoint` is a SAM 3.1 multiplex checkpoint."""

    def __init__(
        self,
        checkpoint,
        device="cuda",
        detect_every=DETECT_EVERY,
        threshold=THRESHOLD,
        known_iou=KNOWN_IOU,
        misses=MISSES,
        detect_side=DETECT_SIDE,
        track_side=TRACK_SIDE,
    ):
        import torch
        from muggled_sam.demo_helpers.video_data_storage import SAMVideoMemoryBank
        from muggled_sam.make_sam import make_sam_from_state_dict

        self.torch = torch
        self.bank = SAMVideoMemoryBank
        self.detect_every = int(detect_every)
        self.threshold = float(threshold)
        self.known_iou = float(known_iou)
        self.misses = int(misses)
        self.detect_cfg = {"max_side_length": int(detect_side), "use_square_sizing": True}
        self.track_cfg = {"max_side_length": int(track_side), "use_square_sizing": True}
        dtype = torch.bfloat16 if "cuda" in device else torch.float32
        core = make_sam_from_state_dict(weights(checkpoint))
        self.detector = core.get_detector_context().to(device=device, dtype=dtype)
        self.tracker = core.get_tracking_context().to(device=device, dtype=dtype)

    def mask_of(self, logits, shape) -> np.ndarray:
        full = self.torch.nn.functional.interpolate(
            logits.float(), size=tuple(shape), mode="bilinear", align_corners=False
        )
        return (full > 0.0).cpu().numpy().squeeze()

    def detections(self, frame, prompts) -> List[tuple]:
        encoded = self.detector.encode_image(frame, **self.detect_cfg)
        found = []
        for prompt in prompts:
            exemplars = self.detector.encode_exemplars(encoded, text=prompt)
            masks, _, scores, _ = self.detector.generate_detections(
                encoded, exemplars, detection_filter_threshold=self.threshold
            )
            found += [(prompt, float(scores[0, i]), masks[:, [i]]) for i in range(masks.shape[1])]
        return found

    def track(self, frames, prompts: Sequence[str]) -> List[Dict[int, Detection]]:
        banks: Dict[int, object] = {}
        acquired: Dict[int, tuple] = {}
        missed: Dict[int, int] = defaultdict(int)
        timeline = []
        for index, frame in enumerate(frames):
            shape = frame.shape[:2]
            encoded = self.tracker.encode_image(frame, **self.track_cfg)
            live = {}
            for key, bank in list(banks.items()):
                logits, _, pointer, score = self.tracker.step_video_masking(encoded, **bank)
                if float(score[0]) < 0:
                    missed[key] += 1
                    if missed[key] > self.misses:
                        banks.pop(key)
                    continue
                missed[key] = 0
                bank.store_frame_result(self.tracker.encode_frame_memory(encoded, logits, pointer, score))
                live[key] = Detection(*acquired[key], (), self.mask_of(logits, shape))
            if index % self.detect_every == 0 or not banks:
                known = [box_of(found.mask) for found in live.values()]
                for prompt, score, logits in self.detections(frame, prompts):
                    mask = self.mask_of(logits, shape)
                    box = box_of(mask)
                    if any(iou(box, seen) > self.known_iou for seen in known):
                        continue
                    key = max(banks, default=-1) + 1
                    banks[key] = self.bank()
                    banks[key].store_prompt_result(self.tracker.encode_prompt_memory_from_mask(encoded, logits))
                    acquired[key] = (prompt, score)
                    known.append(box)
                    live[key] = Detection(prompt, score, box, mask)
            timeline.append(
                {key: found._replace(box=box_of(found.mask)) for key, found in live.items()}
            )
        return timeline
