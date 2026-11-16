import math
from collections import deque
from itertools import permutations
from typing import Callable, Optional

import cv2
import numpy as np
from geometry_msgs.msg import PoseArray
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from imav_msgs.msg import HotSpot, WaypointOffset
from py_trees.common import Status

from imav_bt import blackboard as bb
from imav_bt import clock
from imav_bt import interfaces
from imav_bt.behaviors.base import RosBehaviour
from imav_bt.decorators.policy import Deadline


class WaitForGateEstimate(RosBehaviour):
    def __init__(self, name: str, element_id: str):
        super().__init__(name)
        self.element_id = element_id
        self._seen = False

    def setup_ros(self, node):
        node.create_subscription(
            WaypointOffset, interfaces.TOPIC_TRAJ_GEN_OFFSET, self._on_offset, 10
        )

    def initialise(self):
        self._seen = False

    def _on_offset(self, message):
        if message.element_id == self.element_id:
            self._seen = True

    def update(self):
        if self._seen:
            self.feedback_message = f"estimate ready for {self.element_id}"
            return Status.SUCCESS
        self.feedback_message = f"waiting for {self.element_id} estimate"
        return Status.RUNNING


def wait_for_gate(name: str, element_id: str, deadline: float, time_source=None):
    leaf = WaitForGateEstimate(name, element_id)
    kwargs = {} if time_source is None else {"time_source": time_source}
    return Deadline(name=f"{name} Deadline", child=leaf, duration=deadline, **kwargs)


class WaitForPadBelow(RosBehaviour):
    """Hold until every quadrant of the down camera keeps seeing black-and-white pad."""

    def __init__(
        self, name: str, dark: int, bright: int, min_fraction: float,
        samples: int, topic: str,
    ):
        super().__init__(name)
        self.dark = int(dark)
        self.bright = int(bright)
        self.min_fraction = float(min_fraction)
        self.samples = int(samples)
        self.topic = topic
        self._streak = 0

    def setup_ros(self, node):
        node.create_subscription(
            Image, self.topic, self._on_image, qos_profile_sensor_data
        )

    def initialise(self):
        self._streak = 0

    def _on_image(self, message):
        frame = np.frombuffer(message.data, dtype=np.uint8).reshape(
            message.height, message.step
        )[:, : message.width * 3].reshape(message.height, message.width, 3)
        centre = frame[
            message.height // 8 : 7 * message.height // 8,
            message.width // 8 : 7 * message.width // 8,
        ]
        gray = cv2.cvtColor(cv2.resize(centre, (320, 240)), cv2.COLOR_BGR2GRAY)
        pad = (gray < self.dark) | (gray > self.bright)
        fraction = float(min(
            pad[:120, :160].mean(), pad[:120, 160:].mean(),
            pad[120:, :160].mean(), pad[120:, 160:].mean(),
        ))
        self._streak = self._streak + 1 if fraction >= self.min_fraction else 0
        self.feedback_message = f"pad fraction {fraction:.2f}"

    def update(self):
        return Status.SUCCESS if self._streak >= self.samples else Status.RUNNING


def wait_for_pad_below(
    name: str, deadline: float, dark: int, bright: int, min_fraction: float,
    samples: int, topic: str, time_source=None,
):
    leaf = WaitForPadBelow(name, dark, bright, min_fraction, samples, topic)
    kwargs = {} if time_source is None else {"time_source": time_source}
    return Deadline(name=f"{name} Deadline", child=leaf, duration=deadline, **kwargs)


class WaitForHotSpot(RosBehaviour):
    """Confirm the surveyed box is hot and aim at where the detection lands."""

    def __init__(
        self,
        name: str,
        min_confidence: float,
        target_key: str,
        max_distance: float,
        time_source: Optional[Callable[[], float]] = None,
    ):
        super().__init__(name)
        self.min_confidence = float(min_confidence)
        self.target_key = target_key
        self.max_distance = float(max_distance)
        self._now = time_source
        self._since = 0.0
        self._best = None
        self._seen = None
        self._target = None
        self._bb = bb.client(
            f"{name}:hotspot", read=[target_key], write=["hotspot"]
        )

    def setup_ros(self, node):
        self._now = self._now or (
            lambda: node.get_clock().now().nanoseconds * 1e-9
        )
        node.create_subscription(
            HotSpot, interfaces.TOPIC_HOTSPOT, self._on_hotspot, 10
        )

    def initialise(self):
        self._best = None
        self._seen = None
        self._target = getattr(self._bb, self.target_key)
        self._since = self._now()
        if self.target_key != "hotspot":
            self._bb.hotspot = None

    def _on_hotspot(self, message):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if stamp < self._since:
            return
        position = (
            float(message.position.x),
            float(message.position.y),
            float(message.position.z),
        )
        if self._target is None or math.dist(position[:2], self._target[:2]) > self.max_distance:
            return
        if self._best is None or message.confidence >= self._best:
            self._best = float(message.confidence)
            self._seen = position

    def update(self):
        if self._best is None:
            self.feedback_message = "no hot spot on surveyed box"
            return Status.RUNNING
        if self._best < self.min_confidence:
            self.feedback_message = (
                f"best hot spot {self._best:.2f} < {self.min_confidence:.2f}"
            )
            return Status.RUNNING
        self._bb.hotspot = self._seen
        self.feedback_message = (
            f"hot box measured at ({self._seen[0]:.2f}, {self._seen[1]:.2f}) "
            f"confidence {self._best:.2f}"
        )
        return Status.SUCCESS


def wait_for_hotspot(
    name: str, deadline: float, min_confidence: float, target_key: str,
    max_distance: float, time_source=None,
):
    leaf = WaitForHotSpot(
        name, min_confidence, target_key, max_distance, time_source
    )
    kwargs = {} if time_source is None else {"time_source": time_source}
    return Deadline(name=f"{name} Deadline", child=leaf, duration=deadline, **kwargs)


class LatchHotSpot(RosBehaviour):
    """Latch the highest-confidence saturated hot spot seen at any time."""

    def __init__(self, name: str, min_confidence: float):
        super().__init__(name)
        self.min_confidence = float(min_confidence)
        self._best = None
        self._bb = bb.client(f"{name}:hotspot", write=["hotspot"])

    def setup_ros(self, node):
        node.create_subscription(
            HotSpot, interfaces.TOPIC_HOTSPOT, self._on_hotspot, 10
        )

    def initialise(self):
        self._best = None

    def _on_hotspot(self, message):
        if message.confidence < self.min_confidence:
            return
        if self._best is not None and message.confidence <= self._best:
            return
        self._best = float(message.confidence)
        self._bb.hotspot = (
            float(message.position.x),
            float(message.position.y),
            float(message.position.z),
        )

    def update(self):
        self.feedback_message = (
            f"latched hot spot confidence {self._best:.2f}"
            if self._best is not None
            else "no saturated hot spot yet"
        )
        return Status.RUNNING


def latch_hotspot(name: str, min_confidence: float):
    return LatchHotSpot(name, min_confidence)


def stable_box_centres(frames, count, samples, max_spread):
    if len(frames) < samples:
        return None
    size = min(count, *(len(frame) for frame in frames))
    if size == 0:
        return None
    reference = frames[0][:size]
    matched = [reference]
    for frame in frames[1:]:
        matched.append(min(
            permutations(frame, size),
            key=lambda ordered: sum(
                math.dist(reference[index][:2], ordered[index][:2])
                for index in range(size)
            ),
        ))
    tracks = list(zip(*matched))
    if any(
        max(math.dist(a[:2], b[:2]) for a in track for b in track) > max_spread
        for track in tracks
    ):
        return None
    return list(reference)


class LatchBoxes(RosBehaviour):
    """Latch confirmed measured crate centres after survey frames agree."""

    def __init__(
        self, name: str, count: int, samples: int, max_spread: float,
        required_count: int, reset: bool,
    ):
        super().__init__(name)
        self.count = int(count)
        self.samples = max(2, int(samples))
        self.max_spread = float(max_spread)
        self.required_count = int(required_count)
        self.reset = bool(reset)
        self._frames = deque(maxlen=self.samples)
        keys = [f"box_{i}" for i in range(self.count)]
        self._bb = bb.client(
            f"{name}:boxes", read=["position", *keys], write=keys
        )

    def setup_ros(self, node):
        node.create_subscription(
            PoseArray, interfaces.TOPIC_HOTSPOT_BOXES, self._on_boxes, 10
        )

    def initialise(self):
        self._frames.clear()
        if self.reset:
            for index in range(self.count):
                setattr(self._bb, f"box_{index}", None)

    def _on_boxes(self, message):
        boxes = [
            (p.position.x, p.position.y, p.position.z) for p in message.poses
        ]
        if boxes:
            self._frames.append(boxes)

    def update(self):
        boxes = stable_box_centres(
            list(self._frames), self.count, self.samples, self.max_spread
        )
        if boxes is None:
            self.feedback_message = (
                f"collecting stable crate poses {len(self._frames)}/{self.samples}"
            )
            return Status.RUNNING
        known = [
            getattr(self._bb, f"box_{index}")
            for index in range(self.count)
            if getattr(self._bb, f"box_{index}") is not None
        ]
        for box in boxes:
            if not any(
                math.dist(box[:2], item[:2]) <= self.max_spread for item in known
            ):
                known.append(box)
        here = self._bb.position
        known.sort(key=lambda box: math.dist(box[:2], here[:2]))
        for index in range(self.count):
            value = known[index] if index < len(known) else None
            setattr(self._bb, f"box_{index}", value)
        self.feedback_message = f"latched {len(known)} stable crates"
        return Status.SUCCESS if len(known) >= self.required_count else Status.RUNNING


def latch_boxes(
    name: str, deadline: float, count: int, samples: int, max_spread: float,
    required_count: int = 1, reset: bool = True, time_source=None,
):
    leaf = LatchBoxes(
        name, count, samples, max_spread, required_count, reset
    )
    kwargs = {} if time_source is None else {"time_source": time_source}
    return Deadline(name=f"{name} Deadline", child=leaf, duration=deadline, **kwargs)


class AcquireTargetDisc(RosBehaviour):
    """Latch the copper-disc position once consecutive SAM3 solves agree."""

    def __init__(
        self,
        name: str,
        samples: int = 3,
        spread_m: float = 0.06,
        timeout_s: float = 20.0,
        time_source: Callable[[], float] = clock.now,
    ):
        super().__init__(name)
        self.samples = int(samples)
        self.spread_m = float(spread_m)
        self.timeout_s = float(timeout_s)
        self._now = time_source
        self._seen = deque(maxlen=self.samples)
        self._consumed = 0.0
        self._last_fresh = 0.0
        self._bb = bb.client(
            f"{name}:target_disc",
            read=["target_disc", "target_disc_stamp"],
            write=["disc_latched"],
        )

    def initialise(self):
        self._seen.clear()
        self._bb.disc_latched = None
        self._consumed = self._bb.target_disc_stamp
        self._last_fresh = self._now()

    def update(self):
        disc = self._bb.target_disc
        stamp = self._bb.target_disc_stamp
        if disc is not None and stamp > self._consumed:
            self._consumed = stamp
            self._last_fresh = self._now()
            self._seen.append(tuple(float(v) for v in disc))

        axes = list(zip(*self._seen)) if len(self._seen) == self.samples else []
        spread = max(max(a) - min(a) for a in axes) if axes else float("inf")
        if spread <= self.spread_m:
            latched = tuple(sum(a) / self.samples for a in axes)
            self._bb.disc_latched = latched
            self.feedback_message = (
                f"disc latched at ({latched[0]:.3f}, {latched[1]:.3f}, {latched[2]:.3f}) "
                f"spread {spread:.3f}m"
            )
            self.info(self.feedback_message)
            return Status.SUCCESS

        if self._now() - self._last_fresh > self.timeout_s:
            self.feedback_message = f"no fresh disc estimate for {self.timeout_s:.1f}s"
            return Status.FAILURE

        self.feedback_message = (
            f"collecting disc estimates {len(self._seen)}/{self.samples} "
            f"spread {spread:.3f}m"
        )
        return Status.RUNNING
