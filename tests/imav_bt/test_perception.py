#!/usr/bin/env python3

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from geometry_msgs.msg import Pose, PoseArray  # noqa: E402
from imav_msgs.msg import HotSpot, WaypointOffset  # noqa: E402
from py_trees.common import Status  # noqa: E402

from imav_bt import blackboard as bb, interfaces  # noqa: E402
from imav_bt.behaviors.perception import (  # noqa: E402
    AcquireTargetDisc,
    LatchBoxes,
    WaitForGateEstimate,
    WaitForHotSpot,
    stable_box_centres,
    wait_for_gate,
)
from imav_bt.decorators.policy import Deadline  # noqa: E402


class FakeLogger:
    def info(self, message):
        pass


class FakeNode:
    def create_subscription(self, msg_type, topic, callback, qos):
        self.msg_type = msg_type
        self.topic = topic
        self.callback = callback

    def get_logger(self):
        return FakeLogger()


class FakeClock:
    def __init__(self):
        self.time = 0.0

    def __call__(self):
        return self.time


class TestWaitForGateEstimate(unittest.TestCase):
    def setUp(self):
        self.node = FakeNode()
        self.leaf = WaitForGateEstimate("Detect", "win_1")
        self.leaf.setup(node=self.node)

    def publish(self, element_id):
        message = WaypointOffset()
        message.element_id = element_id
        self.node.callback(message)

    def test_uses_the_corrector_output_topic(self):
        self.assertEqual(self.node.topic, interfaces.TOPIC_TRAJ_GEN_OFFSET)

    def test_waits_until_the_requested_gate_has_an_accepted_estimate(self):
        self.leaf.tick_once()
        self.assertEqual(self.leaf.status, Status.RUNNING)
        self.publish("bar_red")
        self.leaf.tick_once()
        self.assertEqual(self.leaf.status, Status.RUNNING)
        self.publish("win_1")
        self.leaf.tick_once()
        self.assertEqual(self.leaf.status, Status.SUCCESS)

    def test_an_estimate_is_latched_while_the_leaf_runs(self):
        self.leaf.tick_once()
        self.publish("win_1")
        self.leaf.tick_once()
        self.assertEqual(self.leaf.status, Status.SUCCESS)

    def test_a_stale_estimate_from_before_entry_is_ignored(self):
        self.publish("win_1")
        self.leaf.tick_once()
        self.assertEqual(self.leaf.status, Status.RUNNING)

    def test_helper_applies_a_deadline(self):
        clock = FakeClock()
        node = wait_for_gate("Detect", "win_1", 2.0, time_source=clock)
        self.assertIsInstance(node, Deadline)
        node.setup(node=FakeNode())
        node.tick_once()
        clock.time = 2.1
        node.tick_once()
        self.assertEqual(node.status, Status.FAILURE)


class TestWaitForHotSpot(unittest.TestCase):
    def setUp(self):
        bb.reset()
        self.clock = FakeClock()
        self.writer = bb.client("test:box", write=["box_0"])
        self.writer.box_0 = (4.265, 0.699, 0.3)
        self.node = FakeNode()
        self.leaf = WaitForHotSpot(
            "Check", 1.0, "box_0", 0.45, time_source=self.clock
        )
        self.leaf.setup(node=self.node)
        self.leaf.tick_once()

    def publish(self, x, y, confidence=1.0):
        message = HotSpot()
        message.header.stamp.sec = 1
        message.position.x = x
        message.position.y = y
        message.position.z = 0.3
        message.confidence = confidence
        self.node.callback(message)

    def test_hot_classification_aims_at_the_measured_position(self):
        self.publish(4.165, 0.353)
        self.leaf.tick_once()
        self.assertEqual(self.leaf.status, Status.SUCCESS)
        self.assertEqual(bb.snapshot()["hotspot"], (4.165, 0.353, 0.3))

    def test_a_later_reading_at_the_same_confidence_wins(self):
        self.publish(4.165, 0.353)
        self.publish(4.185, 0.363)
        self.leaf.tick_once()
        self.assertEqual(bb.snapshot()["hotspot"], (4.185, 0.363, 0.3))

    def test_detection_from_another_box_is_rejected(self):
        self.publish(4.9, 0.4)
        self.leaf.tick_once()
        self.assertEqual(self.leaf.status, Status.RUNNING)
        self.assertIsNone(bb.snapshot()["hotspot"])


class TestStableBoxCentres(unittest.TestCase):
    def test_matches_unordered_frames_and_keeps_measured_centres(self):
        frames = [
            [(4.265, 0.699, 0.3), (4.941, 0.361, 0.3)],
            [(4.875, 0.669, 0.3), (4.205, 1.003, 0.3)],
        ]
        boxes = stable_box_centres(frames, 3, 2, 0.35)
        self.assertIsNotNone(boxes)
        self.assertEqual(boxes[0], frames[0][0])
        self.assertEqual(boxes[1], frames[0][1])

    def test_rejects_frames_that_do_not_agree(self):
        frames = [
            [(4.2, 0.7, 0.3), (4.9, 0.4, 0.3)],
            [(3.5, 1.5, 0.3), (5.6, -0.4, 0.3)],
        ]
        self.assertIsNone(stable_box_centres(frames, 3, 2, 0.35))

    def test_waits_for_the_configured_sample_count(self):
        frames = [
            [(4.265, 0.699, 0.3), (4.941, 0.361, 0.3)],
            [(4.875, 0.669, 0.3), (4.205, 1.003, 0.3)],
        ]
        self.assertIsNone(stable_box_centres(frames, 3, 3, 0.35))


class TestLatchBoxes(unittest.TestCase):
    def setUp(self):
        bb.reset()
        writer = bb.client("test:position", write=["position"])
        writer.position = (0.0, 0.0, 0.0)

    @staticmethod
    def frame(points):
        message = PoseArray()
        for x, y in points:
            pose = Pose()
            pose.position.x = x
            pose.position.y = y
            message.poses.append(pose)
        return message

    def sample(self, leaf, points):
        node = FakeNode()
        leaf.setup(node=node)
        leaf.tick_once()
        node.callback(self.frame(points))
        node.callback(self.frame([(x + 0.02, y + 0.01) for x, y in points]))
        leaf.tick_once()

    def test_accumulates_crates_seen_from_two_survey_stations(self):
        south = LatchBoxes("South", 3, 2, 0.35, 1, True)
        self.sample(south, [(0.0, 0.0), (0.7, 0.0)])
        self.assertEqual(south.status, Status.SUCCESS)

        north = LatchBoxes("North", 3, 2, 0.35, 3, False)
        self.sample(north, [(0.7, 0.0), (1.4, 0.0)])
        self.assertEqual(north.status, Status.SUCCESS)
        self.assertEqual(
            sum(
                value is not None
                for key, value in bb.snapshot().items()
                if key.startswith("box_")
            ),
            3,
        )


class TestAcquireTargetDisc(unittest.TestCase):
    def setUp(self):
        bb.reset()
        self.clock = FakeClock()
        self.writer = bb.client(
            "test:target_disc", write=["target_disc", "target_disc_stamp", "disc_latched"]
        )
        self.leaf = AcquireTargetDisc(
            "Acquire", samples=3, spread_m=0.05, timeout_s=5.0, time_source=self.clock
        )
        self.leaf.setup(node=FakeNode())

    def publish(self, stamp, point):
        self.writer.target_disc = point
        self.writer.target_disc_stamp = stamp
        self.leaf.tick_once()

    def test_latches_the_mean_of_agreeing_estimates(self):
        self.leaf.tick_once()
        self.publish(1.0, (2.14, 6.13, 1.20))
        self.publish(2.0, (2.15, 6.13, 1.21))
        self.publish(3.0, (2.16, 6.13, 1.19))
        self.assertEqual(self.leaf.status, Status.SUCCESS)
        self.assertAlmostEqual(bb.snapshot()["disc_latched"][0], 2.15, places=3)

    def test_rejects_a_jumping_estimate(self):
        self.leaf.tick_once()
        self.publish(1.0, (2.14, 6.13, 1.20))
        self.publish(2.0, (2.14, 6.13, 1.55))
        self.publish(3.0, (2.14, 6.13, 1.20))
        self.assertEqual(self.leaf.status, Status.RUNNING)
        self.assertIsNone(bb.snapshot()["disc_latched"])

    def test_a_silent_detector_fails_and_leaves_no_latch(self):
        self.writer.disc_latched = (9.0, 9.0, 9.0)
        self.leaf.tick_once()
        self.assertIsNone(bb.snapshot()["disc_latched"])
        self.clock.time = 6.0
        self.leaf.tick_once()
        self.assertEqual(self.leaf.status, Status.FAILURE)
        self.assertIsNone(bb.snapshot()["disc_latched"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
