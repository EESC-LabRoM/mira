#!/usr/bin/env python3

import os
import sys
import unittest
from types import SimpleNamespace

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from action_msgs.msg import GoalStatus  # noqa: E402
from py_trees.common import Status  # noqa: E402

from imav_bt.behaviors.maneuvers import ExecuteManeuver, maneuver  # noqa: E402
from imav_bt.decorators.policy import Deadline  # noqa: E402


class FakeClock:
    def __init__(self):
        self.time = 10.0

    def __call__(self):
        return self.time

    def advance(self, seconds):
        self.time += seconds


class FakeFuture:
    def __init__(self):
        self._done = False
        self._result = None
        self._error = None
        self._callbacks = []

    def done(self):
        return self._done

    def result(self):
        if self._error is not None:
            raise self._error
        return self._result

    def add_done_callback(self, callback):
        if self._done:
            callback(self)
        else:
            self._callbacks.append(callback)

    def resolve(self, result):
        self._done = True
        self._result = result
        for callback in self._callbacks:
            callback(self)

    def fail(self, error):
        self._done = True
        self._error = error
        for callback in self._callbacks:
            callback(self)


class FakeGoalHandle:
    def __init__(self, accepted=True):
        self.accepted = accepted
        self.result_future = FakeFuture()
        self.cancel_calls = 0

    def get_result_async(self):
        return self.result_future

    def cancel_goal_async(self):
        self.cancel_calls += 1
        return FakeFuture()


class FakeClient:
    def __init__(self, ready=True):
        self.ready = ready
        self.goal_future = FakeFuture()
        self.goals = []

    def server_is_ready(self):
        return self.ready

    def send_goal_async(self, goal, feedback_callback):
        self.goals.append(goal)
        self.feedback_callback = feedback_callback
        return self.goal_future


def silent_node():
    """ExecuteManeuver logs through the node it is set up with."""
    logger = SimpleNamespace(info=lambda message: None, warn=lambda message: None)
    return SimpleNamespace(get_logger=lambda: logger)


def make_leaf(client, clock, **kwargs):
    leaf = ExecuteManeuver(
        "Traverse", "traverse_win_1",
        client_factory=lambda *args: client,
        time_source=clock,
        **kwargs,
    )
    leaf.setup(node=silent_node())
    return leaf


class TestExecuteManeuver(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.client = FakeClient()
        self.leaf = make_leaf(self.client, self.clock)

    def accept(self):
        handle = FakeGoalHandle()
        self.client.goal_future.resolve(handle)
        return handle

    def test_sends_once_and_waits_for_result(self):
        for _ in range(3):
            self.leaf.tick_once()
        self.assertEqual(self.leaf.status, Status.RUNNING)
        self.assertEqual(len(self.client.goals), 1)
        self.assertEqual(self.client.goals[0].maneuver_id, "traverse_win_1")

    def test_reports_action_success(self):
        self.leaf.tick_once()
        handle = self.accept()
        self.leaf.tick_once()
        response = SimpleNamespace(
            status=GoalStatus.STATUS_SUCCEEDED,
            result=SimpleNamespace(detail="complete"),
        )
        handle.result_future.resolve(response)
        self.leaf.tick_once()
        self.assertEqual(self.leaf.status, Status.SUCCESS)
        self.assertEqual(self.leaf.feedback_message, "complete")

    def test_rejected_goal_is_failure(self):
        self.leaf.tick_once()
        self.client.goal_future.resolve(FakeGoalHandle(accepted=False))
        self.leaf.tick_once()
        self.assertEqual(self.leaf.status, Status.FAILURE)

    def test_server_discovery_is_bounded_without_blocking_setup(self):
        clock = FakeClock()
        client = FakeClient(ready=False)
        leaf = make_leaf(client, clock, discovery_s=5.0)
        leaf.tick_once()
        self.assertEqual(leaf.status, Status.RUNNING)
        clock.advance(5.0)
        leaf.tick_once()
        self.assertEqual(leaf.status, Status.FAILURE)

    def test_preemption_cancels_an_accepted_goal(self):
        self.leaf.tick_once()
        handle = self.accept()
        self.leaf.tick_once()
        self.leaf.stop(Status.INVALID)
        self.assertEqual(handle.cancel_calls, 1)

    def test_preemption_cancels_a_goal_accepted_late(self):
        self.leaf.tick_once()
        self.leaf.stop(Status.INVALID)
        self.leaf.initialise()
        handle = FakeGoalHandle()
        self.client.goal_future.resolve(handle)
        self.assertEqual(handle.cancel_calls, 1)

    def test_goal_response_exception_does_not_escape_the_tick(self):
        self.leaf.tick_once()
        self.client.goal_future.fail(RuntimeError("action died"))
        self.leaf.tick_once()
        self.assertEqual(self.leaf.status, Status.FAILURE)

    def test_missing_action_result_is_failure(self):
        self.leaf.tick_once()
        handle = self.accept()
        self.leaf.tick_once()
        handle.result_future.resolve(None)
        self.leaf.tick_once()
        self.assertEqual(self.leaf.status, Status.FAILURE)

    def test_feedback_is_visible_in_the_tree(self):
        self.leaf.tick_once()
        handle = self.accept()
        self.leaf.tick_once()
        self.client.feedback_callback(SimpleNamespace(
            feedback=SimpleNamespace(phase="tracking", progress=0.4)))
        self.leaf.tick_once()
        self.assertEqual(self.leaf.feedback_message, "tracking 40%")
        self.assertFalse(handle.result_future.done())


class TestManeuverHelper(unittest.TestCase):
    def test_wraps_the_action_in_a_deadline(self):
        node = maneuver("Traverse", "traverse_win_1", 12.0)
        self.assertIsInstance(node, Deadline)
        self.assertIsInstance(node.decorated, ExecuteManeuver)


if __name__ == "__main__":
    unittest.main(verbosity=2)
