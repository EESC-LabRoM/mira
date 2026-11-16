from __future__ import annotations


from action_msgs.msg import GoalStatus
from imav_msgs.action import RunManeuver
from py_trees.common import Status
from rclpy.action import ActionClient

from imav_bt import clock
from imav_bt import interfaces
from imav_bt.behaviors.base import RosBehaviour
from imav_bt.decorators.policy import Deadline


class ExecuteManeuver(RosBehaviour):
    def __init__(
        self,
        name: str,
        maneuver_id: str,
        discovery_s: float = 5.0,
        client_factory=ActionClient,
        time_source=clock.now,
    ):
        super().__init__(name)
        self.maneuver_id = maneuver_id
        self.discovery_s = float(discovery_s)
        self._client_factory = client_factory
        self._now = time_source
        self._client = None
        self._goal_future = None
        self._goal_handle = None
        self._result_future = None
        self._terminal = False
        self._started_at = 0.0
        self._feedback = ""

    def setup_ros(self, node):
        self._client = self._client_factory(
            node, RunManeuver, interfaces.ACTION_RUN_MANEUVER
        )

    def initialise(self):
        self._goal_future = None
        self._goal_handle = None
        self._result_future = None
        self._terminal = False
        self._started_at = self._now()
        self.info(f"requesting {self.maneuver_id}")
        self._feedback = ""
        self._send_if_ready()

    def _send_if_ready(self):
        if (
            self._client is None
            or self._goal_future is not None
            or not self._client.server_is_ready()
        ):
            return False
        goal = RunManeuver.Goal()
        goal.maneuver_id = self.maneuver_id
        self._goal_future = self._client.send_goal_async(
            goal, feedback_callback=self._on_feedback
        )
        return True

    def update(self):
        if self._client is None:
            self.feedback_message = "no action client"
            return Status.FAILURE
        if self._goal_future is None and not self._send_if_ready():
            waited = self._now() - self._started_at
            if waited >= self.discovery_s:
                self.feedback_message = (
                    f"traj_gen did not appear within {self.discovery_s:.1f}s"
                )
                return Status.FAILURE
            self.feedback_message = f"waiting for traj_gen ({waited:.1f}s)"
            return Status.RUNNING
        if self._goal_handle is None:
            if not self._goal_future.done():
                self.feedback_message = "sending maneuver"
                return Status.RUNNING
            try:
                self._goal_handle = self._goal_future.result()
            except Exception as exc:
                self.feedback_message = f"goal failed: {exc}"
                return Status.FAILURE
            if self._goal_handle is None or not self._goal_handle.accepted:
                self.feedback_message = "maneuver rejected"
                self.warn(f"{self.maneuver_id} rejected")
                return Status.FAILURE
            self._result_future = self._goal_handle.get_result_async()

        if not self._result_future.done():
            self.feedback_message = self._feedback or "maneuver running"
            return Status.RUNNING
        try:
            response = self._result_future.result()
        except Exception as exc:
            self.feedback_message = f"result failed: {exc}"
            return Status.FAILURE
        if response is None:
            self.feedback_message = "action returned no result"
            return Status.FAILURE
        self._terminal = True
        if response.status == GoalStatus.STATUS_SUCCEEDED:
            self.info(f"{self.maneuver_id}: {response.result.detail}")
        else:
            self.warn(f"{self.maneuver_id}: {response.result.detail}")
        self.feedback_message = response.result.detail
        return (
            Status.SUCCESS
            if response.status == GoalStatus.STATUS_SUCCEEDED
            else Status.FAILURE
        )

    def terminate(self, new_status):
        if self._terminal:
            return
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
        elif self._goal_future is not None:
            self._goal_future.add_done_callback(self._cancel_late_goal)

    def _cancel_late_goal(self, future):
        try:
            goal_handle = future.result()
        except Exception:
            return
        if goal_handle is not None and goal_handle.accepted:
            goal_handle.cancel_goal_async()

    def _on_feedback(self, message):
        feedback = message.feedback
        self._feedback = f"{feedback.phase} {feedback.progress:.0%}"


def maneuver(name: str, maneuver_id: str, deadline: float, time_source=None):
    leaf = ExecuteManeuver(name, maneuver_id)
    kwargs = {"time_source": time_source} if time_source is not None else {}
    return Deadline(name=f"{name} Deadline", child=leaf, duration=deadline, **kwargs)
