from __future__ import annotations

from typing import Callable, Optional

import py_trees
from py_trees import common

from imav_bt import blackboard as bb
from imav_bt import clock


class SkipOnFailure(py_trees.decorators.FailureIsSuccess):
    def __init__(
        self,
        name: str,
        child: py_trees.behaviour.Behaviour,
        mission: Optional[str] = None,
    ):
        super().__init__(name=name, child=child)
        self.mission = mission
        self._bb = (
            bb.client(f"{name}:skip", write=["mission_outcomes"])
            if mission is not None
            else None
        )

    def update(self) -> common.Status:
        status = super().update()
        if self._bb is None or status == common.Status.RUNNING:
            return status
        outcome = (
            bb.Outcome.SKIPPED
            if self.decorated.status == common.Status.FAILURE
            else bb.Outcome.SUCCESS
        )
        outcomes = dict(self._bb.mission_outcomes)
        outcomes[self.mission] = outcome
        self._bb.mission_outcomes = outcomes
        if outcome == bb.Outcome.SKIPPED:
            self.feedback_message = f"{self.mission} skipped; continuing flight"
        return status


class AttemptBudget(py_trees.decorators.Retry):
    def __init__(self, name: str, child: py_trees.behaviour.Behaviour, attempts: int):
        if attempts < 1:
            raise ValueError(f"{name}: attempts must be >= 1, got {attempts}")
        super().__init__(name=name, child=child, num_failures=attempts)
        self._warned = 0

    @property
    def attempts(self) -> int:
        return self.num_failures

    def initialise(self) -> None:
        super().initialise()
        self._warned = 0

    def update(self) -> common.Status:
        status = super().update()
        if self.failures > self._warned and status == common.Status.RUNNING:
            self._warned = self.failures
            self.logger.warning(
                f"[{self.name}] attempt {self.failures} of {self.num_failures} failed; "
                f"re-running {self.decorated.name} unchanged"
            )
        return status


class Deadline(py_trees.decorators.Timeout):
    def __init__(
        self,
        name: str,
        child: py_trees.behaviour.Behaviour,
        duration: float,
        time_source: Callable[[], float] = clock.now,
    ):
        if duration <= 0.0:
            raise ValueError(f"{name}: duration must be > 0, got {duration}")
        super().__init__(name=name, child=child, duration=duration)
        self._now = time_source

    def initialise(self) -> None:
        self.finish_time = self._now() + self.duration
        self.feedback_message = ""

    def update(self) -> common.Status:
        if self.decorated.status != common.Status.RUNNING:
            self.feedback_message = "child finished before deadline"
            return self.decorated.status

        remaining = self.finish_time - self._now()
        if remaining <= 0.0:
            self.feedback_message = f"deadline exceeded after {self.duration:.1f}s"
            self.decorated.stop(common.Status.INVALID)
            return common.Status.FAILURE

        self.feedback_message = f"running [{remaining:.1f}s remaining]"
        return common.Status.RUNNING


def guarded(
    name: str,
    child: py_trees.behaviour.Behaviour,
    *,
    deadline: float,
    attempts: int = 1,
    mission: Optional[str] = None,
    time_source: Callable[[], float] = clock.now,
) -> py_trees.behaviour.Behaviour:
    node: py_trees.behaviour.Behaviour = Deadline(
        name=f"{name} Deadline",
        child=child,
        duration=deadline,
        time_source=time_source,
    )
    if attempts > 1:
        node = AttemptBudget(name=f"{name} Attempts", child=node, attempts=attempts)
    return SkipOnFailure(name=f"{name} Skip", child=node, mission=mission)
