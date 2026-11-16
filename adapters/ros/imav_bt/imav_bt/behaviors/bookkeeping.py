from __future__ import annotations

from typing import Optional

from py_trees.common import Status

from imav_bt import blackboard as bb
from imav_bt.behaviors.base import RosBehaviour


class MarkObjective(RosBehaviour):
    requires_node = False

    def __init__(self, name: str, objective: str, achieved: bool = True):
        super().__init__(name)
        self.objective = objective
        self.achieved = achieved
        self._bb = bb.client(f"{name}:objectives", write=["objectives"])

    def update(self) -> Status:
        objectives = dict(self._bb.objectives)
        objectives[self.objective] = self.achieved
        self._bb.objectives = objectives
        self.feedback_message = f"{self.objective} = {self.achieved}"
        return Status.SUCCESS


class RecordOutcome(RosBehaviour):
    requires_node = False
    _VALID = (bb.Outcome.PENDING, bb.Outcome.SUCCESS, bb.Outcome.SKIPPED, bb.Outcome.FAILED)

    def __init__(self, name: str, mission: str, outcome: str = bb.Outcome.SUCCESS):
        super().__init__(name)
        if outcome not in self._VALID:
            raise ValueError(f"{name}: unknown outcome {outcome!r}")
        self.mission = mission
        self.outcome = outcome
        self._bb = bb.client(f"{name}:outcomes", write=["mission_outcomes"])

    def update(self) -> Status:
        outcomes = dict(self._bb.mission_outcomes)
        outcomes[self.mission] = self.outcome
        self._bb.mission_outcomes = outcomes
        self.feedback_message = f"{self.mission} = {self.outcome}"
        return Status.SUCCESS


class StopRunning(RosBehaviour):
    requires_node = False

    def __init__(self, name: str = "StopRunning"):
        super().__init__(name)
        self._bb = bb.client(f"{name}:stop", write=["running"])

    def update(self) -> Status:
        self._bb.running = False
        self.feedback_message = "flight complete; disarmed"
        self.info("flight plan complete — " + summary())
        return Status.SUCCESS


def summary(prefix: Optional[str] = None) -> str:
    snap = bb.snapshot()
    outcomes = snap.get("mission_outcomes") or {}
    objectives = snap.get("objectives") or {}
    if prefix:
        objectives = {k: v for k, v in objectives.items() if k.startswith(prefix)}

    missions_text = " ".join(f"{k}={v}" for k, v in sorted(outcomes.items())) or "none"
    objectives_text = " ".join(f"{k}={v}" for k, v in sorted(objectives.items())) or "none"
    return f"missions: {missions_text} | objectives: {objectives_text}"
