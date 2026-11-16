from __future__ import annotations

from typing import Optional

from py_trees.common import Status

from imav_bt.behaviors.base import RosBehaviour

OUTCOMES = {
    "success": Status.SUCCESS,
    "failure": Status.FAILURE,
    "running": Status.RUNNING,
}


class Stub(RosBehaviour):
    requires_node = False

    def __init__(
        self,
        name: str,
        outcome: str = "success",
        ticks: int = 1,
        note: str = "",
    ):
        super().__init__(name)
        key = (outcome or "").strip().lower()
        if key not in OUTCOMES:
            raise ValueError(
                f"{name}: outcome must be one of {sorted(OUTCOMES)}, got {outcome!r}"
            )
        if ticks < 1:
            raise ValueError(f"{name}: ticks must be >= 1, got {ticks}")
        self.outcome = OUTCOMES[key]
        self.outcome_name = key
        self.ticks = ticks
        self.note = note
        self._elapsed = 0

    def initialise(self) -> None:
        self._elapsed = 0

    def update(self) -> Status:
        self._elapsed += 1
        suffix = f" — {self.note}" if self.note else ""

        if self.outcome_name == "running":
            self.feedback_message = f"stub: running{suffix}"
            return Status.RUNNING

        if self._elapsed < self.ticks:
            self.feedback_message = f"stub: working {self._elapsed}/{self.ticks}{suffix}"
            return Status.RUNNING

        self.feedback_message = f"stub: {self.outcome_name}{suffix}"
        return self.outcome


def stub_from_config(
    name: str,
    config: Optional[dict] = None,
    note: str = "",
) -> Stub:
    config = config or {}
    return Stub(
        name=name,
        outcome=str(config.get("outcome", "success")),
        ticks=int(config.get("ticks", 1)),
        note=note,
    )


def step_factory(mission_config: Optional[dict] = None):
    steps = (mission_config or {}).get("steps") or {}

    def step(name: str, note: str = "") -> Stub:
        return stub_from_config(name, steps.get(name), note)

    return step
