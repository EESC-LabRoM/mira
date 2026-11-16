from __future__ import annotations

from typing import Callable, Iterable, List

import py_trees
from py_trees.common import Status

from imav_bt import clock
from imav_bt.behaviors.base import RosBehaviour


class Pause(RosBehaviour):
    """Hold the tree on this step for `seconds`, then succeed.

    This is the tree's sleep. A real sleep inside a tick would freeze the whole
    tree -- the safety branch included -- and every ROS callback with it. This
    returns RUNNING until the time is up instead, so everything else keeps
    ticking. It reads imav_bt.clock, which follows sim time under use_sim_time.
    The flight manager holds its last target meanwhile, so the drone hovers.
    """

    requires_node = False

    def __init__(
        self,
        name: str,
        seconds: float,
        time_source: Callable[[], float] = clock.now,
    ):
        super().__init__(name)
        if seconds < 0.0:
            raise ValueError(f"{name}: seconds must be >= 0, got {seconds}")
        self.seconds = float(seconds)
        self._now = time_source
        self._until = 0.0

    def initialise(self) -> None:
        self._until = self._now() + self.seconds

    def update(self) -> Status:
        remaining = self._until - self._now()
        if remaining > 0.0:
            self.feedback_message = f"pausing [{remaining:.1f}s left]"
            return Status.RUNNING
        self.feedback_message = "pause over"
        return Status.SUCCESS


def with_pauses(
    children: Iterable[py_trees.behaviour.Behaviour],
    seconds: float,
    is_step: Callable[[py_trees.behaviour.Behaviour], bool] = lambda child: True,
    time_source: Callable[[], float] = clock.now,
) -> List[py_trees.behaviour.Behaviour]:
    """Put a Pause between consecutive steps of a sequence.

    `is_step` says which children count as a state of their own. An instant
    bookkeeping leaf (marking an objective) is not one, so no pause goes in
    front of it. `seconds <= 0` leaves the children as they are.
    """
    children = list(children)
    if seconds <= 0.0:
        return children
    out: List[py_trees.behaviour.Behaviour] = []
    for child in children:
        if out and is_step(child):
            out.append(Pause(f"Pause {seconds:g}s", seconds, time_source))
        out.append(child)
    return out
