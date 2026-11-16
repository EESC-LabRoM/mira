"""Coloured step announcements for the terminal.

The leaves already log what they are doing ("goal -> box_scan ..."). These say
where the flight is: a phase starting, a step finishing, a step failing or being
cut short. ANSI colour passes straight through `ros2 launch` output. Set
NO_COLOR=1 for plain text, e.g. when grepping a saved log.
"""
from __future__ import annotations

import os
from typing import Any, Optional

import py_trees
from py_trees.common import Status

RESET = "\033[0m"
STYLES = {
    "phase": "\033[1;35m",    # bold magenta
    "start": "\033[1;36m",    # bold cyan
    "done": "\033[1;32m",     # bold green
    "failed": "\033[1;31m",   # bold red
    "stopped": "\033[1;33m",  # bold yellow
}
MARKS = {"phase": "══", "start": "▶", "done": "✔", "failed": "✘", "stopped": "■"}


def colour_enabled() -> bool:
    return not os.environ.get("NO_COLOR")


def paint(kind: str, text: str) -> str:
    mark = MARKS[kind]
    line = f"{mark} {text} {mark}" if kind == "phase" else f"{mark} {text}"
    return f"{STYLES[kind]}{line}{RESET}" if colour_enabled() else line


class Announce(py_trees.decorators.Decorator):
    """Announce when a step starts and how it ends, without changing it.

    The child's status passes straight through. A step cut short while running
    (by the safety branch, a deadline or a retry) is reported as stopped. A step
    that had already finished and is merely being reset says nothing.
    """

    def __init__(
        self,
        child: py_trees.behaviour.Behaviour,
        start: str,
        done: str,
        failed: Optional[str] = None,
        stopped: Optional[str] = None,
        phase: bool = False,
    ):
        super().__init__(name=f"» {child.name}", child=child)
        self.start_text = start
        self.done_text = done
        self.failed_text = failed or f"Failed: {start}"
        self.stopped_text = stopped or f"Stopped: {start}"
        self.phase = phase
        self.node: Optional[Any] = None

    def setup(self, **kwargs: Any) -> None:
        self.node = kwargs.get("node")

    def _say(self, kind: str) -> None:
        text = {
            "phase": self.start_text,
            "start": self.start_text,
            "done": self.done_text,
            "failed": self.failed_text,
            "stopped": self.stopped_text,
        }[kind]
        line = paint(kind, text)
        if self.node is None:
            self.logger.info(line)
            return
        # One severity per call site: rclpy raises if a line logs at two.
        logger = self.node.get_logger()
        if kind == "failed":
            logger.error(line)
        elif kind == "stopped":
            logger.warn(line)
        else:
            logger.info(line)

    def initialise(self) -> None:
        self._say("phase" if self.phase else "start")

    def update(self) -> Status:
        return self.decorated.status

    def terminate(self, new_status: Status) -> None:
        # stop() calls terminate before updating self.status, so self.status is
        # still what this node was doing when it was stopped.
        if new_status == Status.SUCCESS:
            self._say("done")
        elif new_status == Status.FAILURE:
            self._say("failed")
        elif new_status == Status.INVALID and self.status == Status.RUNNING:
            self._say("stopped")


def announce(
    child: py_trees.behaviour.Behaviour,
    start: str,
    done: str,
    failed: Optional[str] = None,
    stopped: Optional[str] = None,
    phase: bool = False,
) -> Announce:
    return Announce(child, start, done, failed, stopped, phase)
