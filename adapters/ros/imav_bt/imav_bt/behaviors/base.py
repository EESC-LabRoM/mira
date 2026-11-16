from __future__ import annotations

from typing import Any, Optional, Tuple

import py_trees
from py_trees.common import Status


class RosBehaviour(py_trees.behaviour.Behaviour):
    requires_node: bool = True

    def __init__(self, name: str):
        super().__init__(name)
        self.node: Optional[Any] = None

    def setup(self, **kwargs: Any) -> None:
        self.node = kwargs.get("node")
        if self.node is None and self.requires_node:
            raise KeyError(f"{self.name}: setup() needs a 'node' keyword argument")
        self.setup_ros(self.node)

    def setup_ros(self, node: Any) -> None:
        pass

    def info(self, message: str) -> None:
        if self.node is not None:
            self.node.get_logger().info(f"[{self.name}] {message}")
        else:
            self.logger.info(f"[{self.name}] {message}")

    def warn(self, message: str) -> None:
        if self.node is not None:
            self.node.get_logger().warn(f"[{self.name}] {message}")
        else:
            self.logger.warning(f"[{self.name}] {message}")


class Condition(RosBehaviour):
    requires_node = False

    def check(self) -> Tuple[bool, str]:
        raise NotImplementedError(f"{self.name}: Condition.check() not implemented")

    def update(self) -> Status:
        ok, reason = self.check()
        self.feedback_message = reason
        return Status.SUCCESS if ok else Status.FAILURE
