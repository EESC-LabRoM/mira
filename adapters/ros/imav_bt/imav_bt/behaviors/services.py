from __future__ import annotations

from typing import Any, Callable, Optional

from py_trees.common import Status
from std_srvs.srv import Trigger

from imav_bt import clock
from imav_bt.behaviors.base import RosBehaviour


class CallService(RosBehaviour):
    def __init__(
        self,
        name: str,
        service: str,
        timeout_s: float = 60.0,
        discovery_s: float = 5.0,
        time_source: Callable[[], float] = clock.now,
    ):
        super().__init__(name)
        self.service = service
        self.timeout_s = float(timeout_s)
        self.discovery_s = float(discovery_s)
        self._now = time_source
        self._client: Optional[Any] = None
        self._future: Optional[Any] = None
        self._sent_at: float = 0.0
        self._started_at: float = 0.0
        self._available = False

    def setup_ros(self, node) -> None:
        self._client = node.create_client(Trigger, self.service)
        self._available = self._client.service_is_ready()

    def initialise(self) -> None:
        self._future = None
        self._started_at = self._now()
        self._sent_at = 0.0
        self._send_if_ready()

    def _send_if_ready(self) -> bool:
        if self._client is None or self._future is not None:
            return self._future is not None
        if not self._available:
            self._available = self._client.service_is_ready()
        if not self._available:
            return False

        self._future = self._client.call_async(Trigger.Request())
        self._sent_at = self._now()
        self.info(f"calling {self.service}")
        return True

    def update(self) -> Status:
        if self._client is None:
            self.feedback_message = f"no service client for {self.service}"
            return Status.FAILURE

        if self._future is None and not self._send_if_ready():
            waited = self._now() - self._started_at
            if waited >= self.discovery_s:
                self.feedback_message = (
                    f"{self.service} did not appear within {self.discovery_s:.1f}s"
                )
                return Status.FAILURE
            self.feedback_message = (
                f"waiting for {self.service} to appear ({waited:.1f}s)"
            )
            return Status.RUNNING

        if self._future.done():
            try:
                response = self._future.result()
            except Exception as exc:
                self.feedback_message = f"{self.service} raised: {exc}"
                return Status.FAILURE
            if response is None:
                self.feedback_message = f"{self.service} returned no response"
                return Status.FAILURE
            self.feedback_message = response.message or (
                "ok" if response.success else "failed"
            )
            level = self.info if response.success else self.warn
            level(f"{self.service}: {self.feedback_message}")
            return Status.SUCCESS if response.success else Status.FAILURE

        elapsed = self._now() - self._sent_at
        if elapsed > self.timeout_s:
            self.feedback_message = (
                f"{self.service} did not answer within {self.timeout_s:.0f}s"
            )
            return Status.FAILURE

        self.feedback_message = f"waiting on {self.service} ({elapsed:.1f}s)"
        return Status.RUNNING

    def terminate(self, new_status: Status) -> None:
        if self._future is not None and not self._future.done():
            self._future.cancel()
        self._future = None
