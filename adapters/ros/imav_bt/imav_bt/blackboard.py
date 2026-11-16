from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Callable, Iterable, Sequence

import py_trees

NAMESPACE = "/imav"


class FlightPlan:
    IDLE = "idle"
    FLIGHT_A = "flight_a"
    FLIGHT_B = "flight_b"
    ALL = (IDLE, FLIGHT_A, FLIGHT_B)


class Outcome:
    PENDING = "pending"
    SUCCESS = "success"
    SKIPPED = "skipped"
    FAILED = "failed"


@dataclass(frozen=True)
class Key:
    name: str
    type: type
    factory: Callable[[], Any]
    writer: str
    doc: str
    optional: bool = False


SCHEMA: tuple[Key, ...] = (
    Key("odom_valid", bool, lambda: False, "SENSED", ""),
    Key("position", tuple, lambda: (0.0, 0.0, 0.0), "SENSED", ""),
    Key("velocity", tuple, lambda: (0.0, 0.0, 0.0), "SENSED", ""),
    Key("yaw", float, lambda: 0.0, "SENSED", ""),
    Key("odom_stamp", float, lambda: 0.0, "SENSED", ""),
    Key("goal_status", str, lambda: "", "SENSED", ""),
    Key("goal_status_stamp", float, lambda: 0.0, "SENSED", ""),
    Key("battery_fraction", float, lambda: 1.0, "SENSED", ""),
    Key("battery_valid", bool, lambda: False, "SENSED", ""),
    Key("flight_plan", str, lambda: FlightPlan.IDLE, "COMMANDED", ""),
    Key("running", bool, lambda: False, "COMMANDED", ""),
    Key("abort_requested", bool, lambda: False, "COMMANDED", ""),
    Key("mission_outcomes", dict, dict, "DERIVED", ""),
    Key("objectives", dict, dict, "DERIVED", ""),
    Key("active_goal", tuple, lambda: None, "DERIVED", "", optional=True),
    Key("hotspot", tuple, lambda: None, "SENSED", "", optional=True),
    Key("box_0", tuple, lambda: None, "SENSED", "", optional=True),
    Key("box_1", tuple, lambda: None, "SENSED", "", optional=True),
    Key("box_2", tuple, lambda: None, "SENSED", "", optional=True),
    Key("target_disc", tuple, lambda: None, "SENSED", "", optional=True),
    Key("target_disc_stamp", float, lambda: 0.0, "SENSED", ""),
    Key("disc_latched", tuple, lambda: None, "DERIVED", "", optional=True),
    Key("doll_count", tuple, lambda: None, "SENSED", "", optional=True),
    Key("safety_reason", str, lambda: "", "DERIVED", ""),
)

_BY_NAME = {k.name: k for k in SCHEMA}


def key_names() -> tuple[str, ...]:
    return tuple(k.name for k in SCHEMA)


def spec(name: str) -> Key:
    if name not in _BY_NAME:
        raise KeyError(
            f"'{name}' is not a declared imav_bt blackboard key. "
            f"Known keys: {', '.join(sorted(_BY_NAME))}"
        )
    return _BY_NAME[name]


def reset() -> None:
    py_trees.blackboard.Blackboard.clear()
    writer = py_trees.blackboard.Client(name="imav_bt_defaults", namespace=NAMESPACE)
    for key in SCHEMA:
        writer.register_key(key=key.name, access=py_trees.common.Access.WRITE)
        setattr(writer, key.name, key.factory())


def client(
    name: str,
    read: Iterable[str] = (),
    write: Iterable[str] = (),
) -> py_trees.blackboard.Client:
    bb = py_trees.blackboard.Client(name=name, namespace=NAMESPACE)
    for key_name in read:
        spec(key_name)
        bb.register_key(key=key_name, access=py_trees.common.Access.READ)
    for key_name in write:
        spec(key_name)
        bb.register_key(key=key_name, access=py_trees.common.Access.WRITE)
    return bb


def validate() -> list[str]:
    reader = py_trees.blackboard.Client(name="imav_bt_validate", namespace=NAMESPACE)
    problems: list[str] = []
    for key in SCHEMA:
        reader.register_key(key=key.name, access=py_trees.common.Access.READ)
        try:
            value = getattr(reader, key.name)
        except KeyError:
            problems.append(f"{key.name}: not set")
            continue
        if value is None:
            if not key.optional:
                problems.append(f"{key.name}: is None but the key is not optional")
            continue
        if not isinstance(value, key.type):
            problems.append(
                f"{key.name}: expected {key.type.__name__}, "
                f"got {type(value).__name__} ({value!r})"
            )
    return problems


def snapshot() -> dict[str, Any]:
    reader = py_trees.blackboard.Client(name="imav_bt_snapshot", namespace=NAMESPACE)
    out: dict[str, Any] = {}
    for key in SCHEMA:
        reader.register_key(key=key.name, access=py_trees.common.Access.READ)
        try:
            out[key.name] = getattr(reader, key.name)
        except KeyError:
            out[key.name] = None
    return out


def keys_by_writer(writer: str) -> Sequence[Key]:
    return tuple(k for k in SCHEMA if k.writer == writer)
