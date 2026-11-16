from __future__ import annotations

TOPIC_GOAL = "/move_base_simple/goal"
TOPIC_BT_STATUS = "~/status"
TOPIC_ODOM = "/odometry"
TOPIC_GOAL_STATUS = "/drone_0_planning/goal_status"
TOPIC_BATTERY = "/battery_status"
TOPIC_TRAJ_GEN_OFFSET = "/traj_gen/accepted_offset"
TOPIC_TRAJ_GEN_WAYPOINT = "/traj_gen/waypoint"
TOPIC_HOTSPOT = "/hotspot/detection"
TOPIC_HOTSPOT_BOXES = "/hotspot/boxes"
TOPIC_TARGET_DISC = "/sam3/target_disc"
TOPIC_DOLLS = "/dolls/detection"

SRV_SET_RUNNING = "~/set_running"
SRV_ABORT = "~/abort"
SRV_ARM_TAKEOFF = "/px4_flight_manager/arm_takeoff"
SRV_LAND = "/px4_flight_manager/land"
ACTION_RUN_MANEUVER = "/traj_gen/run_maneuver"
SRV_STOP_MANEUVERS = "/traj_gen/stop"
SRV_START_MANEUVERS = "/traj_gen/start"
SRV_HOLD_STREAM = "/px4_flight_manager/hold_stream"
SRV_RELEASE_STREAM = "/px4_flight_manager/release_stream"
SRV_DETECTOR_READY = "/hotspot_detector/ready"
SRV_START_DETECTOR = "/hotspot_detector/start"
SRV_STOP_DETECTOR = "/hotspot_detector/stop"
SRV_SHUTDOWN_DETECTOR = "/hotspot_detector/shutdown"
SRV_DISC_READY = "/disc_detector/ready"
SRV_DISC_START = "/disc_detector/start"
SRV_DISC_STOP = "/disc_detector/stop"

SRV_PAYLOAD_DROP_CONE = "/payload/drop_cone"
SRV_PAYLOAD_BLINK_LED = "/payload/blink_hotspot_led"
SRV_PAYLOAD_LEDS_ON = "/payload/leds_on"
SRV_PAYLOAD_LEDS_OFF = "/payload/leds_off"

SRV_DOLLS_START_SWEEP = "/baby_counter/start_sweep"
SRV_DOLLS_STOP_SWEEP = "/baby_counter/stop_sweep"
SRV_DOLLS_COUNT = "/baby_counter/count"


class GoalStatus:
    ACCEPTED = "accepted"
    ACCEPTED_SAFETY_BUBBLE = "accepted:safety_bubble"
    REACHED = "reached"
    REJECTED_PREFIX = "rejected:"
    FAILED_PREFIX = "failed:"

    @staticmethod
    def is_accepted(status: str) -> bool:
        s = (status or "").strip().lower()
        return s == GoalStatus.ACCEPTED or s == GoalStatus.ACCEPTED_SAFETY_BUBBLE

    @staticmethod
    def is_reached(status: str) -> bool:
        return (status or "").strip().lower() == GoalStatus.REACHED

    @staticmethod
    def is_failure(status: str) -> bool:
        s = (status or "").strip().lower()
        return s.startswith(GoalStatus.REJECTED_PREFIX) or s.startswith(
            GoalStatus.FAILED_PREFIX
        )

    @staticmethod
    def is_terminal(status: str) -> bool:
        return GoalStatus.is_reached(status) or GoalStatus.is_failure(status)
