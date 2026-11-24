#!/usr/bin/env python3
"""
test_trees_smoke.py — the assembled tree ticks, and its control flow is correct.

These tests run the REAL tree structure with the placeholder leaves in place.
That is the point of the current phase: the control flow -- ordering, priority,
what happens when a mission fails -- is the part that is expensive to change
later, so it is tested now, while the leaf bodies are still stubs.

No ROS graph and no rclpy node: every placeholder leaf declares
``requires_node = False``, and `test_setup_needs_no_ros_node` guards that
property so the suite stays runnable anywhere.
"""

import os
import sys
import unittest

from paths import IMAV_BT

import py_trees  # noqa: E402
import yaml  # noqa: E402
from py_trees.common import Status  # noqa: E402

from imav_bt import blackboard as bb  # noqa: E402
from imav_bt.behaviors.flight import GotoAnchor  # noqa: E402
from imav_bt.behaviors.maneuvers import ExecuteManeuver  # noqa: E402
from imav_bt.behaviors.services import CallService  # noqa: E402
from imav_bt.trees import (  # noqa: E402
    flight_a,
    flight_b,
    landing,
    mission1_obstacle,
    mission2_darkroom,
    mission3_hotspot,
    mission4_turbine,
)
from imav_bt.trees.root import build_root  # noqa: E402

#: Safety needs odometry, which nothing publishes under unit test. Turning the
#: requirement off keeps these tests focused on mission control flow; the
#: safety branch has its own tests below.
NO_ODOM_REQUIRED = {"safety": {"require_odom": False}}
# The precision landing is opt-in; without it the landing is a plain PX4 land
# and marks no platform objective.
PRECISION_LANDING = {**NO_ODOM_REQUIRED, "landing": {"precision": True}}

TICK_LIMIT = 4000


def run_until_done(root, limit=TICK_LIMIT):
    """Tick until the root reports SUCCESS or FAILURE, then stop."""
    for count in range(1, limit + 1):
        root.tick_once()
        if root.status in (Status.SUCCESS, Status.FAILURE):
            return root.status, count
    raise AssertionError(f"tree did not finish within {limit} ticks")


def arm(plan):
    """Put the tree into a flying state with the given plan selected."""
    writer = bb.client("test", write=["running", "flight_plan"])
    writer.running = True
    writer.flight_plan = plan


class TestSubtreesBuild(unittest.TestCase):
    """Every builder shares the build(config, arena) signature and ticks clean."""

    def setUp(self):
        bb.reset()

    def test_every_mission_builder_ticks_to_completion(self):
        for module in (
            mission1_obstacle,
            mission2_darkroom,
            mission3_hotspot,
            mission4_turbine,
            landing,
        ):
            with self.subTest(module=module.__name__):
                bb.reset()
                status, _ = run_until_done(module.build(None, None))
                self.assertEqual(status, Status.SUCCESS)

    #: The shape build() is really handed: the whole arena.yaml, anchors under
    #: their own key. Passing a bare {name: point} map here is what let the
    #: anchor bug below reach the vehicle.
    ARENA = {"anchors": {"box_area": [0.5, 2.3, 1.5]}, "frame_id": "odom"}

    def test_mission3_live_builds(self):
        """*** The trap. *** The stub tree hides a live tree that does not even
        import: nothing else in this suite touches Mission 3's real leaves."""
        bb.reset()
        tree = mission3_hotspot.build(
            {"maneuver_backend": "px4", "state_pause_s": 0.0}, self.ARENA
        )
        self.assertIn("DropCone", py_trees.display.unicode_tree(tree))

    def test_mission4_touches_sam_then_survey_and_steps_back_once(self):
        bb.reset()
        path = os.path.join(IMAV_BT, "config", "missions.yaml")
        with open(path) as stream:
            mission4 = yaml.safe_load(stream)["missions"]["mission4"]
        tree = mission4_turbine.build({**mission4, "backend": "live", "shots": 4, "tip_m": 0.1})
        names = [node.name for node in tree.iterate()]
        self.assertLess(names.index("StopDiscDetector"), names.index("Front1"))
        self.assertEqual(names.count("Back"), 1)
        self.assertLess(names.index("Front4"), names.index("Back"))
        legs = {n.name: n for n in tree.iterate() if isinstance(n, GotoAnchor)}
        disc = tuple(mission4["disc_m"])
        seen = (disc[0] + 0.05, disc[1] - 0.03, disc[2])
        tip = mission4_turbine.tip_m(0.1)
        writer = bb.client("test", write=["disc_latched"])
        for latched, sam in ((None, disc), (seen, seen)):
            writer.disc_latched = latched
            for name, want in (("Front1", sam), ("Front2", disc), ("Front3", sam), ("Front4", disc)):
                with self.subTest(latched=latched, leg=name):
                    legs[name].initialise()
                    for got, point, offset in zip(legs[name].target, want, tip):
                        self.assertAlmostEqual(got, point - offset, places=6)
        pickup = tuple(p - t for p, t in zip(mission4["pickup_disc_m"], tip))
        for name, want in (("Pickup", pickup), ("Lift", (*pickup[:2], disc[2] - tip[2]))):
            with self.subTest(leg=name):
                legs[name].initialise()
                for got, point in zip(legs[name].target, want):
                    self.assertAlmostEqual(got, point, places=6)
        self.assertLess(names.index("Lift"), names.index("Right"))
        hover = bb.client("test_hover", write=["position", "yaw"])
        hover.position, hover.yaw = (-0.03, -0.02, 0.39), 0.0
        legs["PickupHeight"].initialise()
        for got, point in zip(legs["PickupHeight"].target, (-0.03, -0.02, pickup[2])):
            self.assertAlmostEqual(got, point, places=6)
        self.assertLess(names.index("PickupHeight"), names.index("Pickup"))

    def test_mission3_resolves_its_anchor_from_the_arena(self):
        """*** Regression: a KeyError in flight. ***

        Building the tree is not enough -- an anchor is only looked up when the
        leaf initialises, which is after takeoff. Handing _live_tree the whole
        arena instead of arena["anchors"] builds a tree that flies fine until
        the scan goto initialises, then raises.
        """
        bb.reset()
        tree = mission3_hotspot.build(
            {"maneuver_backend": "px4", "state_pause_s": 0.0}, self.ARENA
        )
        anchored = [
            leaf
            for leaf in tree.iterate()
            if getattr(leaf, "anchor", None) == "box_area"
        ]
        self.assertTrue(anchored, "no leaf flies to the surveyed box anchor")
        for leaf in anchored:
            x, y, _ = leaf._resolve_target()
            self.assertEqual((x, y), (0.5, 2.3))

    def test_a_failed_led_still_drops_the_cone(self):
        """*** Regression: the cone stayed aboard. ***

        blink_hotspot_led is not implemented on the gpio payload, so it answers
        success=False, and CallService turns that into FAILURE. Left bare in the
        memory Sequence it ended the mission one step before DropCone -- losing
        the scoring action to a decorative one.
        """
        bb.reset()
        tree = mission3_hotspot.build(
            {"maneuver_backend": "px4", "state_pause_s": 0.0}, self.ARENA
        )
        blink = next(
            leaf for leaf in tree.iterate() if leaf.name == "BlinkHotspotLed"
        )
        guarded = False
        node = blink.parent
        while node is not None and not guarded:
            guarded = isinstance(node, py_trees.decorators.FailureIsSuccess)
            node = node.parent
        self.assertTrue(
            guarded, "BlinkHotspotLed can fail the mission before DropCone"
        )

    def test_the_survey_locates_the_boxes_before_any_are_read(self):
        """The survey frame is what SAM3 locates the crates from, so it is
        taken high and still, and every reading happens after the latch."""
        bb.reset()
        tree = mission3_hotspot.build(
            {"maneuver_backend": "px4", "state_pause_s": 0.0,
             "survey_alt_m": 3.0, "inspect_alt_m": 2.0, "settle_s": 1.0},
            self.ARENA,
        )
        survey = next(
            leaf for leaf in tree.iterate() if leaf.name == "SurveyBoxes"
        )
        self.assertEqual(survey.z, 3.0)
        self.assertGreater(survey.settle_s, 0.0, "the drone never stops to look")

        drawn = py_trees.display.unicode_tree(tree)
        self.assertLess(drawn.index("SurveyBoxes"), drawn.index("LatchBoxes"))
        self.assertLess(drawn.index("LatchBoxes"), drawn.index("CheckBox0"))
        self.assertLess(drawn.index("StartDetector"), drawn.index("SurveyBoxes"))

    def test_every_box_is_visited_from_its_own_nadir(self):
        """The heat source sits inside a crate, so each crate is read from
        directly above it, at the height its size demands."""
        bb.reset()
        tree = mission3_hotspot.build(
            {"maneuver_backend": "px4", "state_pause_s": 0.0,
             "survey_alt_m": 3.0, "inspect_alt_m": 2.0, "max_boxes": 3},
            self.ARENA,
        )
        for index in range(3):
            leaf = next(
                leaf for leaf in tree.iterate() if leaf.name == f"VisitBox{index}"
            )
            self.assertEqual(leaf.blackboard_key, f"box_{index}")
            self.assertEqual(leaf.z, 2.0)

    def test_drop_preserves_blink_target_and_settles_laterally(self):
        bb.reset()
        tree = mission3_hotspot.build(
            {"maneuver_backend": "px4", "state_pause_s": 0.0}, self.ARENA
        )
        drawn = py_trees.display.unicode_tree(tree)
        self.assertIn("DescendInPlace", drawn)
        self.assertIn("DescendOverCrate", drawn)
        self.assertLess(drawn.index("HoverOverHotBox"), drawn.index("DropCone"))
        for name in ("CentreOverHotBox", "HoverOverHotBox"):
            leaf = next(leaf for leaf in tree.iterate() if leaf.name == name)
            self.assertEqual(leaf.arrival_tolerance_m, 0.10)
            if name == "HoverOverHotBox":
                self.assertEqual(leaf.speed_tolerance_mps, 0.20)
                self.assertEqual(leaf.stable_samples, 3)
                self.assertEqual(leaf.z_tolerance_m, 0.08)
            self.assertEqual(leaf.settle_s, 1.0 if name == "CentreOverHotBox" else 1.5)
            guarded, node = False, leaf.parent
            while node is not None and node.name != "Mission 3: Hot Spot Drop":
                guarded = isinstance(node, py_trees.decorators.FailureIsSuccess)
                if guarded:
                    break
                node = node.parent
            self.assertFalse(guarded)
        centre = next(leaf for leaf in tree.iterate() if leaf.name == "CentreOverHotBox")
        descent = next(leaf for leaf in tree.iterate() if leaf.name == "HoverOverHotBox")
        centre.target = (3.1, 8.5, 1.4346)
        writer = bb.client("changed detection", write=["hotspot", "yaw"])
        writer.hotspot = (4.0, 9.0, 0.0)
        writer.yaw = 0.0
        self.assertEqual(descent._position_source()[:2], centre.target[:2])
        self.assertAlmostEqual(descent._position_source()[2], 1.5346)

    def test_the_drone_steps_clear_after_the_drop(self):
        """Landing happens where Mission 3 leaves the drone, and Mission 3
        leaves it centred over a box. It has to back off first."""
        bb.reset()
        tree = mission3_hotspot.build(
            {"maneuver_backend": "px4", "state_pause_s": 0.0,
             "survey_alt_m": 3.0, "clear_back_m": 1.0},
            self.ARENA,
        )
        drawn = py_trees.display.unicode_tree(tree)
        self.assertIn("ClearOfBoxes", drawn)
        self.assertGreater(
            drawn.index("ClearOfBoxes"),
            drawn.index("DropCone"),
            "the drone backs off before it has dropped anything",
        )

    def test_builders_accept_none_config(self):
        for module in (mission1_obstacle, mission2_darkroom, landing):
            with self.subTest(module=module.__name__):
                self.assertIsNotNone(module.build(None, None))


class TestRoot(unittest.TestCase):
    def setUp(self):
        bb.reset()
        self.root = build_root(NO_ODOM_REQUIRED, {})

    def test_tree_renders(self):
        """If this raises, the tree is malformed in a way ticking may not show."""
        text = py_trees.display.unicode_tree(self.root)
        self.assertIn("Root", text)
        self.assertIn("SafetyOverride", text)
        self.assertIn("FlightPlanRunner", text)

    def test_setup_needs_no_ros_node(self):
        """Guards the property that keeps this suite ROS-free."""
        py_trees.trees.setup(root=self.root)

    def test_idles_until_the_operator_arms_it(self):
        for _ in range(20):
            self.root.tick_once()
            self.assertEqual(self.root.status, Status.RUNNING)
        self.assertEqual(bb.snapshot()["mission_outcomes"], {})

    def test_selected_plan_does_not_run_while_not_running(self):
        writer = bb.client("test", write=["flight_plan"])
        writer.flight_plan = bb.FlightPlan.FLIGHT_A
        for _ in range(20):
            self.root.tick_once()
        self.assertEqual(bb.snapshot()["mission_outcomes"], {})


class TestFlightA(unittest.TestCase):
    """The chained flight -- where the +12 bonus points live."""

    def setUp(self):
        bb.reset()

    def test_flies_mission_1_then_3_then_2_before_landing(self):
        names = [
            child.name for child in flight_a.build(NO_ODOM_REQUIRED, {}).children
        ]
        self.assertEqual(
            names,
            [
                "» ArmAndTakeoff",
                "mission1 Skip",
                "mission3 Skip",
                "mission2 Skip",
                "» Land",
                "StopRunning",
            ],
        )

    def test_live_mission3_waits_for_sam_before_takeoff(self):
        config = {
            **NO_ODOM_REQUIRED,
            "missions": {
                "mission3": {"enabled": True, "maneuver_backend": "px4"}
            },
        }
        names = [child.name for child in flight_a.build(config, {}).children]
        self.assertEqual(names[:2], ["WaitForHotspotDetector", "» ArmAndTakeoff"])

    def test_disabled_mission3_does_not_wait_for_sam(self):
        config = {
            **NO_ODOM_REQUIRED,
            "missions": {
                "mission3": {"enabled": False, "maneuver_backend": "px4"}
            },
        }
        names = [child.name for child in flight_a.build(config, {}).children]
        self.assertNotIn("WaitForHotspotDetector", names)
        self.assertEqual(names[0], "» ArmAndTakeoff")

    def test_flies_all_three_missions_and_lands(self):
        arm(bb.FlightPlan.FLIGHT_A)
        status, _ = run_until_done(build_root(PRECISION_LANDING, {}))
        self.assertEqual(status, Status.SUCCESS)

        outcomes = bb.snapshot()["mission_outcomes"]
        self.assertEqual(
            outcomes,
            {
                "mission1": bb.Outcome.SUCCESS,
                "mission2": bb.Outcome.SUCCESS,
                "mission3": bb.Outcome.SUCCESS,
            },
        )
        self.assertNotIn("landing.moving", bb.snapshot()["objectives"])

    def test_a_completed_flight_does_not_take_off_again(self):
        """*** Regression: an unattended second takeoff. ***

        The tree ticks forever and py_trees restarts a subtree whose previous
        status was not RUNNING. Without StopRunning, FlightA lands, returns
        SUCCESS, and the root re-enters it from the top on the very next tick --
        straight back into ArmAndTakeoff, seconds after touchdown.
        """
        arm(bb.FlightPlan.FLIGHT_A)
        root = build_root(NO_ODOM_REQUIRED, {})
        run_until_done(root)

        self.assertFalse(
            bb.snapshot()["running"], "flight should disarm itself when complete"
        )

        # Keep ticking: the tree must sit in Idle, not start a second flight.
        for _ in range(200):
            root.tick_once()
            self.assertEqual(root.status, Status.RUNNING)
        self.assertFalse(bb.snapshot()["running"])

    def test_a_failed_flight_lands_and_does_not_restart(self):
        arm(bb.FlightPlan.FLIGHT_A)
        root = build_root(NO_ODOM_REQUIRED, {})
        land = next(b for b in root.iterate() if b.name == "Land")
        land.outcome = Status.FAILURE
        for _ in range(200):
            root.tick_once()
        self.assertFalse(bb.snapshot()["running"])
        takeoffs = [b for b in root.iterate() if b.name == "ArmAndTakeoff"]
        self.assertTrue(all(b.status == Status.INVALID for b in takeoffs))

    def test_operator_can_re_arm_for_another_attempt(self):
        """The 30-minute slot allows several attempts, so disarming must not be
        a one-way door."""
        arm(bb.FlightPlan.FLIGHT_A)
        root = build_root(NO_ODOM_REQUIRED, {})
        run_until_done(root)
        self.assertFalse(bb.snapshot()["running"])

        arm(bb.FlightPlan.FLIGHT_A)  # operator calls set_running again
        status, _ = run_until_done(root)
        self.assertEqual(status, Status.SUCCESS)

    def test_a_failed_mission_still_reaches_the_landing(self):
        """*** The property the whole chaining strategy depends on. ***

        Mission 2 fails outright. Missions 1 and 3 must still complete and the
        drone must still land, because the landing and multi-mission bonuses
        are awarded per-mission and would otherwise be lost for missions 1
        and 3 as well.
        """
        config = dict(PRECISION_LANDING)
        config["missions"] = {
            "mission2": {"steps": {"ApproachRoom": {"outcome": "failure"}}}
        }
        arm(bb.FlightPlan.FLIGHT_A)
        status, _ = run_until_done(build_root(config, {}))

        self.assertEqual(status, Status.SUCCESS)
        outcomes = bb.snapshot()["mission_outcomes"]
        self.assertEqual(outcomes["mission1"], bb.Outcome.SUCCESS)
        self.assertEqual(outcomes["mission2"], bb.Outcome.SKIPPED)
        self.assertEqual(outcomes["mission3"], bb.Outcome.SUCCESS)
        self.assertNotIn("landing.moving", bb.snapshot()["objectives"])


    def test_landing_always_puts_the_drone_down(self):
        config = dict(NO_ODOM_REQUIRED)
        config["landing"] = {
            "precision": True,
            "steps": {"PrecisionLanding": {"outcome": "failure"}},
        }
        arm(bb.FlightPlan.FLIGHT_A)
        status, _ = run_until_done(build_root(config, {}))
        self.assertEqual(status, Status.SUCCESS)

    def test_live_precision_landing_owns_the_stream_then_lands(self):
        tree = landing.build(
            {"precision": True},
            {},
            {"flight_backend": "px4"},
        )
        maneuvers = [
            node.maneuver_id for node in tree.iterate()
            if isinstance(node, ExecuteManeuver)
        ]
        services = [
            node.service for node in tree.iterate()
            if isinstance(node, CallService)
        ]
        self.assertEqual(maneuvers, ["landing_approach"])
        self.assertEqual(
            services,
            [
                "/traj_gen/start",
                "/px4_flight_manager/release_stream",
                "/traj_gen/stop",
                "/px4_flight_manager/hold_stream",
                "/px4_flight_manager/land",
            ],
        )

        from unittest.mock import patch
        from imav_bt.decorators.policy import Deadline

        for timeout in (False, True):
            with self.subTest(timeout=timeout):
                now = [0.0]
                approach = (
                    Deadline(
                        "Approach deadline",
                        py_trees.behaviours.Running("Approach"),
                        1.0,
                        time_source=lambda: now[0],
                    )
                    if timeout else py_trees.behaviours.Failure("Approach")
                )
                vision = py_trees.behaviours.Success("Vision")
                touchdown = py_trees.behaviours.Success("Land")
                with patch.object(landing, "maneuver", return_value=approach), \
                     patch.object(landing, "wait_for_pad_below", return_value=vision), \
                     patch.object(landing, "land", return_value=touchdown), \
                     patch.object(
                         landing, "CallService",
                         side_effect=lambda name, service: py_trees.behaviours.Success(name),
                     ):
                    tree = landing.build(
                        {"precision": True}, {}, {"flight_backend": "px4"}
                    )
                tree.tick_once()
                if timeout:
                    self.assertEqual(tree.status, Status.RUNNING)
                    now[0] = 2.0
                    tree.tick_once()
                self.assertEqual(tree.status, Status.FAILURE)
                self.assertEqual(vision.status, Status.INVALID)
                self.assertEqual(touchdown.status, Status.INVALID)

    def test_a_disabled_mission_is_skipped_without_failing(self):
        config = dict(NO_ODOM_REQUIRED)
        config["missions"] = {"mission3": {"enabled": False}}
        arm(bb.FlightPlan.FLIGHT_A)
        status, _ = run_until_done(build_root(config, {}))
        self.assertEqual(status, Status.SUCCESS)
        self.assertNotIn("mission3", bb.snapshot()["mission_outcomes"])

    def test_mission1_gate_degrades_from_red_to_blue(self):
        """A red window is worth 1.0 pt and a blue one 0.5, so red is attempted
        first -- but failing to find red must not lose the gate entirely."""
        cfg = {"steps": {"DetectWindowARed": {"outcome": "failure"}}}
        status, _ = run_until_done(mission1_obstacle.build(cfg, None))
        self.assertEqual(status, Status.SUCCESS)
        objectives = bb.snapshot()["objectives"]
        self.assertNotIn("m1.window_a_red", objectives)
        self.assertTrue(objectives.get("m1.window_a_blue"))

    def test_mission1_survives_a_gate_it_cannot_cross(self):
        """Mission 1's objectives are independent, so one unusable gate costs
        only that gate's points -- it must not fail the mission."""
        cfg = {
            "steps": {
                "DetectWindowARed": {"outcome": "failure"},
                "DetectWindowABlue": {"outcome": "failure"},
            }
        }
        status, _ = run_until_done(mission1_obstacle.build(cfg, None))
        self.assertEqual(status, Status.SUCCESS)
        self.assertTrue(bb.snapshot()["objectives"].get("m1.tubes"))


class TestFlightB(unittest.TestCase):
    def setUp(self):
        bb.reset()

    def test_runs_mission4_and_lands_at_the_base(self):
        arm(bb.FlightPlan.FLIGHT_B)
        status, _ = run_until_done(build_root(NO_ODOM_REQUIRED, {}))
        self.assertEqual(status, Status.SUCCESS)
        self.assertEqual(
            bb.snapshot()["mission_outcomes"], {"mission4": bb.Outcome.SUCCESS}
        )

    def test_live_phase4_waits_for_warm_sam_before_takeoff(self):
        path = os.path.join(IMAV_BT, "config", "missions.yaml")
        with open(path) as stream:
            mission4 = yaml.safe_load(stream)["missions"]["mission4"]
        mission4 = {**mission4, "backend": "live", "tip_m": 0.1}
        tree = flight_b.build({"flight_backend": "px4", "missions": {"mission4": mission4}})
        names = [node.name for node in tree.iterate()]
        self.assertLess(names.index("WaitForDiscDetector"), names.index("ArmAndTakeoff"))

    def test_a_failed_touch_still_comes_down(self):
        config = dict(NO_ODOM_REQUIRED)
        config["missions"] = {"mission4": {"steps": {"Front1": {"outcome": "failure"}}}}
        arm(bb.FlightPlan.FLIGHT_B)
        status, _ = run_until_done(build_root(config, {}))
        self.assertEqual(status, Status.SUCCESS)
        self.assertEqual(
            bb.snapshot()["mission_outcomes"], {"mission4": bb.Outcome.SKIPPED}
        )

    def test_flight_b_does_not_use_the_landing_platform(self):
        """Mission 4 earns no landing bonus, so flying to the pad is pure risk."""
        arm(bb.FlightPlan.FLIGHT_B)
        run_until_done(build_root(NO_ODOM_REQUIRED, {}))
        objectives = bb.snapshot()["objectives"]
        self.assertNotIn("landing.moving", objectives)
        self.assertNotIn("landing.static", objectives)


class TestSafetyPreemption(unittest.TestCase):
    """The root is a reactive Selector so safety can interrupt a running mission."""

    def setUp(self):
        bb.reset()

    def test_abort_preempts_a_running_mission(self):
        # Park mission 2 on a step that never finishes, so the flight is
        # genuinely mid-mission when the abort lands. (Success-only stubs let a
        # Sequence run all its children in a single tick, so without this the
        # flight would already be over.)
        config = dict(NO_ODOM_REQUIRED)
        config["missions"] = {
            "mission2": {"steps": {"ApproachRoom": {"outcome": "running"}}}
        }
        root = build_root(config, {})
        arm(bb.FlightPlan.FLIGHT_A)
        for _ in range(5):
            root.tick_once()
        self.assertTrue(bb.snapshot()["running"], "flight should still be in progress")

        bb.client("test", write=["abort_requested"]).abort_requested = True
        root.tick_once()

        self.assertEqual(bb.snapshot()["safety_reason"], "operator abort requested")
        self.assertIn(
            "EmergencyLand",
            py_trees.display.unicode_tree(root, show_status=True),
        )

    def test_missing_odometry_is_an_emergency_once_armed(self):
        """Absence of pose IS the emergency -- unlike a missing battery sensor."""
        root = build_root({"safety": {"require_odom": True}}, {})
        arm(bb.FlightPlan.FLIGHT_A)
        root.tick_once()
        self.assertEqual(bb.snapshot()["safety_reason"], "no odometry received")

    def test_missing_battery_sensor_does_not_ground_the_drone(self):
        """A drone with no battery topic must still fly."""
        root = build_root(NO_ODOM_REQUIRED, {})
        arm(bb.FlightPlan.FLIGHT_A)
        root.tick_once()
        self.assertEqual(bb.snapshot()["safety_reason"], "")

    def test_low_battery_trips_once_a_reading_exists(self):
        root = build_root(
            {"safety": {"require_odom": False, "min_battery": 0.25}}, {}
        )
        writer = bb.client("test", write=["battery_valid", "battery_fraction"])
        writer.battery_valid = True
        writer.battery_fraction = 0.18
        arm(bb.FlightPlan.FLIGHT_A)
        root.tick_once()
        self.assertIn("battery 0.18", bb.snapshot()["safety_reason"])

    def test_geofence_breach_trips(self):
        root = build_root(
            {
                "safety": {
                    "require_odom": False,
                    "geofence": [0.0, 14.0, 0.0, 7.0, 0.0, 4.0],
                }
            },
            {},
        )
        writer = bb.client("test", write=["odom_valid", "position"])
        writer.odom_valid = True
        writer.position = (20.0, 3.0, 1.5)  # outside the 14 m arena length
        arm(bb.FlightPlan.FLIGHT_A)
        root.tick_once()
        self.assertIn("outside geofence", bb.snapshot()["safety_reason"])

    def test_safety_is_quiet_while_idle(self):
        """On the ground with no odometry, an unarmed tree must not scream."""
        root = build_root({"safety": {"require_odom": True}}, {})
        for _ in range(10):
            root.tick_once()
        self.assertEqual(bb.snapshot()["safety_reason"], "")


if __name__ == "__main__":
    unittest.main(verbosity=2)
