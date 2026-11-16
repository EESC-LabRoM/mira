#!/usr/bin/env python3

import math
import os
import unittest

import yaml

from imav_bt.traj_gen.maneuvers import Completion, ManeuverLibrary, ZERO, local_routes
from imav_bt.traj_gen.segments import _norm, _sub
from imav_bt.traj_gen.path import Gate


GATES = [
    Gate("win_1", (0.0, 1.0, 1.2), (0.0, 1.0, 0.0), 1.0, 0.3),
    Gate("bars_blue", (0.0, 3.0, 0.2), (0.0, 1.0, 0.0), 1.0, 0.8),
    Gate("tube_post", (-0.4, 5.0, 1.0), (0.0, 1.0, 0.0), 1.0, 0.15),
]


class TestCrossing(unittest.TestCase):
    """The crossing is straight and at constant velocity -- no pitch inside it."""

    def setUp(self):
        self.library = ManeuverLibrary(GATES)

    @staticmethod
    def _acceleration(segment, t, dt=1e-3):
        before = segment.evaluate(max(0.0, t - dt))[1]
        after = segment.evaluate(min(segment.duration, t + dt))[1]
        return math.sqrt(sum(((after[i] - before[i]) / (2.0 * dt)) ** 2
                             for i in range(3)))

    def test_the_crossing_is_flown_at_the_configured_gate_speed(self):
        segment = self.library.build("traverse_win_1", ZERO)
        for i in range(21):
            _, velocity = segment.evaluate(segment.duration * i / 20.0)
            self.assertAlmostEqual(_norm(velocity), GATES[0].v_gate, places=9)

    def test_no_acceleration_step_where_the_approach_meets_the_crossing(self):
        """The regression guard for the design this replaced.

        The old GateManeuver accelerated 0 -> v_gate over 0.2 m at 2.5 m/s^2 and
        then handed over to a zero-acceleration crossing, so the drone had to
        de-pitch instantly at the gate entry -- at the tightest gap on the
        course. The property that matters is therefore at the *seam*, not inside
        either segment: measuring only inside a GateSegment asserts a constant
        against itself and cannot fail.
        """
        approach = self.library.build("approach_win_1", (-1.0, -2.0, 1.5), ZERO)
        crossing = self.library.build("traverse_win_1", ZERO)

        self.assertSequenceEqual(
            tuple(round(v, 9) for v in approach.evaluate(approach.duration)[0]),
            tuple(round(v, 9) for v in crossing.evaluate(0.0)[0]))
        for a, b in zip(approach.evaluate(approach.duration)[1],
                        crossing.evaluate(0.0)[1]):
            self.assertAlmostEqual(a, b, places=6)

        leaving = self._acceleration(approach, approach.duration)
        entering = self._acceleration(crossing, 0.0)
        self.assertLess(leaving, 0.05, "approach still accelerating at the gate")
        self.assertLess(entering, 1e-9, "crossing is not constant velocity")
        # And the approach really does accelerate somewhere -- otherwise the
        # assertions above would pass on a segment that never moves.
        self.assertGreater(
            max(self._acceleration(approach, approach.duration * i / 50.0)
                for i in range(1, 50)), 0.5)

    def test_the_crossing_spans_half_length_either_side_of_the_plane(self):
        segment = self.library.build("traverse_win_1", ZERO)
        self.assertSequenceEqual(
            tuple(round(v, 9) for v in segment.start), (0.0, 0.7, 1.2))
        self.assertSequenceEqual(
            tuple(round(v, 9) for v in segment.end), (0.0, 1.3, 1.2))


class TestManeuverLibrary(unittest.TestCase):
    def setUp(self):
        self.library = ManeuverLibrary(GATES)

    def test_approach_ends_at_gate_speed_not_at_rest(self):
        # The whole difference between the continuous profile and stopping at
        # every gate. Ending at rest would put the re-acceleration inside the
        # crossing, where there is no margin for the pitch it costs.
        position = (-1.0, -2.0, 1.5)
        velocity = (0.1, 0.0, 0.0)
        segment = self.library.build("approach_win_1", position, velocity)

        self.assertEqual(segment.start, position)
        self.assertEqual(segment.start_velocity, velocity)
        self.assertSequenceEqual(
            tuple(round(value, 9) for value in segment.end), (0.0, 0.7, 1.2))
        self.assertEqual(segment.end_velocity, (0.0, 1.0, 0.0))
        speed, acceleration = segment.peak()
        self.assertLessEqual(speed, self.library.v_max + 1e-9)
        self.assertLessEqual(acceleration, self.library.a_max + 1e-9)

    def test_stage_clearance_includes_the_gate_half_length(self):
        library = ManeuverLibrary(GATES, stage_distance=0.4)
        target = library.stage_target("stage_win_1")
        self.assertAlmostEqual(GATES[0].plane_point[1] - target[1], 0.7)

    def test_blue_bars_are_one_continuous_maneuver(self):
        segment = self.library.build("traverse_bars_blue", ZERO)
        self.assertEqual(segment.start, (0.0, 2.2, 0.2))
        self.assertEqual(segment.end, (0.0, 3.8, 0.2))

    def test_offset_moves_approach_and_traverse_together(self):
        self.assertTrue(self.library.set_offset("win_1", (0.1, -0.2, 0.05)))
        approach = self.library.build("approach_win_1", ZERO)
        traverse = self.library.build("traverse_win_1", ZERO)
        self.assertEqual(approach.end, traverse.start)
        self.assertEqual(approach.end_velocity, traverse.evaluate(0.0)[1])
        self.assertEqual(traverse.start, (0.1, 0.5, 1.25))

    def test_traverse_requires_arriving_at_gate_speed(self):
        crossing = self.library.build("traverse_win_1", ZERO)
        entry, v_gate = crossing.start, crossing.evaluate(0.0)[1]
        self.assertTrue(self.library.ready(
            "traverse_win_1", entry, v_gate, 0.12, 0.2))
        # Stopped in front of the gate is now a refusal, not the happy path.
        self.assertFalse(self.library.ready(
            "traverse_win_1", entry, ZERO, 0.12, 0.2))
        self.assertFalse(self.library.ready(
            "traverse_win_1", (0.0, -0.4, 1.2), v_gate, 0.12, 0.2))

    def test_the_circuit_is_one_continuous_trajectory(self):
        # No seam may step the position or exceed the configured limits.
        library = ManeuverLibrary(GATES, v_max=1.0, a_max=1.0)
        segment = library.build("circuit", (-2.0, -2.0, 1.5))
        samples = [
            segment.evaluate(segment.duration * i / 2000.0) for i in range(2001)
        ]
        dt = segment.duration / 2000.0
        for (before, v_before), (after, v_after) in zip(samples, samples[1:]):
            self.assertLessEqual(_norm(_sub(after, before)), 1.0 * dt + 1e-6)
            self.assertLessEqual(_norm(v_after), 1.0 + 1e-6)
            self.assertLessEqual(
                _norm(_sub(v_after, v_before)) / dt, 1.0 + 1e-3
            )

    def test_configured_turn_is_one_continuous_transition(self):
        turn = Gate("turn", (2.05, 4.6, 0.75), (0.0, -1.0, 0.0), 0.1, 0.2)
        transitions = {
            ("bars_blue", "turn"): {
                "point": (1.25, 4.9, 0.5),
                "velocity": (0.3, 0.0, 0.0),
                "v_max": 0.4,
                "a_max": 0.4,
            }
        }
        library = ManeuverLibrary(
            GATES[:2] + [turn],
            v_max=1.0,
            a_max=1.0,
            transitions=transitions,
        )
        library.build("circuit", (-2.0, -2.0, 1.5))
        path = library.path
        transition_index = path.gate_index["turn"] - 1
        transition = path.segments[transition_index]
        point, velocity = transition.evaluate(transition.parts[0].duration)

        self.assertEqual(point, transitions[("bars_blue", "turn")]["point"])
        self.assertEqual(velocity, transitions[("bars_blue", "turn")]["velocity"])
        self.assertEqual(len(path.segments), 5)
        self.assertEqual(
            path.phase_at(path.starts[transition_index]),
            ("turn", "approaching"),
        )
        self.assertTrue(path.locked("turn", path.starts[transition_index]))

    def test_the_surveyed_circuit_crosses_every_gate_once(self):
        # A link that has to arrive at v_gate over too short a chord buys the
        # time by looping back, which re-crosses a plane it already passed.
        survey = os.path.join(
            os.path.dirname(__file__), "..", "config", "arena.yaml"
        )
        with open(survey) as stream:
            table = yaml.safe_load(stream)["gates"]
        gates = [
            Gate(
                g["element_id"],
                tuple(g["plane_point"]),
                tuple(g["direction"]),
                g["v_gate"],
                g["half_length"],
            )
            for g in table
        ]
        library = ManeuverLibrary(gates, v_max=0.8, a_max=1.0)
        segment = library.build("circuit", (-2.25, -6.0, 1.5))
        track = [
            segment.evaluate(segment.duration * i / 6000.0)[0][1]
            for i in range(6001)
        ]
        for gate in table:
            plane = gate["plane_point"][1]
            crossings = sum(
                1
                for before, after in zip(track, track[1:])
                if (before - plane) * (after - plane) < 0.0
            )
            self.assertEqual(crossings, 1, f"{gate['element_id']} re-crossed")

    def test_a_correction_moves_a_gate_the_drone_has_not_reached(self):
        library = ManeuverLibrary(GATES, v_max=1.0, a_max=1.0)
        library.build("circuit", (-2.0, -2.0, 1.5))
        self.assertTrue(library.replan("tube_post", (0.2, 0.0, 0.1), 0.0))
        moved = library.path.segments[
            library.path.gate_index["tube_post"]
        ].start
        self.assertAlmostEqual(moved[0], -0.2)
        self.assertAlmostEqual(moved[2], 1.1)

    def test_a_gate_already_being_flown_into_is_not_moved(self):
        library = ManeuverLibrary(GATES, v_max=1.0, a_max=1.0)
        segment = library.build("circuit", (-2.0, -2.0, 1.5))
        self.assertFalse(
            library.replan("win_1", (0.3, 0.0, 0.0), segment.duration)
        )

    def test_a_gate_faster_than_v_max_is_refused_not_flown(self):
        library = ManeuverLibrary(GATES, v_max=0.5, a_max=1.0)
        with self.assertRaises(ValueError):
            library.build("circuit", (-2.0, -2.0, 1.5))

    def test_tube_post_deviation_starts_at_current_state(self):
        position = (0.0, 4.0, 0.7)
        velocity = (0.0, 0.1, 0.0)
        segment = self.library.build("deviate_tube_post", position, velocity)
        self.assertEqual(segment.start, position)
        self.assertSequenceEqual(
            tuple(round(value, 9) for value in segment.end), (-0.4, 5.15, 1.0))


class TestDescend(unittest.TestCase):
    """#35: decoupled, purely vertical descent between the red bar and the
    blue bars, accepted at 3 cm of altitude and 0.2 m/s of vertical rate."""

    def setUp(self):
        # The two elements as surveyed. Their maneuvers meet at y -4.00:
        # -4.50 + 0.3 + 0.2 leaving the red bar, -3.00 - 0.8 - 0.2 entering the
        # blue bars. Same column, 2.00 m apart in z.
        self.red = Gate("bar_red", (0.0, -4.50, 2.20), (0.0, 1.0, 0.0), 1.0, 0.3)
        self.blue = Gate("bars_blue", (0.0, -3.00, 0.20), (0.0, 1.0, 0.0), 1.0, 0.8)
        self.library = ManeuverLibrary([self.red, self.blue])

    def test_the_committed_half_lengths_do_leave_link_room(self):
        # #35 argues the descent must be decoupled because +/-0.5 m crossings on
        # both sides consume the whole 1000 mm gap. arena.yaml uses 0.3 and
        # 0.8, so 400 mm of link survives and the premise no longer holds. The
        # manoeuvre is kept for the 800 mm bar reversion, not for this gap.
        red_exit = self.library.gate_segment("bar_red").end
        blue_entry = self.library.gate_segment("bars_blue").start
        self.assertAlmostEqual(red_exit[1], -4.20, places=9)
        self.assertAlmostEqual(blue_entry[1], -3.80, places=9)
        self.assertAlmostEqual(blue_entry[1] - red_exit[1], 0.40, places=9)
        self.assertAlmostEqual(blue_entry[2] - red_exit[2], -2.00, places=9)

    def test_the_descent_never_moves_horizontally(self):
        start = (0.0, -4.20, 2.20)
        segment = self.library.build("descend_bars_blue", start)
        for i in range(41):
            position, velocity = segment.evaluate(segment.duration * i / 40.0)
            self.assertAlmostEqual(position[0], start[0], places=9)
            self.assertAlmostEqual(position[1], start[1], places=9)
            self.assertAlmostEqual(velocity[0], 0.0, places=9)
            self.assertAlmostEqual(velocity[1], 0.0, places=9)

    def test_the_descent_starts_and_ends_at_rest_on_the_entry_altitude(self):
        segment = self.library.build("descend_bars_blue", (0.0, -3.80, 2.20))
        self.assertEqual(segment.evaluate(0.0)[1], ZERO)
        position, velocity = segment.evaluate(segment.duration)
        self.assertAlmostEqual(position[2], 0.20, places=9)
        self.assertAlmostEqual(velocity[2], 0.0, places=9)

    def test_the_descent_respects_its_own_speed_and_acceleration_limits(self):
        library = ManeuverLibrary([self.red, self.blue], v_descent=0.6, a_descent=1.0)
        segment = library.build("descend_bars_blue", (0.0, -3.80, 2.20))
        samples = [segment.evaluate(segment.duration * i / 200.0)
                   for i in range(201)]
        self.assertLessEqual(max(abs(v[2]) for _, v in samples), 0.6 + 1e-9)
        step = segment.duration / 200.0
        rates = [abs(samples[i + 1][1][2] - samples[i][1][2]) / step
                 for i in range(200)]
        self.assertLessEqual(max(rates), 1.0 + 1e-6)

    def test_the_descent_follows_the_corrected_altitude(self):
        self.library.set_offset("bars_blue", (0.0, 0.0, 0.05))
        segment = self.library.build("descend_bars_blue", (0.0, -3.80, 2.20))
        self.assertAlmostEqual(segment.end[2], 0.25, places=9)

    def test_a_moving_drone_may_not_start_the_descent(self):
        # The whole point of #35: a descent begun while still flying forward is
        # the diagonal the geometry has no room for.
        self.assertFalse(self.library.ready(
            "descend_bars_blue", (0.0, -3.80, 2.20), (0.0, 1.0, 0.0), 0.12, 0.2))
        self.assertTrue(self.library.ready(
            "descend_bars_blue", (0.0, -3.80, 2.20), ZERO, 0.12, 0.2))

    def test_a_drone_off_the_column_may_not_start_the_descent(self):
        self.assertFalse(self.library.ready(
            "descend_bars_blue", (0.0, -3.00, 2.20), ZERO, 0.12, 0.2))

    def test_the_criterion_is_altitude_and_vertical_rate_not_a_sphere(self):
        default = Completion(position=0.08, speed=0.2, settle_timeout=3.0)
        criterion = self.library.completion("descend_bars_blue", default)
        target = (0.0, -3.80, 0.20)

        # 2 cm of altitude error and 5 cm of horizontal drift meets #35. A 3 cm
        # sphere would have rejected it.
        self.assertTrue(criterion.satisfied(
            (0.05, -3.80, 0.22), (0.0, 0.0, 0.1), target))
        # 4 cm of altitude error does not.
        self.assertFalse(criterion.satisfied(
            (0.0, -3.80, 0.24), ZERO, target))
        # Nor does 0.3 m/s of vertical rate.
        self.assertFalse(criterion.satisfied(
            (0.0, -3.80, 0.20), (0.0, 0.0, 0.3), target))

    def test_ordinary_maneuvers_keep_the_default_criterion(self):
        default = Completion(position=0.08, speed=0.2, settle_timeout=3.0)
        self.assertIs(self.library.completion("traverse_bars_blue", default), default)

    def test_the_descent_gets_longer_to_settle_than_an_ordinary_maneuver(self):
        # The levelling happens at z 0.20, inside ground effect (#7).
        default = Completion(position=0.08, speed=0.2, settle_timeout=3.0)
        criterion = self.library.completion("descend_bars_blue", default)
        self.assertGreater(criterion.settle_timeout, default.settle_timeout)


class TestWaypoint(unittest.TestCase):
    """Mission 3 flies to points the colour filter finds, not to surveyed gates."""

    def setUp(self):
        self.library = ManeuverLibrary(GATES)
        self.library.set_waypoint((1.0, 2.0, 0.8))

    def test_a_waypoint_maneuver_is_refused_until_a_point_arrives(self):
        library = ManeuverLibrary(GATES)
        self.assertFalse(library.ready("goto_waypoint", ZERO, ZERO, 0.1, 0.1))
        library.set_waypoint((1.0, 2.0, 0.8))
        self.assertTrue(library.ready("goto_waypoint", ZERO, ZERO, 0.1, 0.1))

    def test_the_translation_flies_to_the_point_it_was_given(self):
        """Including its altitude: the tree decides whether z changes by what
        it puts in the point, and a level move asks for the current z."""
        segment = self.library.build("goto_waypoint", (0.0, 0.0, 2.5))
        self.assertEqual(segment.end, (1.0, 2.0, 0.8))

    def test_a_point_at_the_current_altitude_is_a_level_move(self):
        self.library.set_waypoint((1.0, 2.0, 2.5))
        segment = self.library.build("goto_waypoint", (0.0, 0.0, 2.5))
        self.assertEqual(segment.end, (1.0, 2.0, 2.5))

    def test_the_descent_holds_the_position_it_started_at(self):
        segment = self.library.build("descend_waypoint", (1.0, 2.0, 2.5))
        self.assertEqual(segment.end, (1.0, 2.0, 0.8))

    def test_a_waypoint_carries_no_heading_of_its_own(self):
        """There is no gate plane to face, so the drone keeps the yaw it has."""
        self.assertIsNone(self.library.heading("goto_waypoint"))

    def test_the_descent_settles_on_the_same_terms_as_a_gate_descent(self):
        default = Completion(position=0.08, speed=0.2, settle_timeout=3.0)
        criterion = self.library.completion("descend_waypoint", default)
        self.assertGreater(criterion.settle_timeout, default.settle_timeout)
        self.assertIsNotNone(criterion.vertical)


class TestRoutes(unittest.TestCase):
    """Configured waypoint routes fly independently of surveyed gates."""

    def setUp(self):
        path = os.path.join(
            os.path.dirname(__file__), "..", "config", "routes.yaml"
        )
        with open(path) as stream:
            routes = yaml.safe_load(stream)["routes"]
        self.routes = routes
        self.library = ManeuverLibrary(GATES, routes=routes)

    def test_every_configured_route_can_be_commanded(self):
        for name in self.routes:
            self.assertIn(name, self.library.maneuver_ids)
            self.assertTrue(self.library.ready(name, ZERO, ZERO, 0.1, 0.1))

    def test_a_route_ends_on_its_last_waypoint(self):
        for name, route in self.routes.items():
            segment = self.library.build(name, (0.0, 0.0, 1.75))
            target = tuple(route["waypoints"][-1]["position"])
            self.assertLess(_norm(_sub(segment.end, target)), 1e-6)

    def test_routes_are_flown_in_the_surveys_frame(self):
        """Gates are loaded origin-relative; a route waypoint must match, or
        the dark room sits a whole survey origin away from where it is."""
        origin = (-2.25, -6.0, 0.0)
        with open(
            os.path.join(os.path.dirname(__file__), "..", "config", "routes.yaml")
        ) as stream:
            raw = yaml.safe_load(stream)["routes"]
        surveyed = raw["mission2_enter"]["waypoints"][0]["position"]
        local = local_routes(raw, origin)["mission2_enter"]["waypoints"][0]["position"]
        self.assertEqual(
            local, [p - o for p, o in zip(surveyed, origin)]
        )

    def test_a_route_faces_the_heading_it_declares(self):
        x, y = self.routes["mission2_enter"]["heading"]
        self.assertAlmostEqual(
            self.library.heading("mission2_enter"), math.atan2(y, x), places=9
        )

    def test_a_route_starts_where_the_drone_is(self):
        segment = self.library.build("mission2_enter", (1.0, 2.0, 1.75))
        self.assertEqual(segment.evaluate(0.0)[0], (1.0, 2.0, 1.75))

    def test_landing_approach_stops_on_the_invariant_pad_centre(self):
        with open(
            os.path.join(os.path.dirname(__file__), "..", "config", "arena.yaml")
        ) as stream:
            pad = tuple(yaml.safe_load(stream)["anchors"]["landing_pad"])
        segment = self.library.build("landing_approach", (-2.90, 3.90, 1.89))
        position, velocity = segment.evaluate(segment.duration)
        self.assertTrue(all(abs(a - b) < 1e-9 for a, b in zip(position, pad)))
        self.assertEqual(tuple(round(v, 9) for v in velocity), ZERO)


if __name__ == "__main__":
    unittest.main(verbosity=2)
