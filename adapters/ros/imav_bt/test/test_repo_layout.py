#!/usr/bin/env python3
"""
test_repo_layout.py — the reorg contract, defended by a test rather than by memory.

The 2026 housekeeping pass deleted `edgellm_vlm_ros`, folded `traj_gen` into this
package, moved the top-level `models/` under `imav_arena`, relocated the `planner`
package under `ego-planner-swarm`, and de-submoduled `raptor`. A leftover path or a
`get_package_share_directory("traj_gen")` still parses, still imports and still
passes every other test in this suite -- it fails at launch time, on the aircraft.
So the dead tokens and the share lookups are asserted here.

Skips itself when run from an installed copy, where the source tree is not visible.
"""

import ast
import os
import re
import unittest
import xml.etree.ElementTree as ET


def _repo_root():
    """Walk up until a directory holding both first-party packages appears."""
    path = os.path.dirname(os.path.abspath(__file__))
    while True:
        if all(os.path.isdir(os.path.join(path, pkg))
               for pkg in ("adapters", "sim", "app")):
            return path
        parent = os.path.dirname(path)
        if parent == path:
            return None
        path = parent


REPO = _repo_root()

#: Directories that are vendored, generated, or upstream: not ours to keep clean.
SKIP_DIRS = {
    ".git", "build", "install", "log", "__pycache__", ".vscode",
    "realsense-ros", "px4_msgs", "px4_autopilot", "uav_simulator",
    "rl_tools", "px4",
}

SUFFIXES = (".py", ".md", ".yaml", ".yml", ".xml", ".txt", ".cmake", "CMakeLists.txt")

#: Paths and symbols the reorg removed. Any survivor is a stale reference.
#: `planner_wrapper/` is fully dead now too: it used to live on at
#: ego-planner-swarm/src/planner/planner_wrapper/, but that whole tree was
#: removed (see git history).
DEAD_PATTERNS = tuple(re.compile(pattern) for pattern in (
    r"edgellm_vlm_ros",
    r"ego-planner-swarm",
    r"planner_wrapper/",
    r"traj_gen/config",
    r"traj_gen/test",
    r"""get_package_share_directory\(\s*['"]traj_gen['"]""",
    r"from traj_gen\.",
    r"relative_goal_to_map",
    r"fig8_pos_cmd",
    r"rl-tools/embedded_platforms",
    r'repo_root\(\), "models"',
))

#: Lines that legitimately name a removed thing: upstream URLs, and the flight-test
#: records that must keep saying which node produced a measurement. They mark
#: themselves with `(removed)` or a link, so the exemption cannot be claimed silently.
EXEMPT = re.compile(r"https?://|\(removed\)|git history")

#: Packages whose manifests and launch files must resolve.
FIRST_PARTY = {
    "imav_bt": "adapters/ros/imav_bt",
    "imav_arena": "sim/imav_arena",
    "gt_gate_detector": "adapters/perception/gt_gate_detector",
    "hotspot_detector": "adapters/perception/hotspot_detector",
    "imav_msgs": "interfaces/imav_msgs",
}

#: Dependencies satisfied by the ROS distribution or rosdep, not by this tree.
EXTERNAL_PACKAGES = {
    "rclpy", "rclcpp", "py_trees", "python3-yaml", "python3-numpy",
    "python3-scipy", "python3-pymavlink", "python-pymavlink", "python3-opencv",
    "python3-jetson-gpio",
    "std_msgs", "std_srvs",
    "sensor_msgs", "geometry_msgs", "nav_msgs", "action_msgs",
    "visualization_msgs", "rcl_interfaces", "tf2_ros", "tf2",
    "ament_index_python", "ament_cmake", "ament_cmake_python",
    "ament_lint_auto", "ament_lint_common", "rosidl_default_generators",
    "rosidl_default_runtime", "builtin_interfaces", "launch", "launch_ros",
    "realsense2_camera", "quadrotor_msgs", "px4_msgs",
    "tf2_geometry_msgs", "ros_gz_bridge", "mira_description",
}

SHARE_RE = re.compile(r"""get_package_share_directory\(\s*['"]([A-Za-z0-9_]+)['"]""")
PREFIX_RE = re.compile(r"""get_package_prefix\(\s*['"]([A-Za-z0-9_]+)['"]""")


def _tracked():
    """Paths git tracks, so a developer's untracked scratch notes never fail this."""
    import subprocess

    try:
        out = subprocess.run(["git", "-C", REPO, "ls-files", "-z"],
                             capture_output=True, text=True, check=True)
    except (OSError, subprocess.CalledProcessError):      # pragma: no cover
        return None
    return {name for name in out.stdout.split("\0") if name}


def _sources():
    """Every tracked first-party source file, as (relative path, text)."""
    tracked = _tracked()
    for dirpath, dirnames, filenames in os.walk(REPO):
        dirnames[:] = [d for d in dirnames if d not in SKIP_DIRS]
        for name in filenames:
            if not name.endswith(SUFFIXES):
                continue
            full = os.path.join(dirpath, name)
            relative = os.path.relpath(full, REPO)
            if tracked is not None and relative not in tracked:
                continue
            try:
                with open(full, encoding="utf-8") as stream:
                    text = stream.read()
            except (OSError, UnicodeDecodeError):        # pragma: no cover
                continue
            yield relative, text


def _package_names():
    """Every package.xml <name> in the tree, so deps can be resolved locally."""
    names = set()
    for dirpath, dirnames, filenames in os.walk(REPO):
        dirnames[:] = [d for d in dirnames if d not in SKIP_DIRS]
        if "package.xml" in filenames:
            try:
                root = ET.parse(os.path.join(dirpath, "package.xml")).getroot()
            except ET.ParseError:                        # pragma: no cover
                continue
            element = root.find("name")
            if element is not None and element.text:
                names.add(element.text.strip())
    return names


@unittest.skipIf(REPO is None, "source tree not visible from an installed copy")
class TestNoDeadPaths(unittest.TestCase):
    def test_deleted_paths_are_referenced_nowhere(self):
        offenders = []
        here = os.path.relpath(os.path.abspath(__file__), REPO)
        for path, text in _sources():
            if path == here:                 # this file names the tokens on purpose
                continue
            for number, line in enumerate(text.splitlines(), start=1):
                if EXEMPT.search(line):
                    continue
                for pattern in DEAD_PATTERNS:
                    if pattern.search(line):
                        offenders.append(f"{path}:{number}: {pattern.pattern}")
        self.assertEqual(
            offenders, [],
            "stale references to paths the reorg removed:\n  "
            + "\n  ".join(offenders))

    def test_the_top_level_models_directory_is_gone(self):
        self.assertFalse(os.path.isdir(os.path.join(REPO, "models")),
                         "models/ was merged into imav_arena/models/")

    def test_the_moved_models_are_where_imav_arena_looks(self):
        for model in ("x500", "x500_base", "x500_livox_mid360",
                      "livox_mid360", "mono_cam"):
            with self.subTest(model=model):
                self.assertTrue(
                    os.path.isdir(os.path.join(REPO, FIRST_PARTY["imav_arena"], "models", model)),
                    f"imav_arena/models/{model} missing")


@unittest.skipIf(REPO is None, "source tree not visible from an installed copy")
class TestPackageReferencesResolve(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.known = _package_names() | EXTERNAL_PACKAGES

    def _first_party_files(self):
        for package in FIRST_PARTY:
            root = os.path.join(REPO, FIRST_PARTY[package])
            for dirpath, dirnames, filenames in os.walk(root):
                dirnames[:] = [d for d in dirnames if d not in SKIP_DIRS]
                for name in filenames:
                    if name.endswith((".py", ".xml")):
                        yield os.path.join(dirpath, name)

    def test_every_package_share_lookup_names_a_real_package(self):
        missing = []
        here = os.path.abspath(__file__)
        for full in self._first_party_files():
            if not full.endswith(".py") or os.path.abspath(full) == here:
                continue
            with open(full, encoding="utf-8") as stream:
                text = stream.read()
            for match in SHARE_RE.finditer(text):
                if match.group(1) not in self.known:
                    missing.append(f"{os.path.relpath(full, REPO)}: {match.group(1)}")
            for match in PREFIX_RE.finditer(text):
                if match.group(1) not in self.known:
                    missing.append(f"{os.path.relpath(full, REPO)}: {match.group(1)}")
        self.assertEqual(
            missing, [],
            "package lookups that resolve to nothing:\n  " + "\n  ".join(missing))

    def test_every_declared_dependency_exists(self):
        missing = []
        for package in FIRST_PARTY:
            manifest = os.path.join(REPO, FIRST_PARTY[package], "package.xml")
            if not os.path.isfile(manifest):
                missing.append(f"{package}: no package.xml")
                continue
            root = ET.parse(manifest).getroot()
            for tag in ("depend", "exec_depend", "build_depend",
                        "buildtool_depend", "test_depend"):
                for element in root.findall(tag):
                    name = (element.text or "").strip()
                    if name and name not in self.known:
                        missing.append(f"{package}: <{tag}>{name}")
        self.assertEqual(
            missing, [],
            "declared dependencies that name no package:\n  " + "\n  ".join(missing))


@unittest.skipIf(REPO is None, "source tree not visible from an installed copy")
class TestPhysicalLaunchContract(unittest.TestCase):
    """Physical launches keep surveyed coordinates and one motion owner."""

    def nodes(self, name):
        path = os.path.join(REPO, FIRST_PARTY["imav_bt"], "launch", f"{name}.launch.py")
        with open(path) as f:
            text = f.read()
        tree = ast.parse(text)
        nodes = {}
        for call in (node for node in ast.walk(tree) if isinstance(node, ast.Call)):
            executable = next(
                (kw.value.value for kw in call.keywords
                 if kw.arg == "executable" and isinstance(kw.value, ast.Constant)),
                None,
            )
            if executable:
                nodes[executable] = ast.get_source_segment(text, call)
        return text, nodes

    def test_live_trees_read_the_survey_in_the_local_frame(self):
        for name, survey in (
            ("mission1_physical", "arena.yaml"),
            ("mission3_physical", "hangar.yaml"),
        ):
            with self.subTest(launch=name):
                text, nodes = self.nodes(name)
                self.assertIn('"local_anchors": True', nodes["bt_node.py"])
                self.assertIn(survey, text)

    def test_physical_goal_conversions_match_their_sources(self):
        """Every node that turns a goal into a PX4 setpoint reads the estimator
        frame the vehicle publishes. One left at the ENU default rotates the
        goal 90 degrees, which is how Phase 3 flew off to the side."""
        converters = ("pos_cmd_to_raptor.py", "px4_flight_manager.py")
        for name in ("mission1_physical", "mission3_physical", "phase4_physical"):
            _, nodes = self.nodes(name)
            for executable in converters:
                if executable not in nodes:
                    continue
                with self.subTest(launch=name, node=executable):
                    self.assertIn('"local_flu": True', nodes[executable])

    def test_phase3_launches_forward_sam_readiness_parameters(self):
        for name in (
            "mission1_sitl",
            "mission1_physical",
            "mission3_sitl",
            "mission3_physical",
        ):
            with self.subTest(launch=name):
                text, _ = self.nodes(name)
                self.assertIn('"sam3_engine",', text)
                self.assertIn('"sam3_warmup_runs",', text)
                self.assertIn('"sam3_min_memory_mb",', text)

    def test_phase3_launches_bring_up_the_thermal_array(self):
        """The hot crate is picked in the MLX90640, so a launch that drops the
        cone without the array running has no reading to pick it on."""
        for name in ("mission1_physical", "mission3_physical"):
            with self.subTest(launch=name):
                text, _ = self.nodes(name)
                self.assertIn("thermal_cam.launch.py", text)
                self.assertIn('"thermal_topic"', text)

    def test_phase4_has_one_goal_controller(self):
        for name in ("phase4_sitl", "phase4_physical"):
            with self.subTest(launch=name):
                _, nodes = self.nodes(name)
                self.assertIn("px4_flight_manager.py", nodes)
                self.assertNotIn('"goal_topic"', nodes["px4_flight_manager.py"])
                self.assertNotIn("waypoint_follower.py", nodes)
                self.assertNotIn("pos_cmd_to_raptor.py", nodes)


if __name__ == "__main__":
    unittest.main()
