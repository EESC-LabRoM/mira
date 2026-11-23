<div align="center">
  <img src="site/assets/favicon.svg" width="72" alt="MIRA logo">
  <h1>MIRA: Modular Indoor Research Architecture</h1>
  <b>An open-source micro-UAV for indoor research</b>
  <br>
  Lucas K. de Oliveira*, Felipe Tommaselli*, João Aires Marsicano*, Marco S. Tayar, Pedro A. R. Saraiva, Gianluca Capezzuto, Ricardo V. Godoy, Marcelo Becker
  <br>
  University of São Paulo (USP), Brazil &nbsp;·&nbsp; *Equal contributions
  <br><br>
  <img src="https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/PX4-1.14-1a73e8" alt="PX4 1.14">
  <img src="https://img.shields.io/badge/Gazebo-Harmonic-f58220" alt="Gazebo Harmonic">
  <img src="https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white" alt="Ubuntu 22.04">
  <br><br>
  <img src="site/assets/media/mira-turntable.gif" width="420" alt="MIRA turntable">
  <img src="site/assets/media/mira-explode.gif" width="420" alt="MIRA exploded assembly">
  <br>
  <a href="https://arxiv.org/abs/2607.11785">Paper</a>
  &nbsp;·&nbsp;
  <a href="https://eesc-labrom.github.io/mira/">Project page</a>
  &nbsp;·&nbsp;
  <a href="https://eesc-labrom.github.io/mira/#mechanical">Interactive 3D model</a>
  &nbsp;·&nbsp;
  <a href="https://eesc-labrom.github.io/mira/hardware-guide/">Hardware Guide</a>
  &nbsp;·&nbsp;
  <a href="https://vln-on-the-fly.github.io/">VLN on the Fly</a>
  &nbsp;·&nbsp;
  <a href="#install">Get started</a>
</div>

**MIRA** (Modular Indoor Research Architecture) is an open-source micro-UAV for indoor research, described in [this paper](https://arxiv.org/abs/2607.11785). The baseline is a replicable 3D-printed PLA airframe with detachable arms and a containerized low-level ROS 2 package that manages the companion-to-autopilot bridge over Micro XRCE-DDS. It is a white-box design: the companion computer, the flight controller and the other subsystems can be replaced without firmware refactoring. This repository also carries the mission stack the team flies at IMAV: a Livox Mid-360 and FAST-LIO, down and front cameras and a thermal array, a PX4 flight controller running a reinforcement-learning flight policy, and a behavior-tree mission layer. The same code flies in Gazebo Harmonic with PX4 SITL and on the vehicle.

# What's in it for you?

The repository is a hexagon: mission logic in the middle, ROS, PX4 and hardware as adapters around it, and the estimators, RL training and vehicle description isolated in `app/`.

* Missions
  * Four IMAV missions written as [py_trees](https://github.com/splintered-reality/py_trees) behavior trees: obstacle course, dark room with doll counting, hot-spot detection with cone drop, and turbine-disc touch.
  * Two flight plans (A: missions 1, 3 and 2 with precision landing; B: mission 4), a safety branch that lands on low battery or stale odometry, and an operator abort service.
* Control
  * A trajectory generator at 100 Hz with per-route speed and acceleration limits, a flight manager at 50 Hz, and a bridge to PX4 offboard setpoints.
  * The RAPTOR foundation policy, trained with [RL-tools](https://github.com/rl-tools/rl-tools) and compiled into the PX4 firmware, as the inner loop.
* Estimation
  * [FAST-LIO](https://github.com/hku-mars/FAST_LIO) LiDAR-inertial odometry fed to PX4 EKF2 as external vision, with an OptiTrack bridge as an alternative.
* Perception
  * Text-prompted SAM3 with TensorRT, PyTorch and tracking backends, a thermal-aided hot-spot detector, a doll counter, a YOLO-pose gate detector and a disc detector.
* Payload
  * Servo cone release and a WS2812 LED strip on the Jetson.
* Simulation
  * Gazebo Harmonic arenas with the MIRA model, PX4 SITL from the pinned firmware fork, and a ground-truth gate detector for testing without the network.
* Hardware
  * Fusion 360 and STEP CAD, URDF with meshes and the calibrated sensor poses.

The [project page](https://eesc-labrom.github.io/mira/) walks through the mechanical design, the hardware, the data pipeline and the controller with interactive animations. Its source is in [`site/`](site).

# Repository layout

The migration to the hexagon is in progress, so some placements are transitional: `adapters/ros/imav_bt` still holds the whole mission package, and `sim/imav_arena` holds the simulator until it moves to its own repository.

```
adapters/ros/imav_bt       mission package, split into core and adapters in later phases
adapters/sensors           camera_publisher, thermal_cam
adapters/perception        hotspot_detector, baby_counter, gt_gate_detector
interfaces/imav_msgs       messages
sim/imav_arena             simulator, leaves this repository
app/fast_lio               estimator, as is
app/livox                  livox_ros_driver2, lio_bringup
app/px4_msgs               submodule, pinned at PX4 release/1.14
app/quadrotor_msgs         messages, as is
app/bridges                localization_bridge
app/raptor                 RL training, PX4 external modules
app/urdf                   mira_description, 3D_models
docker/
site/                      project page (GitHub Pages)
```

# Credits and citation

MIRA is developed by the Mobile Robotics Group at the University of São Paulo (USP). If you use it in academic work, please cite the paper:

```bibtex
@article{deoliveira2026mira,
  title   = {MIRA: A Modular Open-Source Micro-UAV for Indoor Research},
  author  = {de Oliveira, Lucas K. and Tommaselli, Felipe and Marsicano, Jo{\~a}o Aires and
             Tayar, Marco S. and Saraiva, Pedro A. R. and Capezzuto, Gianluca and
             Godoy, Ricardo V. and Becker, Marcelo},
  journal = {arXiv preprint arXiv:2607.11785},
  year    = {2026},
  url     = {https://arxiv.org/abs/2607.11785}
}
```

For the language-guided navigation stack built by the same team, see [VLN on the Fly](https://vln-on-the-fly.github.io/) ([paper](https://arxiv.org/abs/2609.20191), [code](https://github.com/peDrontonio/VLNontheFly)).

MIRA builds on [PX4](https://github.com/PX4/PX4-Autopilot), [FAST-LIO](https://github.com/hku-mars/FAST_LIO), [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2), [RL-tools](https://github.com/rl-tools/rl-tools), [SAM 3](https://github.com/facebookresearch/sam3), [py_trees](https://github.com/splintered-reality/py_trees) and [three.js](https://threejs.org) for the project page.

This work was supported by the São Paulo Research Foundation (FAPESP), grants #2025/20858-7, #2025/08520-0 and #2025/22381-3, and by Petrobras, using resources from the ANP R&D clause, in partnership with USP and FAFQ, under cooperation agreements #2023/00016-6 and #2023/00013-7.

# Install

Clone with submodules:

```bash
git clone --recurse-submodules https://github.com/EESC-LabRoM/mira.git ~/MIRA
```

Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic. Once per machine:

```bash
sudo apt install ros-humble-desktop ros-humble-py-trees python3-colcon-common-extensions \
  ros-humble-ros-gzharmonic-sim ros-humble-ros-gzharmonic-bridge ros-humble-ros-gzharmonic-image \
  gz-harmonic python3-opencv python3-scipy python3-numpy python3-yaml libeigen3-dev
pip install pymavlink
```

`rosdep` is not usable here: `imav_bt` asks for `python-pymavlink` and vendored `quadrotor_msgs` for `Eigen3`, and neither key resolves.

Build the mission stack and its dependencies. The drone's own packages — `fast_lio`, `livox_ros_driver2`, `lio_bringup`, `camera_publisher`, EGO-Planner — are built separately onboard, so name what you need instead of building the whole tree. Build from a terminal with only `/opt/ros` sourced, or colcon warns about overriding the workspace it is about to write:

```bash
cd ~/MIRA
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to imav_bt imav_arena hotspot_detector
```

`--symlink-install` does not prune what a branch removed. After a merge or a revert that deletes files, `rm -rf build install log` and build again; a stale prefix leaves dangling symlinks and a package whose Python is no longer on the path.

`px4_msgs` is the submodule in `app/px4_msgs`, pinned at PX4 `release/1.14` to match the simulator firmware. On a checkout without it, run `git submodule update --init --recursive`.

PX4 SITL, for the Gazebo missions. The clone is pinned by `app/raptor/UPSTREAM.txt` and gitignored:

```bash
cd ~/MIRA
./app/raptor/fetch_px4.sh
cd app/raptor/px4/px4_autopilot && make px4_sitl_default
```

PX4 talks to ROS through a Micro XRCE-DDS Agent, which the arena launch starts. The packaged 1.0.2 cannot serve PX4's 2.x client, so build 2.4.3 into `~/.local` and keep `~/.local/bin` on `PATH`:

```bash
git clone -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git ~/Micro-XRCE-DDS-Agent
cd ~/Micro-XRCE-DDS-Agent
cmake -B build -DCMAKE_INSTALL_PREFIX=~/.local
cmake --build build --target install
```

Policy training and firmware builds run in Docker and need none of the above.

# Gazebo

On the configured workstation, run this in each new terminal:

```bash
cd ~/MIRA
export PATH=/usr/bin:/bin:$PATH
source /opt/ros/humble/setup.bash
source install/setup.bash
```

**Fly the circuit.** Starts Gazebo, PX4, camera and lidar, then takes off automatically. The viewer follows the drone.

```bash
ros2 launch imav_bt mission1_sitl.launch.py
```

**Without the viewer:**

```bash
ros2 launch imav_bt mission1_sitl.launch.py gui:=false
```

**Center before the first window, then land:**

```bash
ros2 launch imav_bt mission1_sitl.launch.py \
  gate_source:=window stage_only:=true stage_distance:=0.4
```

Window detection requires rectified images on `/front_camera/rect/image_rect` and matching `/front_camera/rect/camera_info`; this launch does not start rectification. The default circuit uses surveyed gates, not window detection.

**Wait before takeoff:**

```bash
ros2 launch imav_bt mission1_sitl.launch.py autostart:=false
```

Start it from another prepared terminal:

```bash
ros2 service call /imav_bt/set_running std_srvs/srv/SetBool '{data: true}'
```

**Phase 4 with SAM3 loaded before takeoff:**

```bash
ros2 launch imav_bt phase4_sitl.launch.py sam3_engine:=/absolute/path/to/sam3.engine
```

The drone takes off, sidesteps right to the disc, latches it with SAM3, flies forward slowly to touch it (the SAM3 latch first, then the survey), steps back and lands. The disc is `disc_m` under `mission4` in `config/missions.yaml`, measured from the takeoff spot with +x forward; the ring tip is the `ring_tip_m` launch argument, ahead of the front camera mount in `sim/imav_arena/config/airframe.yaml`, which has to match `adapters/sensors/camera_publisher/Data/calibration_front_mira.yaml`.

The tree waits for the engine to load, two camera-frame warm-ups, and the memory check before takeoff. `sam3_engine` defaults to `$IMAV_SAM3_ENGINE`; if neither points to an existing engine, takeoff is blocked. `sam3_min_memory_mb:=0` reports memory without enforcing a limit.

**Watch it in Foxglove.** The bridge needs the simulator's clock, or the 3D panel drops
everything the mission stamps:

```bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765 use_sim_time:=true
```

In a 3D panel, fixed frame `odom`: `/arena/markers` is the arena and its surveyed anchors,
`/traj_gen/trajectory_path` the trajectory still to fly.

**All options:**

```bash
ros2 launch imav_bt mission1_sitl.launch.py --show-args
```

`Ctrl+C` stops the simulation.

# Physical UAV

Mission commands only, startup commands will be added separately (@peDrontonio and @marcotayar). These assume the ROS environment, PX4 connection, estimator and sensor drivers are already running. Do not run EGO-Planner alongside this mission.

Expected inputs: `/lio/odometry` and MAVProxy at `udpin:0.0.0.0:14551`. The launch uses the hangar survey and waits for you to start the mission.

**Fly the circuit:**

```bash
ros2 launch imav_bt mission1_physical.launch.py
```

**Center before the first window, then land:**

```bash
ros2 launch imav_bt mission1_physical.launch.py \
  gate_source:=window stage_only:=true stage_distance:=0.4
```

Window detection needs the same rectified image topics listed above.

**Start the selected mission**, from another prepared terminal:

```bash
ros2 service call /imav_bt/set_running std_srvs/srv/SetBool '{data: true}'
```

This can arm and take off. Keep `autostart` disabled on the aircraft.

**Phase 4 with SAM3 loaded before takeoff:**

```bash
ros2 launch imav_bt phase4_physical.launch.py sam3_engine:=/absolute/path/to/sam3.engine
```

Power the aircraft on at the takeoff spot facing the blade: the Mission 4 `disc_m` in `config/missions.yaml` is measured from there.

Keep `autostart` disabled. `sam3_engine` defaults to `$IMAV_SAM3_ENGINE`; if neither points to an existing engine, or loading and warm-up fail, the aircraft remains grounded. `sam3_min_memory_mb:=0` leaves the memory limit disabled.

**Land now**, from another prepared terminal:

```bash
ros2 service call /imav_bt/abort std_srvs/srv/Trigger
```

The tree stops the mission and lands where it stands. `Ctrl+C` only stops the
ROS processes, it does not land.

**All options:**

```bash
ros2 launch imav_bt mission1_physical.launch.py --show-args
```

# License

The package manifests declare the MIT license. There is no top-level license file yet; third-party components keep their own licenses (see the `LICENSE` file in each folder, for example `app/fast_lio` and `app/raptor`).
