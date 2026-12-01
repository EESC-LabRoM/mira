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
  <img src="https://img.shields.io/badge/PX4-1.15-1a73e8" alt="PX4 1.15">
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
  <a href="#run-it">Run it</a>
  <a href="https://eesc-labrom.github.io/mira/hardware-guide/">Hardware Guide</a>
  &nbsp;·&nbsp;
  <a href="https://vln-on-the-fly.github.io/">VLN on the Fly</a>
  &nbsp;·&nbsp;
  <a href="#install">Get started</a>
</div>

**MIRA** is an open-source micro-UAV for indoor research, described in [this paper](https://arxiv.org/abs/2607.11785): a replicable 3D-printed airframe with detachable arms, a ROS 2 to PX4 bridge over uXRCE-DDS, and the behavior-tree mission stack the team flies at IMAV. The same code flies in Gazebo Harmonic with PX4 SITL and on the vehicle.

# Run it

On Ubuntu 22.04 with [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) installed:

```bash
sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list
sudo apt update
sudo apt install gz-harmonic ros-humble-ros-gzharmonic ros-humble-py-trees ros-humble-pcl-ros python3-colcon-common-extensions python3-pip

git clone --recurse-submodules https://github.com/EESC-LabRoM/mira.git ~/MIRA
cd ~/MIRA
pip install "numpy<2" pymavlink onnxruntime -r app/px4/PX4-Autopilot/Tools/setup/requirements.txt
make -C app/px4/PX4-Autopilot px4_sitl_default
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
ros2 launch imav_bt sim.launch.py
```

Gazebo opens, PX4 boots, and after about 45 s the drone takes off, flies the obstacle course and the dark room, and lands on the pad.

Recommended, to watch the mission in [Foxglove](https://foxglove.dev) (3D panel, fixed frame `odom`):

```bash
sudo apt install ros-humble-foxglove-bridge
ros2 launch foxglove_bridge foxglove_bridge_launch.xml use_sim_time:=true
```

# Fly the vehicle

The flight controller runs the same PX4 as the simulation. Flash the Pixhawk 6C once:

```bash
sudo apt install gcc-arm-none-eabi
make -C app/px4/PX4-Autopilot px4_fmu-v6c_default upload
```

On the Jetson, clone and `colcon build` as above, plus `pip install Jetson.GPIO spidev` for the cone servo and the LED strip. With the sensor drivers, LIO (`/lio/odometry`) and the uXRCE-DDS agent to the flight controller running:

```bash
ros2 launch imav_bt mission1_physical.launch.py
```

Start the mission from another terminal; this arms and takes off:

```bash
ros2 service call /imav_bt/set_running std_srvs/srv/SetBool '{data: true}'
```

Land where it stands:

```bash
ros2 service call /imav_bt/abort std_srvs/srv/Trigger
```

`Ctrl+C` stops the ROS processes; it does not land.

# Repository layout

```
adapters/ros/imav_bt       behavior trees, trajectory generator, PX4 flight manager, launch files
adapters/perception        hot-spot detector, doll counter, ground-truth gate detector
adapters/sensors           camera and thermal drivers (Jetson)
interfaces/imav_msgs       messages and actions
sim/imav_arena             Gazebo arenas and PX4 SITL bringup
app/px4                    PX4-Autopilot v1.15.4 (submodule)
app/px4_msgs               PX4 messages, release/1.15 (submodule)
app/micro_ros_agent        uXRCE-DDS Agent (submodule)
app/fast_lio, app/livox    LiDAR-inertial odometry and the Mid-360 driver
app/urdf                   CAD, URDF, meshes and sensor calibration
app/raptor                 RL policy training, not used by the missions
tests                      all tests
site                       project page
```

# Citation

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

MIRA is developed by the Mobile Robotics Group at the University of São Paulo (USP) and builds on [PX4](https://github.com/PX4/PX4-Autopilot), [FAST-LIO](https://github.com/hku-mars/FAST_LIO), [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2), [SAM 3](https://github.com/facebookresearch/sam3), [py_trees](https://github.com/splintered-reality/py_trees) and [three.js](https://threejs.org). See also [VLN on the Fly](https://vln-on-the-fly.github.io/), the language-guided navigation stack from the same team.

This work was supported by the São Paulo Research Foundation (FAPESP), grants #2025/20858-7, #2025/08520-0 and #2025/22381-3, and by Petrobras, using resources from the ANP R&D clause, in partnership with USP and FAFQ, under cooperation agreements #2023/00016-6 and #2023/00013-7.

# License

MIT, see [LICENSE](LICENSE). Third-party code keeps its own license: `app/fast_lio` (GPL-2.0), `app/livox/livox_ros_driver2` (MIT), `app/raptor` and the submodules under `app/`.
