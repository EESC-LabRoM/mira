# MIRA airframe

Isolated from the mission code: the CAD, the URDF and the meshes derived from it.

```
3D_models/
├── fusion360/          # Fusion 360 native CAD files
├── step/               # STEP exchange format (vendor-neutral)
└── images/             # Rendered images
mira_description/       # URDF, meshes, install hook for GZ_SIM_RESOURCE_PATH
```

| Component | Fusion 360 | STEP |
|-----------|-----------|------|
| Full assembly | `fusion360/mira_assembly.f3z` | `step/mira_assembly.step` |
| Main body frame | `fusion360/mira_main_body.f3d` | `step/mira_main_body.step` |
| Propeller guards | `fusion360/mira_propellers_guard.f3d` | `step/mira_propellers_guard.step` |
| Spacer | `fusion360/mira_spacer.f3d` | `step/mira_spacer.step` |

## Gazebo model (`mira_description`)

`urdf/mira.urdf` is the MIRA airframe built from `3D_models/step/mira_assembly.step`: visual meshes per assembly group, a guard-footprint box collision, four `rotor_N` links with the PX4 `MulticopterMotorModel` plugins (same layout and spin directions as `gz_x500`), and the PX4 sensor set on `base_link` (`imu_sensor`, `magnetometer_sensor`, `air_pressure_sensor`, `navsat_sensor`).

Frames follow the real-drone calibration (`base_link` is FLU with its origin at the Pixhawk IMU):

| Frame | Source |
|-------|--------|
| `lidar_link` | `app/livox/lio_bringup/Data/calibration_lidar_mira.yaml` |
| `front_camera_link`, `down_camera_link` | `adapters/sensors/camera_publisher/Data/calibration_{front,down}_mira.yaml` |
| `thermal_cam_link` | `adapters/sensors/thermal_cam/Data/calibration_thermal_mira.yaml` |
| `cone_release` | `adapters/ros/imav_bt/Data/calibration_payload_mira.yaml` |
| `*_optical_frame` | `camera_link` → optical, as in `adapters/sensors/camera_publisher/scripts/static_tf_broadcaster.py` |

Gazebo sensors: `front_camera` (640x480), `down_camera` (820x616, half the real resolution), `gpu_lidar` (Mid-360 scan pattern, topic `scan/points`). Camera FOVs come from the calibration `fx`.

```bash
colcon build --packages-select mira_description
source install/setup.bash
gz sdf -p $(ros2 pkg prefix mira_description)/share/mira_description/urdf/mira.urdf
```

The install hook adds `<prefix>/share` to `GZ_SIM_RESOURCE_PATH`, so a world can `<include><uri>model://mira_description</uri></include>`.

Masses are estimates (no weights are stored in the repo). Edit `MASS_KG` in `scripts/step_to_meshes.py`, regenerate (`pip install cadquery trimesh fast_simplification`), and paste the printed `base_link` / rotor inertials into the URDF:

```bash
python3 app/urdf/mira_description/scripts/step_to_meshes.py \
  app/urdf/3D_models/step/mira_assembly.step app/urdf/mira_description/meshes
```

The PX4 SITL airframe `4001` still carries the x500 rotor geometry (`CA_ROTORn_PX/PY`). The MIRA rotors sit at `rotor_N_joint` in the URDF: 0.175 m apart in x and 0.14 m in y, not 0.348 m square.
