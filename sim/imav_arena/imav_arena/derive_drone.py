import argparse
import copy
import math
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET

from imav_arena.airframe import (
    camera_hfov_deg,
    camera_mount,
    collision_box,
    gripper_mount,
    lidar_body_band_deg,
    lidar_mount_pitch_deg,
    lidar_mount_rpy_deg,
    lidar_native_fov_deg,
    lidar_origin_m,
)

SOURCE = "x500_livox_mid360"


def _models_dir():
    from ament_index_python.packages import get_package_share_directory

    return os.path.join(get_package_share_directory("imav_arena"), "models")


def flatten(source_dir, models_dir):
    from imav_arena.paths import px4_models

    sdf_path = os.path.join(source_dir, "model.sdf")
    px4 = px4_models()
    if not os.path.isdir(px4):
        raise SystemExit(f"PX4 gz models are missing: {px4} (git submodule update --init --recursive)")
    env = dict(os.environ)
    search = os.pathsep.join(
        [px4, models_dir, env.get("GZ_SIM_RESOURCE_PATH", "")]
    )
    env["GZ_SIM_RESOURCE_PATH"] = search
    # gz sdf resolves model:// through SDF_PATH.
    env["SDF_PATH"] = search
    out = subprocess.run(
        ["gz", "sdf", "-p", sdf_path],
        capture_output=True,
        text=True,
        env=env,
        check=True,
    )
    return out.stdout


def _box_collision(link, name, pose, size):
    col = ET.SubElement(link, "collision", name=name)
    ET.SubElement(col, "pose").text = " ".join(str(value) for value in pose)
    box = ET.SubElement(ET.SubElement(col, "geometry"), "box")
    ET.SubElement(box, "size").text = " ".join(str(value) for value in size)


def _box_visual(link, name, pose, size):
    visual = ET.SubElement(link, "visual", name=name)
    ET.SubElement(visual, "pose").text = " ".join(str(value) for value in pose)
    box = ET.SubElement(ET.SubElement(visual, "geometry"), "box")
    ET.SubElement(box, "size").text = " ".join(str(value) for value in size)


def virtualize_sensors(model, base):
    links = {link.get("name"): link for link in model.findall("link")}
    down_model = next(
        child
        for child in model.findall("model")
        if child.get("name") == "mono_cam_down"
    )
    down_link = down_model.find("link")

    lidar = copy.deepcopy(links["laser_link"].find("sensor[@name='gpu_lidar']"))
    front = copy.deepcopy(links["camera_link"].find("sensor[@name='camera']"))
    down = copy.deepcopy(down_link.find("sensor[@name='camera']"))

    lidar_pose = (
        *lidar_origin_m(),
        *(math.radians(v) for v in lidar_mount_rpy_deg()),
    )
    front_xyz, front_rpy = camera_mount("front")
    down_xyz, down_rpy = camera_mount("down")
    front_pose = (*front_xyz, *(math.radians(v) for v in front_rpy))
    down_pose = (*down_xyz, *(math.radians(v) for v in down_rpy))
    for sensor, name, pose, frame in (
        (lidar, "gpu_lidar", lidar_pose, "lidar_link"),
        (front, "front_camera", front_pose, "front_camera_optical_frame"),
        (down, "down_camera", down_pose, "down_camera_optical_frame"),
    ):
        sensor.set("name", name)
        sensor.find("pose").text = " ".join(str(value) for value in pose)
        sensor.find("gz_frame_id").text = frame
        base.append(sensor)

    down.find("camera/horizontal_fov").text = (
        f"{math.radians(camera_hfov_deg('down')):.5f}"
    )

    lo, hi = lidar_native_fov_deg()
    vertical = lidar.find("ray/scan/vertical")
    vertical.find("min_angle").text = f"{math.radians(lo):.5f}"
    vertical.find("max_angle").text = f"{math.radians(hi):.5f}"

    lidar_visual_z = collision_box()[2] / 2 - 0.025 * (
        math.cos(lidar_pose[4]) + math.sin(lidar_pose[4])
    )
    lidar_visual_pose = (*lidar_pose[:2], lidar_visual_z, *lidar_pose[3:])
    front_visual_pose = (front_pose[0] - 0.01, *front_pose[1:])
    down_visual_pose = (*down_pose[:2], down_pose[2] + 0.01, *down_pose[3:])
    _box_visual(base, "lidar_visual", lidar_visual_pose, (0.05, 0.05, 0.05))
    _box_visual(
        base, "front_camera_visual", front_visual_pose, (0.02, 0.04, 0.04)
    )
    _box_visual(
        base, "down_camera_visual", down_visual_pose, (0.02, 0.04, 0.04)
    )

    reach, _, gripper_z = gripper_mount()
    _box_visual(
        base,
        "gripper_arm_visual",
        (reach / 2, 0.0, gripper_z, 0.0, 0.0, 0.0),
        (reach, 0.02, 0.02),
    )
    _box_visual(
        base,
        "gripper_jaw_visual",
        (reach, 0.0, gripper_z, 0.0, 0.0, 0.0),
        (0.03, 0.08, 0.03),
    )

    for child in list(model):
        name = child.get("name", "")
        if (
            (
                child.tag == "link"
                and name in ("laser_link", "imu_link", "camera_link")
            )
            or (
                child.tag == "joint"
                and name
                in (
                    "laser_imu_joint",
                    "livox_mid360_joint",
                    "front_camera_joint",
                    "down_camera_joint",
                )
            )
            or (child.tag == "model" and name == "mono_cam_down")
            or (
                child.tag == "frame"
                and name
                in (
                    "_merged__livox_mid360__model__",
                    "_merged__mono_cam__model__",
                )
            )
        ):
            model.remove(child)


def replace_collisions(sdf_text, name):
    root = ET.fromstring(sdf_text)
    model = root.find("model")
    model.set("name", name)

    removed = 0
    for link in model.findall("link"):
        for col in link.findall("collision"):
            link.remove(col)
            removed += 1

    base = next(l for l in model.findall("link") if l.get("name") == "base_link")
    virtualize_sensors(model, base)
    front, side, height = collision_box()
    pad_width = 0.03
    pad_height = 0.02
    body_height = height - pad_height
    _box_collision(
        base,
        "base_link_collision",
        (0, 0, pad_height / 2, 0, 0, 0),
        (front, side, body_height),
    )
    x = front / 2 - pad_width / 2
    y = side / 2 - pad_width / 2
    z = -(height - pad_height) / 2
    for index, (px, py) in enumerate(((x, y), (x, -y), (-x, y), (-x, -y))):
        _box_collision(
            base,
            f"contact_pad_{index}",
            (px, py, z, 0, 0, 0),
            (pad_width, pad_width, pad_height),
        )
    return ET.tostring(root, encoding="unicode"), removed


def flatten_mira():
    from ament_index_python.packages import get_package_share_directory

    urdf = os.path.join(
        get_package_share_directory("mira_description"), "urdf", "mira.urdf"
    )
    return subprocess.run(
        ["gz", "sdf", "-p", urdf], capture_output=True, text=True, check=True
    ).stdout


def derive(out_dir="/tmp/x500_raptor"):
    models = _models_dir()
    name = os.path.basename(out_dir.rstrip("/"))

    if name == "mira":
        text, removed = flatten_mira(), 0
    else:
        text, removed = replace_collisions(
            flatten(os.path.join(models, SOURCE), models), name
        )
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, "model.sdf"), "w") as f:
        f.write(text)
    with open(os.path.join(out_dir, "model.config"), "w") as f:
        f.write(
            f"""<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
</model>
"""
        )
    for extra in ("meshes", "materials"):
        src = os.path.join(models, SOURCE, extra)
        if name != "mira" and os.path.isdir(src):
            shutil.copytree(
                src, os.path.join(out_dir, extra), dirs_exist_ok=True
            )
    return out_dir, removed


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", default="/tmp/x500_raptor")
    args = p.parse_args()
    out, removed = derive(args.out)
    f, s_, h = collision_box()
    lo, hi = lidar_body_band_deg()
    nlo, nhi = lidar_native_fov_deg()
    print(
        f"{out}\n  {removed} collisions replaced by a "
        f"{f*1000:.0f} x {s_*1000:.0f} x {h*1000:.0f} mm envelope\n"
        f"  lidar tilted {lidar_mount_pitch_deg():.0f} deg nose-down, native "
        f"{nlo:.0f}..{nhi:.0f}, body band {lo:.0f}..{hi:+.0f} deg"
    )
    return 0


if __name__ == "__main__":
    main()
