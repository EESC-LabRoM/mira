from __future__ import annotations

import argparse
import os
import re
import shutil
import sys
import xml.etree.ElementTree as ET

# Walls, ceiling and the OSB panels around the window. The blue and red frame
# markers stay opaque: they are the features the window detector looks for.
SEE_THROUGH = ("v_teto", "v_parede_", "v_osb_")

EXTRA = """
    <plugin filename="gz-sim-contact-system"
            name="gz::sim::systems::Contact"/>
    <plugin filename="gz-sim-imu-system"
            name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-air-pressure-system"
            name="gz::sim::systems::AirPressure"/>
    <plugin filename="gz-sim-sensors-system"
            name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
"""

GUI = """
    <gui fullscreen="1">
      <plugin filename="MinimalScene" name="3D View">
        <gz-gui>
          <title>3D View</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">docked</property>
        </gz-gui>
        <engine>ogre2</engine>
        <scene>scene</scene>
        <ambient_light>0.6 0.6 0.6</ambient_light>
        <background_color>0.75 0.82 0.9</background_color>
        <camera_pose>-0.25 -9.0 3.2 0 0.28 1.5708</camera_pose>
      </plugin>
      <plugin filename="GzSceneManager" name="Scene Manager">
        <gz-gui>
          <property key="resizable" type="bool">false</property>
          <property key="width" type="double">5</property>
          <property key="height" type="double">5</property>
          <property key="state" type="string">floating</property>
          <property key="showTitleBar" type="bool">false</property>
        </gz-gui>
      </plugin>
      <!-- A world's <gui> replaces Gazebo's default layout wholesale, so these
           have to be listed or they are simply absent: without
           InteractiveViewControl the mouse cannot move the camera, and without
           CameraTracking there is no /gui/follow or /gui/move_to. -->
      <plugin filename="InteractiveViewControl" name="Interactive view control">
        <gz-gui>
          <property key="resizable" type="bool">false</property>
          <property key="width" type="double">5</property>
          <property key="height" type="double">5</property>
          <property key="state" type="string">floating</property>
          <property key="showTitleBar" type="bool">false</property>
        </gz-gui>
      </plugin>
      <plugin filename="CameraTracking" name="Camera Tracking">
        <gz-gui>
          <property key="resizable" type="bool">false</property>
          <property key="width" type="double">5</property>
          <property key="height" type="double">5</property>
          <property key="state" type="string">floating</property>
          <property key="showTitleBar" type="bool">false</property>
        </gz-gui>
      </plugin>
      <plugin filename="SelectEntities" name="Select Entities">
        <gz-gui>
          <property key="resizable" type="bool">false</property>
          <property key="width" type="double">5</property>
          <property key="height" type="double">5</property>
          <property key="state" type="string">floating</property>
          <property key="showTitleBar" type="bool">false</property>
        </gz-gui>
      </plugin>
      <!-- Right-click a model for "Follow" / "Move to". -->
      <plugin filename="EntityContextMenuPlugin" name="Entity context menu">
        <gz-gui>
          <property key="state" type="string">floating</property>
          <property key="width" type="double">5</property>
          <property key="height" type="double">5</property>
          <property key="showTitleBar" type="bool">false</property>
        </gz-gui>
      </plugin>
      <!-- What the hot-spot detector sees. The dropdown picks another camera. -->
      <plugin filename="ImageDisplay" name="Down camera">
        <gz-gui>
          <title>Down camera</title>
          <property type="bool" key="showTitleBar">true</property>
          <property type="string" key="state">floating</property>
          <property type="double" key="width">360</property>
          <property type="double" key="height">320</property>
          <property type="double" key="z">1</property>
          <anchors target="3D View">
            <line own="right" target="right"/>
            <line own="top" target="top"/>
          </anchors>
        </gz-gui>
        <topic>/world/@WORLD@/model/@MODEL@_0/link/base_link/sensor/down_camera/image</topic>
        <topic_picker>true</topic_picker>
      </plugin>
      <!-- The hot-spot detector's colour filter: only what the HSV window keeps
           stays in colour. Bridged in from ROS /hotspot_detector/debug, so it
           is blank unless the detector is running. -->
      <plugin filename="ImageDisplay" name="Color filter">
        <gz-gui>
          <title>Color filter</title>
          <property type="bool" key="showTitleBar">true</property>
          <property type="string" key="state">floating</property>
          <property type="double" key="width">360</property>
          <property type="double" key="height">320</property>
          <property type="double" key="z">1</property>
          <anchors target="Down camera">
            <line own="right" target="right"/>
            <line own="top" target="bottom"/>
          </anchors>
        </gz-gui>
        <topic>/hotspot_detector/debug</topic>
        <topic_picker>true</topic_picker>
      </plugin>
      <plugin filename="WorldControl" name="World control">
        <gz-gui>
          <title>World control</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">floating</property>
          <property type="double" key="height">72</property>
          <property type="double" key="width">121</property>
          <property type="double" key="z">1</property>
          <anchors target="3D View">
            <line own="left" target="left"/>
            <line own="bottom" target="bottom"/>
          </anchors>
        </gz-gui>
        <play_pause>true</play_pause>
        <step>true</step>
        <use_event>true</use_event>
      </plugin>
      <plugin filename="WorldStats" name="World stats">
        <gz-gui>
          <title>World stats</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">floating</property>
          <property type="double" key="height">110</property>
          <property type="double" key="width">290</property>
          <property type="double" key="z">1</property>
          <anchors target="3D View">
            <line own="right" target="right"/>
            <line own="bottom" target="bottom"/>
          </anchors>
        </gz-gui>
        <sim_time>true</sim_time>
        <real_time>true</real_time>
        <real_time_factor>true</real_time_factor>
        <iterations>true</iterations>
      </plugin>
    </gui>
"""

ENVIRONMENT = """
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
"""


def arena_source(name: str = "arena.sdf") -> str:
    if os.path.isabs(name):
        return name
    try:
        from ament_index_python.packages import get_package_share_directory

        share = get_package_share_directory("imav_arena")
        candidate = os.path.join(share, name)
        if os.path.isfile(candidate):
            return candidate
    except Exception:
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.join(os.path.dirname(here), name)


def derive_room(out_dir: str, transparency: float = 0.75) -> tuple[str, int]:
    """Shadow model://dark_room with a translucent copy, for watching a flight.

    Camera sensors render the same scene as the viewer, so this changes what
    the down camera sees inside the room. Debug aid only, never the default.
    """
    models = os.path.join(os.path.dirname(arena_source()), "models")
    source = os.path.join(models, "dark_room")
    out = os.path.join(out_dir, "models", "dark_room")
    shutil.copytree(source, out, dirs_exist_ok=True)

    tree = ET.parse(os.path.join(source, "model.sdf"))
    touched = 0
    for visual in tree.getroot().iter("visual"):
        if not visual.get("name", "").startswith(SEE_THROUGH):
            continue
        material = visual.find("material")
        if material is not None:
            # A PBR albedo map takes its alpha from the texture and ignores
            # <transparency>; a plain material is what actually goes see-through.
            for pbr in material.findall("pbr"):
                material.remove(pbr)
            for channel in ("ambient", "diffuse"):
                node = material.find(channel)
                if node is not None:
                    node.text = f"0.8 0.8 0.85 {1.0 - transparency:.3f}"
        node = ET.Element("transparency")
        node.text = f"{transparency:.3f}"
        visual.insert(0, node)
        touched += 1

    tree.write(os.path.join(out, "model.sdf"))
    return out, touched


def derive(out_dir: str, source: str | None = None, model: str = "x500_raptor") -> str:
    source = source or arena_source()
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, "arena_world.sdf")

    with open(source) as f:
        text = f.read()

    text = re.sub(
        r"libignition-gazebo-(.*?)-system\.so", r"gz-sim-\1-system", text
    )
    text = text.replace("ignition::gazebo::systems::", "gz::sim::systems::")

    def _physics(match: re.Match[str]) -> str:
        block = match.group(0)
        block = re.sub(
            r"<max_step_size>[^<]*</max_step_size>",
            "<max_step_size>0.0025</max_step_size>",
            block,
        )
        block = re.sub(
            r"<real_time_factor>[^<]*</real_time_factor>",
            "<real_time_factor>1.0</real_time_factor>",
            block,
        )
        return re.sub(
            r"\s*<real_time_update_rate>[^<]*</real_time_update_rate>",
            "",
            block,
        )

    text = re.sub(r"<physics\b.*?</physics>", _physics, text, flags=re.DOTALL)

    anchor = re.search(r".*SceneBroadcaster.*\n", text)
    if anchor is None:
        raise SystemExit(
            f"{source}: no SceneBroadcaster plugin to anchor insertion to"
        )

    if "gz-sim-imu-system" not in text:
        world = re.search(r'<world\s+name="([^"]+)"', text)
        gui = GUI.replace("@WORLD@", world.group(1) if world else "arena_world").replace("@MODEL@", model)
        text = text[: anchor.end()] + EXTRA + gui + text[anchor.end() :]
    if "<atmosphere" not in text:
        anchor = re.search(r".*SceneBroadcaster.*\n", text)
        text = text[: anchor.end()] + ENVIRONMENT + text[anchor.end() :]

    with open(out, "w") as f:
        f.write(text)
    return out


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out-dir", default="/tmp/arena_gz")
    parser.add_argument("--source", default=None)
    args = parser.parse_args()

    out = derive(args.out_dir, args.source)
    print(f"wrote {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
