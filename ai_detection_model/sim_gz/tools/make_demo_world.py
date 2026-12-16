"""Presentation copy of a building: the same world plus a 3-D follow camera behind the robot.

    python3 tools/make_demo_world.py --seed 137      -> worlds/building_s137_demo.sdf (+ models/morphobot_airy_demo)

Differences from the normal world, and why they do not change the experiment:
  * the robot carries an extra camera 1.4 m behind and 0.85 m above it, looking down at it ("chase" view,
    topic /chase_camera). It has no visual or collision, so the robot's own camera and both Airy LiDARs
    cannot see it; their data is unchanged.
  * world gravity is off. The robot is moved kinematically (teleported) anyway; without gravity it does not
    fall between the small animation steps of a flight through the slab hole. Every other object is static.
  * the REAL robot (v1.6 kneel & flip, models/morphobot_v16 from morphobot-v3.1/robot.js) is added as one model
    per rigid part (body, 4 x hip, 4 x arm + wheel + prop, 4 prop discs), posed every animation frame by the
    bridge ("move" with "parts", ai/v16.py). Visibility flags keep the two robots apart:
        world and building   default flags      seen by every camera / LiDAR
        Gazebo robot body    flags 0x1          seen by its own camera + LiDARs (as in training), NOT by the chase camera
        real robot (v1.6)    flags 0x2          seen ONLY by the chase camera
    so the AI's camera and both Airy clouds are exactly what they were, except for the robot's own shadow: the
    real robot casts it, the hidden Gazebo robot body does not (since 16/12: under the sun outside, the box's
    shadow beside a real robot without one made it look as if it floated). The robot's camera therefore sees the
    real robot's shadow, as it would on the real robot. --no-v16 leaves it out.
"""

from __future__ import annotations

import argparse
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

CHASE = """
    <!-- ======================================================== presentation-only follow camera -->
    <link name="chase_cam">
      <pose>-1.40 0 0.85 0 0.50 0</pose>
      <inertial><mass>0.001</mass><inertia><ixx>1e-7</ixx><iyy>1e-7</iyy><izz>1e-7</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
      <sensor name="chase" type="camera">
        <topic>chase_camera</topic>
        <update_rate>15</update_rate>
        <always_on>1</always_on>
        <camera>
          <horizontal_fov>1.50</horizontal_fov>
          <image><width>640</width><height>360</height><format>R8G8B8</format></image>
          <clip><near>0.10</near><far>40</far></clip>
          VISMASK_CHASE
        </camera>
      </sensor>
    </link>
    <joint name="chase_joint" type="fixed"><parent>base_link</parent><child>chase_cam</child></joint>
"""


ROBOT_FLAGS, V16_FLAGS = 0x1, 0x2
ALL = 0xFFFFFFFF


def demo_model(v16: bool) -> str:
    src = ROOT / "models" / "morphobot_airy"
    dst = ROOT / "models" / "morphobot_airy_demo"
    dst.mkdir(parents=True, exist_ok=True)
    sdf = (src / "model.sdf").read_text()
    sdf = sdf.replace('<model name="morphobot_airy">', '<model name="morphobot_airy_demo">')
    chase = CHASE.replace("VISMASK_CHASE", f"<visibility_mask>{ALL & ~ROBOT_FLAGS}</visibility_mask>" if v16 else "")
    if v16:
        # the Gazebo robot's own body: seen by its sensors (unchanged data), hidden from the chase camera, no
        # shadow (the real robot casts it)
        sdf = re.sub(r"(<visual name=\"[^\"]*\">)", rf"\1<visibility_flags>{ROBOT_FLAGS}</visibility_flags>"
                     r"<cast_shadows>0</cast_shadows>", sdf)
        # its sensors never see the real-robot model
        mask = f"<visibility_mask>{ALL & ~V16_FLAGS}</visibility_mask>"
        sdf = sdf.replace("<camera>", "<camera>" + mask).replace("<lidar>", "<lidar>" + mask)
    k = sdf.rindex("</model>")
    sdf = sdf[:k] + chase + "  " + sdf[k:]
    (dst / "model.sdf").write_text(sdf)
    (dst / "model.config").write_text((src / "model.config").read_text().replace(
        "<name>morphobot_airy</name>", "<name>morphobot_airy_demo</name>"))
    return "model://morphobot_airy_demo"


def v16_models() -> str:
    """One model per rigid part of the real robot, parked under the floor until the bridge poses it."""
    import json

    meta = json.loads((ROOT / "models" / "morphobot_v16" / "parts.json").read_text())
    out = ["\n    <!-- ============ the REAL robot (v1.6 kneel & flip), seen only by the chase camera -->"]
    inertial = ("<inertial><mass>0.1</mass><inertia><ixx>1e-3</ixx><iyy>1e-3</iyy><izz>1e-3</izz>"
                "<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>")
    for k, (part, meshes) in enumerate(meta["parts"].items()):
        vis = []
        for j, m in enumerate(meshes):
            c = m["color"]
            r, g, b = (int(c[i:i + 2], 16) / 255 for i in (1, 3, 5))
            vis.append(f'<visual name="v{j}"><visibility_flags>{V16_FLAGS}</visibility_flags><cast_shadows>1</cast_shadows>'
                       f'<geometry><mesh><uri>model://morphobot_v16/meshes/{m["mesh"]}</uri></mesh></geometry>'
                       f'<material><ambient>{r:.3f} {g:.3f} {b:.3f} 1</ambient><diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse>'
                       f'<specular>0.2 0.2 0.2 1</specular></material></visual>')
        out.append(f'    <model name="v16_{part}"><pose>{k} 0 -50 0 0 0</pose><link name="l"><gravity>0</gravity>{inertial}'
                   + "".join(vis) + "</link></model>")
    for leg in meta["legs"]:                       # spinning-prop discs, shown only while the props have thrust
        out.append(f'    <model name="v16_disc_{leg["name"]}"><pose>0 0 -50 0 0 0</pose><link name="l"><gravity>0</gravity>'
                   f'{inertial}<visual name="v"><visibility_flags>{V16_FLAGS}</visibility_flags><cast_shadows>0</cast_shadows><transparency>0.55</transparency>'
                   f'<geometry><cylinder><radius>{meta["P"]["propR"]:.4f}</radius><length>0.003</length></cylinder></geometry>'
                   f'<material><ambient>0.15 0.16 0.18 1</ambient><diffuse>0.15 0.16 0.18 1</diffuse></material></visual>'
                   f'</link></model>')
    return "\n".join(out) + "\n  "


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--no-v16", action="store_true", help="leave out the real-robot (v1.6) model")
    a = ap.parse_args()
    src = ROOT / "worlds" / f"building_s{a.seed}.sdf"
    if not src.exists():
        raise SystemExit(f"{src} missing: run tools/make_world.py --seed {a.seed} first")
    uri = demo_model(not a.no_v16)
    w = src.read_text()
    w, n = re.subn(r"<uri>model://morphobot_airy(_full)?</uri>", f"<uri>{uri}</uri>", w)
    if n != 1:
        raise SystemExit("robot include not found in the world file")
    w = w.replace('<world name="building">', '<world name="building">\n    <gravity>0 0 0</gravity>', 1)
    if not a.no_v16:
        k = w.rindex("</world>")
        w = w[:k] + v16_models() + w[k:]
    dst = src.with_name(f"building_s{a.seed}_demo.sdf")
    dst.write_text(w)
    print(dst)


if __name__ == "__main__":
    main()
