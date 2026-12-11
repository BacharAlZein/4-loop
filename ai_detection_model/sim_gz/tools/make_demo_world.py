"""Presentation copy of a building: the same world plus a 3-D follow camera behind the robot.

    python3 tools/make_demo_world.py --seed 137      -> worlds/building_s137_demo.sdf (+ models/morphobot_airy_demo)

Differences from the normal world, and why they do not change the experiment:
  * the robot carries an extra camera 1.4 m behind and 0.85 m above it, looking down at it ("chase" view,
    topic /chase_camera). It has no visual or collision, so the robot's own camera and both Airy LiDARs
    cannot see it; their data is unchanged.
  * world gravity is off. The robot is moved kinematically (teleported) anyway; without gravity it does not
    fall between the small animation steps of a flight through the slab hole. Every other object is static.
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
        </camera>
      </sensor>
    </link>
    <joint name="chase_joint" type="fixed"><parent>base_link</parent><child>chase_cam</child></joint>
"""


def demo_model() -> str:
    src = ROOT / "models" / "morphobot_airy"
    dst = ROOT / "models" / "morphobot_airy_demo"
    dst.mkdir(parents=True, exist_ok=True)
    sdf = (src / "model.sdf").read_text()
    sdf = sdf.replace('<model name="morphobot_airy">', '<model name="morphobot_airy_demo">')
    k = sdf.rindex("</model>")
    sdf = sdf[:k] + CHASE + "  " + sdf[k:]
    (dst / "model.sdf").write_text(sdf)
    (dst / "model.config").write_text((src / "model.config").read_text().replace(
        "<name>morphobot_airy</name>", "<name>morphobot_airy_demo</name>"))
    return "model://morphobot_airy_demo"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, required=True)
    a = ap.parse_args()
    src = ROOT / "worlds" / f"building_s{a.seed}.sdf"
    if not src.exists():
        raise SystemExit(f"{src} missing: run tools/make_world.py --seed {a.seed} first")
    uri = demo_model()
    w = src.read_text()
    w, n = re.subn(r"<uri>model://morphobot_airy(_full)?</uri>", f"<uri>{uri}</uri>", w)
    if n != 1:
        raise SystemExit("robot include not found in the world file")
    w = w.replace('<world name="building">', '<world name="building">\n    <gravity>0 0 0</gravity>', 1)
    dst = src.with_name(f"building_s{a.seed}_demo.sdf")
    dst.write_text(w)
    print(dst)


if __name__ == "__main__":
    main()
