"""Architecture / process diagrams for the FYP2 report and docs (Graphviz `dot` required).

Writes PNGs to outputs/figures/:
  fig_system_architecture.png   deployed system on the robot (sensors -> Raspberry Pi 5 -> actuators)
  fig_ai_pipeline.png           AI development pipeline (data -> training -> calibration -> export -> tests)
  fig_live_sim.png              AI-in-the-loop simulation (browser sim <-> Python model server)

Run:  python scripts/make_report_figures.py
"""

from __future__ import annotations

import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "outputs" / "figures"

STYLE = """
  graph [fontname="Times", fontsize=17, bgcolor="white", pad=0.25, nodesep=0.35, ranksep=0.45, newrank=true];
  node  [fontname="Times", fontsize=16, shape=box, style="rounded,filled", fillcolor="#ffffff", color="#3b3f45", penwidth=1.1, margin="0.14,0.07"];
  edge  [fontname="Times", fontsize=13, color="#5b6068", arrowsize=0.7, penwidth=1.0];
"""

SYSTEM = """digraph G { rankdir=TB; %s
  cam [label="Camera\n(CSI, 64° FOV)"]; lid [label="2 × 2-D LiDAR\ntop (horizontal) · front (vertical)"];
  prop [label="IMU · barometer · encoders · GNSS"];
  {rank=same; cam; lid; prop;}
  subgraph cluster_pi { label="Raspberry Pi 5  ·  ROS 2  ·  ONNX Runtime"; style="rounded"; color="#2a72d6"; penwidth=1.8;
    subgraph cluster_ai { label="Camera AI"; style="rounded,filled"; fillcolor="#eef4fc"; color="#2a72d6";
      tn [label="TerrainNet v3\nP(impassable)"]; pn [label="PersonNet v3\nP(person) + box"];
      tg [label="Temporal gate"]; }
    subgraph cluster_geo { label="LiDAR geometry"; style="rounded,filled"; fillcolor="#f4f5f7"; color="#9aa1aa";
      loc [label="Localisation\nICP + EKF"]; map [label="3-D map →\nheatmaps → A*"]; prof [label="Front profile\nobstacle · gap"]; }
    dec [label="Decision tree\n(LiDAR first,\ncamera confirms)", fillcolor="#fff4ec", color="#e3562a"];
    fsm [label="Mission state machine\n+ safety supervisor", fillcolor="#fff4ec", color="#e3562a"];
  }
  pico [label="Pi Pico\nservos · wheel motors"]; fc [label="Flight controller\nESC + BLDC"];
  hailo [label="optional Hailo-8L AI HAT+\n(runs the camera AI)", style="rounded,dashed", color="#9aa1aa"];
  {rank=same; pico; fc; hailo;}
  cam -> tn; cam -> pn; tn -> tg; pn -> tg; lid -> loc; prop -> loc; lid -> prof; loc -> map;
  tg -> dec; prof -> dec; dec -> fsm; map -> fsm; fsm -> pico; fsm -> fc;
}""" % STYLE

PIPELINE = """digraph G { rankdir=TB; %s
  subgraph cluster_d { label="1. Data"; style="rounded"; color="#9aa1aa";
    p365 [label="Places365 photos\\n2,700 · 27 scene types"]; pf [label="Penn-Fudan photos\\n170 · 423 people"];
    sim  [label="Sim v3 capture\\n8 missions · 9,768 frames\\ndomain randomisation", fillcolor="#eef4fc", color="#2a72d6"];
    lab  [label="Auto-labels\\nterrain: front-LiDAR profile\\nperson: 3-D box + ray-cast visibility", fillcolor="#eef4fc", color="#2a72d6"]; }
  split [label="Splits by mission\\n(no frame leakage)"];
  subgraph cluster_t { label="2. Training"; style="rounded"; color="#9aa1aa";
    tt [label="TerrainNet v3\\nMobileNetV2, last 4 blocks\\nAdamW · cosine · label smoothing"]; pt [label="PersonNet v3\\nSSDLite fine-tune\\nreal + sim in every batch"]; }
  cal [label="3. Temperature\\ncalibration (T)"];
  exp [label="4. Export\\nONNX FP32 + INT8\\n(NumPy NMS for SSD)"];
  rel [label="5. Reliability suite\\nreal + sim test · 7 corruptions\\ntemporal · INT8 parity", fillcolor="#fff4ec", color="#e3562a"];
  dep [label="6a. Robot\\nRaspberry Pi 5 / ROS 2"]; live [label="6b. Live AI-in-the-loop\\nsimulation (v3 sim)"];
  p365 -> split; pf -> split; sim -> lab -> split; split -> tt; split -> pt; tt -> cal -> exp; pt -> exp; exp -> rel; rel -> dep; rel -> live;
}""" % STYLE

LIVE = """digraph G { rankdir=TB; %s
  subgraph cluster_b { label="Browser: morphobot-sim-v3.0.html (patched copy)"; style="rounded"; color="#2a72d6"; penwidth=1.5;
    world [label="3-D collapsed building\\n5 storeys · 3 survivors · fire"]; rcam [label="Onboard camera render\\n448 × 252, robot's mount pose"];
    bridge [label="Bridge (web/mbai.js)\\ntemporal gate · live panel\\ncamera degradation tests", fillcolor="#eef4fc", color="#2a72d6"];
    dtree [label="Sim decision tree + mission FSM\\n(LiDAR profile + gated AI outputs)"]; robot [label="Robot motion\\ndrive · crouch · crawl · fly"]; }
  subgraph cluster_s { label="Python: scripts/sim_ai_server.py"; style="rounded"; color="#e3562a"; penwidth=1.5;
    tn [label="TerrainNet v3\\nP(impassable) + evidence map"]; pn [label="PersonNet v3\\nP(person) + box"]; log [label="Session log (CSV)\\nevery analysed frame"]; }
  world -> rcam -> bridge; bridge -> tn [label="raw RGBA frame\\n(HTTP, localhost)"]; bridge -> pn; tn -> bridge [label="JSON"]; pn -> bridge;
  tn -> log [style=dashed]; bridge -> dtree [label="MODEL DECIDES\\n(or watches)"]; dtree -> robot -> world;
}""" % STYLE


def render(name: str, src: str):
    """dot -> SVG, then rasterise the SVG in headless Chrome (Graphviz's own PNG renderer cannot see the Windows
    fonts and falls back to a monospace face; Chrome renders the SVG text in Times New Roman)."""
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / f"{name}.dot").write_text(src, encoding="utf-8")
    svg = OUT / f"{name}.svg"
    subprocess.run(["dot", "-Tsvg", str(OUT / f"{name}.dot"), "-o", str(svg)], check=True, capture_output=True)
    from playwright.sync_api import sync_playwright
    html = ("<html><body style='margin:0;background:#fff'>"
            "<style>text{font-family:'Times New Roman',Times,serif}</style>" + svg.read_text(encoding="utf-8") + "</body></html>")
    with sync_playwright() as pw:
        b = pw.chromium.launch(channel="chrome", headless=True)
        pg = b.new_page(device_scale_factor=2.5)
        pg.set_content(html)
        pg.locator("svg").screenshot(path=str(OUT / f"{name}.png"))
        b.close()
    print("wrote", OUT / f"{name}.png")


if __name__ == "__main__":
    render("fig_system_architecture", SYSTEM)
    render("fig_ai_pipeline", PIPELINE)
    render("fig_live_sim", LIVE)
