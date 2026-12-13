# How to run the Gazebo rescue simulation

Two windows: **WSL** runs Gazebo and the sensor bridge, **Windows PowerShell** runs the AI and records the video.
Every command below is typed in **PowerShell**, from the `ai_detection_model` folder.

## 0. One-time check

```powershell
cd <your clone>\4-loop\ai_detection_model
wsl -l -v                      # Ubuntu-24.04 must be listed
python -c "import torch, onnxruntime, cv2; print('ok')"
```

Set this once per PowerShell window (it is this folder as WSL sees it):

```powershell
$W = "/mnt/" + (Get-Location).Path.Substring(0,1).ToLower() + ((Get-Location).Path.Substring(2) -replace '\\','/')
```

## 1. Pick the building (the seed)

The seed is the building. Each number gives a different random two-storey collapsed building: layout, slab opening,
partitions, low beam, debris, rubble, 2-4 survivors (lying, standing, slumped, partly buried), textures, lights.
A missing building is generated automatically the first time.

| Seeds | What they are | Use for results? |
|---|---|---|
| 100-131 | training buildings (the networks learned on these) | **no** |
| 132-135 | validation buildings | no |
| **136-139** | **test buildings**, never seen in training | **yes** |
| **300-399** | new unseen buildings (also used by the 100-building benchmark) | **yes** |
| any other number | a new random building | yes |

All recordings so far used **137** because it is the building the real-robot executor was tuned and checked on.
Another seed may show a case the executor has not met yet (watch the `unresolved` count in the result JSON).

## 2. Start the building (Gazebo + bridge)

```powershell
$SEED = 138
Start-Process wsl -ArgumentList "-d Ubuntu-24.04 -u root -- bash $W/sim_gz/run_mission_sim.sh $SEED --demo"
```

- `--demo`: presentation world (same building + a follow camera behind the robot + the real v1.6 robot model).
  Leave it out for a plain, faster world without video camera.
- `--gui`: also open the Gazebo 3-D window (heavy on a laptop GPU).
- Wait about **40 s** until the WSL window prints `bridge ready on port 5599`.

## 3. Run the mission (choose the circumstances here)

```powershell
python sim_gz/ai/gz_mission.py --seed $SEED --demo --v16-trace --tag _s$SEED
```

`--demo` = smooth motion + live dashboard window + MP4. Add any of these to change the circumstances:

| Option | Effect |
|---|---|
| `--noise 1` | default: v3.1 sensor and motion noise (LiDAR 2 cm + 1 % dropout, odometry and gyro drift) |
| `--noise 0` | perfect sensors and odometry (best case) |
| `--noise 2` | twice the v3.1 noise (harsher conditions) |
| `--no-slam` | odometry only, no LiDAR scan matching (shows how far the position drifts) |
| `--policy frontier` | simple frontier exploration instead of the AI search (baseline to compare) |
| `--start spawn` | start on the street outside instead of just inside the door (TravNet was not trained outdoors: expect errors) |
| `--speed 8` | faster animation in the video (default 4 × the robot's real speed) |
| `--no-v16` | do not draw the real v1.6 robot (AI robot only, faster) |
| `--tag _name` | suffix for the output files, so runs do not overwrite each other |

A recording with `--demo` takes about **45 min** (the mission itself is about 9 simulated minutes). Without
`--demo` a mission takes a few minutes.

Outputs, in `outputs/search/`: `gz_mission_s<SEED>_ai_search<tag>.mp4` (video, kept local),
`.json` (all numbers), `_report.txt` (INSARAG-style report), `_dashboard.png`, `_report_card.png`.

## 4. Stop

```powershell
wsl -d Ubuntu-24.04 -u root -- bash $W/sim_gz/stop_sim.sh
```

If WSL hangs (a "timed out" error): `wsl --terminate Ubuntu-24.04`, then start again from step 2.

## 5. Several buildings in a row (no video)

```powershell
powershell -File sim_gz\run_live_eval.ps1 -Tag _test 136 137 138 139
```

Starts and stops the simulator for each building; logs in `outputs/pipeline_logs/`, results in `outputs/search/`.

## 6. Smoke / dust / darkness and 100 buildings (fast benchmark, no Gazebo)

```powershell
python sim_gz/ai/bench_search.py --seeds 300-399 --tag _clear
python sim_gz/ai/bench_search.py --seeds 300-399 --recall-scale 0.4 --tag _smoke
```

`--recall-scale 0.4` = the person detector finds only 40 % of what it normally does (smoke, dust, darkness).
`--pose-err` adds position error. This mode is not in the live Gazebo mission yet.
