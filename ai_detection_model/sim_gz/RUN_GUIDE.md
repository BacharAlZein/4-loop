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
| **1137** | **scenario**: building 137 + a 14-15 cm ridge of rubble across floor 0 at x = 5.1 m (no way round it): the real robot must fly over it on the same floor (`tools/make_world.py`, `SCENARIOS`) | demo of the same-floor flight |
| **2137** | **test site**: building 137 in a yard. The robot starts on the team's base pad 6.5 m west of it (tent, generator, vehicle, barriers). 3 entrances: the west door buried by a 0.5-1 m heap of masonry, south doors A (x 2.2) and B (x 9.0, small rubble in front). The robot finds the entrances itself, goes in, searches and returns to the base (`tools/make_world.py`, `SITES`; `ai/site_mission.py`) | demo of entry choice and return to base |
| **3138** | **test site with designed barriers**: building 138 (tidied: rubble 0.6-1.4 cm chips, its debris pile a solid 1.2-1.6 m heap, no tilted slab), base 5 m NORTH. Way in: north door A, whose lintel has fallen 0.6 m in front of it onto two debris blocks (underside 0.50 m): **crouch** under it to enter. North door B and the west door are buried (1.3-1.7 m). Inside: the building's own beam (0.50 m: **crouch**) and a debris ridge 0.36-0.42 m high wall to wall across the east room at x = 8.9 m: **fly over** it to reach the east room and the slab opening | demo: crouch in, fly over inside |
| **3139** | **test site with designed barriers**: building 139 (tidied the same way), base 5 m EAST. Way in: a new east door behind a U of debris 0.40-0.45 m high, 2.4 m out from the facade and closed to it: **fly over** to enter. The west door and a new south door are buried. Inside: a beam fallen across the partition doorway onto two debris blocks (underside 0.50 m): **crouch** to reach the west room | demo: fly over to get in, crouch inside |

The final recordings (14/12) use **137** (floor change through the slab opening) and **1137** (137 + the ridge:
same-floor flight over rubble), the buildings the real-robot executor was tuned and checked on. Another seed may show
a case the executor has not met yet (watch the `unresolved` count in the result JSON). 1137 is a test scenario
built for the demo (an added ridge), not one of the random test buildings: say so when it is shown.

## 2. Start the building (Gazebo + bridge)

```powershell
$SEED = 138
Start-Process wsl -ArgumentList "-d Ubuntu-24.04 -u root -- bash $W/sim_gz/run_mission_sim.sh $SEED --demo"
```

- `--demo`: presentation world (same building + a follow camera behind the robot + the real v1.6 robot model).
  Leave it out for a plain, faster world without video camera.
- `--gui`: also open the Gazebo 3-D window (heavy on a laptop GPU).
- Wait about **40 s** until the WSL window prints `bridge ready on port 5599`.
- **Restart it (step 4, then step 2) before every recording.** Gazebo's memory grows by about 1.5-2 GB per
  recorded mission; with WSL's 7.6 GB a second or third mission in the same session can run out of memory and the
  simulator stops answering (the mission then stops with `simulator lost` after 3 failed observations).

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
| `--no-anim` | quick test: no animation (with `--smooth --v16-trace` the real-robot trace is still written, for an offline check with `v16_replay.py`); 1-3 min |
| `--tag _name` | suffix for the output files, so runs do not overwrite each other |
| `--battery 300` | test site only: the mission time the battery allows, in s (default 900, the 15 min budget). The robot returns when the time left only just covers the way back (x 1.25 + 45 s) |

A recording with `--demo` takes about **15-20 min** (the mission itself is about 4-6 simulated minutes since the
14/12 search rules; up to 50 min if it searches longer). Without `--demo` a mission takes a few minutes.
Missions vary from run to run (the simulator's timing changes what each scan sees): record two takes and keep the
better one if it is for a presentation.

Outputs, in `outputs/search/`: `gz_mission_s<SEED>_ai_search<tag>.mp4` (video, kept local),
`.json` (all numbers), `_report.txt` (INSARAG-style report), `_dashboard.png`, `_report_card.png`.

### Test site 2137: entrances and return to base

```powershell
Start-Process wsl -ArgumentList "-d Ubuntu-24.04 -u root -- bash $W/sim_gz/run_mission_sim.sh 2137 --demo"
python sim_gz/ai/gz_mission.py --seed 2137 --demo --v16-trace --tag _site
python sim_gz/ai/gz_mission.py --seed 2137 --demo --v16-trace --battery 300 --tag _site_battery
```

Any world with a `site` entry in its JSON runs this way (`--start` is ignored there). The mission has four phases,
shown on the dashboard: ENTER (find the entrances, survey round the building if none is open, go in through the
quickest open one), SEARCH (the unchanged AI search), RETURN (search complete, or the battery reserve: fly down if
upstairs, then the quickest known way to the base, through any door), DONE. The map shows the base pad and the
entrances (green open, red blocked, grey not seen well enough); the report has an ACCESS line (every entrance and its
status, the one used) and a RETURN line (back at base or not, the way out, how long the way back took).
Assumptions [A]: the building's walls are straight and axis-aligned in the robot's map (it is put down facing the
building), and the building is the only structure at the site taller than 2.35 m.

### Test sites 3138 / 3139: designed barriers (crouch under, fly over)

```powershell
Start-Process wsl -ArgumentList "-d Ubuntu-24.04 -u root -- bash $W/sim_gz/run_mission_sim.sh 3138 --demo"
python sim_gz/ai/gz_mission.py --seed 3138 --smooth --no-anim --v16-trace --tag _t      # quick test, 2-4 min
python sim_gz/ai/v16_replay.py outputs/search/gz_mission_s3138_ai_search_t_v16trace.pkl   # real robot, offline
python sim_gz/ai/gz_mission.py --seed 3138 --smooth --video --v16-trace --tag _rec      # recording, ~16 min
```

(3139 the same way; restart the simulator before each recording.) The worlds' JSON lists the designed barriers
(`site.barriers`: name, CROUCH / FLY OVER, where). `v16_replay.py` and a live recording's JSON
(`real_robot_barrier_check`) match every mode change of the real robot to them: a floor flight belongs to the slab
opening, anything else is "NOT AT A BARRIER" (the check for "no random transitions"). If you change
`make_world.py`, delete `data/sim_gz/trav_cache/labels_s<seed>.npz`: the truth map used for scoring is cached.
Final takes (16/12): `gz_mission_s3138_ai_search_rec5.*` and `gz_mission_s3139_ai_search_rec.*`.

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
`--return-base` = after the search the robot drives back to where it was put down (flying down first if upstairs),
or earlier when the time left only just covers the way back; adds the share back at the start and the way-back time.
`--pose-err` adds position error. This mode is not in the live Gazebo mission yet.
