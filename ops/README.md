# MorphoBot Ground Station: control room (Instruction.md §3)

The control room is a separate program on its **own port (8766)**, apart from the simulation (8765). Each operator
opens it on their own laptop. Everyone sees the same live mission; one operator at a time commands the robot.

```powershell
node C:\cloud\fyp\4-loop\ops\server.mjs            # --port 8766 --host 0.0.0.0
```

Open `http://localhost:8766/`. Other laptops on the same Wi-Fi use the address the server prints at start-up. Then
start the simulation (`morphobot-v5.0`, see its README). It connects by itself.

No npm packages: plain Node (≥ 18). The transport is HTTP + Server-Sent Events. For the real robot (Pi 5 ↔ laptops
over Wi-Fi), this is an assumption **[A]**.

## What it does (mapped to Instruction.md §3)

| § | Item | Where |
|---|---|---|
| 3.1 | Several operators, each on their own laptop, all in sync | Every operator gets the same live stream. The roster shows names, roles and who holds control |
| 3.1 | Position, heading, path history, status | The robot is an arrow on its floor's map, with its path so far (yellow) and its planned route (green on the ground, blue dashed in the air). The building section on the left shows which floor it is on |
| 3.2 | Thermal / heat view | **There is no thermal camera on the hardware.** The heat layer shows what the barometer felt along the robot's track, and its hot-air flags appear as hot spots that operators mark as "fire" or "not fire". A thermal camera is listed as *not fitted (proposed)* |
| 3.3 | LiDAR map streaming + storage | The robot's own map for each floor (free / crouch / fly-over / wall / no floor / searched by camera) streams every 2 s. It is stored in `data/<mission>/maps/` (latest, plus an archive copy every 60 s) |
| 3.4 | Victim reports | Each report has an ID, the mission time, the floor + x, z on our map ± error, PersonNet confidence and a camera still. Operators confirm or reject it; the shared list and the map update for everyone |
| 3.5 | Robot feedback | Battery % and estimated time left before the return reserve, link strength (modelled), sensor health (LiDAR return rates, camera/networks, barometer), coverage per floor, hazards and alerts (heat, smoke, bumper, stuck, low battery, time), and the mission log |
| 3.5 | Live camera | One frame per second from the robot's camera, the same frame the networks see |
| 3.6 | Commands | Pause, resume, return to base, send to a point (click), search an area again (click), no-go area (drag), emergency stop, drive by hand (W/A/S/D, T take off or land, C crouch, Q/E/R/F in the air) |
| 3.6 | Single controller, roles, handover | The server enforces it. The lead gives or takes control; analysts can ask for it; observers only watch. The e-stop works for every operator. Control goes back to the lead if the controller disconnects |
| 3.6 | Safety | The robot's own checks stay on whoever drives: the bumper, and the drop check before mapped holes. Link failsafes are in the sim (see the v5.0 README). In the air the e-stop lands in place; it never cuts the props mid-air [A] |
| 3.6 | Command log | Every command is stored with the operator's name, an ISO timestamp, the mission time and its delivery status (sent / received / no ack / robot offline) |
| 3.7 | Storage | `data/<mission>/`: `mission.json`, `events.jsonl`, `commands.jsonl`, `telemetry.jsonl` (1 Hz), `victims.json` (with stills), `hotspots.json`, `maps/`. `GET /api/missions` and `/api/missions/<id>` serve them back for review |

## Demo: two operators and a control handover

1. Start both servers and the simulation (`?seed=3`).
2. Laptop A joins as **lead** ("Bashar") and gets control automatically.
3. Laptop B joins as **analyst** ("Ali"). Ali's command buttons are greyed out. He clicks *Ask for control*.
4. Bashar sees "asks for control" next to Ali and clicks *Give control to Ali*. Both screens show Ali in yellow.
5. Ali uses *Send robot to a point* on the floor map. The robot plans a route and goes.
6. Bashar (no control) presses **Emergency stop**. It works, because the e-stop is open to everyone. Bashar clicks
   *Take control*, then *Resume*.
7. When a victim report arrives, either operator confirms it. The command log shows who did what, and when.
