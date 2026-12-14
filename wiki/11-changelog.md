# 11 Changelog

[← wiki home](README.md)

Newest first. One line per change; PR numbers in brackets (merge dates in UTC). Add a line with every PR that changes behaviour.

## 2026-12

| Date | Change |
|---|---|
| 2026-12-13 | Docs coherence pass: small-grid mission file comments describe the 2 × 2 m area (they still said 3 × 3 m); root README status updated to December (die search flown); flight operations lists the small grid's clear area. [#44] |
| 2026-12-11 | Small grid search area 3 × 3 m → **2 × 2 m** (lanes 1 m apart, 2.5 m box; file name unchanged). Die detector falls back to any `/dev/v4l/by-id/usb-Arducam*` device when the configured one is missing (the Arducam loses its serial in the by-id name at USB 2). First real flights of the small grid logged: 1 full success in 3; centring sway and a hard landing after a takeover in test 3. [#42] |
| 2026-12-11 | Small grid: Arducam frames **decoded** 10 → 5 per second (`capture_fps: 5.0`, same as the YOLO rate; the camera itself still sends 10) to free more CPU for cuVSLAM (still ~24 Hz with VIO pauses at 10). [#42] |
| 2026-12-11 | Die detector: `capture_fps` (default 10) decodes at most 10 Arducam frames a second (grab all, decode every third) to stop starving cuVSLAM; live-video page polls one newest frame at a time and retries (the MJPEG page froze); status reports `camera_sent_fps`. Bench test of the small grid logged (LAND did not auto-disarm; SD abort arrived while already landing). [#42] |
| 2026-12-11 | Small grid: die detector limited to 5 Hz (`rate_hz` 10 → 5) after YOLO at 10 Hz slowed cuVSLAM from 29 to ~24 Hz with 0.3–0.6 s VIO pauses on the bench. [#42] |
| 2026-12-11 | MVP 2 small grid: `sweep_center_3m_vio.yaml` (1.75 m high, 3 × 3 m area centred on takeoff, 2 lanes 1.5 m apart, 3.5 m box), unit test with the die at corners/edges/centre, SITL run passed. Die detector: **live annotated video in a browser** (MJPEG on port 8081, mission state in the overlay, `stream_*` settings), readable overlay at 640 px, quiet exit on SIGTERM; `check_mission.sh` prints the video address. [#42] |
| 2026-12-10 | Remote access: Tailscale installed on the Orin (`ssh uav-nd-orin@uav-nd-orin`, starts at boot); USB-C re-checked (charge-only cable was the problem; VPN note); Bluetooth access point confirmed running, not yet paired. Wiki page 05 access table + troubleshooting. [#43] |
| 2026-12-03 | MVP 2 die detector bench test: Arducam set by its fixed `/dev/v4l/by-id/` path in `sweep_center_vio.yaml`; Ultralytics + CUDA PyTorch in `~/yolo_venv`, YOLO 10 Hz on the GPU next to cuVSLAM (29 Hz). [#20] |
| 2026-12-03 | **MVP 2, sweep and center** (`sweep_center_vio.yaml`): sweep a 7 × 7 m area centred on the takeoff spot, centre on the `target` die, hover 30 s over it, RTL. `center_end: hover_rtl` / `center_hover_s` in the mission; new `die_detector` node (Arducam + YOLO `dice_v3` → `/uav/die/target`, tilt-corrected, `/uav/die/status`, debug video), started by `start_mission.sh` for sweep missions, checked by `check_mission.sh`; Ultralytics in its own venv `~/yolo_venv`. Unit- and SITL-tested; detector not yet run on the Arducam. [#19] |
| 2026-12-03 | PR #9 (`dice-tracking-sim`) closed unmerged: its dice work was already on `main` via #6; its only remaining change was #15's revert of the drone-height code. |

## 2026-11

| Date | Change |
|---|---|
| 2026-11-23 | New wiki page 13 *Testing the fast mission* (stages, bench steps, results); props-off bench test of the fast square passed (steps 3, 4, 5); checklist F1 step 5 clarified (throttle down, how to disarm after a takeover). [#18] |
| 2026-11-23 | `check_mission.sh` reports READY after a finished run (DONE/PILOT/ABORTED, disarmed, SD LOW) instead of failing. [#18] |
| 2026-11-23 | Rule added to `CLAUDE.md`, `AGENTS.md` and the wiki: every PR into `main` carries its wiki update; after merges, check every merged PR is in this changelog. [#17] |
| 2026-11-23 | Diagrams redrawn in Mermaid (README system + flight flow; wiki: navigation sources, boot services, VIO pipeline, bridge states, mission state machines, mission start sequence, development loop). [#16] |
| 2026-11-23 | Root `README.md` rewritten as the UAV-ND project overview (research, competition, codebase, wiki, credit to Corebrum Synapse); upstream README kept as `SYNAPSE_README.md`. [#14] |
| 2026-11-23 | Wiki created (`wiki/`). [#13] |
| 2026-11-23 | Fast 10 m square at 3 m: `path_mode: waypoints` (corner by corner, Cube plans each leg), `path_speed: 0.0` = Cube default speed (~3.8 m/s on 10 m sides), real-flight steps 1.0 → 2.0 → 0.0; `FcCommander.do_speed` (MAV_CMD_DO_CHANGE_SPEED); bridge jump gate 4 → 7 m/s; `select_mission.sh` / `~/.uav_mission` choose the boot mission. Decision: no Mission Planner parameter changes. [#13] |
| 2026-11-19/20 | **First autonomous 3 m square on VIO flown: complete success.** |
| 2026-11-19 | Autonomous 3 m VIO square started at boot by RC ch6 (`uav-mission` replaces `uav-fclink` at boot, `check_mission.sh`, per-boot log files); SITL kit in `uav_mission/sitl/`. [#12] |
| 2026-11-19 | Per-boot service logs (`boot####_*`); SSH over Bluetooth setup (not installed yet). [#11] |
| 2026-11-19 | Recordings numbered `run####` instead of dated (Orin clock reads 1969 outdoors). [#10] |
| 2026-11-19 | Teammates: dice detection YOLO model + tools in `packages/object-detection/` [#7]; drone-height die tracking in `die_tracking/` [#6, #8] (#6 merged by mistake, left as is). |
| 2026-11-18 | Outdoor flight on VIO, first LOITER on VIO (~0.2 m hold). |
| 2026-11-18 | `uav-fclink` boot service (read-only MAVROS + bridge + recorder, Cube-replug watchdog), `check_all.sh`. [#5] |
| 2026-11-18 | GPS-denied Cube settings file `cube_gps_denied.parm`, final D435i mount in the bridge, camera and cuVSLAM boot services with checks. [#4] |
| 2026-11-17 | Bench carry test on VIO passed. |
| 2026-11-13 | First real flights (manual, ARK Flow). |
| 2026-11-12 | MVP mission packages (`uav_vio`, `uav_gnc`, `uav_mission`), Cube parameter backup + checker, RC ch6 start [#1]; drone MCP tools `packages/synapse-drone-claude-code` [#2]. |
| 2026-11-09 | Airframe bench test: VIO fused on set 2 after restoring reverted parameters. |
| 2026-11-08 | Mission profiles hover / square / sweep-and-return; GPS-denied EKF origin in PREFLIGHT; mission tested in ArduCopter 4.6.3 SITL. |
| 2026-11-07 | Design decisions: ArduPilot + MAVROS (not PX4), switchable EKF sources, Jetson command scope, packages `uav_vio` / `uav_gnc` / `uav_mission`. |
| 2026-11-04 | cuVSLAM stereo-inertial live on the D435i (OpenVINS abandoned). |
