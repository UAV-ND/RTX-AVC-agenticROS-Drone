# 12 Open items and known issues

[← wiki home](README.md)

Update this list when something is done or found. Dates are when it was raised.

## Next up

| Item | Notes |
|---|---|
| Fly the fast 10 m square | Bench test passed 2026-11-23. Flights G-1 (1.0) → G-2 (2.0) → G-3 (0.0, Cube default, ~3.8 m/s); check logs between flights; ~16 × 16 m clear area. [13](13-fast-mission-testing.md), checklist Part G |
| MVP 2 small grid (`sweep_center_3m_vio.yaml`, 2 × 2 m) | Flown 2026-12-11, 1 success in 3. **Fix the centring sway** (±0.25–0.5 m left/right in tests 1 and 3 with healthy VIO): proposed `center_kp` 0.6→0.35, `center_kd` 0.1→0, `center_ma_len` 5→2, `center_max_speed` 0.5→0.3; reproduce in SITL with a detection delay first. Before every flight: `sudo jetson_clocks`, `check_cuvslam.sh` ≥ 28 Hz. RTL climbs to 3 m (RTL_ALT) before landing |
| 2026-12-11 | **Test 3 ended in a hard ground impact** after a pilot takeover in ALT_HOLD with the throttle pulled to minimum (−52° / +30° pitch). Inspect props, arms and mounts. Briefing: keep the throttle centred when taking over; start with the mode switch on LOITER |
| MVP 2: sweep and center (`sweep_center_vio.yaml`) | Unit- and SITL-tested with `fake_die`; detector bench-tested 2026-12-03 (Ultralytics installed, Arducam path set, YOLO 10 Hz on the GPU next to cuVSLAM, cuVSLAM 29 Hz). Next: props-off with a real die under the camera (detections, `image_top`: die forward → x grows, left → y grows; yellow scored low on a simulated frame), then fly: hover over a die (detector only) → small sweep → full mission. The search area is 7 × 7 m centred on the takeoff spot (decision 2026-12-03: it takes off anywhere and searches around itself) |
| Precise return to the 5 ft start square | VIO landed 3 cm from takeoff (EKF frame); ground truth not measured yet |
| Decide how AI agents drive the drone | `packages/synapse-drone-claude-code` (PR #2) has tools like `drone_takeoff` / `drone_navigate`, but the 2026-11-07 decision is that agents only start/abort `uav_mission` and read status. Reconcile: map the tools onto `/uav/mission/start|abort` and `/uav/mission/state` |
| Teammates' open PRs | #3 mission-3 reroute helper (`drone-tools`). Update the wiki when it merges. (#15, the revert of #8, was merged into `dice-tracking-sim` only; #9 was closed unmerged, so `main` keeps the height code) |

## Open issues

| Raised | Issue |
|---|---|
| 2026-11-09 | **Battery failsafe not set for 6S** (BATT_LOW_VOLT 10.5, no critical action). EE team; until then crews watch time/voltage |
| 2026-11-09/17 | Cube parameters silently reverted twice; cause unconfirmed (old file in Mission Planner?). Check every flight day |
| 2026-11-13 | "Ground mag anomaly, yaw re-aligned" after every takeoff |
| 2026-11-18 | cuVSLAM variance briefly exceeds the 0.02 gate at takeoff/landing → sub-second bridge holds (tolerated) |
| 2026-11-18 | Baro height lags the rangefinder near the ground → LAND touches down faster than 0.5 m/s |
| 2026-11-18 | Cube IMU heater blocks arming ~2.5 min in the cold |
| 2026-11-19 | Cube `.BIN` for the first autonomous square not collected |
| 2026-11-17 | ARK Flow / rangefinder position offsets (FLOW_POS_*, RNGFND1_POS_*) not measured |
| 2026-12-11 | With the die detector running (YOLO 10 Hz on the GPU) cuVSLAM dropped 29 → ~24 Hz with 9 VIO pauses of 0.3–0.6 s in 2 min (it was 29 Hz on 2026-12-03). Small grid now runs YOLO at 5 Hz; check the effect. Cube stream rates also low this boot (attitude 4 Hz, position 2 Hz): run `check_cube_params.py` |
| 2026-12-11 | **LAND did not auto-disarm on the bench** (props off) for 75 s; on 2026-11-23 it took 4 s. EKF height read ~1.3 m while on the bench under VIO (0.1 m after switching to ARK Flow). Find out why before relying on auto-disarm; meanwhile the pilot disarms with SF (up, then down) once it sits still |
| 2026-12-11 | Arducam missing from USB after every reboot today (3 times); came back when re-plugged. Fix the cable/port before flying |
| 2026-12-11 | A ground station on the Cube's USB (Mission Planner, MAVProxy, `check_cube_params.py`) lowers the running SR0 rates (saved values stay 10). Symptom: `check_fclink` attitude 4 Hz / position 2 Hz. Fix: power-cycle the Cube. Use the telemetry radio for Mission Planner |
| 2026-12-11 | `FLOW_POS_X` / `FLOW_POS_Z` found at 0.1 m (were 0): who set them? Confirm the measured ARK Flow offset |
| 2026-11-23 | cuVSLAM at 22 Hz (normal 26–30) with skipped frames (66 ms between frames) → 0.3–0.5 s bridge holds, 10 in ~30 min on the bench (camera itself 30 fps, 0 drops). Under the fast mission's 1.0 s VIO timeout, but watch it; check Orin load (`tegrastats`) and clocks |
| 2026-11-17 | Orin in 25 W mode with dynamic clocks; `sudo jetson_clocks` pins them (1344 MHz, tried 2026-12-11; resets at reboot) |
| 2026-11-18 | Bluetooth SSH access point installed and running (`uav-bt-nap`, 169.254.77.1); no laptop paired or tested yet. Low priority now that Tailscale + USB-C work (2026-12-10) |
| 2026-11-08 | Orin has no RTC battery: clock reads 1969 without network |
| — | `packages/ros-camera/src/vio/CLAUDE.md` describes the OpenVINS era and is partly outdated; the wiki is current |
| — | Root `CLAUDE.md` / `AGENTS.md` describe upstream Synapse (ground robot), not the drone |
