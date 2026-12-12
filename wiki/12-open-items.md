# 12 Open items and known issues

[← wiki home](README.md)

Update this list when something is done or found. Dates are when it was raised.

## Next up

| Item | Notes |
|---|---|
| Fly the fast 10 m square | Steps `path_speed` 1.0 → 2.0 → 0.0 (Cube default, ~3.8 m/s); check VIO logs between flights. Needs a ~16 × 16 m clear area. Checklist Part G |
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
| 2026-11-17 | ARK Flow / rangefinder position offsets: set 2026-12-12 (ARK Flow 100 mm in front of center, X 0.1); Z 0.1 not measured yet |
| 2026-11-17 | Orin in 25 W mode with dynamic clocks; pinning clocks might steady cuVSLAM rate (untested) |
| 2026-11-18 | Bluetooth SSH written (`orin_setup/bluetooth_ssh/`), not installed or tested |
| 2026-12-12 | Competition ([13](13-competition.md)): BrainChip Akida form factor, host and which task runs on it (required, score ×2) |
| 2026-12-12 | Competition: NFC reader IC (PN7160 / PN5180 / ST25R200 / other) → driver stack; Type 4 NFC-B support; top-face coverage for the C3 multi-tag bonus |
| 2026-12-12 | Competition: on-drone read indicator (LED/buzzer) not chosen |
| 2026-12-12 | Competition: on-device STT and LLM choice; leader↔drone comms path (RFD900x vs own Wi-Fi link) |
| 2026-12-12 | Competition: claw servo model, control path (Cube AUX vs Jetson GPIO/PWM), squeeze-force limit, grasp-verification method |
| 2026-12-12 | Competition: Cube final position / IMU position offsets (humans set them in Mission Planner) |
| 2026-12-12 | Competition: field-orientation convention for compass/quadrant intents ("north" on the day) |
| 2026-12-12 | Competition: behavior for "remain undetected" abort and for a target change during the NFC read or grasp |
| 2026-12-12 | Competition: which RC switch is the kill switch; the rules' test needs a safe landing within 10 s, and SF (ch5) disarm drops the drone |
| 2026-12-12 | `mvp/uav_simplified_software_architecture_v2.svg` / `v3.svg` show PX4 + uXRCE-DDS + QGroundControl; the drone runs ArduPilot + MAVROS + Mission Planner. Redraw or mark them outdated |
| 2026-12-12 | Cube↔Jetson link is now TELEM2 → FTDI FT232 → `/dev/ttyPixhawk` @ 921600 with HW flow control (Cube micro-USB disconnected; 0 % loss on the autopilot, 2026-12-12); code and `cube_gps_denied.parm` moved to TELEM2 (`serial-hwfc`, `SR2_*`). Not yet run on the Orin; MAVROS reconnect after a Cube reboot over TELEM2 untested |
| 2026-11-08 | Orin has no RTC battery: clock reads 1969 without network |
| — | `packages/ros-camera/src/vio/CLAUDE.md` describes the OpenVINS era and is partly outdated; the wiki is current |
| — | Root `CLAUDE.md` / `AGENTS.md` describe upstream Synapse (ground robot), not the drone |
