# 12 Open items and known issues

[← wiki home](README.md)

Update this list when something is done or found. Dates are when it was raised.

## Must fix before flight (code audit 2026-12-12)

From the [2026-12-12 code audit](audits/2026-12-12/00-MASTER-SUMMARY.md). Each needs a regression test, SITL and a bench run before the next flight.

| Item | Notes |
|---|---|
| **FC link loss ends in a hovering drone** | FAILSAFE sends LAND while the link is down, so the Cube never gets it. When the link returns the Cube is in GUIDED, `LAND` allows only mode LAND (`ALLOWED_MODES`, `mission_core.py`), so the pilot-override rule moves to PILOT (terminal) and LAND is never resent. The existing test's 5 s outage is just under the threshold. [Audit 01](audits/2026-12-12/01-flight-control-audit.md) |
| **No Cube backstop if the Jetson stops** | Live params 2026-12-12: `FS_GCS_ENABLE` 0, `BATT_LOW_VOLT` 10.5 (3S value on 6S), `BATT_CRT_VOLT` / `BATT_FS_CRT_ACT` 0, `FENCE_ENABLE` 0. Team decision on values; humans set them in Mission Planner (rule 1). [Audit 01](audits/2026-12-12/01-flight-control-audit.md), [02](audits/2026-12-12/02-vio-boot-audit.md) |
| **VIO gap gate lets big jumps through** | Allowed step is `max_speed * dt + step_margin` (`vio_bridge_core.py`), so after a 5 s cuVSLAM dropout ~35 m passes; the audit's probe sent an 8.2 m + 90° jump to the EKF with zero jumps counted. [Audit 02](audits/2026-12-12/02-vio-boot-audit.md) |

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
| 2026-11-17 | ARK Flow / rangefinder position offsets (FLOW_POS_*, RNGFND1_POS_*) not measured |
| 2026-11-17 | Orin in 25 W mode with dynamic clocks; pinning clocks might steady cuVSLAM rate (untested) |
| 2026-11-18 | Bluetooth SSH written (`orin_setup/bluetooth_ssh/`), not installed or tested |
| 2026-11-08 | Orin has no RTC battery: clock reads 1969 without network |
| — | `packages/ros-camera/src/vio/CLAUDE.md` describes the OpenVINS era and is partly outdated; the wiki is current |
| — | Root `CLAUDE.md` / `AGENTS.md` describe upstream Synapse (ground robot), not the drone |
