# UAV-ND drone: master summary (2026-12-12)

> **Snapshot, read before using.** A read-only code audit of commit `e54b1a4` (`main` after PR #20), done by
> AI agents on 2026-12-12 to give the whole team the same context. It is not a team decision. Taken **before** the
> Cube↔Jetson link moved to TELEM2 (PR #22), so mentions of the Cube's USB link, `SR0_*` and the inode watchdog are
> out of date. Line numbers drift: **re-check a finding against the current code before acting on it**, and keep
> the TODO(verify) marks. `graphify-out/` was a local graph, not in the repo.
>
> **Status since the audit:** the code cited by findings 1 and 3 is unchanged on `main`. Finding 2 confirmed on the
> live Cube parameters (2026-12-12 backup: `FS_GCS_ENABLE` 0, `BATT_LOW_VOLT` 10.5, `BATT_CRT_VOLT` 0,
> `FENCE_ENABLE` 0). All three are tracked as must-fix-before-flight in [12 Open items](../../12-open-items.md).

Based on seven read-only audits (files 01–07 in this folder). The two findings marked **[verified]** were re-checked against the code by hand; everything else is the agents' reading, with their own TODO(verify) marks kept.

## 1. What the system is

Python ROS 2 stack on a Jetson Orin Nano, flying a Cube Orange (ArduCopter 4.6.3) in GUIDED mode:

`D435i → cuVSLAM → vio_mavros_bridge → EKF3 set 2` and `mission_core → CommandGate → FcCommander → MAVROS → Cube`, with `die_detector` (Arducam + YOLO dice_v3) feeding `/uav/die/target`. RC SD (ch6) starts/aborts. Everything under `packages/*` (TypeScript) is upstream ground-robot code that does not fly the drone.

Current capability: MVP 2, a 7×7 m sweep, centre over the red die, hover, return. 98 pure-Python tests pass (13 uav_gnc, 65 uav_mission, 20 uav_vio), only after installing pyyaml (undeclared).

## 2. Fix before adding features (ranked)

| # | Finding | Report |
|---|---|---|
| 1 | **[verified] Link loss ends in a hovering drone.** FAILSAFE → LAND is sent while the link is down, so it never reaches the Cube. When the link returns, LAND only allows mode LAND (`mission_core.py:56`), so the pilot-override rule (`:252`) sees GUIDED and moves to PILOT (terminal). LAND is never resent. The existing test uses a 5 s outage, just under the threshold. | 01 |
| 2 | **No backstop if the Jetson stops.** Cube holds the last GUIDED target; `FS_GCS_ENABLE 0`, `BATT_LOW_VOLT 10.5` is a 3S value on a 6S pack, no fence (2026-11-09 parm file; live params TODO(verify)). A restarted mission node refuses to start while armed. | 01, 02 |
| 3 | **[verified] VIO gap gate lets big jumps through.** Allowed step = `max_speed × dt + margin` (`vio_bridge_core.py:242`), so after a 5 s cuVSLAM dropout 35 m passes. The agent's probe produced an 8.2 m + 90° jump to the EKF with zero jumps counted. | 02 |
| 4 | Nothing on the Cube switches VIO → flow on its own (EKF3 behaviour TODO(verify) in SITL). If MAVROS/USB/Orin dies, the EKF stays on VIO with no data. | 02 |
| 5 | `max_speed` bounds velocity setpoints only, not position targets or RTL. `square_10m_fast_vio.yaml` (`path_speed 0`) flies at the Cube default (~10 m/s). | 01, 06 |
| 6 | No pose freshness check in flight (stale pose disables altitude/radius clamps); CENTER keeps steering ~2 s on a lost die; pilot-override check pauses 3 s after every state change; NaN passes the clamps. | 01 |
| 7 | Camera/cuVSLAM config, launch file and Dockerfile exist only in `~/vio_config` on the Orin. Not backed up in the repo. | 02 |
| 8 | Boot scripts delete old logs/bags (60 boot, 40 run folders), contradicting wiki rule 9 "never delete recorded data". | 06, 01 |
| 9 | Detection at sweep height: a die is ~19 px at 3 m after resize, training data was at ~1.5 m. Risk of a full sweep seeing nothing. mAP 0.941 is optimistic (neighbouring-frame leakage into val, no test set). | 03 |
| 10 | Undeclared pyyaml dependency; code defaults differ from yaml (bridge camera pitch 30° vs real −0.6°) so starting without `vio_bridge.yaml` gives a tilted world. | 07, 06 |

Also: ROS domain 0 with host networking (anyone on the Wi-Fi can publish), a typo in `~/.uav_mission` silently flies the default square, and the generic `synapse-claude-code` MCP server (ungated `ros2_service_call`/`ros2_param_set`) must never run on the drone.

## 3. Strengths to keep

- Pure-Python cores (`mission_core`, `vio_bridge_core`, `guidance`, `rc_trigger_core`) with thin ROS wrappers, all unit-tested.
- Single commander (`FcCommander`) with allowlist and clamps; CommandGate dedupes and retries.
- Test → SITL → bench → flight process, every mission yaml loaded in a test, strong wiki with a changelog line per PR.
- Verified-correct geometry (`die_geometry`), frames and ENU→NED conventions (03, 01). Parameter names in `cube_gps_denied.parm` all appear in the 4.6.3 dump.
- Drone MCP package design principle (coarse verbs, no raw velocity).

## 4. Where the competition stands (04)

Of 45 requirements checked against the rules PDF v0.4, only three are done: no GPS, no beacons/calibration points, configurable time limit. Missing: leader intent and replan (target colour is a fixed launch parameter, `die_detector.py:81`), NFC (all nine behaviours), claw, start-zone landing (return is the Cube's RTL to the arming point), field frame/start corner, Appendix B logging, obstacle avoidance, Akida (×2 score).

Trap for whoever extends `mission_core`: every new state must be added to `ALLOWED_MODES` and `GUIDED_FLIGHT`, or it raises `KeyError` (line 252) or silently skips the failsafe/battery/abort rules.

Agent 04's recommendations (labelled by it as judgement, not team decisions): ST25R200 NFC on a small MCU that also drives claw and indicator; 1–1.5 B LLM on CPU plus a rules parser; YOLO to TensorRT (GPU already 90–94 % busy); Akida as a colour classifier on YOLO crops; torque-limited smart-servo claw; dedicated Wi-Fi for the leader link. Hard date: spectrum plan due to the mentor 2027-01-31. Qual Test and regional attachment not yet released.

Kill switch: SD (ch6) goes through Orin software (`rc_trigger_core.py:69-71`), so it cannot be the kill switch. Team decision still open.

## 5. Upstream TypeScript layer (05)

- `packages/synapse-drone-claude-code` calls `/drone/*` and `uav_msgs/*` that don't exist; real interface is `/uav/mission/start|abort` (Trigger) and `/uav/mission/state` (JSON). It also offers takeoff/navigate, which wiki rule 4 forbids. Suggested rewrite: `mission_start`, `mission_abort`, `mission_state`, `mission_set_intent`, snapshot.
- Zenoh (upstream default) has stub service/action calls; only rosbridge or local can carry `/uav/mission/*`.
- OpenClaw routes use `requireAuth:false` with state-changing GETs; rosbridge/Zenoh unauthenticated; several runtime internet paths (marketplace, HuggingFace, cloud adapters) conflict with rule R4.
- No node_modules, so no real `tsc` build was run.
- There is no on-edge LLM host in the repo.

## 6. Repo hygiene and process (07)

- 1,193 tracked colcon files under `build/`, `install/`, `log/` (62 % of tracked files); ~21 MB `.pt` weights incl. a duplicate `dice_v3.pt`; an NVIDIA `.deb` in object-detection. No real secrets found (paths only checked).
- No CI. About 75 % of drone commits come from one shared account. Nothing merged since 2026-12-04; open PR #18 conflicts with the new `13-competition.md`.
- 15 doc-drift items (wiki says 79 tests, actual 98; stale repo URL with hard-coded paths in `sweep_center_vio.yaml` and `die_detector.py`; changelog dates).
- Coverage gap: nothing that talks to the Cube or ROS is tested (`FcCommander`, `mission_node`, `die_detector`, `vio_mavros_bridge`, `rc_trigger_node`).

## 7. Suggested order of work (for you to approve; nothing started)

1. Fixes 1, 2, 3, 5, 6 above, each with a regression test (add a >6 s link-outage test and a gap-jump test first; they should fail today). Then SITL, then bench.
2. Add pyyaml to `package.xml`, back up `~/vio_config` into the repo, stop the log/bag auto-deletion, fix `.gitignore` and untrack `build/ install/ log/`.
3. Add tests for `FcCommander` (mock MAVROS) before extending it.
4. Then the competition features in the agent-04 phase order (state-machine `competition` profile, intent path, NFC gating on colour, start-zone landing, logging).

## 8. What I did not verify

Nothing was run on the Orin, SITL, or the Cube; ArduPilot/MAVROS behaviour claims are TODO(verify) in the reports. TypeScript was never compiled. Agents 03/04 skimmed a couple of files rather than reading every line (noted in their reports). The unverified 15-item doc-drift and hygiene lists come from agent 07 and were not re-checked by me.

Reports: 01 flight control · 02 VIO/boot · 03 perception · 04 competition gap & design · 05 Synapse TS · 06 interface control document · 07 process/tests/hygiene.
