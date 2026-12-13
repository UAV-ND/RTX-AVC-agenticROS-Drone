# 01 Flight-control audit: uav_gnc + uav_mission core

Repo: `RTX-AVC-agenticROS-Drone`, branch `minjae/experiment` (HEAD e54b1a4). Audit date 2026-12-12. Read-only: nothing in the repo was changed.

Scope, all read in full: `ros2_ws/src/uav_gnc/**` (limits.py, guidance.py, fc_commander.py, tests), `uav_mission/uav_mission/{mission_core,mission_node,rc_trigger_core,rc_trigger_node}.py`, `uav_mission/test/*`, `uav_mission/config/*.yaml`. Also read, because the core depends on them: `uav_vio/uav_vio/fc_status_core.py`, the publish gate in `vio_bridge_core.py`/`vio_mavros_bridge.py`, the publish path in `die_detector.py`, `launch/mission.launch.py`, `systemd/uav-mission.service`, `systemd/start_mission.sh`, and the `.parm` files (`packages/ros-camera/src/vio/*.parm`, `sitl/sitl_gps_denied.parm`).

Paths below are relative to `ros2_ws/src/` unless they start at the repo root.

---

## Summary

The core is small, readable and mostly well built. The state machine is pure Python and deterministic. All FC traffic goes through one narrow class, one-shot commands are retried, and setpoints are streamed. All 78 unit tests pass. The review found **2 critical** and **9 important** problems. Most of them are in the failure paths, not the nominal path:

1. **Critical: a long FC-link loss leaves the drone hovering with nobody commanding it.** If the link is down for longer than `failsafe_hold_s + mode_grace_s` (6 s), the mission goes FAILSAFE → LAND → **PILOT** and never sends LAND. The drone keeps hovering in GUIDED at 3 m. Reproduced against the core (probe 1).
2. **Critical: the Cube has no backstop if the Jetson stalls, crashes or restarts in the air.** In GUIDED the Cube holds the last position target forever (velocity targets stop after `GUID_TIMEOUT` 3 s, then it hovers). The last recorded Cube params (`cube_known_good_2026-11-09.parm`) have `FS_GCS_ENABLE 0`, and `BATT_LOW_VOLT 10.5` is a 3S value on a 6S pack, so the battery failsafe never fires either. A restarted mission node comes up IDLE and refuses to start because the drone is "already armed". The competition rules page (§8) asks for a failsafe for a Jetson stall. TODO(verify) the live Cube params; the parm file is dated 2026-11-09.
3. **Important:**
   - The pose is not checked for freshness in flight, and a stale pose disables the altitude and radius clamps on velocity setpoints.
   - CENTER keeps driving toward a stale offset for up to 2 s after the die is lost.
   - The pilot-override check is suppressed for 3 s after every state change, so LAND/RTL can re-command the mode after the pilot has taken over. PREFLIGHT has no override check at all.
   - `max_speed` does not limit position targets. The old parm file has `WPNAV_SPEED` 10 m/s and `RTL_SPEED` 0.
   - The EKF yaw source changes from ExtNav to compass on the failsafe source switch.
   - The circle geofence does not fit a field with the start in a corner.
   - The ch6 abort is skipped if the switch pauses in the middle position.
4. **Tests:** there are none for `FcCommander`, `mission_node` or `rc_trigger_node`. The `FakeCopter` test harness never applies the `Limits` clamps. None of the failure paths above is tested.
5. **Competition features** (intent/replan, NFC, grasp, start-zone landing, field geofence, obstacle avoidance) all plug into `mission_core` as new states and global rules. Only the geofence and avoidance touch `uav_gnc`. The `Inputs`/`Cmd` contract has to grow; the `CommandGate` and `FcCommander` design can stay.

---

## Architecture as built

```
RC ch6 ──> rc_trigger_node ──Trigger──> /uav/mission/{start,abort}
                                               │
MAVROS topics ──> MissionNode.inputs() ──Inputs──> Mission.step() ──[Cmd]──> CommandGate.filter() ──> FcCommander.execute() ──> MAVROS srv/topics ──> Cube
/uav/die/target ─┘   (10 Hz timer)                 (pure state machine)       (dedupe one-shots,        (clamps + allowlist)
/mavros/odometry/out (VIO fresh)                                               stream setpoints)
```

### uav_gnc
- `limits.py`
  - `Limits` `:7-12`: `max_alt`/`min_alt` above the ground z at arming, `max_radius` around the arming point, `max_speed`, `max_vz`.
  - `clamp_hold` `:15-29`: pulls a target outside the radius back onto it along the same bearing, and clamps z to [min_alt, max_alt].
  - `clamp_velocity` `:32-56`: speed caps, and removes the outward component at the radius and altitude limits.
- `guidance.py`
  - `sweep_path` `:18-28`: lawnmower lanes.
  - `PathFollower` `:31-72`: carrot on a leash (`max_lead`), with `progress()` to resume a sweep.
  - `Pid` `:84-97`: integral clamp, output clamp, derivative on the error.
  - `CenterController` `:100-128`: moving average plus one PID per axis; body FLU → world ENU at `:127-128`.
- `fc_commander.py` `FcCommander` `:45-160`
  - Mode allowlist `:33`: {GUIDED, LAND, RTL, LOITER, BRAKE}.
  - `do_origin` `:81`, `do_arm` `:89`, `do_takeoff` `:92-95` (clamped to max_alt).
  - `do_speed` `:97-101`: MAV_CMD_DO_CHANGE_SPEED, clamped to [0.1, max_speed].
  - `do_ekf_source` `:103-107`: has an on-accept callback, because ArduPilot switches silently.
  - `do_hold` `:109-122`: clamp_hold, then `FRAME_LOCAL_NED` with ENU values (MAVROS converts).
  - `do_velocity` `:124-138`: clamp_velocity.
  - `_call` `:141-160`: async service call that logs accept/reject.
  - It never disarms and never writes params.

### uav_mission core
- `mission_core.py`
  - Definitions: states, `GUIDED_FLIGHT`, `AIRBORNE` and per-state `ALLOWED_MODES` at `:45-56`; `Params` `:63-107`; `Inputs` `:130-150`; `Cmd` `:154-157`; `STREAMED = {hold, velocity}` `:160`.
  - `Mission.start` `:212-221` resets only if the mission is terminal and the drone is disarmed. `abort` `:223-227` sets a flag. `step` `:230-239` runs the global rules, then the per-state handler (via `getattr`).
  - Global rules `:242-271`, in this order:
    1. PREFLIGHT abort.
    2. Disarmed in a flight state → ABORTED.
    3. Mode not allowed after `mode_grace_s` → PILOT.
    4. Link lost, or VIO lost on set 2 → FAILSAFE (GUIDED states).
    5. VIO lost in RTL → LAND.
    6. GUIDED states only: abort → LAND, low battery → RTL, time limit → RTL.
  - State handlers:
    - `_preflight` `:274-288`: origin → GUIDED → arm; then records ground_z, yaw_hold, home and t_takeoff.
    - Flight: `_takeoff` `:290-323`, `_hover` `:325-333`, `_path` `:335-342`, `_transit` `:344-351`, `_sweep` `:353-372`, `_center` `:374-402`, `_path_waypoints` `:450-465`.
    - Recovery and landing: `_failsafe` `:404-411`, `_land` `:413-420`, `_rtl` `:422-426`.
  - Takeoff frame → local ENU at `:441-443`: rotation by `yaw_hold` around `home`.
  - `CommandGate` `:500-518`: one-shot commands are keyed by `kind` and sent on change or every `retry_s`. Setpoints pass through every tick.
- `mission_node.py`
  - Parameters come from the dataclass defaults (`:44-45`). The YAML type must match (enforced by the `_load_cfg` test). Timeouts `:46-48`: link 3 s, pose 0.5 s, VIO 0.5 s.
  - The input snapshot is built at `:136-149`:
    - `link_ok` = MAVROS connected and `/mavros/state` ≤ 3 s old.
    - `vio_ok` = `/mavros/odometry/out` ≤ `vio_timeout_s` old. The bridge publishes only while TRACKING (`vio_bridge_core.py:285`).
    - `source_set` = the FC statustext or the last accepted command, else the RC ch10 position (`fc_status_core.py:88-89`).
  - Detection time is the receipt time (`:126-131`).
  - Each tick (`:173-187`): step the mission, set the FcCommander origin, log events, then gate and execute the commands.
- `rc_trigger_core.py:55-83`: a debounced LOW→HIGH edge starts the mission; HIGH→LOW while flying aborts it. `rc_trigger_node.py` reads `/mavros/rc/in` and the mission state JSON and calls the Trigger services.
- Process model: one launch (`launch/mission.launch.py`) runs MAVROS, the bridge, the mission, rc_trigger and the detector. systemd `Restart=always` restarts the whole stack only when the launch exits or the Cube's USB device disappears (the watchdog in `start_mission.sh`). If `mission_node` alone crashes, it is **not** restarted.

### Frames, units, signs (checked)
- **Local frame:** MAVROS ENU (x east, y north, z up). Yaw is ENU (counter-clockwise from +x). `yaw_from_quat` (`mission_node.py:36-37`) is the standard ZYX yaw. Under VIO, "east/north" is just the camera's start pose, which is why missions are given in the takeoff frame.
- **Takeoff frame → local:** `x = hx + c·f − s·l`, `y = hy + s·f + c·l` (`mission_core.py:441-443`). Correct for forward/left with ENU yaw.
- **CenterController body FLU → world:** `vx = c·vf − s·vl`, `vy = s·vf + c·vl` (`guidance.py:127-128`). Correct. The die-centre computation at `mission_core.py:392-393` uses the same rotation. A unit test checks yaw = 90° (`test_guidance.py:55-63`), and the harness uses yaw 0.3 rad on purpose.
- **Setpoints:** `coordinate_frame = FRAME_LOCAL_NED` with ENU values. MAVROS `setpoint_raw/local` converts position, velocity and yaw ENU→NED. This agrees with the flown 3 m square (corners within 7 cm, non-zero yaw). TODO(verify) in the MAVROS source that the yaw conversion applies in the installed version.
- **Takeoff altitude:** `param7` is metres above home. Home is set at arming from the EKF origin, which matches `ground_z` in the mission. TODO(verify) against the ArduCopter 4.6.3 source; it has worked in flight.
- **Height source:** `EK3_SRC1_POSZ` = `EK3_SRC2_POSZ` = 1 (**baro**) in every parm file, so every altitude in this code is baro height relative to the height at arming. See I-9.

---

## Findings

Severity:
- **Critical:** can leave the aircraft uncommanded or unsafe in a plausible scenario.
- **Important:** wrong behaviour in a realistic failure, or a gap against a team rule or competition rule.
- **Minor:** robustness or clarity.

### Critical

**C-1. A long FC-link loss ends in PILOT and never sends LAND: the drone hovers with nobody commanding it.**
- **Where:** the mode rule `mission_core.py:252-254` runs before `_land` `:413-420`. `ALLOWED_MODES[LAND] = {'LAND'}` `:56`.
- **Scenario:**
  1. In SWEEP the USB/MAVROS link drops; `link_ok` goes false after 3 s.
  2. FAILSAFE streams holds that never arrive.
  3. After `failsafe_hold_s` (3 s) the mission enters LAND. The LAND command is lost too.
  4. The link comes back more than `mode_grace_s` (3 s) after LAND was entered. The first tick sees mode `GUIDED`, which is not allowed in LAND, so the mission goes to **PILOT** and stops commanding.
  5. The Cube stays in GUIDED, holding the last target at flight altitude.
- **Reproduced:** probe 1 (link down 8 s) gave `['SWEEP', 'FAILSAFE', 'LAND', 'PILOT']`, mode GUIDED, armed, z 3.0. The existing test `test_link_loss_failsafe_then_land_when_link_returns` passes only because its outage is 5 s.
- **Fix:** measure the grace period from the last mode **we commanded**, not from state entry. In this case the FC is still GUIDED and we asked for LAND, so re-send LAND rather than hand over to the pilot. At minimum, don't count time while `link_ok` is false. Add a test with an outage of 10 s or more.

**C-2. The Cube has no failsafe if the Jetson stops sending setpoints (stall, mission_node crash, or a stack restart in the air).**
- **Where:** a design gap.
  - Only velocity targets time out (`fc_commander.py:124-125`).
  - `mission_node` has nothing that catches an armed drone the mission no longer controls ("orphan" check) when it starts.
  - `Mission.start` refuses when the drone is armed (`mission_core.py:192-193`).
  - `launch/mission.launch.py:46-47` has no respawn or on-exit handling.
- **ArduPilot behaviour:**
  - A GUIDED **position** target is held indefinitely.
  - A velocity target stops after `GUID_TIMEOUT` (3 s in `cube_known_good_2026-11-09.parm`); then the vehicle hovers.
  - `FS_GCS_ENABLE 0`, so there is no GCS-heartbeat failsafe. Even if it were enabled, MAVROS keeps sending heartbeats while only the mission node is dead.
  - `BATT_LOW_VOLT 10.5` is 1.75 V/cell on 6S, and `BATT_CRT_VOLT 0`, `BATT_LOW_MAH 0`, `BATT_FS_CRT_ACT 0`. No battery failsafe fires.
  - `FENCE_ENABLE 0`.
- **Scenario:** a Python exception in a callback, the Orin running out of memory (YOLO + cuVSLAM now, an LLM later), or a USB re-enumeration (the watchdog restarts the whole stack). Each time, the drone hovers in GUIDED until the pilot acts. In the competition, the pilot or the kill switch is the only way out.
- **Fix options** (a team decision, because humans own the params):
  - (a) An ArduPilot Lua watchdog on the Cube: GUIDED with no setpoint for N s → LAND. Needs `SCR_ENABLE`, set by a human.
  - (b) When mission_node starts, if the FC is armed in GUIDED and the mission is IDLE, command LAND through FcCommander. This covers restarts, not stalls.
  - (c) Set the battery thresholds for 6S (a human param change), so the battery failsafe is a real backstop.

  Recommended: (a) + (b) + (c). TODO(verify) the live Cube values of `FS_GCS_ENABLE`, `BATT_*`, `GUID_TIMEOUT` and `FENCE_*`; the parm file is a month old.

### Important

**I-1. Pose freshness is not checked in flight, and a stale pose disables the velocity clamps.**
- **Where:** `mission_node.py:141-142,175` reuses the last pose and sets `fc.pos` from it. The global rules (`mission_core.py:242-271`) ignore `pose_ok`.
- **Scenario:** `/mavros/local_position/pose` stops (the EKF loses its position, so ArduPilot stops sending LOCAL_POSITION_NED) while `/mavros/state` is still fresh. In CENTER, the altitude loop (`:401`) keeps commanding a climb or descent computed from the frozen z. `clamp_velocity` checks the limits against the same frozen position, so the altitude and radius cut-offs never trigger. Probe 3: with `pose_ok=False` the mission still produced velocity `(0.37, 0.49, 0.80)` (vz is then capped to `max_vz`). The carrot states freeze harmlessly, because the carrot never gets more than `max_lead` ahead.
- **Fix:** add a global rule: no fresh pose for more than `pose_timeout_s` in any airborne state → FAILSAFE (EKF to set 1, then LAND). The Cube's `FS_EKF_ACTION 1` (LAND) may already fire in this case. TODO(verify) which fires first, in SITL.

**I-2. CENTER keeps driving toward a stale offset for up to `lost_s` after the die disappears.**
- **Where:** `mission_core.py:376-402`. A new sample is added only when the die is seen (`:376`), but the velocity is recomputed every tick from the moving average until `t_det` is older than `lost_s` (2 s).
- **Scenario:** the die leaves the frame (occlusion, a detector dropout, tilt). The drone keeps moving toward the old offset at up to 0.5 m/s per axis, about 1 m past the die, and the integrator keeps winding up. Probe 4: commanded speed stayed at 0.60–0.64 m/s for 1.9 s with no detections. In the congested challenge, that metre is unplanned motion near obstacles.
- **Fix:** when `not _seen_now(i)`, command zero horizontal velocity (or hold the current position) and freeze the PID integrator. Keep the 2 s timer only for deciding to go back to SWEEP.

**I-3. The pilot-override check is suppressed after every state change, so LAND, RTL and PREFLIGHT can re-command the mode after the pilot takes over.**
- **Where:** `mission_core.py:252` (`now - t_state > mode_grace_s`). PREFLIGHT returns early at `:244-247` without the mode rule, then sends GUIDED at `:282-283`.
- **Scenarios:**
  - The pilot flips to LOITER within 3 s of entering LAND or RTL (after an abort, low battery or the time limit). The mission re-sends LAND/RTL every `retry_s` and wins. In probe 5 the pilot's LOITER was overwritten and the final mode was LAND.
  - The pilot changes mode after arming, during PREFLIGHT. The mission keeps sending GUIDED until the PREFLIGHT timeout (20 s). Probe 6.
  - Detections flicker so that CENTER and SWEEP alternate, each lasting less than 3 s (CENTER lasts at least `lost_s` = 2 s; SWEEP→CENTER takes about 0.5 s). The override is then never detected, and a later battery/time RTL or abort LAND switches the pilot's mode.

  All three break README rule 2 ("never add code that fights the pilot").
- **Fix:** keep `mode_requested` and `t_mode_requested` in the mission. A mode that is neither the current mission mode nor the requested one is a pilot override straight away. Use the grace period only to wait for a requested change to show up. Apply this in PREFLIGHT too.

**I-4. `max_speed` does not limit position targets; the FC's own speed limits apply.**
- **Where:** `do_hold` (`fc_commander.py:109-122`) has no speed bound. `do_speed` is sent only when `path_speed > 0` (`mission_core.py:458`). The docstring (`fc_commander.py:9-16`) reads as if the safety box covered speed. The old parm file has `WPNAV_SPEED 1000` (10 m/s) and `RTL_SPEED 0` (which means WPNAV_SPEED).
- **Scenario:**
  - `square_10m_fast_vio` with `path_speed 0` flies at the Cube default on purpose; its `max_speed 2.0` does not apply.
  - Any large jump in the target flies at WPNAV_SPEED (within the radius): HOVER over the die, the FAILSAFE hold, the first hold in `_path_waypoints`, the SWEEP 'return'.
  - Every RTL flies at RTL_SPEED, i.e. WPNAV_SPEED. DO_CHANGE_SPEED only lasts until the next mode change.

  Indoors, in a 13.7 m field with obstacles, this is the biggest speed risk. TODO(verify) the live WPNAV_SPEED and RTL_SPEED.
- **Fix:**
  - Send `speed` (capped at `max_speed`) every time GUIDED is entered, including after a mode change back to GUIDED.
  - Keep the carrot leash for every position target.
  - Ask the humans to set `RTL_SPEED` and a lower `WPNAV_SPEED` for indoor configs.
  - Document `max_speed` as covering velocity setpoints and the speed command, not as a hard limit.

**I-5. The EKF yaw source changes on the failsafe source switch (VIO → flow).**
- **Where:** `mission_core.py:406-407,418-419` switches to set 1. Parms: `EK3_SRC1_YAW 1` (compass), `EK3_SRC2_YAW 6` (ExtNav).
- **Scenario:** VIO drops mid-sweep and the mission switches to set 1. EKF3 resets yaw from the **compass**, which is unreliable indoors (steel, motor currents), so the local-frame heading jumps:
  - The streamed `yaw_hold` (in the VIO frame) makes the drone physically rotate by the jump.
  - Flow velocities are rotated by the new yaw, so position hold drifts during the 3 s hold and the landing.
- **TODO(verify):** measure the jump on the bench or in SITL (log `EKF yaw reset` / XKFS). Also confirm whether EKF3 resets the XY position on this switch (POSXY 6 → 0); the code assumes the local frame stays continuous.
- **Fix:** if the jump is large, consider changing `EK3_SRC1_YAW` (GSF, or none with continuation; a human param decision), or stream holds with `IGNORE_YAW` after the switch. Treat this as a ground-test item before relying on FAILSAFE.

**I-6. A VIO dropout goes undetected when the source set is unknown.**
- **Where:** the VIO-loss check at `mission_core.py:255` (`source_set == 2 and not vio_ok`). `fc_status_core.py:88-89` returns None when there is no statustext and no RC data (RC data needs `SR0_RC_CHAN`).
- **Scenario:** `require_vio false` (the default in `mission.yaml`), the EKF actually on set 2 (ch10 in MID), and no RC data streamed. If VIO dies, `vio_lost` is never true. With `require_vio true` the start check forces a known set, so the current flight configs are covered.
- **Fix:** refuse to start when `source_set is None`, or treat None as "maybe VIO" for the loss rule.

**I-7. The geofence is a circle around the arming point, the wrong shape for a corner start.**
- **Where:** `limits.py:20-25`; and `FENCE_ENABLE 0` on the Cube.
- **Scenario:** the competition start zone is in a corner of a field of about 13.7 m × 13.7 m (`wiki/13-competition.md` §3). A circle big enough to reach the far corner (≥ 19.4 m) lets the drone leave the field by up to about 19 m past the two outer edges that meet at the start corner. A smaller circle cuts off the far corner. The circle also moves with the arming position rather than being tied to the field.
- **Fix:** replace or supplement it with a rectangle in the field frame, from config: field size, start corner, orientation, and margins for 15" props with guards. Apply it in both `clamp_hold` and `clamp_velocity`. See the extension points.

**I-8. The RC abort is skipped if the switch rests in the middle, and RC start/abort rely on a 2 Hz copy of the mission state.**
- **Where:** `rc_trigger_core.py:69` (`prev == HIGH`); `rc_trigger_node.py:51-55`.
- **Scenario:** the pilot moves the 3-position switch HIGH → MID (held at least 0.5 s) → LOW. `prev` is MID, so there is no abort. Also, `mission_state` comes from a 2 Hz JSON topic. If the mission node dies, the last state (for example 'SWEEP') sticks, and start/abort calls fail with "service not available", which is only logged.
- **Fix:** abort on any stable LOW (or any non-HIGH position) while flying. Treat the mission state as stale after about 2 s.

**I-9. Baro is the only height source.**
- **Where:** every parm file has `EK3_SRC*_POSZ 1`. Every altitude in the code is baro-relative: `ground_z`, `min_alt`, `takeoff_alt`, the CENTER altitude loop (`mission_core.py:401`).
- **Scenario:** indoors, baro drifts and prop wash from 15" props disturbs it. Over a 7 min run that adds up to tens of cm. That is tolerable at 3 m, but not for the low passes the NFC read and the grasp will need. TODO(verify) whether `EK3_RNG_USE_HGT` is set on the live Cube. This is mostly a param question, but the code assumes z is height above the floor.

### Minor

- **M-1. NaN and inf pass the clamps unclamped.** In `limits.py:21-28,42-55`, `hypot(nan) > r` is False, and `min`/`max` keep NaN. Probe 2: `clamp_hold((nan,0,3))` came back unclamped, and `clamp_velocity((inf,0,0))` gave `(nan, 0, 0)`. Nothing produces these values today, but FcCommander is the last check before the Cube. It should reject non-finite setpoints (log and drop) in `do_hold`, `do_velocity` and `do_takeoff`. In `do_takeoff` (`fc_commander.py:93`), `min(nan, max_alt)` is NaN.
- **M-2. A non-finite yaw becomes 0, which means "face east / VIO x".** `fc_commander.py:121,137`. Use `IGNORE_YAW` (keep the current heading) instead of an arbitrary heading.
- **M-3. FAILSAFE from TAKEOFF on the ground climbs to `min_alt`.** `mission_core.py:484` and `limits.py:26`: if VIO is lost right after arming, the hold is set at ground z and clamp_hold raises it to +0.5 m. Probe 8. Better: LAND at once when z − ground_z < min_alt.
- **M-4. The battery percentage can't be trusted.** `mission_node.py:103-105` uses the MAVROS `percentage`. With `BATT_MONITOR 4` and `BATT_CAPACITY 6000`, ArduPilot computes it from mAh used since boot, so a half-charged pack reads 100 %, which makes `min_start_battery` and `rtl_battery` meaningless. An unknown battery (None) also allows the start and disables the RTL rule (probe 7). Use voltage per cell (or require the `BATT_*` params set for 6S), and refuse to start on None in real-drone configs.
- **M-5. CENTER can last until the time limit.** `mission_core.py:374-402`: the only exits are target lost, centred, or a global rule. A constant bias bigger than `center_tol` (from calibration or tilt) keeps the drone in CENTER until `time_limit_s`. Add a CENTER timeout that resumes the sweep and remembers the location.
- **M-6. Detection latency is ignored.** `mission_node.py:127-131` stamps detections when they arrive, and the detector stamps them after inference (`die_detector.py:193`). The offset belongs to the pose at image capture. At 0.5 m/s with about 100–200 ms latency that is a 5–10 cm bias, which the moving average makes worse. Carry the capture stamp through and compensate from the pose history.
- **M-7. The PID integral and derivative run on repeated samples.** `guidance.py:91-97` runs every tick (0.1 s), but the moving average only changes at the detection rate. The integral grows on held values, and the derivative spikes when a new sample arrives. Fine at the current gains; worth knowing when retuning.
- **M-8. An abort during arming can leave the drone armed.** `mission_core.py:244-246`: the async arm reply can arrive after PREFLIGHT → ABORTED. ArduPilot's `DISARM_DELAY 10` should then disarm it on the ground. TODO(verify) that auto-disarm applies in GUIDED.
- **M-9. The speed command does not survive a mode change.** DO_CHANGE_SPEED is reset on a mode change. `_path_waypoints` re-sends it every `retry_s`, so it is fine there, but any future return to GUIDED must re-send it (see I-4).
- **M-10. Out of scope, but noticed:** `start_mission.sh` deletes old run folders (`head -n -40 | xargs -r rm -rf`). That conflicts with README rule 9 ("Never delete recorded data"). TODO(verify) whether `UAV_LOG_ROOT` is one of the protected folders.
- **M-11.** The FcCommander mode allowlist includes LOITER and BRAKE, which the mission never uses. Harmless, but BRAKE would be a useful stop primitive for FAILSAFE (see the extension points).

---

## Test results

- **Environment:** venv `/private/tmp/claude-501/s/233614819840/scratchpad/venv_flight` (Python 3.13.2) with `pytest` and `pyyaml`. The config tests in `test_mission_core.py` need `pyyaml`; numpy is not needed.
- **Command:** `PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=uav_gnc:uav_mission:uav_vio pytest -p no:cacheprovider uav_gnc/test uav_mission/test`

| Suite | Tests collected | Result |
|---|---|---|
| `uav_gnc/test/test_guidance.py` | 7 | pass |
| `uav_gnc/test/test_limits.py` | 6 | pass |
| `uav_mission/test/test_mission_core.py` | 42 | pass |
| `uav_mission/test/test_rc_trigger_core.py` | 9 | pass |
| `uav_mission/test/test_die_geometry.py` | 14 (11 functions, parametrized) | pass |
| **Total** | **78** | **78 passed, 0 failed, 0 skipped (0.23 s)** |

None of the test files import rclpy, so nothing was skipped. The flip side is that `fc_commander.py`, `mission_node.py` and `rc_trigger_node.py` have **no tests at all**.

Extra probes (script `/private/tmp/claude-501/s/233614819840/scratchpad/probe/probe.py`, which reuses the repo's `FakeCopter`) confirmed C-1, I-1, I-2, I-3, M-1, M-3 and M-4 as described above.

---

## Coverage gaps

Ratings:
- **Good:** nominal and edge cases tested.
- **Partial:** nominal path only.
- **None:** not tested.

| Function | Rating | Notes |
|---|---|---|
| `limits.clamp_hold` | good | Inside the box, altitude up/down, radius along the bearing. Not tested: NaN, origin = None |
| `limits.clamp_velocity` | good | Speed cap, radius outward/inward, altitude limits. Not tested: NaN, radius and speed limits together |
| `guidance.sweep_path` | good | Lanes, bad input. Not tested: odd lane count, y_min == y_max |
| `guidance.PathFollower` | good | Speed, corners, leash, resume. Not tested: dt = 0 or negative, single-point path |
| `guidance.Pid` | partial | Caps only. Derivative term and dt = 0 untested |
| `guidance.CenterController` | partial | Moving average and one rotation. Reset and PID dynamics untested |
| `FcCommander.*` (all) | **none** | Nothing tested: allowlist, clamp wiring, type masks, frames, takeoff and speed clamps, source callback, `_call` failure paths |
| `Mission.preflight_problems` | good | Most branches |
| `Mission.start/abort` | good | Restart only on the ground; abort before takeoff |
| `_global_rules` | partial | Tested: pilot override in SWEEP/CENTER, battery, time limit, VIO on set 1/2, disarm. **Untested:** override in PREFLIGHT/TAKEOFF/HOVER/PATH/LAND/RTL/FAILSAFE, the grace window, link loss > 6 s, abort in LAND/RTL, battery None |
| `_preflight` | good | Origin, timeout |
| `_takeoff` | partial | Sent once, re-sent. **Timeout → LAND untested** |
| `_hover/_path/_transit/_sweep` | good | Nominal, resume, return |
| `_center` | partial | Finds, centres, lost → resume. **Untested:** velocity while unseen, never converging, varying yaw |
| `_failsafe` | partial | VIO-loss path; link-loss path only with a short outage |
| `_land/_rtl` | partial | Nominal only. LAND rejected and link down untested |
| `_path_waypoints` | good | Speed steps, settle |
| `CommandGate.filter` | good | Dedupe, retry, streaming |
| `mission_node.*` | **none** | Input freshness, battery parsing, detection counting, origin wiring, reset on start |
| `rc_trigger_core.RcTrigger` | good | Edges, debounce, RC loss. **HIGH→MID→LOW abort untested** |
| `rc_trigger_node` | **none** | |

Important untested behaviours:
1. **The clamps in a full mission run.** `FakeCopter` receives the `Cmd`s directly and bypasses `FcCommander`/`Limits`. No test shows that a mission stays inside the safety box through the real clamp path.
2. **The failure paths found here:** long link loss (C-1), stale pose (I-1), target lost in CENTER (I-2), pilot override right after a state change (I-3).
3. **ROS plumbing.** There are no node-level tests with a mocked MAVROS (launch_testing, or a fake node object). FcCommander only needs `create_client`, `create_publisher`, `get_clock` and `get_logger`, so pure tests with a stub node are cheap and would cover the type masks, frames and allowlist.
4. **Real ArduPilot behaviour** (GUIDED timeout, yaw reset on a source switch, takeoff altitude frame, RTL speed) can only be checked in SITL. The `sitl/` folder exists, but none of these checks is scripted.

---

## Strengths (keep these)

- **Pure core with a thin ROS shell.** `mission_core`, `limits`, `guidance`, `rc_trigger_core` and `fc_status_core` have no ROS imports, so they are fast to test and easy to replay. New features should follow the same pattern.
- **One commander, with an allowlist and clamps at the boundary** (`fc_commander.py`). Every caller gets the limits. It never writes params and never disarms. This matches README rules 1 and 3 exactly.
- **The "wanted commands" + CommandGate pattern.** The state machine gives the same answer however often a tick repeats, lost replies are retried, and setpoints are streamed. One-shot and streamed commands can't race inside the core: only one handler runs per tick, and TAKEOFF deliberately sends no hold.
- **Takeoff-frame geometry.** It keeps missions independent of VIO's arbitrary world frame, and it is the right base for a configurable field frame.
- **Careful handling of known failure cases:**
  - An EKF origin is sent so the drone can arm without GPS.
  - The mission reports a source-set change when the command is accepted (ArduPilot itself is silent).
  - VIO freshness is gated on the bridge's TRACKING state, and `vio_timeout_s` is tuned from real bridge pauses.
  - The RC start is edge-triggered and debounced, and does nothing at boot.
- **Config tests** check that YAML types match the declared parameter types (which avoids an rclpy crash at startup) and that each flight config fits its own safety box.
- **The sweep resume** (`PathFollower.progress`) is exact and tested.
- **Logging:** the event list with reasons, plus the JSON state at 2 Hz, is a good base for the Appendix B logs.

---

## Extension points & impact

How the code is built today:
- New behaviour means new state(s) in `mission_core` plus new `Inputs` fields filled by `mission_node`.
- Only if it commands the FC does it also need a new `Cmd` kind with a `do_<kind>` in `FcCommander`.
- The gate and dispatcher need no change for new one-shot kinds; a new setpoint kind needs an entry in `STREAMED`.

| Feature | Plugs in at | Touches | Impact radius |
|---|---|---|---|
| **Leader's Intent / replan** (validated intent from the LLM) | A new `intent` input (sequence number + parsed struct) in `Inputs`, handled in `_global_rules` like `abort_requested`; a `replan()` operator call next to `start/abort` (`mission_core.py:212-227`); a ROS service or topic in `mission_node` | `Params` gets mutable mission-target fields (target colour, avoid regions, hints). `_sweep_points` must become the output of a region-aware planner instead of a fixed rectangle. CENTER/NFC/GRASP need a safe "release and abort" exit. The `die_detector` target must change at runtime (today it is a fixed param, `target` in `sweep_center_vio.yaml`) | **Large:** mission_core (global rules, sweep generation, all mid-task states), mission_node, die_detector. Not uav_gnc |
| **NFC read state** | New states `CONFIRM_COLOR → ALIGN_OVER_DIE → NFC_READ → REPORT` after CENTER (`mission_core.py:386-397`, which goes to LAND/HOVER today) | New `Inputs` for NFC events (UID, tag technology, die colour at read time); a debounce set in Mission. The low hover needs precise height (I-9) and either `min_alt` below 0.5 m or a separate low-altitude limit in `Limits`. Reads must be gated on a confirmed colour (−10 per wrong-colour read) | Medium: mission_core, mission_node, meaning of `Limits.min_alt` |
| **Grasp** | A new `Cmd('claw', ...)`. If the claw is driven by the Cube (AUX servo via MAV_CMD_DO_SET_SERVO), it **must** go through `FcCommander` (a new `do_claw`, allowlisted and force-limited). If it is on Jetson GPIO, keep it out of FcCommander but in a payload module with its own limits | States `GRASP → VERIFY_GRASP`. Hover throttle changes after the grasp, which affects the TAKEOFF stability thresholds and the CENTER altitude loop | Medium: mission_core, fc_commander (if via the Cube), a new payload module |
| **Start-zone landing** | Replace `RTL` (`mission_core.py:422-426`), which is a Cube mode whose speed and altitude we don't control (I-4), with GUIDED states: `RETURN_TO_START` (carrot to `home`), then `ALIGN_OVER_ZONE` (reuse CenterController with a tape detector), then `LAND` | `home` is already recorded at arming (`:286`). The tape detector is a new perception input shaped like `/uav/die/target`. A footprint check needs the aircraft size in `Params`. Keep Cube RTL only as a failsafe | Medium: mission_core (new states; battery and time rules should go to RETURN instead of RTL), mission_node (new input) |
| **Field geofence** | `uav_gnc/limits.py`: add a rectangle (field frame → local frame through the takeoff transform) to `clamp_hold` and `clamp_velocity`. `FcCommander.set_origin` becomes `set_field(...)` | `Limits` gets field size, start corner, orientation and margin. All configs and the `_load_cfg` tests change. Planned paths should be clipped beforehand, so the clamp is a last resort rather than what shapes the path | Little code, high safety value: limits.py, fc_commander.py, configs, tests |
| **Obstacle avoidance** | Between the mission's wanted hold/velocity and `FcCommander`: an avoidance filter in `uav_gnc` (pure, like `limits`) that takes the D435i obstacle map. Apply it in `do_hold`/`do_velocity`, or as a planner that outputs the polylines `PathFollower` already follows | A new perception input (obstacle list in local ENU). The carrot leash (`max_lead`) acts as the look-ahead distance that must be clear. Margins for 15" props with guards. A blocked path forces a replan, which gives SWEEP/TRANSIT a new exit | **Large:** uav_gnc (new module and a hook in FcCommander), mission_core path generation, a new perception node |
| **Time budget for the 7 min run** | The time-limit rule in `_global_rules` (`mission_core.py:270-271`) | Replace the fixed `time_limit_s → RTL` with "remaining time < estimated return time + margin → RETURN". `t_takeoff` is set at arming, which roughly matches the competition clock. TODO(verify) when the competition clock starts | Small |
| **Jetson-stall / orphan guard** (C-2) | `mission_node.__init__` or its first ticks: if armed, in GUIDED and the mission is IDLE, send `Cmd('mode', ('LAND',))` through the gate | One new rule, plus the Cube params that humans own | Small |

Suggested order: fix C-1, C-2, I-1, I-2 and I-3, and add the missing tests (FcCommander with a stub node, long outage, stale pose, pilot override right after a state change), **before** adding any new states. Each new mid-task state adds more edge cases to `_global_rules`, and the PILOT/grace logic is the part most likely to break as states are added.
