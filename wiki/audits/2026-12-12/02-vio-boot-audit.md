# 02 VIO + boot audit (UAV-ND, AVC 2026-27)

Audit date 2026-12-12, branch `minjae/experiment` (HEAD e54b1a4). Read-only review: nothing in the repo was
edited. Paths are relative to the repo root. Anything not confirmed from
code, the 4.6.3 parameter dump or a test run here is marked **TODO(verify)**.

Scope read in full: `ros2_ws/src/uav_vio/**`, `ros2_ws/src/uav_mission/{systemd,launch,sitl}/**`,
`orin_setup/**`, the four `.parm` files, `packages/ros-camera/src/vio/check_cube_params.py`, and the wiki pages
README, 01, 03, 05, 09, 13. The mission core was read only where it touches VIO (source-set failover).

---

## Summary

The VIO bridge is careful and well tested. The mount transform, frame chain, velocity lever arm and covariance
rotation are correct (checked by hand and by the 20 passing unit tests), and jump absorption works as designed.
The weak points are around it rather than in the core maths:

1. **Critical: the gap check scales with gap length without limit.** After a gap of `dt` seconds, any step up to
   `7 m/s * dt` and any rotation up to `300 deg/s * dt` is accepted as real motion. A cuVSLAM restart or a
   relocalisation therefore goes straight to the EKF as a teleport. Reproduced here: an 8.2 m jump plus a 90 deg yaw
   step after a 5 s gap, and 2.2 m after 1.3 s, were all published with `jumps 0`.
2. **Critical: no flight-controller-side fallback from VIO to ARK Flow.** Only `uav_mission` (in GUIDED states)
   or the pilot's SG switch moves the EKF from set 2 to set 1. The bridge docstrings say EKF3 falls back by
   itself; it doesn't (TODO(verify) in SITL). If the USB link drops, MAVROS crashes or the Orin browns out, the EKF
   stays on set 2 with no aiding.
3. **Critical: the camera and cuVSLAM configs aren't versioned.** `~/vio_config/d435i_vio.yaml`,
   `cuvslam_live.launch.py` and the Docker build exist only on the Orin. One disk failure loses them, and they can't
   be audited.
4. **Important:** failing over changes the yaw source from ExtNav to compass (an arbitrary yaw step indoors).
   Restarting the bridge drops the absorbed-jump offset. The flight stack runs on the default ROS domain 0 with
   host networking. There is no FC-side failsafe if the Jetson stops sending. The launch files have no respawn.
   Bag and log retention counts files and ignores free disk space. "Don't move the drone after cuVSLAM starts"
   clashes with a start corner the judges pick on the day.

The parameter names in `cube_gps_denied.parm` all appear in the live 4.6.3 dump. One older file's comment about
`RNGFND1_MIN/MAX` being the 4.6 names is contradicted by the dump.

---

## As-built data flow

```
D435i (IR1+IR2 848x480@30, IMU 250 Hz accel, emitter off)   ~/vio_config/d435i_vio.yaml   [NOT in repo]
  | realsense2_camera (uav-camera.service -> systemd/start_camera.sh:37)
  v
cuVSLAM 4.6 Docker uavnd/cuvslam:4.6, --network host        start_cuvslam.sh:28-38, /cfg/cuvslam_live.launch.py [NOT in repo]
  | /visual_slam/tracking/odometry (camera_link pose in cuVSLAM odom = camera pose at start; twist in camera_link)
  v
vio_mavros_bridge (rclpy)                                    uav_vio/vio_mavros_bridge.py
  on_odom :83-112 -> Sample -> Bridge.process (vio_bridge_core.py:203-287)
    T_raw = T_wo @ T_oc @ T_cb                                vio_bridge_core.py:216
    v_b = R_bc (v_c + w_c x p_cb)  (lever arm)                :217
    stale/too_old drop :206-211; WAIT_INIT :222-235; gate :237-283; output + cov rotate/floor :296-316
  rate cap 30 Hz :98; header.stamp = camera stamp :102; frame odom / child base_link :103-104
  | /mavros/odometry/out (RELIABLE, depth 10)   + /vio_bridge/status JSON 1 Hz :124-130
  v
MAVROS (fc_link.launch.py:34-48; read-only plugin set :29, +command plugins when allow_commands)
  odom(ENU/FLU) -> odom_ned / base_link_frd static TFs -> MAVLink ODOMETRY; TIMESYNC 10 Hz (config/mavros_params.yaml)
  | USB CDC  /dev/serial/by-id/...CubeOrange...-if00 (fc_link.launch.py:28, mission.launch.py:29)
  v
Cube Orange, ArduCopter 4.6.3: VISO_TYPE 1, VISO_DELAY_MS 30, VISO_*_M_NSE floors, EKF3 set 2 =
  POSXY 6 / VELXY 6 / POSZ 1 (baro) / YAW 6     (packages/ros-camera/src/vio/cube_gps_denied.parm:31-35, 60-71)
ARK Flow (DroneCAN CAN1) -> EKF3 set 1 = VELXY 5 / POSZ 1 / YAW 1 (compass)   (cube_gps_denied.parm:25-29)
EK3_SRC_OPTIONS 0 -> only the active set's velocities are fused  (:42)

Monitoring / failover
  fc_status (fc_status_node.py) <- /mavros/state, /mavros/rc/in ch10, statustext, /vio_bridge/status,
      /uav/ekf_source_cmd -> /uav/fc_status JSON (warnings: fc_status_core.py:91-106)
  mission_node: vio_ok = /mavros/odometry/out seen within vio_timeout_s (mission_node.py:133-145)
  mission_core: GUIDED state + source_set 2 + !vio_ok -> FAILSAFE: ekf_source(1), hold, land
      (mission_core.py:255-260, 406-419); vio_timeout_s 1.5 s (square_3m_vio.yaml:31), 1.0 s (square_10m_fast_vio.yaml:35)
```

Frame note: the bridge's world is ENU-like with x = body heading at cuVSLAM start. After MAVROS's ENU→NED swap,
the EKF's "north" is the drone's initial **left**. It is arbitrary but consistent. The field-orientation config for
compass/quadrant intents (wiki 13 §2) must map onto this frame explicitly and never assume EKF north = field
north.

Boot chain (all `WantedBy=multi-user.target`):

| Unit | Ordering / deps | Restart | Notes |
|---|---|---|---|
| `uav-camera` | After/Wants `network-online.target` | on-failure, 5 s | waits ≤ 60 s for USB 8086:0b3a, warns on USB 2 (`start_camera.sh:16-34`) |
| `uav-cuvslam` | After camera + docker, `Requires=docker`, `PartOf=uav-camera` | on-failure, 10 s | waits for IR/IMU topics (`start_cuvslam.sh:23-25`); ~1 min to first output |
| `uav-mission` | After/Wants cuvslam, `Conflicts=uav-fclink` | **always**, 5 s | waits ≤ 240 s for VIO, then launches MAVROS+bridge+fc_status+mission+rc_trigger(+die_detector); bag after `sleep 10`; USB-inode watchdog exits 3 on Cube replug (`start_mission.sh:72-78`) |
| `uav-fclink` | same, read-only plugins | always, 5 s | same watchdog |
| `uav-bt-nap` | After bluetooth/NM | always | `orin_setup/bluetooth_ssh` (not installed per wiki 05) |

The mission file is picked from `~/.uav_mission` in `uav_env.sh:8-13` (falls back to `square_3m_vio.yaml`), and a
copy goes into the run folder (`start_mission.sh:42`).

---

## Findings

### Critical

**C1. The gap check scales with `dt` without limit, so restarts and relocalisations teleport the output.**
`ros2_ws/src/uav_vio/uav_vio/vio_bridge_core.py:242-251, 266-270`.
- *Scenario:* cuVSLAM goes quiet for `dt` seconds and comes back in a different frame. That happens on a container
  or camera restart (`PartOf=uav-camera`, `Restart=on-failure`) or on a relocalisation after tracking loss. The
  limits become `7*dt + 0.05` m and `300*dt + 3` deg. Since `prev_raw` is updated on every frame, even
  high-covariance ones, the reset is never seen as a jump. Probe
  (`/private/tmp/claude-501/s/233614819840/scratchpad/probe/probe_gap.py`, gates from `vio_bridge.yaml`):
  `gap 5.0 s at [6,4,3] yaw 90 -> published [0,0,0] yaw 0, jumps 0`;
  `gap 1.3 s at [2,0,1] -> [0,0,0], jumps 0`; `gap 0.5 s at [0.3,0,1] -> [0,0,0], jumps 0`.
  When VIO comes back, EKF3 resets its position to the external-nav measurement (TODO(verify): the EKF3 reset after
  extnav timeout), so the vehicle "is" somewhere else, and LOITER or GUIDED drives it toward the old target.
  In a mission, gaps longer than `vio_timeout_s` (1.0-1.5 s) trigger the failsafe first, so the worst case there
  is a short gap with a relocalisation of up to about 3.5 m (0.5 s). In **manual LOITER on set 2** (flown
  2026-11-18) nothing protects against any gap length.
- *Fix (small, in the core):* bound the plausible step by the last velocity:
  `step <= |v_world|*dt + 0.5*a_max*dt^2 + step_margin`, with `a_max` ≈ 3 m/s² as a new gate parameter, and
  apply the same idea to rotation. Above a hard limit (say 2 s), re-anchor as for a jump. Add a "cuVSLAM reset"
  detector (pose returns to about identity, or covariance ≥ 1.0 after a gap) that latches output off until
  disarmed, or re-anchors explicitly. Add a unit test for each probe case above.

**C2. No flight-controller-side fallback from VIO (set 2) to ARK Flow (set 1).**
`vio_bridge_core.py:27-28` and `vio_mavros_bridge.py:14-16` say "EKF3 times out the external-nav source and falls
back to source set 1". ArduPilot EKF3 does not change source sets on its own (TODO(verify) in 4.6.3 SITL). The
only automatic switch is `mission_core.py:255-260/406-419`, which needs MAVROS and the mission node alive and the
mission in a GUIDED state.
- *Scenarios:* (a) the Cube's USB re-enumerates (it has happened, wiki 05) → the watchdog stops the **whole**
  stack (`start_mission.sh:74-77`) → about 20 s with no mission node and no VIO. (b) MAVROS crashes: `ros2 launch`
  keeps running, nothing respawns it (`fc_link.launch.py:38-48`, no `respawn`), and the watchdog only checks the
  launch PID. (c) Orin brownout, thermal shutdown or OOM. (d) A pilot flying LOITER on set 2. In every case the EKF
  stays on set 2, dead-reckons on the IMU alone (EK3_SRC_OPTIONS 0, so flow isn't fused), and ends in an EKF
  failsafe LAND with a poor position estimate (FS_EKF_ACTION 1, THRESH 0.8 in the dump). Indoors, near nets and
  obstacles, that is a contact risk. Rule §8 also requires a failsafe if the Jetson stalls.
- *Fix (humans decide; the Jetson never writes params):* (1) an FC-side Lua script that switches to set 1 when
  ExtNav is stale (ArduPilot ships an extnav/optflow auto-switch example; TODO(verify) the name and 4.6
  compatibility). Installing a script is a human Mission Planner action, so it keeps the "no FC writes from the
  Orin" rule. (2) Discuss `EK3_SRC_OPTIONS` bit 0 (fuse all velocities), which keeps flow velocity fused on set 2.
  It breaks the "never fused at the same time" decision, so it is a team call. (3) Fix the docstrings so nobody
  relies on an automatic fallback.

**C3. Camera and cuVSLAM configuration live outside the repo.** `start_camera.sh:6`, `start_cuvslam.sh:35-38`,
`wiki/02-repo-map.md:36`. The RealSense config (emitter off, IMU rate, resolution), the cuVSLAM launch
(IMU noise, camera-IMU extrinsics, frames, `tracking_mode`) and the Dockerfile for `uavnd/cuvslam:4.6` exist only in
`~/vio_config` on one Orin. *Scenario:* the disk dies or someone edits a file in place → VIO silently changes or
disappears days before the competition, and this audit can't review the extrinsics. *Fix:* commit
`~/vio_config/{d435i_vio.yaml,cuvslam/,Dockerfile}` under `ros2_ws/src/uav_vio/config/` (or `orin_setup/`) and point
the scripts there. TODO(verify): the cuVSLAM IMU/extrinsic settings themselves.

### Important

**I1. Failover changes the yaw source.** `cube_gps_denied.parm:29` (SRC1_YAW 1 compass) vs `:35` (SRC2_YAW 6
ExtNav). The VIO world yaw is the body heading at cuVSLAM start, not magnetic north, so a set 2→1 switch in flight
resets EKF yaw by an arbitrary angle, worse with an indoor compass next to 4×12 A motors. If the mission then
holds a GUIDED *position*, the hold point may be rotated metres away (TODO(verify): whether EKF3 rotates the NE
position states on a yaw reset). *Fix:* after failover, use velocity-only behaviour (LAND or zero-velocity
setpoints), not position holds. Test the switch in SITL (see Ops). Consider `EK3_SRC1_YAW 0` (no yaw aiding,
gyro hold) for short failovers (TODO(verify): allowed values and arming behaviour in 4.6.3).

**I2. Restarting the bridge drops `T_off`, so the output steps by every jump absorbed earlier.**
`vio_bridge_core.py:154, 262`. With `level_mode none` the world frame survives a bridge restart (it comes from
cuVSLAM's origin), but the re-anchoring offset doesn't. *Scenario:* one absorbed 0.5 m occlusion jump at takeoff,
then the stack restarts after a Cube USB replug → the EKF sees a 0.5 m step. *Fix:* if the vehicle is armed when
the bridge starts, stay in WAIT_INIT, or persist `T_off` (e.g. `/tmp/vio_bridge_state.npz`) and reload it.

**I3. The ROS graph is open to the network.** `uav_env.sh` sets no `ROS_DOMAIN_ID` or
`ROS_AUTOMATIC_DISCOVERY_RANGE`. cuVSLAM runs with `--network host` (`start_cuvslam.sh:28`). The SITL runs on
domain 42 precisely to stay away from the drone (sitl/README.md:5), so the real stack sits on default domain 0, the
same domain as every Synapse and Docker setup in this repo (`docker/*.yml`). Any laptop on the same Wi-Fi with
domain 0 can publish to `/mavros/*`, `/uav/mission/*` or `/visual_slam/*`. *Fix:* set a unique `ROS_DOMAIN_ID` in
`uav_env.sh` and `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (Jazzy) for the flight stack, with an explicit opt-in for
the GCS/leader link.

**I4. No FC failsafe if the Jetson goes silent.** The 4.6.3 dump has `FS_GCS_ENABLE 0` and `SYSID_MYGCS 255`.
MAVROS heartbeats don't count as a GCS anyway (TODO(verify): MAVROS system_id and how ArduCopter matches GCS
heartbeats). In GUIDED, a stalled Orin leaves the last target active (velocity targets time out after a few
seconds, TODO(verify) `GUID_TIMEOUT`). Combined with C2, a stall means set 2 with no data. *Fix:* human decision,
together with the Lua fallback in C2.

**I5. A wrong mission name silently flies the default mission.** `uav_env.sh:8-13`. A typo in `~/.uav_mission`
logs a WARNING and flies `square_3m_vio`. In competition that means an autonomous flight of the wrong mission.
*Fix:* exit non-zero (the service won't come up, and `check_mission.sh` then fails loudly) instead of falling back.

**I6. The launch files never respawn a dead node.** `fc_link.launch.py:38-65`, `mission.launch.py:47-64`: no
`respawn`, no `on_exit=Shutdown`. A dead bridge is handled (the mission fails over); a dead MAVROS or mission node
isn't (see C2b). *Fix:* `respawn=True, respawn_delay=1` for MAVROS. For the bridge, respawn only once I2 is fixed.
For the mission node, decide whether a restart while airborne should LAND or hand over to the pilot.

**I7. Clock steps can stall the bridge.** `vio_bridge_core.py:206-211` drops stamps ≤ the previous one and stamps
more than 0.25 s old by the node clock. The Orin has no RTC and boots in 1969 (wiki 03). If NTP gets a fix
mid-session (Wi-Fi joins late), the host clock jumps by decades and the RealSense global-time mapping and MAVROS
timesync both see a step. *Scenario:* the bridge drops everything as too old, or (after a backward correction) as
stale until the stamps catch up, and the mission fails over. TODO(verify): realsense `global_time_enabled`
behaviour under a clock step, and which time daemon runs. *Fix:* allow clock stepping only at boot (chrony
`makestep 1 3`, or disable time sync on the flight image), and start `uav-camera` after `time-sync.target` when a
network is present.

**I8. Moving the drone after boot clashes with competition logistics.** wiki 03 "Don't move the drone after cuVSLAM
starts"; `level_mode none` (`vio_bridge.yaml:27`) assumes the drone sits level at cuVSLAM start. Carrying the drone
to a judge-chosen corner after boot either needs perfect tracking during the carry, or a restart. Restarting
`uav-camera` restarts cuVSLAM but not the bridge, so the old `T_off` is applied to the new frame (I2), and the
gap passes as "plausible" (C1). *Fix:* add a disarmed-only "re-origin" service on the bridge, or restart camera,
cuVSLAM and the mission stack together through one documented command run at the start box. `level_mode
camera_imu` is already implemented and tested and removes the "must be level" requirement.

**I9. Disk retention counts files and ignores free space.** `start_mission.sh:44` keeps 40 runs,
`uav_env.sh:52` keeps 60 boot folders, `ROS_LOG_DIR=$UAV_LOG_ROOT/roslog` is **never pruned**, and die-detector
MJPG video records while armed (`die_detector.py:205-227`). Each bag records for the whole power-on (rough estimate
~0.2 GB/h of topics, TODO(verify) on a real run). No free-space check; a full disk kills the recorder and
the Appendix B logs, and can break ROS logging. Pulling the battery leaves the mcap unindexed (wiki 05).
*Fix:* `ros2 bag record --max-bag-duration 60` (a battery pull then loses at most one chunk), prune by free space
(e.g. keep ≥ 5 GB), and prune `roslog`.

### Minor

- **Rate cap drops frames on jitter.** `vio_mavros_bridge.py:98`: with `max_rate_hz 30` and a 30 Hz source, a frame
  arriving at 31 ms is dropped (hence 29.4 Hz to the Cube). Use `max_rate_hz: 0` or 35.
- **`max_speed: 7.0` is looser than needed.** `vio_bridge.yaml:36` was raised for a 5 m/s square, but missions now
  send ≤ 2 m/s (`square_10m_fast_vio.yaml:48`) and the Cube default is about 3.8 m/s. Tightening to about 4-5
  shrinks the C1 window.
- **TIMESYNC's role is overstated.** `mavros_params.yaml:2-3`: ArduPilot jitter-corrects ODOMETRY timestamps and
  then subtracts `VISO_DELAY_MS` (TODO(verify) in `AP_VisualOdom`), so the effective latency setting is
  `VISO_DELAY_MS 30`. Measured cuVSLAM latency is 17-21 ms plus exposure, DDS and USB time. Check against DataFlash
  VISO timing vs IMU (TODO(verify)).
- **The EKF doesn't see VIO's real uncertainty.** `vio_bridge_core.py:296-313`: ArduPilot floors the error with
  `VISO_POS_M_NSE 0.2` / `VISO_YAW_M_NSE 0.2` (TODO(verify): the exact formula in 4.6), and the bridge suppresses
  output above 0.02 m² (≈0.14 m σ, below that floor). The covariance the EKF gets is effectively constant; only the
  binary gate protects it. That's fine, but worth knowing. The twist covariance ignores the lever arm (≈0.17 m ×
  σ_ω, negligible, documented at :304).
- **`stats.events` grows forever** (`vio_bridge_core.py:128, 200`). Use `collections.deque(maxlen=500)`.
- **Body origin coupling.** The bridge's `base_link` is the Cube centre and `VISO_POS_* = 0`. If humans later set
  `INS_POS*_` for the 0.05 m lateral Cube offset (wiki 13 §6), `VISO_POS_*` or the bridge mount must change with it.
  `FLOW_POS_* = 0` (`cube_gps_denied.parm:79-81`, dump) although the ARK Flow sits about 200 mm behind centre
  (wiki 13). Already listed as a human task.
- **Parameter names vs 4.6.3.** Every name in `cube_gps_denied.parm` appears in `cube_known_good_2026-11-09.parm`
  (a 4.6.3 dump). `uavnd_gps_denied_stage1.parm:23-25` says `RNGFND1_MIN/MAX` (metres) are the "4.6 and newer"
  names, but the 4.6.3 dump has `RNGFND1_MIN_CM`/`MAX_CM`, so the comment is wrong for 4.6.3 (the metre names come
  later, TODO(verify) which version). `RNGFND1_GNDCLEAR 14` is in cm on 4.6.3 (the dump has it). `FLOW_FYSCALER 0`
  next to `FLOW_FXSCALER -85` looks like a one-axis calibration, TODO(verify). `GPS1_TYPE` is the correct 4.6
  name (the dump has it).
- **Checker gaps.** `check_cube_params.py:21-25` CRITICAL omits `FS_EKF_ACTION`, `FS_EKF_THRESH`,
  `RC5_OPTION` (disarm switch), `FLTMODE_CH` (pilot takeover), `EK3_FLOW_USE` and `RNGFND1_ORIENT`. The RC and
  failsafe ones are safety items.
- **Hard-coded Cube paths in five places:** `fc_link.launch.py:28`, `mission.launch.py:29`, `start_mission.sh:15`,
  `start_fclink.sh:13`, `check_cube_params.py:19`. Replacing the Cube or moving to TELEM means editing all of them.
- **Bluetooth pairing auto-accepts during the window** (`bt_pair.py:55-63` trusts on any request). Acceptable
  for a 60 s window. Note that BT and USB 3 (D435i, Arducam) radiate in 2.4 GHz near the FrSky X8R that carries the
  kill switch; check RC range with everything powered (TODO(verify)).
- **`network-online.target`** (`uav-camera.service:3-4`) can delay boot by the NetworkManager wait-online timeout
  when there's no network (TODO(verify) on the Orin). The camera doesn't need the network.
- **`run[0-9]{4}` pruning glob** stops matching at run 10000 (`start_mission.sh:44`). Cosmetic.

---

## Test results

Environment: macOS (Apple M1), Python 3.13.2, venv
`/private/tmp/claude-501/s/233614819840/scratchpad/venv_vio` with pytest, numpy and scipy (the core imports
scipy). Command:

```
cd ros2_ws/src/uav_vio && PYTHONPATH=$PWD <venv>/bin/python -m pytest -q -p no:cacheprovider test
....................  20 passed in 2.63s
```

- `test_vio_bridge_core.py` (10 tests): frame and twist recovery against ground truth with a 30 deg tilted camera,
  level world, init waits for low covariance, stale/too-old drops, jump absorption plus continuity, rotation
  jump, high-covariance hold without re-anchor, plausible gap kept, implausible gap → jump, camera_imu levelling on
  a slope.
- `test_fc_status_core.py` (10 tests): aux switch thresholds, statustext parsing, warning logic, commanded switch.
- **Missing coverage (probe written in scratchpad, not in the repo):** a long gap followed by a frame reset (C1),
  with the gates from `vio_bridge.yaml` (tests use the `GateParams()` defaults: `max_speed 4`, so the yaml's 7 m/s
  is never tested). `/private/tmp/claude-501/s/233614819840/scratchpad/probe/probe_gap.py` reproduces the teleport
  in all three cases.
- Bridge cost: about 91 µs per `process()` on the M1
  (`/private/tmp/claude-501/s/233614819840/scratchpad/probe/bench.py`), roughly < 0.5 ms on the Orin's A78AE
  (TODO(verify)). Not a latency concern.
- Not run: ROS nodes, launch files, `bridge_replay_check` (needs rosbag2 and the recorded bags), SITL.

---

## Ops and boot risks

**Single points of failure**
1. **Cube USB link**: carries VIO, mission commands and monitoring. A replug restarts the whole stack, and there's
   no FC-side fallback (C2). Moving to TELEM2 (Extension 4) avoids USB enumeration but has its own open hardware
   fault.
2. **The mission node is the only automatic failover path** (C2, I6).
3. **D435i + cuVSLAM**: one camera, one estimator; set 1 is the backup but only through (2) or the pilot.
4. **Orin-only configs** (C3) and one Orin disk.
5. **RC link** for the kill switch: independent of the Orin by design (good). The 2.4 GHz noise check is open.

**Failure scenarios mid-flight (as built)**

| Event | What happens | Gap |
|---|---|---|
| cuVSLAM short gap < `vio_timeout_s` | bridge HOLD, EKF dead-reckons, resumes; motion across the gap kept | relocalisation ≤ 3.5 m passes (C1) |
| cuVSLAM gap > `vio_timeout_s` in GUIDED | mission → set 1, hold, land | yaw source change (I1); bridge later resumes in a new frame, ignored on set 1 (OK) |
| cuVSLAM/camera restart in manual LOITER on set 2 | output teleports when it resumes (C1) | pilot must switch SG |
| camera driver hangs (no exit) | `Restart=on-failure` never fires; VIO stops; mission fails over | no camera liveness watchdog |
| MAVROS crash | not respawned; launch stays up; watchdog blind | C2(b), I6 |
| Cube USB replug | whole stack restarts (~20 s incl. `sleep 10`), new mission node IDLE while airborne | C2(a), I2 |
| Bridge crash | not respawned; mission fails over | I2 if it were respawned |
| Orin clock step | bridge drops input | I7 |
| Disk full | recorder/loggers fail silently | I9 |

**Boot ordering.** Mostly sound: topic-based waits (`wait_for_topic`) instead of relying on systemd ordering, plus a
conflict between mission and fclink. Things to watch: (a) `Type=simple` units are "started" immediately, so
`After=` orders nothing useful (handled by the topic waits); (b) cuVSLAM needs about 1 min, so boot-to-ready is
roughly 2-3 min (TODO(verify)); (c) the bag starts 10 s after launch (`start_mission.sh:53`), so the first 10 s
of MAVROS/bridge output aren't recorded. That's fine pre-flight but worth knowing when debugging start-up.

**Latency budget (VIO path)**, mostly from wiki numbers: exposure to driver stamp (unknown, TODO(verify)) +
cuVSLAM 17-21 ms + DDS/bridge < 1 ms + MAVROS + USB about 1-3 ms (TODO(verify)) → about 20-30 ms against
`VISO_DELAY_MS 30`. The EKF fuses at the delayed horizon, so a mismatch shows up as innovation, not instability.
Measure it (DataFlash `VISP`/`VISV` vs `XKF` innovations).

**CPU/GPU contention on the Orin Nano (8 GB shared, 25 W).** The wiki bench run measured YOLO 10 Hz on the GPU
alongside cuVSLAM at 29 Hz, so there's headroom today. The services set no priorities: no `Nice`, `CPUWeight`,
`OOMScoreAdjust` or `MemoryMax`, and `jetson_clocks` isn't used. Adding an edge LLM, STT, depth processing and
possibly Akida host work on 8 GB of shared memory makes the **OOM killer** the real risk, and it may pick the
cuVSLAM container. *Recommend:* `OOMScoreAdjust=-900` and higher `CPUWeight` for cuVSLAM and the mission stack, a
`MemoryMax` on the LLM service, and a tegrastats log in each run folder.

**SITL coverage.** SITL feeds "vicon" ExtNav on **set 1** (`sitl/sitl_gps_denied.parm:5-9`). The bridge, the
set 2→1 failover and the yaw-source change are never exercised. SITL can do all three: vicon on set 2,
`SIM_FLOW_ENABLE` plus a rangefinder on set 1 with compass yaw, then kill the vicon stream mid-mission. That
would also answer C2's and I1's TODO(verify)s.

---

## Strengths

- **The core is pure, ROS-free and unit-tested against ground truth** (`vio_bridge_core.py`, 10 tests), with an
  offline replay tool on real bags (`bridge_replay_check.py`). Gate values come from recorded data
  (`vio_bridge.yaml:2-4`).
- **Correct maths:** REP-103 mount (`mount_transform`, positive pitch = down), body-origin velocity with the lever
  arm (`:217`), pose covariance rotated into the corrected world frame including the re-anchor (`:299`), output
  floors (`:309-313`).
- **Jump absorption** keeps the published track continuous, so the EKF never sees an occlusion teleport. This
  matters because MAVROS doesn't set `reset_counter` (`:20-22`).
- **Read-only by construction:** a default plugin allowlist with no param, mission or setpoint plugins
  (`fc_link.launch.py:29`); the Jetson-never-writes-params rule is enforced in code, not only by convention.
- **fc_status** catches the subtle ArduPilot behaviour that commanded source switches are silent
  (`fc_status_core.py:11-13`), and flags set 2 without a tracking bridge.
- **Ops hygiene:** numbered runs/boots (no RTC), per-boot service logs with timestamps, the mission params copied into
  each run, read-only `check_*.sh` with clear PASS/FAIL, duplicate-process and port-in-use guards, a USB-inode
  watchdog, clean stop ordering (bag first), `Conflicts=` between mission and fclink, Arducam opened by
  `/dev/v4l/by-id` (not an index).
- **Parameter discipline:** an overlay `.parm` without calibration values, a 4.6.3 known-good dump, and a read-only
  checker run every flight day.

---

## Extension points & impact

**1. D435i depth for obstacle avoidance**
- *Touches:* `~/vio_config/d435i_vio.yaml` (C3: put it in the repo first) to enable the depth stream;
  `check_camera.sh` (depth fps, and the emitter check at `:64-67`); a new node (e.g.
  `uav_mission/obstacle_map.py`, pure core plus a ROS wrapper like the bridge) publishing an obstacle grid in the
  bridge's world frame (use `/mavros/local_position` or the bridge output for the pose); the planner in
  `mission_core.py` / `uav_gnc` safety box; bag topic list in `start_mission.sh:54-58`.
- *Conflict:* VIO requires the **IR emitter off** (wiki 03). Passive stereo depth on plain cardboard boxes may be
  sparse. Options: emitter on/off interleaving (`emitter_on_off`), feeding cuVSLAM only the emitter-off frames
  (halves its rate, TODO(verify) cuVSLAM tolerance), or accepting passive depth with textured obstacles.
  USB 3 bandwidth (two IR streams, depth and IMU) is fine; CPU/GPU load goes up (see contention). Keep it out
  of the VIO process.

**2. Downward camera for start-zone landing**
- *Touches:* the existing Arducam path in `die_detector.py` (already opened by `/dev/v4l/by-id`,
  `sweep_center_vio.yaml:80`). Add a tape detector (blue-tape square vs blue die: use shape and size, wiki 13 §8)
  to the same node or a sibling sharing the capture, so two processes don't fight over `/dev/video`. Then
  `die_geometry.py` (pixel → metres with rangefinder height), a `LAND_IN_ZONE` state in `mission_core.py` with
  footprint margins, the mission yaml, and `check_mission.sh` (detector status).
- *State estimation impact:* final alignment should use relative visual offsets, not EKF absolute position, so VIO
  drift over 13.7 m doesn't matter. During failover (set 1) the same visual servo still works.

**3. Extra loggers (rules Appendix B)**
- *Touches:* a small logger node or extension of the mission node writing JSONL to `$UAV_BOOT_LOG_DIR` /
  the run folder (both already exist and are fsynced per line through `log_service_to_file`). Fields: vehicle ID,
  system start/end, target discovery (time, position, colour), every leader message (raw plus parsed intent), NFC
  events, state transitions, EKF/flow health (`/uav/fc_status`, `/vio_bridge/status`), kill/failsafe events.
  Add the new topics to the bag list (`start_mission.sh:54-58`).
- *Watch:* use a monotonic clock plus mission-relative time (the wall clock can read 1969 or jump, I7); size-based
  pruning (I9); `--max-bag-duration` so a battery pull doesn't lose the log; R9 (velocity at the GCS) can reuse
  `/mavros/local_position/velocity_local`.

**4. Moving the Cube link to a TELEM UART (`/dev/ttyTHS1` → TELEM2)**
- *Touches (FC, humans):* `SERIAL2_PROTOCOL 2` and `SERIAL2_BAUD 921` are already set in the dump, but **all
  `SR2_*` are 0** → set them like `SR0_*` (10/10/2/5/2/2); `BRD_SER2_RTSCTS` per wiring; add the SR2 values to
  `cube_gps_denied.parm` and the `STREAMS` list in `check_cube_params.py:26`.
- *Touches (Orin):* the `fcu_url` default in `fc_link.launch.py:28` and `mission.launch.py:29` →
  `/dev/ttyTHS1:921600` (make it one env var in `uav_env.sh`, used by both launches and both start scripts);
  `start_mission.sh:15,25-32,72-78` and `start_fclink.sh:13,20-28,63-69`: the by-id wait and the inode watchdog are
  USB-specific (a UART never disappears, so the watchdog becomes a no-op; replace it with a MAVROS-heartbeat
  watchdog, which also covers I6); `check_cube_params.py:19` port; `check_fclink.sh` thresholds unchanged. Serial
  console/getty on `ttyTHS1` must be disabled (TODO(verify) on JetPack 7), and the user needs `dialout`
  (already in the units).
- *Open:* the Nov 5 fault (the Cube never hears the Orin on TELEM2) must be fixed first. Bandwidth: ODOMETRY at
  30 Hz plus streams fit easily at 921600 baud. TIMESYNC and `VISO_DELAY_MS` should be re-measured after the
  move.

---

*Not covered:* mission_core logic beyond failover (another audit), cuVSLAM internals and extrinsics (C3), the
ArduPilot source-level claims marked TODO(verify) (no SITL or firmware source on this machine), and anything on
the live Orin.
