# 06 Interface Control Document (as-built): UAV-ND drone software

Scope: `ros2_ws/src/uav_gnc`, `ros2_ws/src/uav_vio`, `ros2_ws/src/uav_mission` (nodes, launch, config, systemd,
SITL) and `packages/synapse-drone-claude-code/src` (agent-side expectations). Repo
the repo root, branch `minjae/experiment` (HEAD e54b1a4 = `main` after PR #20),
read-only analysis, 2026-12-12. Paths are relative to `ros2_ws/src/` unless they start with `packages/`, `wiki/`
or `~`. "TODO(verify)" means I could not confirm it from the repo (MAVROS internals, Cube state, Orin files
outside the repo).

Conventions: ROS 2 Jazzy, rclpy. `BE` = `qos_profile_sensor_data` (BEST_EFFORT, KEEP_LAST 5, volatile).
`R10` = depth `10` (RELIABLE, KEEP_LAST 10, volatile).

---

## 1. ROS graph

### 1.1 Node inventory

| Node (name) | Executable / entry | Started by |
|---|---|---|
| `mavros` | `mavros/mavros_node` | `uav_vio/launch/fc_link.launch.py:38-48` |
| `vio_mavros_bridge` | `uav_vio.vio_mavros_bridge:main` (`uav_vio/setup.py:25`) | `fc_link.launch.py:59-62` if `bridge:=true` |
| `fc_status` | `uav_vio.fc_status_node:main` (`uav_vio/setup.py:26`) | `fc_link.launch.py:63-65` if `status:=true` (default) |
| `bridge_replay_check` | `uav_vio.bridge_replay_check:main` (`uav_vio/setup.py:27`); offline CLI, reads mcap bags, no graph | by hand |
| `uav_mission` | `uav_mission.mission_node:main` (`uav_mission/setup.py:23`); hosts `uav_gnc.FcCommander` as a library | `uav_mission/launch/mission.launch.py:47-48` |
| `rc_trigger` | `uav_mission.rc_trigger_node:main` (`uav_mission/setup.py:26`) | `mission.launch.py:49-51` if `rc_trigger:=true` |
| `die_detector` | `uav_mission.die_detector:main` (`uav_mission/setup.py:25`); Ultralytics from `die_venv` on PYTHONPATH | `mission.launch.py:52-59` if `die_detector:=true` |
| `fake_die` | `uav_mission.fake_die:main` (`uav_mission/setup.py:24`); SITL | `mission.launch.py:60-64` if `fake_die:=true` |
| `realsense2_camera` (`/camera/camera`) | external | `systemd/start_camera.sh:37` |
| cuVSLAM (`/visual_slam/*`) | external, Docker `uavnd/cuvslam:4.6`, container `uav_cuvslam`, launch file `~/vio_config/cuvslam/cuvslam_live.launch.py` (outside repo) | `systemd/start_cuvslam.sh:28-38` |
| `check_camera`, `check_cuvslam`, `check_fclink`, `check_mission`, `sitl_rec` | inline Python, transient | `systemd/check_*.sh`, `sitl/rec.py` |

### 1.2 `vio_mavros_bridge` (`uav_vio/uav_vio/vio_mavros_bridge.py`, core `vio_bridge_core.py`)

| Dir | Topic | Type | Rate | QoS | frame_id | Ref |
|---|---|---|---|---|---|---|
| sub | `input_topic` = `/visual_slam/tracking/odometry` | `nav_msgs/Odometry` | ~26-30 Hz | BE | cuVSLAM `odom` / child `camera_link` | `:40`, `:62` |
| sub | `imu_topic` = `/camera/camera/imu` (only `level_mode: camera_imu`, destroyed once leveled) | `sensor_msgs/Imu` | ~250 Hz | BE | `camera_imu_optical_frame` | `:64-66`, `:80` |
| pub | `output_topic` = `/mavros/odometry/out` | `nav_msgs/Odometry` | input rate, capped at `max_rate_hz` 30; only in state TRACKING | RELIABLE, KEEP_LAST 10 | `odom` / child `base_link` | `:41-43`, `:57-59`, `:98-112` |
| pub | `/vio_bridge/status` (hard-coded name) | `std_msgs/String` JSON | 1 Hz | R10 | n/a | `:60`, `:67`, `:124-130` |

Output header stamp = cuVSLAM input stamp (camera clock; MAVROS timesync maps it to FCU time) (`:102`). No services.

Parameters (`:39-52`; gate params generated from `GateParams`, `vio_bridge_core.py:80-92`). Override file:
`uav_vio/config/vio_bridge.yaml`, loaded only by `fc_link.launch.py:61`.

| Param | Code default | `vio_bridge.yaml` | Units | Ref |
|---|---|---|---|---|
| `input_topic` / `output_topic` | `/visual_slam/tracking/odometry` / `/mavros/odometry/out` | same (`:7-8`) | | `:40-41` |
| `frame_id` / `child_frame_id` | `odom` / `base_link` | same (`:9-10`) | must match MAVROS TF names | `:42-43` |
| `cam_x`, `cam_y`, `cam_z` | 0, 0, 0 | 0.134, 0.0, -0.110 (`:18-20`) | m, base_link FLU | `:44` |
| `cam_roll_deg`, `cam_yaw_deg` | 0, 0 | 0, 0 (`:21`, `:23`) | deg | `:45-46` |
| `cam_pitch_down_deg` | **30.0** | **-0.6** (`:22`) | deg, + = lens down | `:45` |
| `level_mode` | `none` | `none` (`:27`) | `none` / `camera_imu` | `:49` |
| `imu_topic`, `level_samples` | `/camera/camera/imu`, 200 | same (`:28-29`) | | `:52`, `:65` |
| `max_rate_hz` | 30.0 | 30.0 (`:31`) | Hz | `:50` |
| `max_speed` | **4.0** | **7.0** (`:36`) | m/s | core `:81` |
| `step_margin` | 0.05 | 0.05 | m | core `:82` |
| `max_ang_rate_deg` / `ang_margin_deg` | 300 / 3 | same | deg/s, deg | core `:83-84` |
| `max_pos_var` | 0.02 | 0.02 | m^2 | core `:85` |
| `max_gap_s` | 0.3 | 0.3 | s | core `:86` |
| `recover_frames` | 15 | 15 | frames | core `:87` |
| `predict_max_s` | 0.5 | 0.5 | s | core `:88` |
| `max_age_s` | 0.25 | 0.25 | s (<= 0 disables) | core `:89` |
| `min_pos_var` / `min_rot_var` / `min_vel_var` | 1e-4 / 1e-4 / 1e-3 | same | m^2, rad^2, (m/s)^2 | core `:90-92` |

### 1.3 `fc_status` (`uav_vio/uav_vio/fc_status_node.py`, core `fc_status_core.py`)

| Dir | Topic | Type | Rate | QoS | Ref |
|---|---|---|---|---|---|
| sub | `/mavros/state` | `mavros_msgs/State` | ~1 Hz | BE | `:36` |
| sub | `/mavros/rc/in` | `mavros_msgs/RCIn` | Cube `SR0_RC_CHAN` (5 Hz in `sitl/sitl_gps_denied.parm:25`) | BE | `:37` |
| sub | `/mavros/statustext/recv` | `mavros_msgs/StatusText` | event | BE | `:38` |
| sub | `/vio_bridge/status` | `std_msgs/String` | 1 Hz | R10 | `:39` |
| sub | `/uav/ekf_source_cmd` | `std_msgs/UInt8` | event | R10 | `:40` |
| pub | `/uav/fc_status` | `std_msgs/String` JSON | 1 Hz | R10 | `:41-42`, `:68-71` |

Parameter `source_switch_channel` = 10 (`:29`). No yaml sets it (`fc_link.launch.py:63-65` passes no parameters). No services.

### 1.4 `uav_mission` (`uav_mission/uav_mission/mission_node.py` + `uav_gnc/uav_gnc/fc_commander.py`)

Publishes

| Topic | Type | Rate | QoS | Ref |
|---|---|---|---|---|
| `/uav/mission/state` | `std_msgs/String` JSON | 2 Hz | R10 | `mission_node.py:84`, `:86`, `:189-199` |
| `/uav/ekf_source_cmd` | `std_msgs/UInt8` | event: only when the FC **accepts** MAV_CMD 42007 | R10 | `mission_node.py:60`, `:116-119`; `fc_commander.py:103-107` |
| `/mavros/setpoint_raw/local` | `mavros_msgs/PositionTarget` | 10 Hz (every tick) while a `hold`/`velocity` Cmd is wanted | R10 | `fc_commander.py:56`, `:109-138`; tick `mission_node.py:85` |
| `/mavros/global_position/set_gp_origin` | `geographic_msgs/GeoPointStamped` (no frame_id) | every `retry_s` while PREFLIGHT and `home_ok` false | R10 | `fc_commander.py:57`, `:81-87`; `mission_core.py:278-281` |

Subscribes (`mission_node.py:72-81`; all BE except `/uav/die/target` R10)

| Topic | Type | Use |
|---|---|---|
| `/mavros/state` | `mavros_msgs/State` | `link_ok` (connected and fresh <= `link_timeout_s`), armed, mode (`:93-94`, `:139-143`) |
| `/mavros/local_position/pose` | `geometry_msgs/PoseStamped` | x, y, z, yaw (ENU); `pose_ok` fresh <= `pose_timeout_s` (`:96-98`) |
| `/mavros/local_position/velocity_local` | `geometry_msgs/TwistStamped` | `vz` only (`:100-101`) |
| `/mavros/battery` | `sensor_msgs/BatteryState` | `percentage` if 0..1, else None (`:103-105`) |
| `/mavros/statustext/recv` | `mavros_msgs/StatusText` | EKF source set from text; severity <= WARNING into `fc_errors` (deque 3) (`:111-114`) |
| `/mavros/rc/in` | `mavros_msgs/RCIn` | RC source-set switch on `source_switch_channel` (`:107-109`) |
| `/mavros/odometry/out` | `nav_msgs/Odometry` | **freshness only**: `vio_ok` = bridge output within `vio_timeout_s` (`:133-134`, `:145`) |
| `/uav/die/target` | `geometry_msgs/PointStamped` | x (fwd), y (left); z and header ignored; receipt time used (`:126-131`) |
| `/mavros/home_position/home` | `mavros_msgs/HomePosition` | `home_ok` latch (never cleared) (`:121-124`) |

Services served: `/uav/mission/start`, `/uav/mission/abort` (`std_srvs/Trigger`; `:82-83`, handlers `:152-170`).
Services called through `FcCommander` (async, retried by `CommandGate` every `retry_s`, `mission_core.py:500-518`):
`/mavros/set_mode` (`SetMode`), `/mavros/cmd/arming` (`CommandBool`), `/mavros/cmd/command` (`CommandLong`)
(`fc_commander.py:53-55`). Start is refused unless all three are ready (`mission_node.py:153-154`).

Parameters: every field of `mission_core.Params` (`mission_core.py:63-107`) and `uav_gnc.limits.Limits`
(`limits.py:7-12`) is declared with its default's Python type (`mission_node.py:44-45`), so a YAML int for a float
param is rejected. Node-only params at `:46-51`, `:54`, `:69`. **Only one params file is loaded**: launch arg
`params:=` (`mission.launch.py:31`, `:48`), default `config/mission.yaml`; the boot service passes
`$UAV_MISSION_PARAMS` (`systemd/start_mission.sh:50-51`).

| Param | Default | Units | Ref | Non-default value in |
|---|---|---|---|---|
| `profile` | `sweep` | hover / square / sweep | `mission_core.py:64` | flight_test `hover`; square_3m, square_10m `square` |
| `hover_s` | 10.0 | s | `:65` | flight_test 20; square_3m 5; square_10m 5 |
| `square_side` | 1.0 | m (negative = mirrored) | `:66` | square_3m 3.0; square_10m 10.0 |
| `path_speed` | 0.3 | m/s (waypoints: 0 = no speed cmd) | `:67` | square_10m 1.0 |
| `path_mode` | `carrot` | carrot / waypoints | `:68` | square_10m `waypoints` |
| `path_settle_s` | 2.0 | s | `:69` | (square_10m restates) |
| `takeoff_alt` | 3.0 | m above ground_z | `:70` | flight_test 1.5; square_3m 1.5 |
| `alt_tol` / `vz_tol` / `stable_s` | 0.3 / 0.2 / 2.0 | m, m/s, s | `:71-73` | none |
| `preflight_timeout_s` / `takeoff_timeout_s` / `takeoff_retry_s` | 20 / 30 / 5 | s | `:74-76` | none |
| `min_start_battery` | 0.5 | fraction | `:77` | flight_test, square_10m, sweep 0.6 |
| `rtl_battery` | 0.3 | fraction | `:78` | flight_test, square_10m 0.35 |
| `time_limit_s` | 600.0 | s from takeoff | `:79` | flight_test 120; square_3m 150; square_10m 150; sweep 240 |
| `failsafe_hold_s` / `mode_grace_s` | 3.0 / 3.0 | s | `:80-81` | none |
| `require_vio` | false | bool | `:82` | true in all four flight files |
| `sweep_end` | `rtl` | rtl / return | `:84` | flight_test `return` |
| `area_x_min/x_max/y_min/y_max` | 2 / 6 / 2 / 6 | m, takeoff frame | `:85-88` | flight_test 0.5/2.5/0/1.5; sweep -2.5/2.5/-2.5/2.5 |
| `lane_spacing` | 1.0 | m | `:89` | flight_test 0.75; sweep 2.5 |
| `transit_speed` / `sweep_speed` | 0.5 / 0.5 | m/s | `:90-91` | flight_test 0.3 / 0.3 |
| `max_lead` / `wp_tol` | 1.0 / 0.3 | m | `:92-93` | square_10m wp_tol 0.5 |
| `seen_frames` / `lost_s` / `det_timeout_s` | 5 / 2.0 / 0.3 | frames, s, s | `:95-97` | sweep det_timeout_s 0.5 |
| `center_tol` / `centered_s` | 0.15 / 5.0 | m, s | `:98-99` | none |
| `center_end` / `center_hover_s` | `land` / 30.0 | land / hover_rtl, s | `:100-101` | sweep `hover_rtl` |
| `center_kp/ki/kd`, `center_max_speed`, `center_ma_len` | 0.6/0.05/0.1, 0.5, 5 | (m/s)/m, m/s per axis, samples | `:102-106` | none |
| `alt_kp` | 0.8 | (m/s)/m | `:107` | none |
| `max_alt` | 5.0 | m above ground_z | `limits.py:8` | flight_test 2.5; square_3m 2.5; square_10m 4.0; sweep 4.0 |
| `min_alt` | 0.5 | m above ground_z | `limits.py:9` | none |
| `max_radius` | 20.0 | m horizontal from limits origin | `limits.py:10` | flight_test 3.5; square_3m 5.0; square_10m 16.0; sweep 7.0 |
| `max_speed` | 1.0 | m/s horizontal; velocity setpoints + DO_CHANGE_SPEED cap only | `limits.py:11` | flight_test 0.5; square_3m 0.5; square_10m 2.0; sweep 0.7 |
| `max_vz` | 0.5 | m/s | `limits.py:12` | flight_test 0.3; square_3m 0.3 |
| `link_timeout_s` / `pose_timeout_s` | 3.0 / 0.5 | s | `mission_node.py:46-47` | none |
| `vio_timeout_s` | 0.5 | s | `:48` | square_3m 1.5; square_10m 1.0; sweep 1.5 |
| `source_switch_channel` | 10 | RC ch, 1-based | `:49` | none |
| `origin_lat` / `origin_lon` / `origin_alt` | 41.7030 / -86.2390 / 220.0 | deg, deg, m | `:50-51` (also `fc_commander.py:58`) | none |
| `retry_s` | 1.5 | s | `:54` | none |
| `det_gap_s` | 0.3 | s | `:69` | sweep 0.5 |

### 1.5 `rc_trigger` (`uav_mission/uav_mission/rc_trigger_node.py`, core `rc_trigger_core.py`)

| Dir | Name | Type | Rate / QoS | Ref |
|---|---|---|---|---|
| sub | `/mavros/rc/in` | `mavros_msgs/RCIn` | BE | `:34` |
| sub | `/uav/mission/state` | `std_msgs/String`, reads only key `state` | R10 | `:35`, `:51-55` |
| call | `/uav/mission/start`, `/uav/mission/abort` | `std_srvs/Trigger` | on debounced edges | `:36`, `:65-83` |
| pub | `/uav/rc_trigger/status` | `std_msgs/String` JSON | 1 Hz, R10 | `:37`, `:39`, `:85-89` |

Params: `channel` 6 (`:28`; launch arg `rc_channel`, `mission.launch.py:37`, `:50`; boot service from
`UAV_RC_CHANNEL`, `start_mission.sh:50`); `low_us` 1300, `high_us` 1700, `hold_s` 0.5 s, `rc_timeout_s` 1.0 s,
`abort_on_low` true (`rc_trigger_core.py:20-25`, declared `rc_trigger_node.py:29`). The launch passes only `channel`
(`mission.launch.py:50`), so **no yaml can set the TriggerParams**. "Flying" = mission state not in
`{IDLE, DONE, PILOT, ABORTED, ''}` (`rc_trigger_core.py:16`).

### 1.6 `die_detector` (`uav_mission/uav_mission/die_detector.py`, geometry `die_geometry.py`)

| Dir | Name | Type | Rate / QoS | frame_id | Ref |
|---|---|---|---|---|---|
| sub | `/mavros/local_position/pose` | `PoseStamped` (z, roll, pitch) | BE | | `:103`, `:147-151` |
| sub | `/mavros/state` | `mavros_msgs/State` (armed) | BE | | `:104`, `:153-154` |
| pub | `/uav/die/target` | `geometry_msgs/PointStamped` | one per processed frame with a target-colour die, <= `rate_hz` | R10, `base_link` | `:105`, `:191-196` |
| pub | `/uav/die/status` | `std_msgs/String` JSON | 1 Hz, R10 | | `:106-107`, `:237-252` |
| dev | camera via OpenCV V4L2, MJPG; **not a ROS topic** | | | | `:44-49`, `:111` |

Params (`:80-92`). Override: the `die_detector:` section of the same params file (`mission.launch.py:53`); only
`sweep_center_vio.yaml:73-89` has one. `record_dir` is always overridden from launch arg `die_record_dir` (`:54`).
`target` is read once at start; there is no parameter callback, so the target colour cannot change at runtime.

| Param | Default | `sweep_center_vio.yaml` | Units |
|---|---|---|---|
| `weights` | `~/Documents/uav-nd/agenticROS-Drone/die_tracking/models/dice_v3.pt` (`:37`) | same (`:77`) | path |
| `target` | `red_dice` | `red_dice` (`:75`) | YOLO class name (`black_dice`, `blue_dice`, `yellow_dice`, `red_dice`) |
| `conf` | 0.5 | 0.5 | 0..1 |
| `imgsz` | 640 | not set | px |
| `device` | `''` = auto GPU `0` / `cpu` (`:138-143`) | not set | |
| `camera` | `'0'` | `/dev/v4l/by-id/usb-Arducam_Arducam_B0495__USB3_2.3MP__Arducam_202500915_0001-video-index0` (`:80`) | index or path |
| `width` / `height` | 1920 / 1200 | same | px |
| `hfov_deg` | 82.0 | same | deg |
| `image_top` | `forward` | `forward` (`:87`) | forward / left / back / right |
| `min_height` | 0.5 | 0.5 | m |
| `die_side_m` | 0.1524 | not set | m |
| `rate_hz` | 10.0 | 10.0 | Hz (upper bound) |
| `record_dir` | `''` | from launch | path |

### 1.7 `fake_die` (`uav_mission/uav_mission/fake_die.py`, SITL)

sub `/mavros/local_position/pose` (BE, `:45`); pub `/uav/die/target` (R10, `:47`) at `rate_hz` (`:48`) only while the
die is inside the simulated footprint and alt >= `min_alt` (`:58-79`). Params: `die_x` 4.0, `die_y` 4.0 (local ENU m),
`half_fov_deg` 30, `min_alt` 1.0, `noise_std` 0.03, `hide_after_s` -1, `hide_for_s` 0, `rate_hz` 10 (`:36-41`, `:48`).
Launch sets `die_x`, `die_y`, `hide_after_s`, `hide_for_s` (`mission.launch.py:38-41`, `:60-64`).

### 1.8 Producer -> topic -> consumers

| Topic | Producer(s) | Consumers |
|---|---|---|
| `/visual_slam/tracking/odometry` | cuVSLAM | `vio_mavros_bridge`; `check_cuvslam.sh:25`; `start_mission.sh:34` and `start_fclink.sh:32` (wait/notice); both bags |
| `/mavros/odometry/out` | `vio_mavros_bridge` | MAVROS `odometry` plugin (-> MAVLink ODOMETRY); `uav_mission` (freshness); `check_fclink.sh:29`; both bags |
| `/vio_bridge/status` | `vio_mavros_bridge` | `fc_status`; both bags |
| `/uav/fc_status` | `fc_status` | `check_fclink.sh:32`; both bags. **Not `uav_mission`** |
| `/uav/ekf_source_cmd` | `uav_mission` | `fc_status`; mission bag |
| `/uav/mission/state` | `uav_mission` | `rc_trigger`; `check_mission.sh:19`; `sitl/rec.py:27`; mission bag |
| `/uav/rc_trigger/status` | `rc_trigger` | `check_mission.sh:20`; mission bag |
| `/uav/die/target` | `die_detector` or `fake_die` | `uav_mission`; mission bag |
| `/uav/die/status` | `die_detector` | `check_mission.sh:23`; mission bag |
| `/mavros/setpoint_raw/local` | `FcCommander` | MAVROS `setpoint_raw`; mission bag |
| `/mavros/global_position/set_gp_origin` | `FcCommander` | MAVROS `global_position` |

---

## 2. MAVROS / MAVLink surface

### 2.1 Plugin sets (`uav_vio/launch/fc_link.launch.py`)

| Set | Plugins | Ref | Used when |
|---|---|---|---|
| READ_ONLY | `sys_status`, `sys_time`, `imu`, `local_position`, `odometry`, `rc_io` | `:29` | always (`uav-fclink` via `start_fclink.sh:45`, which never passes `allow_commands`) |
| COMMAND (added) | `command`, `setpoint_raw`, `global_position`, `home_position` | `:31`, selected `:36-37` | `allow_commands:=true`; `mission.launch.py:46` hard-codes it, so every mission launch (boot service and SITL) has it |

Other MAVROS node params: `fcu_url` (default `CUBE_USB` = `/dev/serial/by-id/usb-Hex_ProfiCNC_CubeOrange_440045001451303437363830-if00:115200`, `:28`, `:54`; duplicated in `mission.launch.py:28-29`, `start_fclink.sh:13`, `start_mission.sh:15`), `gcs_url ''`, `tgt_system 1`, `tgt_component 1`, `fcu_protocol v2.0`, `plugin_allowlist` (`:40-47`); plus `uav_vio/config/mavros_params.yaml:4-8` (`/mavros/time`: `timesync_mode MAVLINK`, `timesync_rate 10.0`, `system_time_rate 1.0`). TODO(verify): that the `/mavros/time` key matches the `sys_time` plugin's node name in the installed MAVROS 2 version (otherwise timesync stays off and odometry stamps are not mapped to FCU time).

### 2.2 MAVROS topics and services used, and the plugin each needs

| MAVROS interface | Dir (from our side) | Plugin | Our users | MAVLink |
|---|---|---|---|---|
| `/mavros/state` | sub | `sys_status` | `fc_status_node.py:36`, `mission_node.py:73`, `die_detector.py:104`, `check_fclink.sh:31` | HEARTBEAT |
| `/mavros/battery` | sub | `sys_status` | `mission_node.py:76` | SYS_STATUS / BATTERY_STATUS |
| `/mavros/statustext/recv` | sub | `sys_status` | `fc_status_node.py:38`, `mission_node.py:77` | STATUSTEXT |
| `/mavros/imu/data` | sub (check, bags) | `imu` | `check_fclink.sh:27` | ATTITUDE(_QUATERNION), RAW/SCALED_IMU |
| `/mavros/local_position/pose` | sub | `local_position` | `mission_node.py:74`, `die_detector.py:103`, `fake_die.py:45`, `check_fclink.sh:28`, `sitl/rec.py:28` | LOCAL_POSITION_NED + ATTITUDE |
| `/mavros/local_position/velocity_local` | sub | `local_position` | `mission_node.py:75` | LOCAL_POSITION_NED |
| `/mavros/odometry/out` | pub (bridge) | `odometry` | `vio_mavros_bridge.py:57` | ODOMETRY (to FC) |
| `/mavros/rc/in` | sub | `rc_io` | `fc_status_node.py:37`, `mission_node.py:78`, `rc_trigger_node.py:34`, `check_fclink.sh:30` | RC_CHANNELS (needs `SR0_RC_CHAN` > 0) |
| (timesync) | n/a | `sys_time` | needed for camera->FCU stamp mapping | TIMESYNC, SYSTEM_TIME |
| `/mavros/set_mode` | call | `sys_status` | `fc_commander.py:53`, `:74-79` | SET_MODE (custom_mode by name) |
| `/mavros/cmd/arming` | call | `command` | `fc_commander.py:54`, `:89-90` | COMMAND_LONG MAV_CMD_COMPONENT_ARM_DISARM (400), arm only |
| `/mavros/cmd/command` | call | `command` | `fc_commander.py:55`, `:92-107` | COMMAND_LONG (table 2.3) |
| `/mavros/setpoint_raw/local` | pub | `setpoint_raw` | `fc_commander.py:56`, `:109-138` | SET_POSITION_TARGET_LOCAL_NED |
| `/mavros/global_position/set_gp_origin` | pub | `global_position` | `fc_commander.py:57`, `:81-87` | SET_GPS_GLOBAL_ORIGIN |
| `/mavros/home_position/home` | sub | `home_position` | `mission_node.py:81` | HOME_POSITION |

Note: `/mavros/set_mode` is served by `sys_status`, which is in the read-only set. `uav-fclink` could therefore change
mode if any node called it; nothing in that stack does (only `FcCommander`, which only runs in `uav_mission`).

### 2.3 MAV_CMDs, modes, setpoint encodings

| What | Value | Params sent | Clamp | Ref |
|---|---|---|---|---|
| MAV_CMD_NAV_TAKEOFF | 22 | `param7` = alt (m) | `min(alt, max_alt)` | `fc_commander.py:30`, `:92-95` |
| MAV_CMD_DO_CHANGE_SPEED | 178 | `param1`=1 (ground speed), `param2`=speed, `param3`=-1 (throttle unchanged) | `[0.1, max_speed]` | `:31`, `:97-101` |
| MAV_CMD_SET_EKF_SOURCE_SET | 42007 | `param1` = set (mission only ever sends 1) | none | `:32`, `:103-107`; `mission_core.py:58-59`, `:407`, `:419` |
| MAV_CMD_COMPONENT_ARM_DISARM | 400 (via `CommandBool value=True`) | arm only; disarm never sent | none | `:89-90` |
| SET_MODE | names | allowlist `GUIDED, LAND, RTL, LOITER, BRAKE`; mission uses GUIDED, LAND, RTL | allowlist | `fc_commander.py:33`, `:74-79`; `mission_core.py:283`, `:417`, `:426` |
| SET_GPS_GLOBAL_ORIGIN | lat/lon/alt = `origin_lat/lon/alt` | header.stamp only | none | `fc_commander.py:81-87`; `mission_node.py:50-51`, `:57` |
| Position target | `coordinate_frame` FRAME_LOCAL_NED (1), `type_mask` POS_YAW (ignore vel, accel, yaw_rate); values given in **ENU**, MAVROS converts | x, y, z, yaw | `clamp_hold`: radius, `[min_alt, max_alt]` above origin z | `:36-38`, `:109-122`; `limits.py:15-29` |
| Velocity target | same frame flag, `type_mask` VEL_YAW; ENU m/s | vx, vy, vz, yaw | `clamp_velocity`: `max_speed`, `max_vz`, outward component removed at radius/alt limits | `:40-42`, `:124-138`; `limits.py:32-56` |

Mode expectations per mission state (pilot override detection): GUIDED in TAKEOFF/HOVER/PATH/TRANSIT/SWEEP/CENTER,
`{GUIDED, LAND}` in FAILSAFE, `{LAND}` in LAND, `{RTL, LAND}` in RTL (`mission_core.py:55-56`, `:252-254`).

Cube-side parameters the interface depends on (set by humans, not by code): `VISO_TYPE 1`, `EK3_SRC2_*` = ExternalNav
(wiki `09-cube-parameters.md:31-33`), `RC10_OPTION 90` (source-set switch, `fc_status_core.py:7`), `SR0_RC_CHAN > 0`
(`fc_status_node.py:13`), `RTL_ALT 300` (wiki 09:37), `WPNAV_SPEED/ACCEL` defaults (wiki 09:39). SITL equivalents in
`uav_mission/sitl/sitl_gps_denied.parm:1-27` (note: SITL external nav is on **set 1**, `:5-9`).

---

## 3. Message contracts

### 3.1 `/uav/die/target` (`geometry_msgs/PointStamped`)

| Field | Producer semantics | Consumer use |
|---|---|---|
| `header.frame_id` | `'base_link'` (`die_detector.py:194`, `fake_die.py:75`) | ignored |
| `header.stamp` | **publish time** after YOLO (`die_detector.py:193`); frame capture time `t_frame` is read (`:161`) but never used | ignored; mission uses receipt time (`mission_node.py:127-131`) |
| `point.x` | metres forward of the drone, ground plane, **level, heading-aligned** frame (roll/pitch removed, yaw kept) (`die_geometry.py:15-18`, `:50-66`) | `det_fwd` (`mission_node.py:131`) |
| `point.y` | metres left, same frame | `det_left` |
| `point.z` | YOLO confidence 0..1 of the best target-colour box (`die_detector.py:195`); `fake_die` sends constant 0.9 (`fake_die.py:78`) | **ignored** |
| Presence | published only when a die of `target` class is seen, pose known, height >= `min_height` (`die_detector.py:186-196`). Absence = not seen | `det_frames` counts messages with gaps <= `det_gap_s` (`mission_node.py:128-129`); "seen now" = last message <= `det_timeout_s` old (`mission_core.py:471-472`); lost = > `lost_s` (`:379`) |

Consumer conversion: level-body offset -> world ENU with yaw only (`mission_core.py:392-393`; `guidance.py:121-128`).

### 3.2 `/uav/mission/state` (`std_msgs/String`, JSON, 2 Hz)

| Key | Type | Always? | Meaning | Ref |
|---|---|---|---|---|
| `state` | str | yes | IDLE, PREFLIGHT, TAKEOFF, HOVER, PATH, TRANSIT, SWEEP, CENTER, LAND, RTL, FAILSAFE, DONE, PILOT, ABORTED | `mission_core.py:45-47`, `:488` |
| `reason` | str | yes | reason of the last transition ('' at start) | `:488` |
| `in_state_s` | float or null | yes | s in state, null in IDLE | `:489` |
| `mission_s` | float or null | yes | s since arming in PREFLIGHT (named takeoff) | `:490` |
| `carrot` | [x, y, z] | PATH/TRANSIT/SWEEP | current position target (local ENU) | `:492-493` |
| `path_point` | "i/n" | PATH/TRANSIT/SWEEP | follower segment index | `:494` |
| `target_offset` | [fwd, left] | CENTER with data | moving-average die offset, m | `:495-496` |
| `link_ok` | bool | yes | | `mission_node.py:193` |
| `armed` | bool | yes | | `:193` |
| `mode` | str | yes | FC mode, '' before first state | `:193` |
| `pose_ok` | bool | yes | | `:193` |
| `alt` | float or null | yes | z - ground_z, null before arming | `:194` |
| `pos` | [x, y] | yes | local ENU, m | `:195` |
| `home_ok` | bool | yes | | `:195` |
| `battery` | float or null | yes | fraction 0..1 | `:196` |
| `vio_ok` | bool | yes | bridge output fresh | `:196` |
| `source_set` | int or null | yes | effective EKF set (FC-side if known, else RC) | `:196`; `fc_status_core.py:88-89` |
| `fc_errors` | [str] (<= 3) | yes | recent FC STATUSTEXT with severity <= WARNING | `:197`; `:70`, `:111-114` |
| `preflight_problems` | [str] | yes | reasons start would be refused; only computed in IDLE, else [] | `:198`; `mission_core.py:187-210` |

Consumers and keys read: `rc_trigger` (`state`, `rc_trigger_node.py:53`); `check_mission.sh:35-41` (`state`, `reason`,
`preflight_problems`, `mode`, `armed`, `source_set`, `vio_ok`, `home_ok`, `battery`, `fc_errors`); `sitl/rec.py:17-21`
(`state`, `reason`, `mode`, `armed`, `alt`, `pos`, `preflight_problems`, `fc_errors`).

### 3.3 `/uav/ekf_source_cmd` (`std_msgs/UInt8`)

`data` = EKF source set number the FC **accepted** via MAV_CMD 42007 (`mission_node.py:116-119`, callback wired at
`:56`, fired from `fc_commander.py:105-107`). Published once per accepted command (the gate may resend the same command
every `retry_s` while still wanted, so duplicates are possible). Today only `1` (flow) is ever sent. Exists because
ArduPilot 4.6 does not print "Using EKF Source Set N" for commanded switches (`fc_status_core.py:11-13`). Consumer:
`fc_status` sets `fc_source_set` and clears `ext_nav_in_use` (`fc_status_core.py:74-77`).

### 3.4 `/vio_bridge/status` (`std_msgs/String`, JSON, 1 Hz; `vio_mavros_bridge.py:124-130`, fields `vio_bridge_core.py:117-127`)

| Key | Type | Meaning |
|---|---|---|
| `received`, `published` | int | input frames / output messages (cumulative) |
| `stale`, `too_old` | int | dropped out-of-order / older than `max_age_s` |
| `jumps`, `gaps`, `high_cov`, `holds` | int | gating events (cumulative) |
| `last_reject` | str | `"<kind>: <detail>"` of the last event |
| `jump_absorbed_m` | float (3 dp) | total displacement absorbed into the offset |
| `state` | str | `WAIT_LEVEL`, `WAIT_INIT`, `TRACKING`, `HOLD` (`vio_bridge_core.py:134`) |
| `measured_tilt_deg` | float or null | camera tilt measured by IMU leveling (`camera_imu` mode only) |

Consumer: `fc_status` reads `state`, `published` only (`fc_status_core.py:79-86`).

### 3.5 `/uav/fc_status` (`std_msgs/String`, JSON, 1 Hz; `fc_status_core.py:108-115`)

`connected` (bool), `armed` (bool), `mode` (str), `source_set` (int|null, FC-side else RC), `rc_source_set` (int|null;
PWM < 1200 -> 1, > 1800 -> 3, else 2; `:21-41`), `fc_source_set` (int|null; STATUSTEXT or accepted command),
`ext_nav_in_use` (bool; "using external nav data" seen since last switch, `:70-71`), `bridge_state` (str|null),
`bridge_published` (int|null), `warnings` ([str]; `:91-106`: no/stale MAVROS state > 3 s, not connected, set 2 while
bridge not TRACKING or status stale > 3 s, RC vs FC set mismatch). Consumer: `check_fclink.sh:48-54` (`bridge_state`,
`source_set`, `ext_nav_in_use`, `warnings`).

### 3.6 `/uav/die/status` (`std_msgs/String`, JSON, 1 Hz; `die_detector.py:248-251`)

`ok` (bool, no problem), `problem` (str), `target` (str), `camera` (str), `camera_fps` (float), `detect_hz` (float),
`device` (str), `height` (float|null, EKF z - ground_z), `armed` (bool), `published` (int, cumulative `/uav/die/target`
count), `last` (null or `{conf, px:[u,v], offset:[fwd,left]|null, height_from_die, age_s}`, `:201-203`, `:245-247`).
Consumer: `check_mission.sh:53-57` (`ok`, `detect_hz`, `target`, `camera_fps`, `device`, `problem`, `last`).

### 3.7 `/uav/rc_trigger/status` (`std_msgs/String`, JSON, 1 Hz; `rc_trigger_node.py:86-89`)

`channel`, `pwm` (int|null), `switch` (LOW/MID/HIGH|null), `ready_to_start` (bool), `mission_state` (str), `status`
(free text from `rc_trigger_core.py:58-82`). Consumer: `check_mission.sh:42-47` (substring `'ready'` in `status`).

### 3.8 `/uav/mission/start`, `/uav/mission/abort` (`std_srvs/Trigger`)

start: `success=false` with `'; '`-joined preflight problems, `'mission already <STATE>'`, or "MAVROS command services
not available"; `success=true, 'started'` (`mission_node.py:152-165`; `mission_core.py:212-221`). A finished mission
(DONE/PILOT/ABORTED) resets on the next start if disarmed (`:213-214`). abort: false if IDLE or terminal; otherwise sets
`abort_requested`: PREFLIGHT -> ABORTED, GUIDED flight states -> LAND (`mission_core.py:223-227`, `:244-246`, `:265-267`).
Abort is not honoured in FAILSAFE/RTL/LAND (they already end in LAND/RTL).

---

## 4. Config inventory

All mission files have one top-level node key `uav_mission:` and are loaded **alone** (not layered over `mission.yaml`),
so "not set" means the code default from section 1.4. Their headers say "Overrides mission.yaml defaults"; the effect is
the same only because `mission.yaml` equals the code defaults (diff below). Checked with a script against
`Params()`/`Limits()`/node defaults: no unknown keys and no int/float type mismatches in any file.

| File | Profile | Differs from code default | Not set (code default used) | Selected by |
|---|---|---|---|---|
| `uav_mission/config/mission.yaml` | sweep | **nothing** (51 keys restate defaults) | `path_mode`, `path_settle_s`, `takeoff_retry_s`, `center_end`, `center_hover_s`; no `die_detector:` section | `mission.launch.py:26`, `:31` (launch default). Excluded from `select_mission.sh` listing (`:13`) |
| `square_3m_vio.yaml` | square | square_side 3.0, takeoff_alt 1.5, hover_s 5, require_vio true, vio_timeout_s 1.5, time_limit_s 150, max_alt 2.5, max_radius 5.0, max_speed 0.5, max_vz 0.3 | path_mode (carrot), sweep/center keys, node keys | **boot default**: `systemd/uav_env.sh:13`; `select_mission.sh:8`; test `test_mission_core.py:497`, `:521` |
| `square_10m_fast_vio.yaml` | square, `waypoints` | square_side 10.0, path_speed 1.0, path_mode waypoints, hover_s 5, wp_tol 0.5, require_vio true, vio_timeout_s 1.0, min_start_battery 0.6, rtl_battery 0.35, time_limit_s 150, max_alt 4.0, max_radius 16.0, max_speed 2.0 | sweep/center keys, node keys | `~/.uav_mission` via `select_mission.sh`; test `test_mission_core.py:526` |
| `sweep_center_vio.yaml` | sweep | area -2.5..2.5 both axes, lane_spacing 2.5, det_timeout_s 0.5, det_gap_s 0.5, center_end hover_rtl, require_vio true, vio_timeout_s 1.5, min_start_battery 0.6, time_limit_s 240, max_alt 4.0, max_radius 7.0, max_speed 0.7; `die_detector.camera` = Arducam by-id path | hover_s, square/path keys, `mode_grace_s`, `alt_kp`, node keys except vio_timeout/det_gap | `select_mission.sh`; `start_mission.sh:48` turns on `die_detector` because `profile: sweep`; test `test_mission_core.py:582` |
| `flight_test_vio.yaml` | hover | takeoff_alt 1.5, hover_s 20, sweep_end return, area 0.5/2.5/0/1.5, lane_spacing 0.75, transit/sweep 0.3, require_vio true, min_start_battery 0.6, rtl_battery 0.35, time_limit_s 120, max_alt 2.5, max_radius 3.5, max_speed 0.5, max_vz 0.3 | all center/die keys, vio_timeout_s (so 0.5 s), node keys | `select_mission.sh` only (marked superseded, wiki 04:141). **No test loads it**; profile `hover` means `start_mission.sh` won't start the detector; if switched to `sweep` the detector would start with code defaults (`camera '0'`) |
| `uav_vio/config/vio_bridge.yaml` | n/a | see 1.2 (mount, `max_speed` 7.0) | | `fc_link.launch.py:61` |
| `uav_vio/config/mavros_params.yaml` | n/a | timesync | | `fc_link.launch.py:47` |

How a config is chosen at boot: `select_mission.sh <name>` writes `~/.uav_mission` (`select_mission.sh:19`) ->
`uav_env.sh:8-13` reads it (falls back to `square_3m_vio.yaml` if empty or missing, with a warning) -> exports
`UAV_MISSION_PARAMS` -> `start_mission.sh:22`, `:42` (copies it into the run folder), `:48` (detector on/off by grep
for `profile: sweep`), `:50-51` (`params:=`). `check_mission.sh:12-13` greps the same file for the detector check.
The boot path uses the **source tree** `config/` (`uav_env.sh:10`, `:13`), not the colcon-installed share copy that
`mission.launch.py:26` defaults to: editing a yaml takes effect on restart without a rebuild, but the launch default
(`mission.yaml`) needs `colcon build` (unless `--symlink-install`).

---

## 5. Coordinate frames

| Frame | Definition | Where produced / consumed |
|---|---|---|
| cuVSLAM `odom` | camera pose at cuVSLAM start, **not gravity-aligned** | input to bridge (`vio_bridge_core.py:3-6`) |
| `camera_link` | FLU on the D435i | cuVSLAM child frame; twist in this frame (`:5-6`) |
| `camera_imu_optical_frame` | x right, y down, z forward | D435i IMU; rotated to `camera_link` by `R_LINK_FROM_OPTICAL` (`:38-40`), used only for leveling (`:170`) |
| `base_link` (body FLU) | Cube Orange centre (`vio_bridge.yaml:12`) | `T_bc` = camera mount in body (`mount_transform`, `:55-59`); body pose `T_raw = T_wo · T_oc · T_cb` (`:216`); body twist `v_b = R_bc(v_c + w_c x p_cb)`, `w_b = R_bc w_c` (`:217-218`) |
| bridge world (published as `odom`) | gravity-aligned, origin and yaw = body at cuVSLAM start. `level_mode none`: `T_wo = T_bc` (assumes the drone sits level, `:151`); `camera_imu`: gravity from accel, yaw kept (`:182-194`) | `/mavros/odometry/out` header `odom` / child `base_link` (`vio_mavros_bridge.py:103-104`); covariance rotated into it (`:298-303`) |
| MAVROS `odom_ned` / `base_link_frd` | MAVROS static TFs | MAVROS `odometry` plugin converts to MAVLink ODOMETRY (bridge docstring `vio_mavros_bridge.py:9-11`; `vio_bridge_core.py:8-9`). TODO(verify) exact MAV_FRAME values in the installed MAVROS |
| FC EKF3 local NED | origin = EKF origin (`SET_GPS_GLOBAL_ORIGIN`, fixed lat/lon `fc_commander.py:58`, `:81-87`); under VIO, "north/east" follow the VIO world (wiki 01:73) | inside the Cube |
| MAVROS local ENU (`map`) | ENU view of EKF local NED | `/mavros/local_position/pose`, `velocity_local`; mission `Inputs.x/y/z/yaw` (`mission_core.py:136-140`); yaw from quaternion (`mission_node.py:36-37`) |
| Setpoints | ENU values with `FRAME_LOCAL_NED` flag; MAVROS converts ENU->NED (and ENU yaw->NED yaw) | `fc_commander.py:118`, `:134` |
| Limits origin | `(x, y)` at the first tick after arming + `ground_z` (z at arming) | `mission_node.py:177-178`; `mission_core.py:286`; clamps `limits.py:15-56` |
| Takeoff frame | metres forward/left of `home` (x, y at arming) along `yaw_hold` (yaw at arming) | `_takeoff_to_local` `mission_core.py:441-443`; square `:445-448`; sweep area `:435-439` |
| Level body (heading) frame | body FLU with roll/pitch removed | die offsets (`die_geometry.py:15-18`, `:59-66`); fake_die world->body by yaw (`fake_die.py:25-29`); mission body->world by yaw (`mission_core.py:392-393`, `guidance.py:121-128`) |
| Arducam image | u right, v down, principal point at centre; `image_top` maps image axes to body (`die_geometry.py:37-47`, `:57-58`) | `die_detector.py:190` |
| Heights | mission: z - `ground_z` (z at arming, `mission_core.py:286`); detector: z - last z while disarmed (`die_detector.py:150-151`); fake_die: z - first pose z (`fake_die.py:54-55`) | three slightly different "ground" references |

No field/arena frame exists in code (no start-corner, field size, or "north" parameter); competition intents
(wiki 13 §2-3) would need one.

---

## 6. Process / boot map

### 6.1 Chain

| systemd unit | Ordering | Script | Launch / command | Nodes |
|---|---|---|---|---|
| `uav-camera.service` (`systemd/uav-camera.service:10`, `Restart=on-failure`) | after network-online | `start_camera.sh` | `ros2 launch realsense2_camera rs_launch.py config_file:=~/vio_config/d435i_vio.yaml` (`:6`, `:37`) | `/camera/camera` |
| `uav-cuvslam.service` (`:13-15`, `PartOf=uav-camera`, `Requires=docker`) | after camera, docker | `start_cuvslam.sh` | waits for `/camera/camera/infra1|infra2/image_rect_raw`, `/camera/camera/imu` (`:23-25`); `docker run ... uavnd/cuvslam:4.6 ros2 launch /cfg/cuvslam_live.launch.py tracking_mode:=$UAV_CUVSLAM_MODE` (`:28-38`) | cuVSLAM |
| `uav-mission.service` (`:13`, `Restart=always`, `Conflicts=uav-fclink`) | after cuvslam | `start_mission.sh` | `ros2 launch uav_mission mission.launch.py bridge:=true rc_trigger:=true rc_channel:=$UAV_RC_CHANNEL params:=$UAV_MISSION_PARAMS die_detector:=<true if profile sweep> die_record_dir:=$LOG` (`:50-51`) -> includes `fc_link.launch.py` with `allow_commands:=true` (`mission.launch.py:42-46`) | mavros (RO+CMD plugins), vio_mavros_bridge, fc_status, uav_mission, rc_trigger, [die_detector] |
| `uav-fclink.service` (`:12`, `Restart=always`, `Conflicts=uav-mission`) | after cuvslam | `start_fclink.sh` | `ros2 launch uav_vio fc_link.launch.py bridge:=true` (`:45`) | mavros (RO plugins), vio_mavros_bridge, fc_status |

`install_services.sh` installs `camera cuvslam fclink` by default (`:15`); `mission` must be named and disables
`fclink` (and vice versa) (`:29-36`). Both start scripts refuse to run if a `mavros_node` exists or the Cube port is
held (`start_mission.sh:17-31`, `start_fclink.sh:15-27`) and exit (code 3) when the Cube device disappears or its inode
changes, so systemd restarts the stack (`start_mission.sh:72-77`, `start_fclink.sh:63-68`). Shutdown order: bag
recorder first, then the launch (`start_mission.sh:64-68`).

### 6.2 Environment variables

| Var | Value / default | Set in | Read by |
|---|---|---|---|
| `UAV_REPO` | `/home/uav-nd-orin/Documents/uav-nd/agenticROS-Drone` | `uav_env.sh:3` | `UAV_WS` |
| `UAV_WS` | `$UAV_REPO/ros2_ws` | `uav_env.sh:4` | config path, `install/setup.bash` (`:22`) |
| `UAV_MISSION_PARAMS` | from `~/.uav_mission`, else `config/square_3m_vio.yaml` | `uav_env.sh:8-13` | `start_mission.sh:21-22,42,48,51`; `check_mission.sh:12-13` |
| `UAV_RC_CHANNEL` | 6 | `uav_env.sh:14` | `start_mission.sh:50` |
| `UAV_CUVSLAM_MODE` | 1 (stereo-inertial; 0 stereo) | `uav_env.sh:15` | `start_cuvslam.sh:27,38` |
| `UAV_LOG_ROOT` | `/home/uav-nd-orin/flight_logs` | `uav_env.sh:16` | all start scripts |
| `HOME` | `/home/uav-nd-orin` | `uav_env.sh:17` | |
| `ROS_LOG_DIR` | `$UAV_LOG_ROOT/roslog` | `uav_env.sh:18` | ROS 2 logging |
| `UAV_BOOT_LOG_DIR` | per-boot folder | `uav_env.sh:59` | `start_*.sh` (`recordings.txt`) |
| `ROS_DOMAIN_ID` | **not set** by the scripts (passed into Docker only if already set, `start_cuvslam.sh:34`); SITL uses 42 by hand (`sitl/README.md:24`) | | |
| `PYTHONPATH` | `die_venv/lib/python3*/site-packages` prepended for `die_detector` only | `mission.launch.py:55-58` | `die_detector` |
| `SYNAPSE_CONFIG_PATH`, `SYNAPSE_ROBOT_NAMESPACE` | agent config path / namespace | user | `packages/synapse-drone-claude-code/src/config.ts:12`, `:18` |
| `SYNAPSE_DRONE_DOWNWARD_CAMERA`, `SYNAPSE_DRONE_FORWARD_CAMERA` | camera topics | user | `config.ts:51`, `:61` |

### 6.3 Files read and written

| Path | R/W | By | Ref |
|---|---|---|---|
| `~/.uav_mission` | W | `select_mission.sh` | `:19` |
| `~/.uav_mission` | R | `uav_env.sh`, `select_mission.sh` | `uav_env.sh:8-9`; `select_mission.sh:8` |
| `ros2_ws/src/uav_mission/config/*.yaml` | R | boot path (source tree) | `uav_env.sh:10,13` |
| `~/vio_config/d435i_vio.yaml` | R | camera | `start_camera.sh:6` |
| `~/vio_config/cuvslam/` (mounted `/cfg`, `cuvslam_live.launch.py`) | R | cuVSLAM container | `start_cuvslam.sh:35,38` |
| `~/Documents/uav-nd/agenticROS-Drone/die_tracking/models/dice_v3.pt` | R | die_detector | `die_detector.py:37`; `sweep_center_vio.yaml:77` |
| `~/yolo_venv` | R | die_detector | `mission.launch.py:35` |
| `/dev/serial/by-id/usb-Hex_ProfiCNC_CubeOrange_...-if00` | R/W | MAVROS | `fc_link.launch.py:28` |
| `/dev/v4l/by-id/usb-Arducam_...-video-index0` | R | die_detector | `sweep_center_vio.yaml:80` |
| `/proc/sys/kernel/random/boot_id`, `$UAV_LOG_ROOT/.boot_lock`, `.boot_counter` | R/W | `boot_log_dir` | `uav_env.sh:43-48` |
| `$UAV_LOG_ROOT/boot####_<date>_<bootid>/<camera|cuvslam|fclink|mission>.log`, `recordings.txt` | W | every start script | `uav_env.sh:57-66`; `start_mission.sh:61` |
| `$UAV_LOG_ROOT/roslog/` | W | ROS logging | `uav_env.sh:18` |
| `$UAV_LOG_ROOT/.run_counter` | R/W | start_mission / start_fclink | `start_mission.sh:38-39`; `start_fclink.sh:37-38` |
| `run####_<date>_mission/{bag/ (mcap), bag_record.log, mission_params.yaml, die_NN.avi}` | W | start_mission, die_detector | `start_mission.sh:40-42,54-59`; `die_detector.py:223-229` |
| `run####_<date>_fclink/{bag/, bag_record.log}` | W | start_fclink | `start_fclink.sh:39-51` |
| old `boot####_*` (> 60) and `run####_*_mission` / `_fclink` (> 40) | **deleted** (`rm -rf`) | start scripts | `uav_env.sh:52`; `start_mission.sh:44`; `start_fclink.sh:43` |
| `sitl/rc_state.json` | R/W | `sitl/rc.py` | `rc.py:3,7,12` |
| `<dir>/pose.csv`, `<dir>/state.log` | W | `sitl/rec.py` | `rec.py:11-12` |
| `~/vio_runs/<run>/odom` bags | R | `bridge_replay_check` | `bridge_replay_check.py:5,27-30` |
| `~/.synapse/config.json` | R | agent MCP | `config.ts:20` |

Bag topics: mission bag `start_mission.sh:54-58` (17 topics incl. `/uav/*`, `/mavros/setpoint_raw/local`,
`/mavros/battery`, `/uav/die/*`); fclink bag `start_fclink.sh:48-51` (10 topics). Not recorded anywhere:
`/mavros/home_position/home`, `/mavros/global_position/set_gp_origin`, service calls (`/uav/mission/start|abort`,
`/mavros/cmd/*`, `/mavros/set_mode`); those appear only in `mission.log` via node logging.

---

## 7. Impact matrix

"Docs" = wiki/README references found by grep (file:line). Tests = unit tests that would fail or need changes.

| Interface | If renamed / retyped / re-semanticised, breaks | Tests | Configs | Docs |
|---|---|---|---|---|
| `/visual_slam/tracking/odometry` | bridge param `input_topic` (default + yaml), `check_cuvslam.sh:25`, `start_mission.sh:34`, `start_fclink.sh:32`, both bags, `bridge_replay_check.py:24` | none (core tests feed `Sample` directly) | `vio_bridge.yaml:7` | wiki 03:8; `uav_vio/README.md:13` |
| `/mavros/odometry/out` | MAVROS odometry plugin input; mission `vio_ok` (`mission_node.py:79`); `check_fclink.sh:29`; bags | none | `vio_bridge.yaml:8` | wiki 03:9; `uav_vio/README.md:13` |
| bridge output frame/semantics (`odom`/`base_link`, mount, world) | EKF3 fusion on the Cube (MAVROS TF names must match, `vio_bridge.yaml:9-10`) | `uav_vio/test/test_vio_bridge_core.py` | `vio_bridge.yaml:9-23` | wiki 03:27-28, 01:20 |
| `/vio_bridge/status` (name or keys `state`, `published`) | `fc_status` -> `/uav/fc_status.bridge_state` -> `check_fclink.sh:51` PASS/FAIL and the set-2 warning | `test_fc_status_core.py:37-53,78` | none | wiki 03:11,36; `uav_vio/README.md:13` |
| `/uav/fc_status` (keys) | `check_fclink.sh:48-54`; bags | `test_fc_status_core.py` (summary keys) | none | wiki 03:12,51; `flight-day-checklist.md:119`; `uav_vio/README.md:14,28` |
| `/uav/ekf_source_cmd` | `fc_status` source-set tracking (otherwise it keeps reporting set 2 after a commanded switch to 1 and warns) | `test_fc_status_core.py:84` | none | wiki 04:130; 09:46 |
| `/uav/mission/state` key `state` / state names | `rc_trigger` start/abort gating (`rc_trigger_core.py:16`); `check_mission.sh:35`; `sitl/rec.py` | `test_rc_trigger_core.py` (uses state strings) | none | wiki 04:13,128,132; 06:33; 07:29; 12:14; `flight-day-checklist.md:269,286`; `sitl/README.md:31` |
| `/uav/mission/state` other keys (`preflight_problems`, `fc_errors`, ...) | `check_mission.sh:36-41`; `sitl/rec.py:18-19` | none | none | wiki 04:128; 06:15 |
| `/uav/mission/start` / `abort` | `rc_trigger` (`rc_trigger_node.py:36`); operator CLI; intended agent mapping (wiki 12:14) | none (node not tested) | none | wiki 04:11,27,103,127; 12:14; `mission.launch.py:11-12` comments |
| `/uav/rc_trigger/status` (`status` text) | `check_mission.sh:47` (substring `ready`) | none | none | wiki 04:129 |
| `/uav/die/target` (frame, sign, units, z) | `uav_mission` centering and hover-over-die position (`mission_core.py:376-402`, `:392-393`); `fake_die` must match | `test_mission_core.py:123-262` (FakeCopter emits detections), `test_die_geometry.py` (image_top / sign) | `image_top`, `hfov_deg`, `min_height` in `sweep_center_vio.yaml:83-88`; `det_*`, `seen_frames`, `lost_s`, `center_*` in mission files | wiki 04:164-168; 02:19; 11:13 |
| `/uav/die/status` (keys) | `check_mission.sh:53-57` | none | none | wiki 04:169,184; 11:13 |
| `/mavros/setpoint_raw/local` encoding (mask, frame) | FC behaviour (GUIDED position vs velocity control) | `test_limits.py` (clamps only) | `max_*` limits in every mission file | wiki 06:33 |
| MAV_CMD set / mode allowlist | wiki rule 1 compliance; `fc_status` EKF tracking | `test_mission_core.py` (Cmd kinds) | none | wiki README:51-53 (rule 1), 01:52, 04:196 |
| `set_gp_origin`, `origin_*` params | arming in GPS-denied (PREFLIGHT loops sending origin) | `test_mission_core.py:456` | `mission.yaml:61-63` | wiki 01:73-74 |
| `Params` / `Limits` field names and types | every mission yaml; `mission_node.py:44-45` declares them | `test_mission_core.py:476-492` (`_load_cfg` asserts no unknown keys and matching types; node-only keys hard-coded at `:482-483`) | all 5 mission yamls | wiki 04 (§Profiles, §Safety box), 03:54, README:57 |
| node-only params (`vio_timeout_s`, `det_gap_s`, ...) | `mission_node.py:46-54,69` | `test_mission_core.py:482-483` list must be updated | square_3m, square_10m, sweep | wiki 04:85; 03:54 |
| `die_detector` params (`target`, `camera`, `image_top`) | detector start-up (`SystemExit` on bad `image_top`, `:93-94`; `problem` on bad target `:135-137`) | `test_die_geometry.py:41-58` | `sweep_center_vio.yaml:73-89` | wiki 04:157-172; 12:12 |
| `UAV_MISSION_PARAMS`, `~/.uav_mission` | boot mission selection, detector on/off, check_mission | none | none | wiki 05:24; 04:10,148; 02:41; 11:24 |
| `profile: sweep` grep in `start_mission.sh:48`, `check_mission.sh:13` | changing YAML formatting (e.g. quoting) silently disables the detector and its check | none | mission files | wiki 04:157 |
| fc_link plugin sets / `allow_commands` | `uav_mission` (`services_ready` false -> start refused); read-only guarantee of `uav-fclink` | none | none | `uav_vio/README.md:31-32`; wiki 05:14 (no wiki mention of `allow_commands`) |
| Cube by-id path | 4 hard-coded copies (`fc_link.launch.py:28`, `mission.launch.py:29`, `start_fclink.sh:13`, `start_mission.sh:15`) | none | none | wiki 13 §6 asks for it to be configurable |

---

## 8. Inconsistencies found

### 8.1 Agent package (`packages/synapse-drone-claude-code`) vs the real `/uav/*` interface

| # | Agent expects | Real system | Ref |
|---|---|---|---|
| A1 | Actions `/drone/takeoff`, `/drone/navigate`, `/drone/search`, `/drone/center_and_hover`, `/drone/pick_up`, `/drone/return_home` | none exist; the only commandable interface is `/uav/mission/start` + `/uav/mission/abort` (`std_srvs/Trigger`) | `tools.ts:315,336,363,417,431,445`; `mission_node.py:82-83` |
| A2 | Services `/drone/detect_dice`, `/drone/change_route`, `/drone/abort`, `/drone/set_keepout`, `/drone/set_search_hint` | none exist | `tools.ts:393,463,485,569,594` |
| A3 | Types from package `uav_msgs` (`uav_msgs/action/Takeoff`, `uav_msgs/msg/DroneStatus`, ...) | no `uav_msgs` package in `ros2_ws/src`; type `uav_msgs/srv/SetKeeput` is also misspelt | `tools.ts:316,394,500,570` |
| A4 | Status topic `/drone/status` with fields `mode`, `armed`, `altitude_m`, `battery_voltage`, `active_action` | `/uav/mission/state` JSON String with `mode`, `armed`, `alt`, `battery` (**fraction**, not volts), `state`/`reason`, no `active_action` | `tools.ts:497-515`; section 3.2 |
| A5 | `drone_abort` = cancel goals then **RTL** ("Drone returning to launch") | `/uav/mission/abort` = **LAND in place** (airborne) or ABORTED (before takeoff) | `tools.ts:474-492`; `mission_core.py:265-267` |
| A6 | `drone_takeoff`, `drone_navigate`, `drone_change_route`, keep-outs: agent commands flight directly | wiki rule 4 / 2026-11-07 decision: agents only start/abort missions and read status | wiki README:55, 01:53, 12:14 |
| A7 | Takeoff ceiling 10 m, min 0.3 m, default 3 m | mission `max_alt` 2.5-5 m, `min_alt` 0.5 m; agent altitude not used by mission at all (takeoff_alt comes from yaml) | `safety.ts:18-20`; `limits.py:8-9`; mission yamls |
| A8 | Colours `red|blue|yellow|black` | detector classes `red_dice` etc.; `target` is a start-up param, no runtime change interface (so C3 target swap has no path) | `tools.ts` enums (`:122`, `:143`, `:160`, `:203`); `die_detector.py:81`, `:135-137` |
| A9 | Downward camera ROS topic `/camera/downward/color/image_raw/compressed`, forward `/camera/forward/color/image_raw/compressed` | Arducam is read by OpenCV inside `die_detector`, no ROS image topic; D435i publishes IR `/camera/camera/infra1/image_rect_raw` (emitter off, VIO config). `drone_take_snapshot` cannot work with defaults | `config.ts:47-63`; `die_detector.py:44-49`; `start_cuvslam.sh:23-24` |
| A10 | `TODO: ICD N3 ... target Nov 6` on every name | this document is the as-built answer; the TODOs are a month stale | `tools.ts:7` and each handler |

### 8.2 Producer/consumer mismatches inside the drone stack

| # | Issue | Ref |
|---|---|---|
| B1 | `/uav/die/target` says `frame_id: base_link`, but the offset is in a **level, heading-aligned** frame (roll/pitch removed), not the tilted body frame. Consumers rely on the level meaning (rotate by yaw only) | `die_detector.py:194` vs `die_geometry.py:15-18`; `mission_core.py:392-393` |
| B2 | `/uav/die/target` stamp is publish time after YOLO (36-41 ms on GPU, 317 ms CPU per wiki 04:182); capture time `t_frame` is fetched and discarded. Consumer ignores stamps anyway, so detection latency is uncompensated while the drone moves | `die_detector.py:161`, `:193`; `mission_node.py:127` |
| B3 | `point.z` = confidence is produced but never consumed; fake_die sends a constant 0.9 | `die_detector.py:195`; `fake_die.py:78`; `mission_node.py:131` |
| B4 | `check_mission.sh` passes the RC check if `'ready'` is a substring of `status`; the text `"switch HIGH, mission already <STATE>"` contains "ready" (in "already"). Masked today because the same script also requires state IDLE, but the check itself is wrong | `check_mission.sh:47`; `rc_trigger_core.py:79-80` |
| B5 | Three different "ground height" references: mission = z at arming; detector = last z while disarmed; fake_die = first pose ever (stale across SITL runs) | `mission_core.py:286`; `die_detector.py:150-151`; `fake_die.py:54-55` |
| B6 | `mission_node` does not consume `/uav/fc_status`; it re-implements the source-set logic by embedding `FcStatus` on raw MAVROS topics. Two estimators of the EKF set run in parallel (they agree today because both get accepted commands) | `mission_node.py:61`, `:107-117`; wiki 03:12 claims otherwise |
| B7 | Safety-box `max_speed` caps velocity setpoints and the DO_CHANGE_SPEED value only. Position targets (`hold`) carry no speed limit, so `path_speed: 0.0` in waypoints mode flies at the Cube's WPNAV_SPEED (10 m/s default) even though `square_10m_fast_vio.yaml` sets `max_speed 2.0`. Wiki rule 3 lists `max_speed` as if it bounded every command | `fc_commander.py:97-101`, `:109-122`; `mission_core.py:458`; `square_10m_fast_vio.yaml:24`, `:48`; wiki README:56-57 |
| B8 | `FcCommander.ALLOWED_MODES` includes `LOITER` and `BRAKE`; wiki rule 1 and 01:52 list only GUIDED/LAND/RTL. Unused by the mission (latent capability) | `fc_commander.py:33` |
| B9 | TriggerParams (`low_us`, `high_us`, `hold_s`, `rc_timeout_s`, `abort_on_low`) cannot be set from any yaml: the launch passes only `channel` | `mission.launch.py:49-51`; `rc_trigger_node.py:29` |
| B10 | `/uav/ekf_source_cmd` can be published more than once per switch (the gate re-sends a still-wanted command every `retry_s`; each acceptance publishes) | `mission_core.py:404-420`, `:500-518`; `mission_node.py:116-119` |
| B11 | `uav_mission/package.xml` declares no `python3-opencv` (die_detector imports `cv2`) or `geographic_msgs` (needed via uav_gnc, which declares it); `uav_gnc` uses `geographic_msgs` and declares it. TODO(verify) rosdep impact | `uav_mission/package.xml:10-18`; `die_detector.py:27` |

### 8.3 Code defaults vs config vs comments

| # | Issue | Ref |
|---|---|---|
| C1 | Bridge node default `cam_pitch_down_deg` = **30.0** and core docstring "camera is pitched ~30 deg down"; actual mount -0.6. Any start that omits `vio_bridge.yaml` (the documented `ros2 run` line and `fc_link.launch.py` both pass it) would tilt the world by ~30 deg | `vio_mavros_bridge.py:45`; `vio_bridge_core.py:4-5`; `vio_bridge.yaml:22` |
| C2 | Gate `max_speed` default 4.0 in code vs 7.0 in yaml (wiki 03:30 documents 7) | `vio_bridge_core.py:81`; `vio_bridge.yaml:36` |
| C3 | `uav_vio/README.md:36` says the `cam_*` values are placeholders; they were measured 2026-11-17 | `vio_bridge.yaml:12-17` |
| C4 | Mission yaml headers say "Overrides mission.yaml defaults"; files are loaded alone. Wiki 04:142 says `mission.yaml` holds "defaults for every parameter" but it lacks `path_mode`, `path_settle_s`, `takeoff_retry_s`, `center_end`, `center_hover_s` and any `die_detector:` section | `flight_test_vio.yaml:1`; `square_3m_vio.yaml:2`; `mission.launch.py:31`, `:48` |
| C5 | `guidance.py` says WPNAV_SPEED is 5 m/s by default; wiki 09:39 and `square_10m_fast_vio.yaml:12` say 10 m/s (1000 cm/s) | `uav_gnc/uav_gnc/guidance.py:6` |
| C6 | `uav_env.sh` comment: square_10m flies "up to 5 m/s"; the file caps at 2.0 m/s commanded and ~3.8 m/s at Cube default | `uav_env.sh:7`; `square_10m_fast_vio.yaml:13`, `:48` |
| C7 | `fc_commander.py` docstring lists plugins `sys_status, command, setpoint_raw, global_position`; the mission also needs `home_position` and `local_position` (both are loaded) | `fc_commander.py:18-20`; `fc_link.launch.py:29-31` |
| C8 | Square 3 m config comment: "ch6 back to LOW in flight = abort"; other files say "SD up in flight = abort". Same thing (SD up = PWM LOW per `sitl/README.md:33-35`), but mixed vocabulary | `square_3m_vio.yaml:5`; `sweep_center_vio.yaml:6`; `square_10m_fast_vio.yaml:5` |

### 8.4 Wiki statements contradicted by code

| # | Wiki says | Code does | Ref |
|---|---|---|---|
| W1 | README rule 9: "Never delete recorded data: `~/bags/`, `~/flight_logs/`..." | start scripts auto-delete `boot####` folders beyond 60 and `run####_*_mission`/`_fclink` beyond 40 (`rm -rf`). Wiki 05 doesn't mention retention | `uav_env.sh:51-52`; `start_mission.sh:43-44`; `start_fclink.sh:41-43` |
| W2 | 05:24: `uav_env.sh` sets "ROS domain" | it sets no `ROS_DOMAIN_ID` | `uav_env.sh:1-23` |
| W3 | 03:12 diagram: `/uav/fc_status` -> `uav_mission` | mission doesn't subscribe to it (B6) | `mission_node.py:72-81` |
| W4 | 04:142: `mission.yaml` = defaults for every parameter | see C4 | `mission.yaml` |
| W5 | README rule 1 / 01:52: modes GUIDED/LAND/RTL only | allowlist also has LOITER, BRAKE (B8) | `fc_commander.py:33` |
| W6 | README rule 3: FcCommander clamps commands to `max_speed` | position-target flight speed is unbounded by the box (B7) | `fc_commander.py:109-122` |
| W7 | 04:128: `/uav/mission/state` "~1 Hz+" | 2 Hz | `mission_node.py:86` |
| W8 | 05:34: `check_all.sh` runs "all four" | `check_mission` only if `uav-mission` is active | `check_all.sh:6` |
| W9 | 04:86: "FC link lost: hold, land" | FAILSAFE streams holds and then commands LAND over the same lost link, so the actual landing depends on the Cube's own GCS/companion failsafe (design note) | `mission_core.py:256-258`, `:404-411` |

### 8.5 Documented (competition / wiki 13) but absent interfaces

No interface exists yet for: Leader's Intent input (text/voice -> validated JSON, any state, replan); runtime target
colour change (detector `target` fixed at start, `die_detector.py:81`); field frame / start corner / "north" /
geofence as parameters (only takeoff frame + radius); 7-min run limit (`time_limit_s` is from arming, default 600 s);
NFC read/report/debounce; claw/grasp; read indicator; Appendix B logging (vehicle ID, start/end time, target discovery,
leader messages); ground-station velocity display (R9). The states in wiki 13 §8 (`INTENT_RECEIVED`, `CONFIRM_COLOR`,
`ALIGN_OVER_DIE`, `NFC_READ`, `REPORT_MESSAGE`, `GRASP`, `VERIFY_GRASP`, `RETURN_TO_START`, `LAND_IN_ZONE`, `REPLAN`) do
not exist in `mission_core.py:45-47`.

---

## Unverified (TODO(verify))

- MAVROS internals: `sys_time` param node name `/mavros/time`; ODOMETRY MAV_FRAME values; `set_mode` plugin ownership in the installed MAVROS version.
- Orin-side files outside the repo (`~/vio_config/*`, cuVSLAM launch, actual `~/.uav_mission` value).
- Cube parameter state (only the repo `.parm` files and wiki 09 were read).
