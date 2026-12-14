# 04 Missions

[← wiki home](README.md)

Code: `ros2_ws/src/uav_mission/` (state machine) and `ros2_ws/src/uav_gnc/` (the only code that commands the Cube).

## How a mission runs on the drone

1. At boot `uav-mission` starts MAVROS, the VIO bridge, `fc_status`, `mission_node`, `rc_trigger` and a recorder.
   The mission sits in **IDLE**. Which mission file it uses: `~/.uav_mission` (see below), default `square_3m_vio`.
2. The pilot flips **SD (ch6) down** (LOW → HIGH). `rc_trigger` calls `/uav/mission/start`.
3. **PREFLIGHT** checks everything (link, EKF position, battery, VIO healthy and EKF on set 2, not armed).
   If anything fails, the start is **refused** and nothing happens (reason in `/uav/mission/state` and
   `check_mission.sh`); flip SD up, fix it, flip down again. It also sends the EKF origin if the Cube has none.
4. GUIDED → arm → **TAKEOFF** to `takeoff_alt`, wait until stable (`stable_s`).
5. **PATH** (fly the pattern) → **HOVER** over the start (`hover_s`) → **LAND** (the Cube lands and disarms) → **DONE**.

### State machine (`mission_core.py`)

**Square and hover missions** (what flies today):

```mermaid
stateDiagram-v2
  direction LR
  [*] --> IDLE
  IDLE --> IDLE: start refused<br/>(a check fails)
  IDLE --> PREFLIGHT: start accepted<br/>(SD down or /uav/mission/start)
  PREFLIGHT --> TAKEOFF: GUIDED + armed
  TAKEOFF --> PATH: at altitude, stable<br/>(square)
  TAKEOFF --> HOVER: at altitude, stable<br/>(hover)
  PATH --> HOVER: back over the start
  HOVER --> LAND: hover_s done
  LAND --> DONE: landed + disarmed
  DONE --> [*]
```

**Safety rules**, checked every tick in every flying state (TAKEOFF through CENTER):

```mermaid
stateDiagram-v2
  direction LR
  state "any flying state" as AIR
  AIR --> LAND: SD up (abort)
  AIR --> PILOT: pilot moves the mode switch
  AIR --> FAILSAFE: VIO lost on set 2,<br/>or FC link lost
  AIR --> RTL: low battery,<br/>or time limit
  AIR --> ABORTED: disarmed in flight
  FAILSAFE --> LAND: EKF to set 1,<br/>hold failsafe_hold_s
  RTL --> LAND: VIO lost during RTL
  RTL --> DONE: landed + disarmed
  LAND --> DONE: landed + disarmed
  PILOT --> [*]: pilot flies and lands
  ABORTED --> [*]
  DONE --> [*]
```

Also: PREFLIGHT → ABORTED if it can't enter GUIDED / arm in time (or on abort), and TAKEOFF → LAND on takeoff timeout.

**Competition sweep** (`profile: sweep`; MVP 2 `sweep_center_vio.yaml`, SITL-tested with `fake_die`, not flown):

```mermaid
stateDiagram-v2
  direction LR
  TAKEOFF --> TRANSIT: at altitude, stable
  TRANSIT --> SWEEP: at the search area
  SWEEP --> CENTER: die seen<br/>(seen_frames)
  CENTER --> SWEEP: die lost (lost_s),<br/>resume where it left off
  CENTER --> LAND: centred for centered_s<br/>(center_end land)
  CENTER --> HOVER: centred for centered_s<br/>(center_end hover_rtl)
  HOVER --> RTL: center_hover_s over the die
  SWEEP --> PATH: done, no die<br/>(sweep_end return)
  SWEEP --> RTL: done, no die<br/>(sweep_end rtl)
  PATH --> HOVER: back over the start
  HOVER --> LAND
  LAND --> DONE
  RTL --> DONE
```

In table form, any time in the air:

| Event | What happens |
|---|---|
| SD (ch6) back up | **abort**: LAND where it is |
| Pilot moves the flight-mode switch | **PILOT**: the mission stops commanding immediately |
| VIO lost > `vio_timeout_s` while on set 2 | **FAILSAFE**: switch EKF to set 1 (ARK Flow), hold `failsafe_hold_s`, land |
| FC link lost | hold, land |
| Battery < `rtl_battery` or flight time > `time_limit_s` | **RTL** (RTL_ALT is 3 m) |

What happens when the pilot flips SD:

```mermaid
sequenceDiagram
  autonumber
  actor P as RC pilot
  participant C as Cube Orange
  participant M as MAVROS
  participant T as rc_trigger
  participant N as uav_mission
  participant G as FcCommander
  P->>C: SD (ch6) down
  C->>M: RC_CHANNELS
  M->>T: /mavros/rc/in (ch6 HIGH)
  T->>N: /uav/mission/start
  N->>N: PREFLIGHT checks
  alt a check fails
    N-->>T: refused + reason
  else all OK
    N-->>T: accepted
    N->>G: EKF origin, GUIDED, arm, takeoff
    G->>M: clamped commands
    M->>C: MAVLink
    loop every tick (TAKEOFF, PATH, HOVER)
      N->>G: position target
      G->>M: setpoint (clamped to the safety box)
      M->>C: SET_POSITION_TARGET
    end
    N->>G: LAND
    C-->>N: disarmed, DONE
  end
  Note over P,N: At any time the pilot's mode switch takes control back (state PILOT)
```

ROS interface:

| Name | Type | |
|---|---|---|
| `/uav/mission/start`, `/uav/mission/abort` | `std_srvs/Trigger` | start / abort (what ch6 and an AI agent call) |
| `/uav/mission/state` | `std_msgs/String` JSON, ~1 Hz+ | state, reason, mode, armed, alt, source_set, vio_ok, battery, `preflight_problems`, `path_point`, `fc_errors` |
| `/uav/rc_trigger/status` | String | ch6 trigger status (`ready` when ch6 is LOW and the mission is IDLE) |
| `/uav/ekf_source_cmd` | UInt8 | EKF source switches the mission commanded (the Cube doesn't announce them) |

Watch live: `ros2 topic echo /uav/mission/state --field data`.

## Mission files

| File | Flies | Status |
|---|---|---|
| `config/square_3m_vio.yaml` | 1.5 m high, **3 m square** (forward, left, back, right), 0.3 m/s, carrot mode. Box 5 m radius / 2.5 m / 0.5 m/s. Battery ≥ 50% | **default; flown successfully** |
| `config/sweep_center_vio.yaml` | **MVP 2, sweep and center**: 3 m high, sweeps a **7 × 7 m area centred on wherever it took off** (no field position needed) in 3 lanes 2.5 m apart at 0.5 m/s, centres on the `target` die, **hovers 30 s over it, then RTL** (lands at the takeoff spot). No die: RTL after the sweep. Box 7 m radius / 4 m / 0.7 m/s. Battery ≥ 60%. Starts the die detector | unit- and SITL-tested; detector needs Ultralytics + the Arducam |
| `config/sweep_center_3m_vio.yaml` (name kept; the area is now 2 × 2 m) | **MVP 2, small grid**: same as above but flies at **1.75 m** over a **2 × 2 m area centred on the takeoff spot** (since 2026-12-11; was 3 × 3 m). Put the drone in the middle, the die anywhere inside, ~0.5 m clear of the legs. Two lanes 1 m apart (forward −0.5 → +0.5 m at left ∓0.5 m), so every spot passes near the middle of the image either way round the camera is mounted. Box 2.5 m radius / 4 m / 0.7 m/s; 180 s limit; ~1.5 min flight. Detector: YOLO 5 Hz, Arducam frames decoded 5/s (the camera itself sends 10). At 1.75 m the camera sees 3.0 × 1.9 m and the die is ~1.7× bigger than at 3 m. **RTL first climbs to RTL_ALT (3 m)**, then returns and lands | **flown 2026-12-11**: 1 full success out of 3 (see the flight log); centring sways ±0.25–0.5 m in 2 of 3 runs, tuning open |
| `config/square_10m_fast_vio.yaml` | 3 m high, **10 m square**, corner by corner at the **Cube's default speed** (~3.8 m/s peak). Box 16 m radius / 4 m. Battery ≥ 60%, VIO timeout 1.0 s | simulator-tested; real flights step `path_speed` 1.0 → 2.0 → 0.0 |
| `config/flight_test_vio.yaml` | older hover / square / sweep-and-return test profiles | superseded |
| `config/mission.yaml` | defaults for every parameter, incl. the competition sweep | — |

**Choose the mission** (on the Orin, drone disarmed, props off):
```bash
cd ~/Documents/uav-nd/agenticROS-Drone/ros2_ws/src/uav_mission/systemd
bash select_mission.sh                       # list missions, show the current one
bash select_mission.sh square_10m_fast_vio   # choose (stored in ~/.uav_mission, survives reboots)
sudo systemctl restart uav-mission
bash check_mission.sh                        # shows the parameters file; want MISSION READY
```
Editing a value in a mission file takes effect after `sudo systemctl restart uav-mission`.
YAML gotcha: floats must be written as floats (`0.0`, not `0`) or ROS rejects the parameter.

## Die detector (`die_detector`, MVP 2)

`uav_mission/die_detector.py` + `die_geometry.py`. Started by `start_mission.sh` when the mission file has
`profile: sweep` (settings: the `die_detector:` section of the same file).

- Reads the **downward Arducam** (AR0234, 1920×1200, 82° horizontal) in its own thread, runs **YOLO
  `die_tracking/models/dice_v3.pt`** (YOLO26n, classes `black_dice`, `blue_dice`, `yellow_dice`, `red_dice`)
  on the newest frame, keeps the most confident die of the `target` colour.
- Pixel → metres: pinhole model, height = EKF height above the takeoff spot, the ray levelled with the
  drone's roll/pitch (a 3° lean is ~15 cm at 3 m). Publishes **`/uav/die/target`** (PointStamped, level body
  FLU m, z = confidence), the same contract as `fake_die`.
- **`image_top`** = which way on the drone the top of the image points. **Check it props-off before
  flying**: move a die forward under the camera → `x` grows; to the drone's left → `y` grows. Wrong = the
  drone chases away from the die.
- `/uav/die/status` (JSON, 1 Hz): `ok`/`problem`, `camera_fps`, `detect_hz`, height, the size-based height
  from the die (PR #6 formula) as a cross-check, the last detection. `check_mission.sh` checks it.
- Debug video `die_NN.avi` (annotated, while armed) in the mission's `run####_*_mission` folder;
  `/uav/die/*` are in the bag.
- **Camera load** (2026-12-11): `capture_fps` (default 10) limits how many Arducam frames are decoded per
  second; the camera still sends 30, but only every third is decoded (grab is cheap, MJPEG decode at
  1920×1200 is not). Decoding all 30 cost cuVSLAM frames (29 → ~24 Hz, 0.3–0.6 s VIO pauses). The small
  grid also runs YOLO at `rate_hz: 5`.
- **Live video in a browser** (added 2026-12-11): the annotated frames, armed or
  not, at **`http://uav-nd-orin:8081/`** over Tailscale or **`http://192.168.55.1:8081/`** over the USB-C
  cable. Nothing to install on the laptop. Overlay: boxes (target green), image-centre cross, height, the
  die's forward/left offset in metres, mission state (SWEEP / CENTER / HOVER) and ARMED. 640 px wide,
  ~10 fps, ~20 KB a frame (~1.5 Mbit/s); frames are only encoded while someone watches. Read-only: the page
  can't command anything. The page fetches **one newest frame at a time** (`/frame.jpg`) and retries by itself
  if one doesn't come within 3 s, so it can't freeze behind a backlog (the first version streamed MJPEG and
  froze until a page reload on 2026-12-11; `/stream` is kept for VLC). Settings in the `die_detector:` section: `stream_port` (8081, 0 = off),
  `stream_bind` (0.0.0.0: every network the Orin is on, including campus Wi-Fi), `stream_width`,
  `stream_quality`. `check_mission.sh` prints the address and how many are watching. In flight it needs the
  Orin's network link (Tailscale over Wi-Fi), so expect it to drop at range; the recording is the backup.
  Good for the props-off `image_top` check too.

**Install Ultralytics (once, on the Orin, by a human).** It goes in its own venv so its NumPy 2 / OpenCV
never replace the system ones ROS and the VIO tools use; the launch file adds the venv to the detector's
path only (`die_venv`, default `~/yolo_venv`):
```bash
python3 -m venv ~/yolo_venv
~/yolo_venv/bin/pip install ultralytics "numpy<2"
```
`numpy<2`: the detector also imports ROS (rclpy, messages), which is built against the system NumPy 1.26.
On the Orin (2026-12-03) this installed PyTorch 2.15 with CUDA, and it uses the GPU: YOLO takes 36–41 ms
per frame (CPU only: 317 ms). The detector is capped at `rate_hz` 10; with it running cuVSLAM went from
29.9 to 29.0 Hz (GPU 90–94 % busy). Check `detect_hz` and `device` in `/uav/die/status`.

## Profiles and path modes (`mission_core.py`)

- `profile`: `hover` | `square` | `sweep` (the competition mission: transit, lawnmower sweep, centre on the die, land or return).
- `center_end` (sweep): `land` (default: land on the die) | `hover_rtl` (hold a position target over the
  die for `center_hover_s`, then RTL). Losing the die during that hover does not matter: it holds the
  position where it measured the die.
- `path_mode: carrot` (default): a position target slides along the path at `path_speed`. Smooth, slow
  (position-only targets top out ~1–2 m/s).
- `path_mode: waypoints`: the target is the next corner; ArduPilot plans each leg's speed-up and braking
  (WPNAV_ACCEL 2.5 m/s², jerk-limited) and stops on the corner (next corner within `wp_tol`).
  `path_speed > 0` sends a temporary GUIDED speed limit (`MAV_CMD_DO_CHANGE_SPEED`, after the first hold
  target, because entering position control resets it); `path_speed: 0.0` sends none = the Cube's default
  (WPNAV_SPEED 10 m/s). On 10 m sides acceleration limits the peak to ~3.8 m/s; ~18–20 m sides would be
  needed for 5 m/s. **Decision 2026-11-22: keep 10 m, default speed, no parameter changes.**
- A position + velocity feed-forward version was tried and dropped: the Cube lags ~1 s and it overshot corners by 4.5 m at 5 m/s.

## Safety box (`uav_gnc/limits.py`, set per mission file)

`max_alt`, `min_alt`, `max_radius` (around the takeoff point), `max_speed` (velocity setpoints and the
GUIDED speed limit), `max_vz`. `FcCommander` clamps **every** command to it; out-of-box targets are pulled back in.

## Changing mission code: required steps

1. Unit tests: `cd ros2_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash`, then in each of
   `src/uav_gnc`, `src/uav_mission`, `src/uav_vio`: `python3 -m pytest -q test`. All must pass.
   Add a test for the new behaviour (`test/test_mission_core.py` has a `FakeCopter` physics stub).
2. `colcon build --symlink-install --packages-select uav_gnc uav_mission uav_vio`.
3. SITL run ([06](06-simulation.md)): full mission to DONE, plus abort (ch6) and takeover if you touched those paths.
4. Props-off bench test on the drone (checklist F1), then flight.
