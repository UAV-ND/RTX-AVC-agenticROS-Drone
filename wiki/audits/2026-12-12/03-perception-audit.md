# 03 Perception audit (UAV-ND drone, AVC 2026-27)

Status: complete. Repo read-only, branch `minjae/experiment` at `e54b1a4`. Date: 2026-12-12.
Scope read in full: `ros2_ws/src/uav_mission/uav_mission/{die_detector,die_geometry,fake_die}.py`,
`test/test_die_geometry.py`, `config/sweep_center_vio.yaml`, the detector parts of `launch/mission.launch.py`,
`systemd/{start,check}_mission.sh`; `die_tracking/` (README, requirements, `track_dice.py`, `modules/control.py`,
`modules/sim.py`); `packages/object-detection/` Python, docs, config, `models/history.csv` (TS detector skimmed).
Consumers checked: `mission_node.on_target`, `mission_core._sweep/_center/_seen_now`, `uav_gnc.guidance.CenterController`.
Paths: `um/` = `ros2_ws/src/uav_mission/`, `od/` = `packages/object-detection/`.

---

## Summary

- **The geometry is correct.** I checked the pinhole model, the roll/pitch levelling (Rx then Ry, ROS FLU: +pitch
  nose-down, +roll right side down) and the image→body mapping by hand and with an independent
  Rz·Ry·Rx projection over 2000 random poses (max error 9e-15 m). The weak inputs are **HFOV (82° from the
  datasheet, never calibrated; `sim.py` uses 65°)** and the **height reference** (EKF height gain, not the
  camera-to-die-top distance).
- **The biggest risk is detection at sweep height, not geometry.** At 3 m the 6-inch die is about 56 px at full
  resolution and **about 19 px after the imgsz=640 resize**. Training data was collected at roughly 1–1.5 m
  (`sim.py:28`). The 2026-12-03 bench run had yellow at **0.31 confidence on a simulated 3 m frame, below the 0.5
  threshold**. The likely failure is a full sweep that never sees the die, then "sweep done, no target → RTL".
- **Wrong-colour handling is thin.** NMS is per class and the detector keeps only target-class boxes, so a stronger
  overlapping box of another colour is ignored. There is no colour check, no identity tracking and no "colour
  confirmed" signal. That is fine for MVP 2, but it is the −10 per read NFC risk once NFC lands.
- **Runtime robustness:** the target colour is fixed at startup (C3 replan, 35% of the score, needs a node
  restart). A restart in flight sets `ground_z` to the in-flight z, so height is about 0 and the detector goes
  silent. If the camera unplugs mid-flight it is never reopened, and the status still says `ok: true`.
- **Training pipeline:** clean and reproducible. But with 9 sessions it uses a **tail-of-session val split, so
  neighbouring frames leak** between train and val. There is no test set and best.pt is picked on that same val, so
  mAP50 0.941 is optimistic. There is **no ONNX, TensorRT or Akida export** anywhere in the drone code.
- **Tests:** 65/65 uav_mission tests pass (14 geometry) and 13/13 uav_gnc tests pass. `die_detector.py` and
  `fake_die.py` have **no unit tests**.

## As built

```
Arducam B0495 (AR0234, /dev/v4l/by-id/..., V4L2 MJPG 1920x1200 @30 fps)
  └─ LatestFrame thread: cap.read() loop, keeps newest frame + seq            die_detector.py:40-73
DieDetector worker thread (≤ rate_hz 10):                                     die_detector.py:157-172
  YOLO(dice_v3.pt).predict(conf=0.5, imgsz=640, device=GPU)                    :176
  keep target-class boxes, pick max conf                                       :182-183
  height = EKF z − ground_z (ground_z = last z while disarmed)                 :147-151, 188
  if height ≥ min_height 0.5: pixel_to_offset(u,v,…,hfov 82, image_top, roll, pitch)   :189-190
  publish /uav/die/target PointStamped 'base_link', x fwd, y left (level, heading-aligned), z = conf
  debug video while armed (same thread)                                        :205-229
  /uav/die/status JSON 1 Hz (ok, problem, camera_fps, detect_hz, height, last det)       :237-252
die_geometry.py: focal_px, roll_pitch_from_quat (ZYX), image_to_body (4 mountings), pixel_to_offset, height_from_die
fake_die.py (SITL): die at (die_x, die_y), square footprint ±alt·tan(30°), alt ≥ 1 m, 10 Hz, noise 3 cm, z = 0.9
Consumer: mission_node.on_target → det_seq/det_frames/t_det/(x,y); conf and stamp ignored   mission_node.py:125-130
  mission_core: SWEEP → CENTER after 5 consecutive (gap ≤ 0.5 s); CENTER: 5-sample moving average → PID per
  body axis → world velocity; lost 2 s → resume sweep; centred 5 s within 0.15 m → hover_rtl / land
```

- Model `dice_v3.pt` (YOLO26n, Ultralytics ≥ 8.4), classes `[black_dice, blue_dice, yellow_dice, red_dice]`.
  The same file is in `die_tracking/models/` and `od/models/` (sha1 `22a3b93e…`, identical today).
- Bench (wiki 08, 2026-12-03): 36–41 ms per frame on the GPU (317 ms on CPU), capped at 10 Hz. GPU 90–94% busy
  alongside cuVSLAM (29.9 → 29.0 Hz). No real die under the camera yet. `image_top` not yet verified.
- `die_tracking/` is a separate prototype: pixel-error P/PID → pymavlink body-velocity, its own arm and takeoff.
  A k-means Lab colour-blob fit gives rotation and area (`track_dice.py:89-162`). `sim.py` renders a floor made
  from real Arducam crops. The mission uses only its model and height formula.

### Hand-worked numbers (1920×1200, HFOV 82°)

| Quantity | Value |
|---|---|
| f = 960 / tan 41° | **1104.4 px** |
| Ground footprint at 3 m | 5.22 m (image width) × 3.26 m (height); VFOV 57.0° |
| Die (0.1524 m) at 3 m | 56 px full-res → **18.7 px at imgsz 640** |
| Die at 1.5 m (typical training) | 112 px (82°) / ~150 px (sim's 65°) → 37–50 px at 640 |
| u = 1460 (500 px right), v = 600, h = 3 m, level, image_top forward | right = 500/1104.4 = 0.453 → **(fwd 0, left −1.36 m)** ✓ |
| 5° nose-down, die straight below | appears 96.6 px above centre; uncorrected +0.262 m fwd; corrected 0 ✓ |
| Real HFOV 65° but code uses 82° | code **over-reports offsets by 36%** |
| Camera 0.25 / 0.35 m above floor when landed (h = 3 m) | camera→die-top 3.10 / 3.20 m → offsets −3% / −6%; **at h = 1 m: −13% / −17%** |
| `height_from_die`, die yawed 22.5° / 45° | 2.30 / 2.12 m vs 3.00 true (−23% / −29%) |

---

## Findings ranked

Severity: H = can lose a run or points; M = degrades or misleads; L = hygiene.

### H1. The die is ~19 px at sweep height; training data is closer-range; yellow scored below threshold
- **Where:** `um/config/sweep_center_vio.yaml` (`takeoff_alt: 3.0`, `conf: 0.5`); `um/uav_mission/die_detector.py:83,176`
  (imgsz 640); `die_tracking/modules/sim.py:28` (65° "gives about the die size seen in training" at 1.5 m); wiki 08
  2026-12-03 (yellow 0.31).
- **Scenario:** the sweep runs at 3 m. A 1920×1200 frame is shrunk 3× to 640 wide, so the die becomes about 19 px,
  against the ~40–50 px typical in training. Confidence drops below 0.5 (already seen for yellow; black is the weakest
  class: mAP50-95 0.81, recall 0.78). Nothing is published, the sweep ends and the drone RTLs with "no target". The
  base challenge is lost.
- **Fix:** (a) measure recall per colour against height (1/2/3 m) on the bench with real dice; (b) collect 2.5–3.5 m
  sessions and retrain; (c) imgsz 960–1280, made affordable with TensorRT FP16 (M9); (d) or sweep at 2 m (footprint
  3.5×2.2 m, so lane spacing must drop below 2.2 m); (e) lower `conf` to about 0.3 and lean on the existing
  5-consecutive gate, or use per-class thresholds.

### H2. Wrong-colour acceptance: per-class NMS, target-only filter, no colour check
- **Where:** `die_detector.py:176-183`.
- **Scenario:** a shadowed black die scores `blue_dice 0.55` and `black_dice 0.80` on the same box. Per-class NMS keeps
  both, the filter drops the black one, and the drone centres on the wrong die. The same happens with an orange cone
  or bucket scored red or yellow (cones are competition obstacles, and the decoy set lists a blue box, bottle caps, an
  extinguisher and a backpack, **no cones**), or with the blue start-zone tape scored as `blue_dice`. Today that costs
  time. With NFC, each read is **−10**.
- **Fix:** `predict(..., agnostic_nms=True)`, or drop a target box when an IoU > 0.3 box of another class has ≥ its
  confidence. Add a Lab/HSV check in the box (reuse `die_blob_contour`, `die_tracking/track_dice.py:89-129`). Require
  identity consistency over N frames (world-frame association, M2). Add cones, buckets, boxes and blue tape as training
  negatives. This is the basis of the NFC gate (extension 4).

### H3. Target fixed at startup; an in-flight restart blinds the detector
- **Where:** `die_detector.py:81` (target read once, no param callback or topic); `:150-151` (`ground_z` set whenever
  disarmed, or when None).
- **Scenario:** for C3 "target has changed: return the yellow one" (35% weight) the only option is a node restart.
  After a restart while airborne, `ground_z` becomes the current flight z, so `height` is about 0, below `min_height`,
  and **nothing is published for the rest of the flight**. The same happens after any crash or respawn in flight.
  Before the first `/mavros/state` arrives, `armed` defaults to False, which has the same effect.
- **Fix:** target from a topic (`/uav/intent/target`) or `add_on_set_parameters_callback`. Better: publish **all** dice
  (custom msg or `vision_msgs/Detection2DArray` with colour, conf, offset) and let the mission choose. That also gives
  non-target dice for avoidance. Ground reference from the MAVROS home position or a persisted takeoff z, or from a
  rangefinder (ARK Flow; `TODO(verify)` whether `/mavros/rangefinder/*` is available).

### H4. Validation leakage, so metrics are optimistic (details in the Model/data section)
- **Where:** `od/prepare_dataset.py:55-64` (fewer than 10 sessions, so the last 20% of each session goes to val);
  `od/README.md:81-83` (9 sessions); `od/train.py:62-72` (val used for early stopping and best.pt, then reported).
- **Scenario:** val frames are the tails of the same videos as train. 0.941 mAP50 measures 9 known scenes, not the venue.
  Readiness decisions are made on inflated numbers.
- **Fix:** keep a frozen **test** set of sessions from new places (a venue-like floor, at 3 m, with cones and blue tape)
  that is never used for training or model selection. Report per-class recall at the operating confidence.

### M1. Camera unplug or freeze in flight: never recovered, status says ok
- **Where:** `die_detector.py:56-61` (read failure: sleep 0.05 s forever, never reopens); `:248` (`ok = not problem`);
  the mission ignores `/uav/die/status`.
- **Scenario:** a USB3 drop from vibration. `camera_fps` and `detect_hz` fall to 0. Pre-flight `check_mission.sh` would
  catch it (`detect_hz > 0`), but in flight the sweep continues blind, RTLs with "no target", and the logs show nothing
  obvious. A re-enumerated device needs a new `VideoCapture`.
- **Fix:** reopen with backoff after about 1 s of failed reads. Set `problem` when there has been no new frame for more
  than 1 s, and clear it on recovery. Optionally the mission holds or aborts when the detector is not ok during
  SWEEP/CENTER.

### M2. CENTER steers on stale body-frame offsets
- **Where:** `um/uav_mission/mission_core.py:376-400`; `ros2_ws/src/uav_gnc/uav_gnc/guidance.py:115-128`.
- **Scenario:** detections pause. No new samples are added, but `velocity_world` keeps running the PID on the last
  moving average for up to `lost_s` = 2 s, so the drone moves toward where the die *was* (up to about 1 m at
  0.5 m/s) and the integrator winds up. Averaging body-frame offsets while moving also adds about 0.5 s of lag.
- **Fix (minimal):** zero horizontal velocity when `not _seen_now(i)`. **Better:** convert each detection to a world
  die position using the pose at frame time and average that. The die is stationary, so stale samples stay valid.

### M3. HFOV unverified; lens distortion ignored
- **Where:** `um/uav_mission/die_geometry.py:6-8,25-27`; config `hfov_deg: 82.0`; `die_tracking/modules/sim.py:28` (65°).
- **Scenario:** if the true HFOV is 65°, offsets come out 36% high. Closed-loop centring still converges. **Sweep
  coverage breaks:** the vertical footprint at 3 m would be 2.39 m, so with `image_top: left/right` the 2.5 m lanes
  leave gaps (the config says the lanes overlap whichever way round the camera is mounted, which holds only at 82°).
  Distortion at the edge is `TODO(verify)`.
- **Fix:** checkerboard calibration at 1920×1200 (`cv2.calibrateCamera`). Store fx, fy, cx, cy and distortion as params;
  `cv2.undistortPoints` before the ray. Recheck lane spacing. `TODO(verify)` the B0495 lens part.

### M4. Height reference is not the camera-to-die distance
- **Where:** `die_detector.py:188`; `die_geometry.py:50-66`.
- **Scenario:** EKF height gain ignores the landed camera height h0 and the 0.152 m die top. At 3 m the error is −3 to
  −6%; in the 1 m grasp and NFC phase it is −13 to −17% (`TODO(verify)` the real h0).
- **Fix:** add `camera_height_m` and `target_height_m` params: distance = height + h0 − die_h. Or use the rangefinder
  over the die.

### M5. Timestamps and pose are not taken at frame time
- **Where:** `die_detector.py:161-166` (`t_frame` unused; pose sampled at processing time); `:193` (stamp after inference).
- **Scenario:** roughly 60–120 ms of capture + decode + inference latency (`TODO(verify)` by measurement) is 3–6 cm at
  0.5 m/s, plus an attitude mismatch in manoeuvres. Harmless now (the consumer uses its receive time), but it blocks
  fusion and the M2 world-frame fix.
- **Fix:** stamp at capture (monotonic → ROS time offset), keep a short pose buffer and interpolate at `t_frame`.

### M6. Recording only when armed, on the inference thread
- **Where:** `die_detector.py:205-229`.
- **Scenario:** bench `detect_hz` (disarmed) excludes drawing and encoding a 1920×1200 MJPG frame per detection. The
  flight rate is lower by an unmeasured amount, and the 0.5 s timeouts were tuned without it. The writer is fixed at
  5 fps while detections run at about 10 Hz, so playback is half speed.
- **Fix:** record from a queue in its own thread, or downscale; set the writer fps to `rate_hz`; measure `detect_hz`
  while armed (props off).

### M7. Images whose labels are all unknown become "background"
- **Where:** `od/export_roboflow.py:71-73,131`; `od/prepare_dataset.py:50-51`.
- **Scenario:** a label typed as `Blue Dice` is skipped, so the image gets `boxes = 0` and becomes a **no-dice
  background**. That teaches the model to ignore real dice (`od/README.md:99` warns about exactly this).
- **Fix:** record the skipped-box count per image in the manifest, and exclude any image with skipped boxes (or fail
  the export).

### M8. `die_tracking` flight mode bypasses `uav_gnc.FcCommander`
- **Where:** `die_tracking/track_dice.py:243-270`; `die_tracking/modules/control.py:111-123,189-218`.
- **Scenario:** `--mode flight` arms, takes off and streams velocities over raw pymavlink on `/dev/ttyACM0`, the link
  MAVROS uses. That breaks wiki rule 3 and there is no geofence, yet the README documents it as "Real drone".
- **Fix:** restrict it to sim, dry-run and bench (README note), or gate flight mode behind an explicit flag.

### M9. No optimised inference export; the GPU is shared with cuVSLAM
- **Where:** none (no `.export(`, `.engine` or ONNX in `ros2_ws/`, `die_tracking/`, `od/*.py`).
- **Scenario:** FP32 `.pt` keeps the GPU 90–94% busy and cuVSLAM has already lost about 1 Hz. The H1 imgsz increase
  would starve VIO.
- **Fix:** on the Orin, `yolo export model=dice_v3.pt format=engine half=True imgsz=640` (or 960/1280).
  `YOLO('dice_v3.engine')` keeps the same API, so `die_detector` only needs a new `weights` path. Rebuild per JetPack.
  `TODO(verify)` that YOLO26 exports to TensorRT cleanly on the installed stack.

### Low
- **L1** `frame_id: 'base_link'`, but the values are in a levelled, heading-aligned frame (`die_detector.py:194`), which
  would mislead RViz/TF. Use a documented custom frame id.
- **L2** `height_from_die` uses the axis-aligned box, so a yawed die reads 23–29% low (`die_detector.py:200`,
  `die_geometry.py:69-74`). Diagnostic only. Use the `minAreaRect` side from `track_dice.measure_die`.
- **L3** `fake_die` fidelity (`um/uav_mission/fake_die.py:36-79`): a square ±30° footprint against the real 82°×57°;
  no latency, tilt error, false positives, misses, other dice or confidence spread; constant z = 0.9; `ground_z` = first
  pose; `min_alt` 1.0 against the real 0.5. SITL never exercises H2, M2 or M5. Add `latency_s`, `p_miss`, `p_false`,
  decoy dice and confidence noise.
- **L4** The weights path is hard-coded to one Orin checkout (`die_detector.py:37`, config) and the model is duplicated
  in two folders. Report the weights' sha1 in the status so logs show which model flew.
- **L5** The split switches from tail split to hash split at 10 sessions (`od/prepare_dataset.py:55-67`). Old sessions
  then move sides, which contradicts "stable" (`od/README.md:76-79`) and biases `prev_mAP50_same_val`.
- **L6** No per-class instance counts in `history.csv`, so class balance can't be checked from the repo (`TODO(verify)`).
- **L7** `od/cuda-keyring_1.1-1_all.deb` is committed in a source folder.
- **L8** Thread-safety is acceptable (atomic tuple and dict swaps). The age of `self.pose` is never checked; low risk
  because the mission failsafes on link loss.
- **L9** The wiki `README.md` status row says the detector was "not yet run on the Arducam", but the wiki 08 bench run
  was 2026-12-03.

---

## Test results

Venv `/private/tmp/claude-501/s/233614819840/scratchpad/venv_percep` (Python 3.13, pytest, numpy,
opencv-python-headless, plus pyyaml, which `test_mission_core` needs to load the configs).

| Suite | Result |
|---|---|
| `um/test/` (die_geometry 14 + mission_core + rc_trigger_core), `PYTHONPATH=.:../uav_gnc` | **65 passed** (the first run had 4 failures, all from missing `yaml`) |
| `ros2_ws/src/uav_gnc/test/` (guidance incl. CenterController, limits) | **13 passed** |
| Independent geometry check `/private/tmp/claude-501/s/233614819840/scratchpad/chk/geo_check.py`: 2000 random roll/pitch ±14°, yaw ±172°, h 1–5 m via Rz·Ry·Rx | max error **8.8e-15 m** |

Skipped: **no pytest test imports Ultralytics or rclpy, so none were skipped.** Untested code: `die_detector.py`
(LatestFrame, `process`, `ground_z`, status), `fake_die.py` (including the pure `die_offset_body`), all of
`die_tracking/` and `od/*.py`. Not run: YOLO inference, the camera, SITL.

## Model/data assessment

| Version | Data | Train/val | mAP50 | mAP50-95 | Black / Blue / Yellow / Red mAP50-95 |
|---|---|---|---|---|---|
| dice_v1 | phone camera | 373/122 | 0.883 | 0.727 | 0.881/0.654/0.675/0.697 |
| dice_v2 | first Arducam, 5 videos | 174/45 | 0.907 | 0.874 | 0.660/0.917/0.932/0.989 |
| dice_v3 | +4 sessions, 157 decoy backgrounds | 400/117 | 0.941 | 0.918 | **0.808**/0.953/0.942/0.970 |

- **Leakage** (H4). The val set is small (117 images, some of them background), so per-class numbers are noisy
  (`TODO(verify)` counts).
- **Coverage gaps against the competition:** 3 m altitude (about 19 px dice); black on a dark floor; blue tape;
  cones, buckets and cardboard boxes as negatives; concrete or hardwood floors; venue lighting; motion at 0.5 m/s.
  Augmentation: hsv_h 0.015 (keeps colours apart, good), flips, ±15° rotation, default scale. Consider a larger
  `scale` for small dice.
- **Class order** is fixed in `od/config.yaml:11` and names are matched case-insensitively on export. `die_detector`
  resolves the target **by name**, so it does not depend on order. v1 used capitalised names, which would fail the
  name check cleanly.
- **Export:** only `.pt`. TensorRT is a one-command gain (M9).
- **Akida (MetaTF) readiness: not started.** No code; host undecided (wiki 13 §11). A conversion needs (`TODO(verify)`
  against the installed MetaTF / Akida version):
  1. **Architecture:** YOLO26n uses SiLU and attention-style blocks that the Akida converter does not map directly.
     Use an Akida-native model from BrainChip's `akida_models` (AkidaNet backbone + YOLO-style head, or a classifier)
     with bounded ReLU.
  2. **Training:** quantization-aware training with `quantizeml`, then `cnn2snn.convert`. That is a Keras/TF pipeline
     beside the Ultralytics one; the Roboflow YOLO export can feed it after a format conversion.
  3. **Cheapest path:** an **Akida colour classifier on YOLO crops** (64–96 px; 4 colours + not-die) as the
     colour-confirmation stage. It is small, easy to quantise, and it doubles as the NFC gate. Whether that role earns
     the ×2 multiplier is `TODO(verify)` with the mentor and the rules.
  4. **Runtime:** an M.2/PCIe AKD1000 on the Orin needs the Akida driver on JetPack aarch64 (`TODO(verify)`). An RPi
     host needs a frame or crop link and adds latency.

## Strengths

- `die_geometry.py` is pure, short, correct and well tested (mountings are rotations, not mirrors; tilt signs;
  no-ground-hit; quaternion extraction). It documents the frames and a field check for `image_top`.
- The latest-frame thread solves stale OpenCV buffering. Exceptions are caught so the node stays up. Startup problems
  (no Ultralytics, missing weights, unknown target) surface in `/uav/die/status`, and `check_mission.sh` gates on
  `ok && detect_hz > 0`.
- Camera by `/dev/v4l/by-id`; Ultralytics in its own venv (NumPy conflict handled); debug video per arming;
  `/uav/die/*` bagged.
- One contract shared by the real detector and `fake_die`, so the mission is SITL-testable. The mission requires 5
  consecutive detections before committing.
- An approachable training workflow (MANUAL, versioned models + history, old vs new on the same val, auto-label
  flagging, session-aware split with honest caveats, decoy backgrounds).
- `die_tracking/sim.py` (real-image floor, lag, drift, latency, runs the real model) and the Lab k-means blob fit are
  reusable.

## Extension points & impact

| Extension | What it touches | Notes |
|---|---|---|
| **1. Colour target from intent (incl. C3 swap)** | `die_detector.py` (target topic or param callback; better: publish all dice); `mission_node.py` (intent and detection inputs); `mission_core.py` REPLAN (reset `CenterController`, `det_frames`/`det_seq`, `t_centered`; abort any NFC or grasp on the old die); `fake_die.py` (several coloured dice); `check_mission.sh`; config; wiki 04 | Map `blue` → `blue_dice`. Reject colours with no class (green, orange). Fix H3 first. |
| **2. Start-zone tape detection** | Same Arducam. **Only one process can open the V4L2 device**: add it to `die_detector`'s loop, or split out a camera node publishing Image (costs a full-frame copy). Reuse `pixel_to_offset`. `mission_core` RETURN/LAND_IN_ZONE. Optional class `start_tape` appended to `classes` | HSV blue + thin-line square fit of the 1.524 m outline. Tell it apart from the blue die by shape and scale. The whole aircraft footprint must end inside. |
| **3. Obstacle detection from the D435i** | RealSense launch (wiki 03: depth alongside the IR streams cuVSLAM uses); a new depth→obstacle node (local frame, inflated for 15" props + guards); `mission_core` planning and avoidance; GPU/CPU budget | `TODO(verify)` the emitter setting for cuVSLAM vs depth quality. Non-target dice (ext. 1) are obstacles too. FcCommander unchanged. |
| **4. NFC gating ("colour confirmed")** | `die_detector.py`: `/uav/die/confirmed` (colour, track id, conf, Bool) only when the target class holds ≥ N frames, no overlapping other-colour box, Lab check passes, close enough and centred; cleared **immediately** on a target change. NFC node: accept reads only while confirmed, dedupe by UID; Appendix B log | Guards −10 per read. Can be the Akida stage. Depends on the H2 and M4 fixes. |
| **5. Akida backend swap** | `die_detector.load_model` + `process` lines 176-181 behind a `detect(frame) → [(conf, xyxy, label)]` interface, with param `backend: ultralytics|tensorrt|akida`; an Akida train/convert script in `od/`; a separate venv; backend shown in status | The rest of `process` is already backend-agnostic. An off-Orin host adds a transport and latency. |

Not covered: SITL and hardware runs, measured latency, the real lens part, per-class instance counts (data not in
the repo), the TS COCO detector (skimmed only; it is the upstream follow-me detector, unused by the drone).
