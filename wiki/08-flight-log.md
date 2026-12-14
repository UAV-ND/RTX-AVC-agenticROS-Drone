# 08 Flight log

[← wiki home](README.md)

Newest first. Data lives on the Orin in `~/flight_logs/` (and Cube `.BIN` files collected from the SD card).
Positions are the Cube's EKF estimate (what the navigation source believed), not ground truth.

| Date | What | Result | Data |
|---|---|---|---|
| 2026-12-11 19:12 | **Small grid, test 3** (real flight) | Die found, centring swayed ±0.5 m with banking ±3–6° (VIO healthy until 19:13:12); swing pushed the die to the image edge; then cuVSLAM stalled (2.1 s gap; flight average 23 Hz, Orin rebooted at 18:52 so `jetson_clocks` was off) → **FAILSAFE** (ARK Flow, hold). Pilot took over in ALT_HOLD but pulled the throttle to minimum → **hard ground impact** (−52° / +30° pitch), lay at ~23° tilt, disarmed by itself. Drift seen in the EKF afterwards is not real (no VIO) | `run0032_*_mission`, boot 39; rates and video: `~/flight_logs/replays_2026-12-11/` |
| 2026-12-11 18:45 | **Small grid, test 2** (real flight): **full mission success** | Die found as the sweep began; centred in 10.5 s (offset 4 cm); 30 s hover over the die (camera saw it 2 cm median / 7 cm max from the centre, drone moved 7 × 10 cm); RTL home, **landed 5 cm from takeoff**, auto-disarm. VIO 29.8 Hz, longest gap 0.08 s; Arducam 10 fps sent / 5 decoded, YOLO 5 Hz | `run0030_*_mission`, boot 38 |
| 2026-12-11 18:01 | **Small grid, test 1** (real flight, demo) | Die found 3 s into the sweep; centring swayed ±0.25 m left/right (~10 s period) and never stayed within 0.15 m for 5 s; SD abort after 52 s → LAND → auto-disarm. VIO healthy (29.1 Hz, longest gap 0.14 s). Arducam on USB 2 (960×600, full field of view: size-based height 1.4 m vs 1.75 m) | `run0029_*_mission`, boot 38 |
| 2026-12-11 | **Props-off bench test of the small grid** (Arducam + detector live) | Start → GUIDED, armed, takeoff 1.75 m; no lift-off (props off) → **takeoff timeout → LAND** after 30 s (by design). SD flipped up 23 s later: abort received and accepted in < 5 ms, but the mission was already in LAND, so nothing changed. **LAND did not disarm by itself for 75 s** (on 2026-11-23 it took 4 s); the pilot disarmed with SF. While in LAND, VIO paused > 1.5 s and the mission switched the EKF to set 1 (by design). Mode switch was on STABILIZE (checklist says LOITER). Detector: 30 fps camera / YOLO 10 → 5 Hz; cuVSLAM ~24 Hz with VIO pauses even with `jetson_clocks` → Arducam decode capped at 10 fps. Live video froze until a reload → page now polls one frame at a time. Cube stream rates had been lowered in RAM by a USB ground station (attitude 4 Hz, position 2 Hz); a Cube power-cycle restored 10 Hz | boot 35–36, `run0023_*_mission` |
| 2026-12-11 | MVP 2 **3 × 3 m grid**, simulator + live-video bench test | SITL at 3 m and at 1.75 m (the chosen height): die at a far corner found and centred, hover 2.0–2.5 cm mean from the die, RTL 0.8 cm from takeoff (at 1.75 m RTL climbs to 3 m first) ([06](06-simulation.md)). Live MJPEG stream tested with a synthetic camera over the Orin's Tailscale address: ~10 fps at 640 px; detector exits cleanly in 3 s on SIGTERM/SIGINT with a viewer connected. Arducam not plugged in, so not yet tested with the real camera | — |
| 2026-12-03 | MVP 2 die detector, **bench** (Arducam + YOLO on the Orin, cuVSLAM running, no die in view) | Ultralytics 8.4 / PyTorch 2.15 (CUDA) in `~/yolo_venv`: YOLO `dice_v3` 36–41 ms/frame on the GPU (CPU: 317 ms). Arducam 30 fps at 1920×1200; detector at its 10 Hz cap. GPU 90–94 % busy; cuVSLAM 29.9 → 29.0 Hz, largest gap 67 → 100 ms (OK vs the 1.5 s VIO timeout). On a simulated 3 m frame: all 4 colours found (yellow only 0.31 confidence), red's offset matched the simulator to 1 cm | — |
| 2026-12-03 | MVP 2 sweep and center, **simulator** | Full mission and die-lost-while-centring both passed; hover 2–3 cm mean from the die, RTL landed ≤ 1 cm from takeoff | [06](06-simulation.md) |
| 2026-11-23 | **Props-off bench test of the fast square** | **Passed steps 3, 4, 5.** Timeout: 30 s → LAND → disarmed. Abort (twice): SD up → LAND → disarmed in 4–5 s. Takeover: mode switch → `PILOT` in 0.1 s, no further commands; stayed armed ~60 s because the throttle was raised, disarmed via LAND. cuVSLAM at 22 Hz with short VIO pauses (0.3–0.5 s). Details: [13](13-fast-mission-testing.md) | boot 17, `run0008_*_mission` |
| 2026-11-22 | Fast 10 m square at 3 m, **simulator** | Cube default speed: peak 3.78 m/s, corners ≤ 7 cm, landed 1 cm from start | [06](06-simulation.md) |
| 2026-11-19/20 | **First autonomous 3 m square on VIO** (real drone, SD start) | **Complete success.** 57 s flight; corners within 5–7 cm, median 2 cm from the outline, 0.30 m/s, height 1.35–1.55 m; hover 3 cm and **landed 3 cm from takeoff**; gentle landing, auto-disarm; VIO 29.4 Hz, no gaps, no bridge holds; EKF vs VIO median 2.3 cm. Procedure issues: throttle left low, mode switch on STABILIZE | `first_autonomous_square_run0004/` (README, `analyze_square.py`, `analysis.txt`); boot 13. Cube .BIN not collected |
| 2026-11-18 | Props-off bench test of the mission service | Passed: start, ch6 abort, mode takeover | checklist F1 |
| 2026-11-18 | **Outdoor flight on VIO**, first LOITER on VIO | LOITER held ~0.2 m (< 0.5 m over 14 s); EKF followed VIO ~4 cm; sub-second bridge holds at takeoff/landing (variance 0.024 vs gate 0.02); vibration fine (Z median 7); both landings tipped (arm switch flipped mid-bounce); LOITER sticks were ~70 µs off centre; heater blocked arming ~2.5 min | `2026-11-18_outdoor_vio_flight/` (README, csv, Cube log 00000004) |
| 2026-11-17 | Bench carry test on VIO after parameter restore + final camera mount | Passed: EKF vs VIO median 1 mm (p95 1.7 cm); 0.45 m push → +x 0.45 m, < 3 cm sideways | — |
| 2026-11-13 | **First real flights** (manual, no GPS, ARK Flow; STABILIZE → ALT_HOLD, LAND) | 3 short hops, ~2 min airborne; vibration 7–8 m/s² median, no clipping; hover throttle 16%, ~12.5 A; flow quality ~145; "ground mag anomaly, yaw re-aligned" after every takeoff | Cube logs 00000002/3.BIN |
| 2026-11-09 | Airframe bench test, props off | Set 2 fused VIO after restoring 5 silently reverted params (EKF vs bridge 0.3 cm) | `REPORT_2026-11-09_airframe_bench_test.md` |
| 2026-11-04 | cuVSLAM live, handheld | ~30 Hz, 17–21 ms latency, 3–5 cm loop error over 16 m | `~/vio_runs/` |

## Analysing a new flight

1. Copy the recording: `~/flight_logs/run####_*_mission/` (reindex if the battery was pulled: `ros2 bag reindex`).
2. `python3 ~/flight_logs/first_autonomous_square_run0004/analyze_square.py <bag>` gives the state timeline,
   corner distances, tracking error, VIO rate/gaps/variance, sticks and battery (it assumes the 3 m square;
   change the corner list for other patterns).
3. Cube `.BIN`: mode changes, vibration, EKF innovations, statustext. Orin time ≈ Cube time + a fixed offset
   (6.27 s on 2026-11-18); match them by the arming event.
4. Write a `README.md` in a new `~/flight_logs/<date>_<name>/` folder and add a row here.
