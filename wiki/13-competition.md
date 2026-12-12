# 13 Competition: Mission Bird Dog (AVC 2026–27 rules)

[← wiki home](README.md)

What the drone has to do in the competition and what the code must account for. Source: *2627 Raytheon AVC
Rules **v0.4*** ([PDF](rules/2627-AVC-Rules-v0.4.pdf); check it for exact wording) plus team decisions (Dec 2026).
⚠️ The Qual Test document and the region-specific attachment are not released yet and may add requirements. `CLAUDE.md` imports this page, so every Claude Code session loads
it; other agents (Codex etc.) should read it before working on drone code.

> ⚠️ = unknown / not decided. Never treat ⚠️ items as settled. Ask, or mark `TODO(verify)`.

## How this relates to the current code

The current MVP 2 mission sweeps a **7 × 7 m area centred on the takeoff spot** ([04 Missions](04-missions.md),
[12 Open items](12-open-items.md)). The competition field is about 13.7 m with a start corner the judges pick
on the day. Don't silently change MVP mission configs to competition values; competition values belong in
config, set deliberately and tested through the usual path ([10 Development process](10-development-process.md)).

---

## 1. What the drone must do

A **single autonomous drone** (no UGV) works in an indoor, **GPS-denied** field:

1. Receive a **Leader's Intent** in natural language (voice or text) and interpret it with an **LLM running at the edge**.
2. Take off from the start zone, **search for the target die by color**, and avoid every obstacle and every non-target die.
3. **Read the NFC tag on the correct-color die**, decode the NDEF message and **send it to the leader** with the tag technology and elapsed mission time (§4).
4. *(Bonus, +15 pts per challenge)* Grab the die **without damaging it** and carry it back.
5. **Return to the start zone.** The clock stops when the drone is back in the start zone (changed in v0.4; previously it stopped at NFC delivery). The drone **and** the die (if carried) must end up **fully** inside the zone.

Time limit: **7 min** per run (must be configurable).

| Challenge | Difference | Weight |
|---|---|---|
| 1 – Base | Target given, open field | 10 % + 15 retrieval bonus |
| 2 – Congested | Extra obstacles | 20 % + 15 retrieval bonus |
| 3 – Replan | **Target changes mid-run at an undisclosed time**; **up to 3 NFC tags per die** (bonus for reading more than one) | **35 %** + 15 retrieval bonus |

**BrainChip multiplier:** integrating the Akida **multiplies the entire score (bonuses included) by 2**. It is the single most valuable item in the competition.

Full credit needs the **correct NFC tag read** and/or the correct die retrieved, **zero contact** with obstacles, and a **full return to the start zone**. Time only breaks ties between teams that met every objective.

## 2. Leader's Intent: inputs the code must handle

Commands arrive by voice or text, **at any time during a run**, and can be phrased many ways:

- "Retrieve the blue die and bring it back to the start, avoid everything else."
- "Target has changed: return the yellow one." (target swap mid-run)
- "Abort the mission, remain undetected."
- "Avoid the southwest quarter of the field."
- "The blue object has moved to the northeast quarter."
- "Stay to the far south until the eastern half, then get the blue object in the NE corner." (route constraint plus a hint)

The rules' examples use colors that aren't in play ("green box", "orange box"). The parser must handle a color with no matching die (ask for clarification or reject it), not crash or guess.

Requirements:

- The LLM converts text into a **validated, structured intent** (schema below). Free-form LLM output must never drive actuators directly. If the output fails to parse, reject it or ask for clarification.
- **All inference is on-device.** v0.4: internet "should not be used for execution of the scenario", so no cloud LLM or STT, even if a network is available.
- A new intent must be accepted **in any state** (search, approach, NFC read, grasp, return) and trigger an immediate replan.
- Every message exchanged between the leader and the drone must be logged (§7).

```json
{
  "action": "retrieve | abort | update_constraint | relocate_hint",
  "target_color": "blue | red | yellow | black | null",
  "return_to_start": true,
  "avoid_regions": [{"quadrant": "SW"}],
  "route_constraints": [{"stay": "south", "until": "east_half"}],
  "hints": [{"color": "blue", "region": "NE"}],
  "stealth": false
}
```

Quadrant and compass references assume a field frame. ⚠️ How "north" maps onto the field on competition day is unknown, so make it a config value set before the run.

## 3. Environment

- **Field:** 15 yd × 15 yd (≈ 13.7 m) by default; *the venue can change it*. Flat indoor floor (concrete or hardwood).
- **Start zone:** 5 ft × 5 ft (1.524 m) square, outlined in **blue painter's tape**, in a **corner the judges pick on the day**.
- **Targets:** 6-inch (152.4 mm) foam dice, ≈ 400 g, in 4 colors: **blue, red, yellow, black**. Detection must be robust to lighting and viewing angle; black on a dark floor is the hard case. Note that a **blue** die sits on a field with a **blue**-taped start zone.
- **Obstacles (C2/C3):** cardboard boxes (S/M/L), traffic cones, buckets. Count unknown; **≥ 5 ft between obstacles**.
- The rules text still mentions "must not touch or collect any **ball**", a leftover from an older edition. The targets are dice.

**Everything must be a runtime parameter** (rules §3.3.3): field size, start corner, field orientation, geofence, time limit, target color, color thresholds, flight altitude and speeds.

## 4. NFC requirements (rules §2.9, new in v0.4)

**Tags:** 13.56 MHz, on any **visible (non-bottom) face**. One tag per die in C1/C2; **up to 3 in C3**.

| Priority | Technology | Example tag |
|---|---|---|
| Primary | NFC Forum **Type 2** / NFC-A / ISO 14443-A | NTAG213/215/216 |
| Secondary | **Type 4** / ISO-DEP over NFC-A **or NFC-B** | NTAG 424 DNA |
| Tertiary | **Type 5** / NFC-V / ISO 15693 | ST25TV02KC |

**Payload:** NDEF with one mandatory **Text RTD** record (UTF-8) plus an optional **URI RTD** record. Example text: *"Competition 2 Blue cube is found. Proceed to base station"*. The text fits the smallest tag (NTAG213, 144 bytes).

**Required behavior. The code must:**

1. Detect a compatible tag **on the correct-color die**.
2. Identify the tag technology / protocol family.
3. Retrieve the NDEF message.
4. Parse at least Text RTD and UTF-8 text (URI RTD recommended).
5. Signal a successful read **on the drone** with a visual or audible indicator (⚠️ hardware: LED/buzzer TBD).
6. Transmit and display **message + tag technology + seconds since mission start** to the leader.
7. Handle invalid, unsupported or corrupted content **without crashing**.
8. **Debounce:** no repeated events while the same tag sits in the field (dedupe by UID).
9. **−10 points per tag read from a wrong-color die.** Only enable or accept reads after the die's color is confirmed as the current target. Discard reads that happen near other dice, and re-check color right after a target change.

No smartphone may be used in normal operation. The team must **design, fabricate, program and characterize** the reader. ⚠️ The reader IC is not chosen. The rules list PN7160 (NCI), PN5180, ST25R200 and PN7220 as references. The choice decides the driver stack (NCI/libnfc-nci vs a register-level SPI driver).

**C3 multi-tag bonus:** reading more than one tag needs readers covering several faces, including the **top**. ⚠️ Wall-mounted readers alone don't cover the top face.

## 5. Rules that constrain the code

| | Rule |
|---|---|
| R1 | **No GPS.** Localization must come from onboard sensors only. |
| R2 | **Kill switch** overrides all autonomy (RC → Cube directly, never through the Jetson). The rules' test (§5.2): flip it mid-flight and the drone **safely stops and lands within 10 s**. ⚠️ Which switch is the competition kill switch (a forced LAND, or SD (ch6) abort if it lands in time) is a team decision. Not it: **SF (ch5)** disarm stops the motors even in the air, so the drone falls; it is the last-resort emergency stop ([07 Flight operations](07-flight-operations.md)). The pilot can also take over with the flight-mode switch ([README rule 2](README.md#rules-for-agents-and-humans)). |
| R3 | **LLM-based natural-language** command interpretation. |
| R4 | **Edge processing only**; no internet during execution. |
| R5 | **BrainChip Akida is required** (score ×2). Hardware is purchased through the Raytheon mentor (§6). |
| R6 | **No beacons** (−10 each: any device used *solely* to signal a location, e.g. BT, Wi-Fi, sound, radio) and **no calibration points** (−5 each: objects added to the field only as visual aids). A comms link is not a beacon. Don't base localization on either. |
| R7 | NFC behavior per §4 (wrong-color read −10 each). |
| R8 | Logging per Appendix B (§7). |
| R9 | Display vehicle velocity at the ground station. |
| R10 | Return the die **unharmed** (claw force limit). |

## 6. Hardware the code talks to

Overall hardware and data flow: [01 System overview](01-system-overview.md).

| Role | Part | Interface / notes |
|---|---|---|
| Flight controller | **Cube Orange, ArduCopter V4.6.3** (checked in Mission Planner 2026-12-12) | GCS is **Mission Planner**. ⚠️ **Autopilot choice reopened:** stay on ArduPilot or flash PX4 is not decided. Until it is, mark autopilot-specific code/config `TODO(verify)` and keep the FC interface at the MAVLink level where possible |
| Cube ↔ Jetson link | **TELEM2 → FTDI FT232 USB-serial (USB ID `0403:6001`) → Jetson USB** | `/dev/ttyPixhawk` (udev symlink, `/etc/udev/rules.d/99-pixhawk.rules`), FTDI `latency_timer` = 1 ms. **921600 baud, RTS/CTS hardware flow control on at both ends.** Cube: `SERIAL2_PROTOCOL=2`, `SERIAL2_BAUD=921`, `BRD_SER2_RTSCTS=1`. MAVROS `fcu_url = serial-hwfc:///dev/ttyPixhawk:921600`; pymavlink: open `/dev/ttyPixhawk` at 921600 with `rtscts` enabled. Config default: `/dev/ttyPixhawk`, 921600, hwfc = true, all configurable. The Cube's micro-USB is no longer connected. **Verified 2026-12-12: 0 % sequence loss on sysid 1 / compid 1 (autopilot).** MAVProxy's "link" loss % is inflated by a sparse sysid 1 / compid 0 sender (probably the ADS-B carrier), so **any loss check in our code must count per (sysid, compid)**. `SR2_*` stream rates 10/10/5 confirmed after a power-cycle (2026-12-12). TODO(verify): MAVROS reconnects after a Cube reboot over TELEM2 |
| Companion computer | **Jetson Orin Nano** (25 W mode) | Runs perception, planning, mission manager, LLM. Python 3.12; system pip is blocked (PEP 668), so install into a venv or with pipx (existing venvs: `~/mav_venv` pymavlink/SITL, `~/yolo_venv` die detector; `~/venvs/uav` for new tools), **never** `--break-system-packages`. ModemManager is removed |
| Neuromorphic AI | **BrainChip Akida** (required) | ⚠️ Form factor and host not confirmed (M.2/PCIe on the Jetson vs Raspberry Pi eval kit); bought through the mentor. Models go through BrainChip's MetaTF toolchain (quantize → convert to Akida). ⚠️ Which task runs on it is not decided; die color/object detection is the obvious candidate. Keep the inference backend swappable (Akida / TensorRT) |
| Forward depth | **Intel RealSense D435i** | Obstacle detection and the VIO camera (cuVSLAM) |
| Downward camera | **Arducam AR0234** (USB3, global shutter) | In the center of the claw; final alignment over the die and detecting the start-zone tape |
| Flow + height | **ARK Flow** | Optical flow + rangefinder on the Cube's CAN1 (DroneCAN), straight into EKF3. Mounted **100 mm in front of center** (`FLOW_POS_X` / `RNGFND1_POS_X` 0.1, set in Mission Planner 2026-12-12; Z 0.1 TODO(verify)) |
| Claw | One servo driving two walls on a linear gear | ⚠️ Servo model and control path (Cube AUX via MAVLink vs Jetson GPIO/PWM) TBD. Must limit squeeze force so the foam die stays unharmed |
| NFC reader(s) | On the claw walls | ⚠️ IC/model TBD (§4). Must support Types 2, 4 (A and B) and 5 |
| Read indicator | ⚠️ LED/buzzer TBD | Required by §2.9.1 |
| Telemetry | **RFD900x** (SiK 3.16) on **TELEM1** | MAVLink to the GCS. 57600 baud (`SERIAL1_BAUD=57`), `BRD_SER1_RTSCTS=0`, RTS/CTS off on both radios, air speed 64, Net ID 202, 902–915 MHz |
| RC | **FrSky X8R** | Kill switch and manual override |
| Motors / power | X4110S KV400, 15" props, 6S 6000 mAh | Heavier than in November: learned `MOT_THST_HOVER` 0.43 (2026-12-12; was ~16 % on 2026-11-13). Hover current TODO(verify) from a log. Flight time is short, so minimize hover time. The die (~400 g) below center changes the hover throttle after the grasp |

**Navigation approach (current, ArduPilot; ⚠️ holds only if we stay on ArduPilot, see the autopilot row above):** ArduPilot **EKF3 with switchable source sets**, never fused at the same time ([01](01-system-overview.md#navigation-two-switchable-sources)). GPS is off.

- Set 1: ARK Flow (optical flow + rangefinder). Works with no Orin in the loop; the fallback.
- Set 2: D435i + cuVSLAM VIO as external nav, sent by the Jetson through MAVROS. What autonomous missions fly on.
- Set 3 (no horizontal aiding) is never used.
- **The Jetson never writes flight-controller parameters.** Humans change them in Mission Planner ([09 Cube parameters](09-cube-parameters.md)). That includes the IMU position offsets (ArduPilot `INS_POS*_` parameters), which depend on where the Cube is mounted. ⚠️ Final Cube position undecided; currently ~0.05 m off center laterally.
- Flow quality over low-texture floors may be poor. Log it and have a fallback (switch to the other source set).
- Frame vibration was predicted to fall in the prop band. Check gyro FFT logs before trusting the estimator tuning.
- Verify every parameter name against the installed ArduCopter version and the repo's `.parm` files before using it.

## 7. Required logging (Appendix B)

Timestamped, written to persistent storage on the drone:

- Vehicle ID
- System start time
- Target / destination discovery (when, where, which color)
- **All communication between the leader and the vehicle** (raw text/transcript + parsed intent)
- System end time

Also log NFC events (UID, tag technology, decoded message, mission time, the die color at read time, rejections), state transitions, EKF/flow health, and kill or failsafe events.

## 8. Mission logic

```
IDLE → INTENT_RECEIVED → TAKEOFF → SEARCH → APPROACH_TARGET → CONFIRM_COLOR → ALIGN_OVER_DIE
     → NFC_READ → REPORT_MESSAGE → GRASP → VERIFY_GRASP → RETURN_TO_START → LAND_IN_ZONE → DONE
Any state → REPLAN (new intent) | ABORT | TIMEOUT
KILL (RC hardware) always wins and bypasses software
```

- **Report as soon as possible:** send the NFC message the moment it is read (it carries mission time), then grasp. The clock only stops on return to the start zone, so the return leg is **inside** the 7 minutes. Plan time budgets that leave room for it, and skip the grasp if time is short.
- **C3 multi-tag:** after the first read, try the other faces (if the readers cover them) **only while time allows**. Dedupe by UID.
- **Replan:** a target change during the NFC read or grasp must release or abort safely before heading to the new target, and any reads from the old die must stop immediately. ⚠️ Exact behavior is a team decision.
- **"Remain undetected" abort:** ⚠️ meaning undefined (land in place? return quietly?). Ask the team.
- **Return:** landing must put the whole aircraft *and* the die inside the 1.524 m zone. Use the downward camera to find the blue tape (don't confuse it with the blue die), and allow for the aircraft's footprint (15" props with guards).
- **Flight control:** ArduPilot GUIDED mode. Setpoints are re-sent every tick, and every command goes through `uav_gnc.FcCommander` (safety box). There must be a failsafe if the Jetson stalls.
- **Geofence:** from config, with conservative margins from the field walls.

## 9. Safety rules for code

- Kill switch never depends on companion software.
- No arming, motor tests or flight in any script without an explicit flag. Default to **ArduCopter SITL** ([06 Simulation](06-simulation.md)).
- Avoidance margins assume a large aircraft (15" props + guards); never plan paths that just barely clear an obstacle.

## 10. Working agreements

Team rules: [Rules for agents](README.md#rules-for-agents-and-humans) and [10 Development process](10-development-process.md).

1. After any change, **recheck everything it touches** (configs, params, interfaces, tests, docs).
2. If something is unknown, **say so. Don't guess.** Mark it `TODO(verify)`.
3. Push back on weak designs: single points of failure, rule violations (GPS, cloud/internet, beacons, markers, wrong-color reads), timing risks.
4. Keep competition-specific values in config, never hard-coded.

## 11. Open software questions

Also tracked in [12 Open items](12-open-items.md).

- [ ] Akida hardware form factor and host (via mentor), and which model/task runs on it
- [ ] NFC reader IC (PN7160 / PN5180 / ST25R200 / other) → driver stack; Type 4 NFC-B support; top-face coverage for C3 multi-tag
- [ ] On-drone read indicator (LED/buzzer)
- [ ] On-device STT and LLM choice; leader↔drone comms path (RFD900x vs own Wi-Fi link)
- [ ] Claw servo control path; force limit; grasp-verification method
- [ ] Cube Orange final position (IMU offsets)
- [ ] **Autopilot firmware: ArduPilot vs PX4** (Cube runs ArduCopter V4.6.3 today; reopened 2026-12-12). ArduPilot: GUIDED, EKF3 (`EK3_SRC*`, `FLOW_*`, `RNGFND*`, `INS_POS*_*`; verify names in 4.6.3), ArduPilot SITL; ARK Flow on DroneCAN works on 4.6.3 (`FLOW_TYPE` 6, flown since 2026-11-13). PX4, all TODO(verify): OFFBOARD, `EKF2_*`, PX4 SITL, `MAV_1_*` / `SER_TEL2_*`
- [ ] FC middleware, follows from the autopilot: MAVROS / pymavlink / MAVSDK / ArduPilot DDS (ArduPilot) vs uXRCE-DDS (PX4 only, TODO(verify))
- [ ] Field-orientation convention for compass/quadrant intents
- [ ] Which RC switch is the competition kill switch (must land safely within 10 s; SF disarm drops the drone)
- [ ] Behavior for "remain undetected" and for a target change during the read or grasp
