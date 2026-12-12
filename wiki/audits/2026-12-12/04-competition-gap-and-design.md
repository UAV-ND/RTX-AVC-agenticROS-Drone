# 04 Competition gap analysis and target design (UAV-ND, AVC 2026-27 "Mission Bird Dog")

Read-only analysis of `RTX-AVC-agenticROS-Drone` (branch `minjae/experiment`, HEAD `e54b1a4` = `main` after PR #20), 2026-12-12.
Sources: `wiki/rules/2627-AVC-Rules-v0.4.pdf` (text extracted page by page; § numbers below are the PDF's), every `wiki/*.md`,
`ros2_ws/src/uav_mission/uav_mission/{mission_core,mission_node,rc_trigger_core,die_detector}.py`,
`ros2_ws/src/uav_gnc/uav_gnc/{fc_commander,guidance,limits}.py`, `uav_mission/config/sweep_center_vio.yaml`,
`uav_mission/launch/mission.launch.py`, `uav_mission/systemd/start_mission.sh`, `packages/synapse-drone-claude-code/src/*.ts`.

Conventions: **TODO(verify)** = not settled by the rules or the repo. Anything labelled **Recommendation** is my
judgement, not a fact or a team decision. Rule text is quoted only where it is load-bearing; otherwise paraphrased with its §.

> Not yet released and may change everything below: the **Qual Test** document (§5, §7: 15 % of the score) and the
> **Region-Specific Attachment** (§1.1 p.5). Competition dates per region are blank (§4.1.3).

---

## 1. Requirement traceability matrix

Status: **done** = implemented and exercised; **partial** = some code/hardware exists but not the competition behaviour;
**missing** = nothing in the repo. Risk = chance it costs points or schedule (H/M/L).

### 1.1 Mission and Leader's Intent

| ID | Requirement (rules §) | Status | Evidence (file:line) | Risk |
|---|---|---|---|---|
| R-01 | Interpret natural-language instructions **integrating LLMs** (§3.3.3; §2.2) | missing | No LLM/intent code anywhere in `ros2_ws/src/uav_*`. MCP tools in `packages/synapse-drone-claude-code/src/tools.ts:76-290` are verbs for an *external* agent, not an on-drone parser | H |
| R-02 | Leader's Intent given verbally **or** by text, e.g. microphone or chat (§2.2 p.6, p.7) | missing | No leader link, no UI, no STT | M (text alone satisfies "or") |
| R-03 | All processing at the edge; internet "should not be used for execution of the scenario" (§2.2 p.6; App. A §8) | partial | Everything that exists runs on the Orin (cuVSLAM, YOLO 10 Hz: wiki 04 "Die detector"). LLM/STT host not chosen. Whether the base-station laptop counts as "edge": **TODO(verify)** with mentor (the AVS includes "the system that supports the autonomous vehicle(s)", §2.2 p.6) | M |
| R-04 | Judges may change the target mid-mission without notice; system must "immediately adjust" (§2.2 p.7; C3 §2.5) | missing | Target colour is a static ROS param: `die_detector.py:81` (`target`), set in `sweep_center_vio.yaml` (`target: red_dice`). Mission has no intent input (`mission_core.py:130-150` `Inputs` has no target/intent field) | H (C3 = 35 %) |
| R-05 | Other intent changes the judges may issue: abort "remain undetected", avoid a quarter, object moved to a quarter, route constraint (§2.2 p.8) | missing | No field frame, no keep-out, no hint input. "Remain undetected" meaning is undefined: **TODO(verify)** | M |
| R-06 | Leader's-Intent constraints: stay within the allowed area; avoid unsafe paths/collisions (§2.2 p.7) | partial | Circular box around takeoff only: `limits.py:15-29` (`max_radius`), enforced in `fc_commander.py:109-138` | M |
| R-07 | Handle colours not in play (rules' examples use "green box", "orange box", §2.2 p.7-8) without guessing | missing | Colour whitelist exists only in the MCP layer: `safety.ts:15,43-52` | L |

### 1.2 Navigation, search, obstacles, return

| ID | Requirement (rules §) | Status | Evidence | Risk |
|---|---|---|---|---|
| R-08 | Navigate the field to the target in a GPS-denied indoor field (§2.2, §2.3-2.5) | partial | VIO → EKF3 set 2 flown (3 m square 2026-11-19/20, wiki 08). Sweep + centre: `mission_core.py:344-402`, SITL only (wiki 06); MVP 2 not flown; search area is 7×7 m around takeoff, not the field (`sweep_center_vio.yaml` area_*) | M |
| R-09 | **Shall not employ GPS** (§3.3.2) | done | EKF source sets 1 (flow) / 2 (VIO), GPS off (wiki 09 key values) | L |
| R-10 | Avoid all non-target objects; any obstacle hit forfeits the objective (§2.3; §3.4 note) | partial | No obstacle perception. Implicit protection only by flying at 3 m (`takeoff_alt`). Detector discards non-target dice (`die_detector.py:182-183`), so their positions are not even known | H (C2/C3 = 55 %) |
| R-11 | "Navigating around three-dimensional, real-life obstacles" (§3.1.2); obstacles = cardboard boxes S/M/L, cones, buckets, unknown count, ≥ 5 ft apart (§2.6) | missing | — . Obstacle heights are not stated: **TODO(verify)**. Whether over-flight counts as "navigating around" for a UAV: **TODO(verify)** (§2.6 phrases obstacles in UGV terms) | H |
| R-12 | Entire vehicle system **and** target "return fully" to the 5 ft blue-tape start zone in a judge-chosen corner (§2.8) | partial | Return = Cube RTL to the arming point (`mission_core.py:422-426`), or PATH back to `home` (`:364-369`). Landed 3 cm from takeoff in the **EKF frame** (wiki 08), no ground truth (wiki 12). No tape detection. Footprint margin in a 1.524 m square with 15" props + guards: **TODO(verify)** airframe span | H |
| R-13 | Time limit 7 min; "time stops once the AVS returns to the Starting Zone" (§2.3-2.5) | partial | `time_limit_s` from takeoff → RTL (`mission_core.py:79,270-271`); 240 s in `sweep_center_vio.yaml`. No time budget logic (e.g. skip grasp if late). When the judges' clock starts: **TODO(verify)** | M |
| R-14 | Programmable for start and end location (§3.3.3) | missing | Geometry is takeoff-frame only (`mission_core.py:441-443`); no field corner / orientation | M |
| R-15 | Programmable flight operational boundaries (§3.3.3) | partial | `Limits` circle + alt (`limits.py:6-12`), per mission file | M |
| R-16 | Programmable field dimensions, default 15 yd × 15 yd, venue may change (§3.3.3; §3.1.3) | partial | `area_*` rectangle in takeoff frame exists (`mission_core.py:85-88`); no field model | M |
| R-17 | Programmable time duration (§3.3.3) | done | `time_limit_s` param | L |
| R-18 | Programmable target object changing (§3.3.3) | missing | see R-04 | H |

### 1.3 NFC (§2.9, new in v0.4)

| ID | Requirement (rules §) | Status | Evidence | Risk |
|---|---|---|---|---|
| R-19 | Team designs, fabricates, programs, characterizes and demonstrates a portable reader on a UxV; no smartphone (§2.9) | missing | No hardware chosen (wiki 12, 13 §4) | H |
| R-20 | 13.56 MHz; Type 2 / NFC-A / 14443-A primary; Type 4 / ISO-DEP over NFC-A **or B** secondary; Type 5 / NFC-V / 15693 tertiary; NDEF mandatory; Text RTD mandatory, URI recommended (§2.9.2) | missing | — | H |
| R-21 | Tag on any visible (non-bottom) side; 1 tag in C1/C2, up to 3 in C3 (§2.9) | missing | Reader geometry (claw walls vs top) undecided | H |
| R-22 | 2.9.1-1 Detect a compatible tag **on the correct colour cube** | missing | — | H |
| R-23 | 2.9.1-2 Identify tag technology / protocol family | missing | — | M |
| R-24 | 2.9.1-3 Retrieve the NDEF message | missing | — | H |
| R-25 | 2.9.1-4 Parse at least Text RTD and UTF-8 text | missing | — | M |
| R-26 | 2.9.1-5 Visual or audible indication **on the UxV** | missing | LED/buzzer not chosen | L |
| R-27 | 2.9.1-6 Transmit and display message + tag technology + seconds since mission start to the leader | missing | No leader display; no mission-start timestamp distinct from takeoff (`t_takeoff`, `mission_core.py:170,286`) | H |
| R-28 | 2.9.1-7 Handle invalid / unsupported / corrupted content without crashing | missing | — | M |
| R-29 | 2.9.1-8 No uncontrolled repeated events while a tag sits in the field | missing | — | L |
| R-30 | 2.9.1-9 **−10 per tag read from a wrong-colour cube** | missing | Needs a colour-confirmed gate. Whether a read that is made but never transmitted counts: **TODO(verify)**; design so the RF field is off unless gated | H |
| R-31 | Payload sized for the smallest deployed tag (§2.9.3) | n/a (judges' tags) | Parser must not assume a size | L |
| R-32 | C3 bonus for reading multiple tags (§2.9; §2.5) | missing | Needs reader coverage of several faces incl. top. Bonus size not stated: **TODO(verify)** | M |

### 1.4 Retrieval, platform, safety, AI hardware

| ID | Requirement (rules §) | Status | Evidence | Risk |
|---|---|---|---|---|
| R-33 | Bonus: retrieve the cube and return it **unharmed** to the start zone, +15 per challenge, ×2 with BrainChip (§2.3-2.5; §7 Bonus) | missing | No claw interface. `min_alt` 0.5 m clamps every hold and descending velocity (`limits.py:26`, `:54`), so the current box blocks a descent to grasp height | M (bonus, but ~90 of 330 max pts) |
| R-34 | **BrainChip integration required; multiplies the entire score ×2** (§3.2; §7) | missing | No Akida hardware or code. What "integrating" must demonstrate: **TODO(verify)** with mentor | **H (largest single item)** |
| R-35 | Propeller guards installed (§3.3.2) | TODO(verify) | Hardware; not in repo. Guards also widen the footprint for R-12 | L |
| R-36 | Kill switch that overrides programmed or autonomous operation (§3.3.2) | partial | Pilot mode switch → mission stops commanding (`mission_core.py:252-254` PILOT); SF ch5 disarm (drops the drone). SD ch6 abort goes **through the Orin** (`rc_trigger_core.py:69-71` → `/uav/mission/abort` → LAND), so it is not a kill switch | H |
| R-37 | Test: flip kill switch mid-flight → UAV "safely stops flight and lands within 10 seconds" (§5.2 sample Test 2) | missing (untested) | FLTMODE4 = LAND exists on ch9 (wiki 07). LAND duration from 3 m not measured: **TODO(verify)** | M |
| R-38 | Display UAV velocity (§5.1 sample Req 4; §5.2 Test 2) | partial | Mission Planner over RFD900x shows ground speed from the EKF (no code). Not verified in GPS-denied mode: **TODO(verify)**. Not in a leader UI | L |
| R-39 | FCC compliance; preliminary spectrum plan (frequency, bandwidth, power, interference contingency) to mentor **by 2027-01-31** (§3.3.4) | missing | Document; covers RFD900x, RC 2.4 GHz, any Wi-Fi link, NFC 13.56 MHz | M (hard date) |
| R-40 | FAA regulations if applicable (§3.3.2) | TODO(verify) | Indoor; likely n/a | L |
| R-41 | No beacons (−10 each), no calibration points (−5 each) (§7 Penalties) | done (by design) | VIO + flow, no markers. Keep it that way: no AprilTags on the field. Using the judges' blue tape is not adding an object | L |

### 1.5 Logging and deliverables

| ID | Requirement (rules §) | Status | Evidence | Risk |
|---|---|---|---|---|
| R-42 | App. B logging on the vehicle: Vehicle ID, Vehicle System Start Time, Destination discovery, Communication between Leader and Vehicles, Vehicle System End Time (§9) | partial | Per-run mcap bag of MAVROS/VIO/mission state/RC/battery (`start_mission.sh:54-59`); state transitions logged (`mission_node.py:179-185`). Missing: vehicle ID, leader comms, discovery record, wall-clock times (Orin has no RTC, clock reads 1969 offline: wiki 03, 12) | M |
| R-43 | Requirements Matrix (5 %) and Test Documentation (5 %) required (§5.1, §5.2; §7) | missing | This section seeds the matrix | L effort / M value |
| R-44 | Qualifier test, pass/fail video, 15 % + early-bird bonus (§7) | missing | Document not released | M |
| R-45 | Report / video 10 % (§7) | n/a here | — | L |

Stale rule text to ignore: "must not touch or collect any **ball**" (§2.2 p.7) is a leftover; targets are dice (§2.7). Not
in the matrix because it has no effect beyond R-10.

---

## 2. Target architecture (extends MVP 2)

### 2.1 Principles kept from the current design

1. **`FcCommander` stays the only code that talks to the Cube** and keeps clamping every setpoint (`fc_commander.py:1-20`). New
   peripherals (NFC, claw, indicator) do **not** go through the Cube, so they get their own thin executor, `PeripheralCommander`,
   fed from the same wish list.
2. **Pure core + thin node.** Every new decision lives in a ROS-free module with pytest tests (`intent_core.py`, `nfc_core.py`,
   `field.py`, extended `mission_core.py`); nodes only translate topics into `Inputs` and `Cmd`s into calls.
3. **Mission core returns wishes, `CommandGate` sends them** (`mission_core.py:500-518`). New one-shot kinds (`nfc_gate`,
   `claw`, `indicator`) reuse the gate's dedupe/retry unchanged.
4. **Agents and the LLM never fly.** LLM output becomes a validated `Intent`; only `mission_core` turns an intent into
   setpoints, and those still pass the safety box. Same as README rule 4 for MCP agents.
5. **RC always wins**; nothing here touches the PILOT override (`mission_core.py:252-254`) or SD abort.

### 2.2 Node and data-flow view

```mermaid
flowchart LR
  subgraph GS["Base station (leader laptop, offline)"]
    UI["leader_ui<br/>text box + push-to-talk<br/>shows NFC msg, tag tech, t+s, velocity"]
    MP["Mission Planner<br/>(RFD900x, MAVLink)"]
  end
  subgraph ORIN["Jetson Orin Nano"]
    LL["leader_link<br/>(WebSocket server)"]
    STT["stt (optional)<br/>whisper.cpp"]
    IP["intent_parser<br/>LLM + intent_core validator"]
    MN["mission_node<br/>mission_core (competition profile)"]
    DD["die_detector<br/>ALL dice, every colour"]
    AK["akida_color<br/>colour confirm"]
    ZD["zone_detector<br/>blue-tape square (downward cam)"]
    OB["obstacle_monitor<br/>D435i depth: column clear, ahead"]
    NF["nfc_node<br/>nfc_core"]
    PC["PeripheralCommander<br/>(lib inside mission_node)"]
    FC["FcCommander + Limits<br/>(lib inside mission_node)"]
    LOG["mission_log<br/>Appendix B JSONL"]
  end
  MCU["NFC/claw MCU<br/>reader IC(s), servo, LED/buzzer"]
  CUBE["Cube Orange"]
  UI <-- "Wi-Fi (TODO decide)" --> LL
  LL -- "/uav/leader/text_in" --> IP
  LL -- audio --> STT -- "/uav/leader/text_in" --> IP
  IP -- "/uav/mission/set_intent (srv)" --> MN
  IP -- "/uav/leader/text_out" --> LL
  DD -- "/uav/dice" --> MN
  DD -- crops --> AK -- "/uav/die/color_confirm" --> MN
  ZD -- "/uav/zone/target" --> MN
  OB -- "/uav/obstacles" --> MN
  NF -- "/uav/nfc/event" --> MN
  MN --> PC -- "/uav/nfc/enable, /uav/claw/cmd" --> NF
  NF <-- "USB serial" --> MCU
  MN --> FC -- MAVROS --> CUBE
  MP <-- RFD900x --> CUBE
  MN -- "/uav/mission/state, /uav/mission/report" --> LL
  LL & IP & MN & NF & DD --> LOG
```

### 2.3 Interfaces (new unless marked)

A new `uav_msgs` package is needed anyway (the MCP layer already references non-existent `uav_msgs/*` types,
`tools.ts:316,337,...`; only `synapse_msgs` exists in `ros2_ws/src`). **Recommendation:** typed messages only where a
reply or a safety decision depends on fields; keep JSON-in-`String` for status, like `/uav/mission/state` today.

| Name | Type | Producer → consumer | Notes |
|---|---|---|---|
| `/uav/leader/text_in` | `std_msgs/String` | leader_link / stt → intent_parser, mission_log | raw leader text, timestamped; every message logged (R-42) |
| `/uav/leader/text_out` | `std_msgs/String` | intent_parser, mission_node → leader_link | acks, clarifications, NFC report text |
| `/uav/mission/set_intent` | `uav_msgs/srv/SetIntent` (req: `Intent`; resp: `accepted`, `reason`) | intent_parser → mission_node | the **only** path from language to the mission. mission_core re-validates (defence in depth) |
| `uav_msgs/msg/Intent` | msg | — | `seq`, `action` (retrieve/abort/update_constraint/relocate_hint), `target_color` (enum or empty), `return_to_start`, `avoid_quadrants[]`, `route_stay`/`route_until`, `hint_color`/`hint_region`, `stealth`, `raw_text`, `parser` (llm/rules) |
| `/uav/dice` | `uav_msgs/msg/DieArray` (colour, conf, body-FLU offset, pixel bbox) | die_detector → mission_node, akida_color | replaces "target only"; keep `/uav/die/target` published for the current target so MVP 2 and `fake_die` keep working |
| `/uav/die/color_confirm` | `uav_msgs/msg/ColorVote` (colour, conf, source=akida/yolo) | akida_color → mission_node | second opinion for the NFC gate |
| `/uav/zone/target` | `geometry_msgs/PointStamped` (body FLU offset of the tape-square centre, z = conf) | zone_detector → mission_node | same contract as `/uav/die/target` so `CenterController` is reused |
| `/uav/obstacles` | `std_msgs/String` JSON (`column_clear`, `min_ahead_m`, `max_height_m`) | obstacle_monitor → mission_node | phase 3 |
| `/uav/nfc/enable` | `std_srvs/SetBool` | PeripheralCommander → nfc_node | RF field on only while true |
| `/uav/nfc/event` | `uav_msgs/msg/NfcRead` (uid, tech, ndef_ok, text, uri, error, reader_id, t_mono) | nfc_node → mission_node, mission_log | raw events incl. rejected; mission decides "accepted" |
| `/uav/claw/cmd`, `/uav/claw/state` | `std_msgs/String` / JSON (open/close, position, load) | PeripheralCommander ↔ nfc_node (same MCU) | phase 3 |
| `/uav/mission/report` | `std_msgs/String` JSON | mission_node → leader_link, mission_log | NFC message + tag tech + `t_mission_s` (R-27), discovery events |
| `/uav/mission/start`, `/abort`, `/state` | existing (`mission_node.py:82-84`) | unchanged | `state` JSON gains `target_color`, `intent_seq`, `t_mission_s`, `nfc_reads` |

### 2.4 Intent path: from words to a validated wish

1. `leader_link` publishes raw text (or `stt` transcribes push-to-talk audio; see §3.2).
2. `intent_parser` runs **two parsers on every message**: a deterministic rules parser (colour words, "abort", quadrant
   words, "changed/new tasking") and the LLM with a **grammar-constrained JSON** output (llama.cpp GBNF / JSON schema).
3. `intent_core.validate(candidate, field_cfg)` (pure, unit-tested): schema and enum check, colour ∈ {blue, red, yellow,
   black} else `reject("unknown colour green: which die?")`, quadrant ∈ {NE, NW, SE, SW} / halves, contradictions (abort +
   retrieve) rejected, unknown keys dropped. If LLM and rules disagree on `action` or `target_color`, **reject and ask**
   (never guess, wiki 13 §2). If the LLM times out (budget e.g. 3 s, TODO(verify) after measuring) the rules result alone is
   used when it is unambiguous.
   *Recommendation:* keep the rules parser even though R-01 needs an LLM; the LLM supplies coverage of phrasings, the rules
   parser supplies a cross-check and a fallback. The LLM is still the interpreter (R-01), so this does not drop the requirement. TODO(verify) with mentor that a hybrid is acceptable.
4. `SetIntent` to mission_node; `mission_core.set_intent()` re-checks the enum fields and the current state, returns
   accepted/reason; the reason goes back to the leader.
5. Everything (raw text, both parser outputs, final intent, accept/reject) is logged by `mission_log`.

### 2.5 Changes in `mission_core`

New profile `competition` (keeps `hover`/`square`/`sweep` and their 42 tests untouched). States added to the existing
enum (`mission_core.py:45-47`):

```mermaid
stateDiagram-v2
  direction LR
  [*] --> IDLE
  IDLE --> PREFLIGHT: SD down AND valid retrieve intent
  PREFLIGHT --> TAKEOFF
  TAKEOFF --> SEARCH: at alt (field-frame sweep, hints first, keep-outs skipped)
  SEARCH --> APPROACH: target colour seen seen_frames
  APPROACH --> SEARCH: lost lost_s
  APPROACH --> CONFIRM: centred over die
  CONFIRM --> SEARCH: votes disagree (mark die as 'not target')
  CONFIRM --> DESCEND: YOLO + Akida agree N frames, column clear
  DESCEND --> NFC_READ: at read height
  NFC_READ --> GRASP: accepted read (report sent) and time allows and claw fitted
  NFC_READ --> RETURN: accepted read, no grasp (time or config)
  NFC_READ --> ASCEND: read timeout (retry or give up per config)
  GRASP --> ASCEND: grasp verified / or failed (release)
  ASCEND --> RETURN
  RETURN --> ZONE_ALIGN: over start-zone estimate
  ZONE_ALIGN --> LAND: tape centred (or zone timeout: land at estimate)
  LAND --> DONE
```

Cross-cutting transitions (in `_global_rules`, after the existing ones so RC/link/VIO safety keeps priority):

| Trigger | From | Result |
|---|---|---|
| New intent `retrieve`, different colour | any GUIDED state | close NFC gate (immediately, same tick); if holding a die → `RELEASE` (open claw at low height over current spot, then ASCEND); else ASCEND if below cruise alt; then SEARCH for the new colour, reusing already-seen dice positions of that colour first. Reads from the old die after the change are discarded by seq number |
| New intent `update_constraint` / `relocate_hint` | any GUIDED state | update keep-outs / hint list; recompute the remaining sweep; if the current carrot lies in a new keep-out, ASCEND and re-route. No state change otherwise |
| Intent `abort` | any GUIDED state | `abort_action` param: `land_here` (= today's abort) or `return_and_land`. "Remain undetected" meaning TODO(verify) |
| `t_mission` > `time_budget_s − return_reserve_s` | SEARCH / APPROACH / CONFIRM / GRASP | RETURN (skip the grasp); reserve computed from distance to the zone at `transit_speed` + `zone_align_s` + land time |
| Existing: SD abort, PILOT, FAILSAFE, low battery, disarm | unchanged | unchanged (`mission_core.py:242-271`) |

New `Inputs` fields: `intent_seq`, `dice` (list of colour/offset/conf), `color_votes`, `nfc_seq` + last `NfcRead`,
`claw` (pos, load, ok), `zone_det_*` (same shape as `det_*`), `column_clear`. New `Params`: field size, start corner,
`north_deg`, geofence margin, `read_alt`, `nfc_timeout_s`, `grasp_enabled`, `abort_action`, `time_budget_s`
(420 s default), `return_reserve_s`, `confirm_frames`. New `Cmd` kinds: `nfc_gate (bool)`, `claw ('open'|'close')`,
`indicator` (if the MCU does not drive it itself). `t_mission` starts at the accepted start (intent + SD), not at takeoff,
for the report seconds (R-27; exact judge clock start TODO(verify)).

**NFC gating (R-22, R-30), all in `mission_core`:** the gate opens only in `NFC_READ`, only when (a) CONFIRM passed for
the current `intent_seq`, (b) the confirmed die is the one under the drone (centre offset < `center_tol`), (c) no other die of
any colour is within `nfc_exclusion_m` of the drone in `/uav/dice`. The gate closes on leaving `NFC_READ`, on any intent
change, and on failsafe. A read is accepted only if its timestamp is inside the gate window and its `intent_seq` matches.
`nfc_core` dedupes by UID (debounce, R-29). C3 multi-tag: stay in `NFC_READ` until `n_tags_wanted` distinct UIDs or
`nfc_extra_s` expires, only while the time budget allows.

**Start-zone landing (R-12):** RETURN flies to the zone centre in the **field frame** (from the configured start corner,
not just "home"), ZONE_ALIGN centres on the tape square with `CenterController` fed by `/uav/zone/target`, then LAND.
Today's RTL path stays as the fallback in FAILSAFE/low battery. The blue die vs blue tape confusion is handled by shape
(a thin square outline ~1.5 m wide vs a 15 cm solid cube) in `zone_detector`.

**Safety box (`limits.py`, `fc_commander.py`):** add an optional field rectangle (field frame → local ENU via the arming
pose) with margin, and polygon keep-outs; keep `max_radius` as an outer backstop. Add a per-command `min_alt` override that
only `DESCEND/NFC_READ/GRASP/RELEASE` may use, floored by a separate `min_alt_low` (e.g. 0.3 m, TODO(verify) against
prop-wash and the claw geometry). Defaults keep today's behaviour exactly, so existing configs and `test_limits.py` pass.

### 2.6 Impact radius on existing code, tests and configs

| Thing | Impact | Why |
|---|---|---|
| `mission_core.py` `ALLOWED_MODES` (`:55-56`), `GUIDED_FLIGHT` (`:49`), `AIRBORNE` (`:51`) | **must** list every new state | `_global_rules` indexes `ALLOWED_MODES[s]` (`:252`) → `KeyError` for an unlisted state; states missing from `GUIDED_FLIGHT` skip the failsafe/battery/abort rules (`:256`, `:265`) |
| `mission_core.py` `PROFILES` (`:50`), `preflight_problems` (`:187-210`) | add `competition`; add "no valid intent", field config checks | refused start must say why |
| `mission_core.py` `summary()` (`:486-497`) | add intent/target/nfc fields | state JSON consumers: `check_mission.sh`, MCP, leader UI |
| `test_mission_core.py` (42 tests) | unchanged if old profiles are untouched; `FakeCopter` gains fake dice list, NFC events, zone detections | new tests per transition table row (§4) |
| `limits.py` / `test_limits.py` (6 tests) | additive fields with "off" defaults; existing tests unchanged | |
| `fc_commander.py` | `do_hold`/`do_velocity` take the optional low-alt flag; no new MAVLink commands if the claw is on the MCU (keeps the 2026-11-07 command scope) | |
| `mission_node.py` | new subscriptions/services, `PeripheralCommander` dispatch for non-FC kinds | `self.fc.execute(c)` (`:186-187`) would log "unknown command" for new kinds; route by kind |
| `die_detector.py` | publish all colours on `/uav/dice`; target selection moves into mission_core; keep `/uav/die/target` | `target` param (`:81`) becomes "initial target" only |
| `fake_die.py`, `mission.launch.py` (`:32-64`) | `fake_die` publishes `/uav/dice` with several colours; launch args for new nodes | SITL replan tests need several dice |
| `start_mission.sh` (`:51-59`) | start new nodes for `profile: competition`; add new topics to the bag | detector is started only for `sweep` today |
| `rc_trigger_core.py` | none: `INACTIVE_STATES` (`:16`) is a deny-list, so new states count as flying | verify SD abort in every new state in SITL |
| `sweep_center_vio.yaml`, squares | none | competition values go into a new `competition_*.yaml` (wiki 13: never silently change MVP configs) |
| `check_mission.sh`, `select_mission.sh` | list the new mission, show intent status | |
| `packages/synapse-drone-claude-code` | re-point to real services or delete tools that fly the drone (`drone_takeoff`, `drone_navigate`, `drone_pick_up`, `drone_center_and_hover` contradict README rule 4); `drone_abort` claims RTL but the real abort lands (`tools.ts:491` vs `mission_core.py:267`); `safety.ts:18` ceiling 10 m vs `max_alt` 4 m; typo `SetKeeput` (`tools.ts:570`) | §4 WP4.3 |
| Wiki | 04, 06, 07, 12, 13, checklist, changelog per PR | team rule |

---

## 3. Options analysis for the open decisions

All figures marked "est." are my estimates for planning, **not measurements**; each one needs a bench number on the Orin
(`tegrastats`, `jtop`) before it is relied on. Measured numbers from the repo are cited.

### 3.1 NFC reader IC (R-19 to R-32)

| Option | Tech coverage vs §2.9.2 | Host / stack | For | Against |
|---|---|---|---|---|
| **NXP PN7160** (NCI controller) | A, B, V; T2/T4/T5 (NFC Forum controller) | I²C/SPI to Linux via NXP's NCI stack (libnfc-nci / linux_libnfc-nci) or to an MCU | Discovery loop and tag-type handling in firmware; least protocol code to write | Linux driver build on JetPack 7 / kernel unknown: TODO(verify); NCI is a black box for "characterize" |
| **NXP PN5180** (front end) | A, B, V; all tag types, high RF power | SPI, register level; community libraries are mostly 14443-A/15693 on Arduino/ESP32 | Best read range; fully under our control | We write the 14443-4/B and T4 APDU layers ourselves: largest firmware effort; NFC-B support is the weak spot in open code |
| **ST ST25R200** (front end) + RFAL | A, B, V; T2/T4/T5 (ST lists Forum T2/T4/T5) | SPI to STM32 with ST's RFAL + NDEF library; STEVAL-25R200SA kit has an STM32G0, antennas and tags | Vendor stack covers every required tech and NDEF; kit includes tuning hardware for the "characterize" deliverable | MCU firmware in C; newer part, less community help |
| PN7220 | per §2.9.4 "current high-performance controller" | NCI | Successor to PN7160 | Less documentation found in the repo/rules; TODO(verify) |

**Recommendation:** ST25R200 + RFAL on a small MCU (start with the STEVAL-25R200SA kit), packaged as an "NFC/claw module"
that talks JSON lines over USB serial to `nfc_node`. Reasons: vendor stack already covers A/B/V + NDEF (lowest risk on the
NFC-B Type 4 requirement); RF timing stays off Linux; the read indicator (R-26) lives on the module so it works even if the
Orin is busy; one MCU can multiplex several antennas (claw walls + top for C3) and also drive the claw servo (§3.4). Fallback:
PN7160 on the same MCU footprint if the ST part is unobtainable. Decide by **end of December** because the antenna and claw
mechanics depend on it. Read range with the die between claw walls: TODO(verify) on the bench (typically a few cm for small
tags; this sets `read_alt` and whether the drone must physically close the claw to read).

### 3.2 On-device STT and LLM on the Orin Nano 8 GB

Measured load today (wiki 04/08): cuVSLAM ~29-30 Hz, YOLO `dice_v3` on GPU 36-41 ms/frame capped at 10 Hz, **GPU 90-94 % busy**;
cuVSLAM dropped 29.9 → 29.0 Hz when YOLO started. So the GPU is already the bottleneck; memory has not been measured.

Memory budget (8 GB shared CPU/GPU, all est., TODO(verify) with `tegrastats` during a SITL+camera run):

| Consumer | est. RAM | Note |
|---|---|---|
| Ubuntu 24.04 headless + systemd services | 1.0-1.5 GB | |
| ROS 2 + MAVROS + bridge + fc_status + mission + recorder | 0.5-0.8 GB | |
| realsense2_camera + cuVSLAM (Docker) | 1.0-1.8 GB | |
| die_detector (PyTorch CUDA + Ultralytics) | 1.5-2.5 GB | PyTorch's CUDA context is the heavy part; TensorRT engine est. 0.3-0.6 GB |
| **Subtotal today** | **4.0-6.6 GB** | leaves 1.4-4.0 GB |
| LLM 1-1.5 B params, 4-bit GGUF (e.g. Qwen2.5-1.5B-Instruct, Llama-3.2-1B-Instruct) | 0.8-1.3 GB | short prompts, ctx ≤ 2k |
| LLM 3 B params, 4-bit | 1.8-2.4 GB | likely does not fit next to PyTorch YOLO |
| whisper.cpp tiny.en / base.en | 0.1-0.3 GB | small.en ~0.6-1 GB |

Options:

| Option | For | Against |
|---|---|---|
| A. LLM + STT on the Orin **CPU** (llama.cpp, whisper.cpp), GPU left to cuVSLAM/YOLO | Satisfies "LLM at the edge" on the vehicle without question; no GPU contention with VIO | Slow: est. 5-15 tok/s for 1-1.5 B on the 6 A78AE cores → a ~60-token JSON in est. 4-12 s; CPU load may disturb the 10 Hz mission tick / MAVROS: TODO(verify) |
| B. LLM on the Orin **GPU** | est. 2-5× faster | Steals GPU from cuVSLAM (VIO is the flight-critical sensor) exactly when a replan happens; risk of VIO gaps |
| C. LLM + STT on the **base-station laptop**, offline | Fast, no load on the Orin; laptop is part of the AVS | Whether that is "edge" per §2.2 / App. A: TODO(verify); comms link becomes a dependency for replans |
| D. Free GPU first: YOLO → TensorRT (or onto Akida, §3.3) | Frees GPU time and ~1 GB, helps every other option | Engineering work; re-validate detection accuracy |

**Recommendation:** A + D. Run a 1-1.5 B instruct model with grammar-constrained JSON on the Orin CPU at lowered priority
(`nice`), the rules parser in parallel as cross-check/fallback (§2.4), and whisper.cpp `base.en` on push-to-talk only. In
parallel convert YOLO to TensorRT. Ask the mentor early whether option C is legal; if yes it becomes the fallback when the
Orin is too loaded. Acceptance test: intent → accepted in ≤ 5 s (est. target, TODO set with the team) while cuVSLAM stays
≥ 25 Hz and the mission tick stays 10 Hz.

### 3.3 BrainChip Akida: host and task (R-34, score ×2)

| Option | For | Against |
|---|---|---|
| Akida M.2 / PCIe card in the Orin Nano dev kit's M.2 Key M slot | No extra computer; low latency to the cameras | Driver build for JetPack 7 / Ubuntu 24.04 kernel unknown: TODO(verify) with BrainChip (Discord, App. E); M.2 slot may be taken by the NVMe |
| Raspberry Pi + Akida eval kit (the kit the rules link, §3.2) as a co-processor over Ethernet/USB | Vendor-supported stack; rules point to it | Extra weight, power, wiring, a second computer to boot and monitor; image transport latency |
| Akida on a separate small host with its own camera | Fully decoupled | Duplicate camera; most weight |

Candidate tasks:

| Task | For | Against |
|---|---|---|
| **Die colour classification on detector crops** (confirm step before NFC) | Small CNN, matches Akida's examples (vision edge learning, §3.2 links); sits on the scoring path (gate for the −10 rule); a failure degrades safely (CONFIRM just refuses) | Not a big compute offload |
| Full die detector (Akida YOLO, the VOC YOLO example linked in §3.2) replacing PyTorch YOLO | Frees the Orin GPU (helps §3.2) | Accuracy on black die/dark floor must be re-proven; higher risk on the main perception path |
| Obstacle / start-zone tape classifier | — | Less natural fit |
| Keyword spotting ("abort", colour words) for voice | Akida has audio KWS examples (TODO(verify)) | Voice is optional ("or text") |

**Recommendation:** Akida host decided by what the mentor can deliver **this month**; if the M.2 driver is not confirmed by
mid-January, use the RPi eval kit. Task: start with **colour classification of die crops** as the CONFIRM voter (low risk,
clearly in the loop), and keep the full Akida detector as a stretch goal. Keep the inference backend swappable (wiki 13 §6).
What judges accept as "integrating": TODO(verify) with mentor; plan to show it live in the logs (Akida votes in the
Appendix-B log next to every NFC gate decision).

### 3.4 Claw control path (R-33)

| Option | For | Against |
|---|---|---|
| Cube AUX servo via `MAV_CMD_DO_SET_SERVO` through FcCommander | Uses existing link; logged in `.BIN` | Extends the Jetson's command scope (team rule: say so in the PR); needs SERVOx_FUNCTION set by a human; plain PWM has **no torque limit and no feedback** |
| Orin GPIO/PWM (or I²C PWM board) | Direct | Same lack of feedback; Orin pin access from containers/udev; another Linux-timing dependency |
| **Smart serial-bus servo (torque limit + position/load readback) on the NFC MCU** | Torque limit protects the foam die (R-33 "unharmed"); load/position readback = grasp verification; one module for NFC + claw + indicator | Needs mech team to accept the servo; MCU firmware |

**Recommendation:** smart serial servo on the NFC/claw MCU; mission sees it as `Cmd('claw', ...)` through
`PeripheralCommander`. Leave FcCommander's scope unchanged. Grasp verification = servo position stops short of "closed" +
load above threshold, cross-checked by the die vanishing from the downward camera's centre (it is under the claw).
Squeeze-force value: TODO(verify) with a die on the bench.
**Flagged design risk (needs the mech team now):** to read and grasp, a 15" quad must hover at very low height over a 400 g
foam die; the downwash may push the die away. Measure on the bench/tether before committing the grasp design.

### 3.5 Leader ↔ drone comms link

| Option | For | Against |
|---|---|---|
| RFD900x (MAVLink, already fitted) carrying intent text (e.g. MAVLink STATUSTEXT/tunnel through the Cube to MAVROS) | No new radio; already in spectrum plan | Low bandwidth (no voice audio); text has to cross the Cube's routing; competes with telemetry; custom message plumbing |
| **Dedicated Wi-Fi (team AP or laptop hotspot, 5 GHz) between laptop and Orin** | Carries text, audio, the NFC display page; simplest code (WebSocket); no Cube involvement | One more RF emitter (spectrum plan, venue congestion); not a beacon (comms, R-41) but needs a plan for interference (§3.3.4) |
| ROS 2 DDS directly over Wi-Fi to the laptop | No custom server | DDS discovery over Wi-Fi is fragile; laptop needs ROS |

**Recommendation:** Wi-Fi + a WebSocket `leader_link` node for leader text/voice and the display; RFD900x stays for
MAVLink and Mission Planner (velocity display, R-38). On Wi-Fi loss the drone keeps executing the last accepted intent (a lost
comms link is not a flight-safety event; RC and SD remain the safety path). Put both links in the 2027-01-31 spectrum plan.

### 3.6 Kill switch (R-36, R-37)

| Option | For | Against |
|---|---|---|
| SF ch5 disarm | Already exists | Drops the drone from height; fails "safely stops and lands" |
| SD ch6 abort | Already exists | Goes through Orin software: if the Orin hangs, nothing happens. Not a kill switch |
| **Flight-mode switch to LAND (FLTMODE4 = LAND on ch9, already configured)**, or a dedicated switch with an RC "Land" aux option set by humans | Cube-native, independent of the Orin; overrides GUIDED; the mission sees a mode it did not ask for and goes to PILOT (`mission_core.py:252`) | LAND time from 3 m must be measured ≤ 10 s; one switch then serves both takeover and kill: brief crews |

**Recommendation:** declare a Cube-native LAND switch as the competition kill switch, keep SF disarm as last resort, and run
the §5.2 Test 2 (straight autonomous flight, flip, land ≤ 10 s, velocity displayed) in SITL then on the drone in January. This
is cheap and closes R-36/R-37/R-38 early.

### 3.7 Obstacle avoidance approach (R-10, R-11)

**Recommendation (to confirm with mentor, TODO(verify)):** cruise above obstacle height (obstacle heights unknown; boxes,
cones, buckets are usually well under 1.5 m, TODO(verify) at the venue), so horizontal avoidance reduces to (a) the
geofence + keep-outs and (b) a **descent column check** before any descent below cruise altitude (DESCEND, ZONE_ALIGN/LAND)
using D435i depth and the downward camera. That needs far less code than a 3-D planner. Open technical question: the D435i's
IR emitter is off for VIO (wiki 03); passive stereo depth on cardboard may still be usable, and the RealSense can alternate
emitter on/off frames: TODO(verify) whether cuVSLAM tolerates that. If the rules are read as requiring lateral avoidance by a
UAV, a 2-D occupancy grid from depth + A* in the field frame is the next step (phase 3, size L).

---

## 4. Phased roadmap (dependency-ordered work packages)

Assumes an April 2027 competition (semester template, §4.1.1; actual regional date TODO(verify), §4.1.3). Sizes: S ≈ ≤ 1
person-week, M ≈ 2-3, L ≈ 4-6, XL > 6 (est.). Test ladder per team process (wiki 10): **U** unit (pytest, `FakeCopter`) → **S**
SITL (domain 42) → **B** props-off bench → **F** flight. Every WP is its own PR with its wiki update.

### Phase 0: decisions, deadlines, cheap points (now → 2027-01-10)

| WP | What | Files touched | Tests | Depends | Risk | Size |
|---|---|---|---|---|---|---|
| 0.1 | Fly MVP 2 (already planned in wiki 12): props-off die check, hover-over-die, small sweep, full | none (configs exist) | B, F | — | M (first flight with the Arducam/YOLO) | M |
| 0.2 | Kill-switch decision + §5.2 Test 2 (LAND ≤ 10 s, velocity shown in Mission Planner) | wiki 07, checklist; maybe RC aux option (humans, Mission Planner) | S (mode switch to LAND in SITL), B, F | — | L | S |
| 0.3 | Procurement: Akida (via mentor), ST25R200 kit (+ PN7160 fallback), smart servo, LED/buzzer, Wi-Fi AP | — | — | — | **H (lead times)** | S |
| 0.4 | Requirements Matrix + Test Documentation skeleton from §1 of this doc (10 % of score) | new doc (team's choice of place) | — | — | L | S |
| 0.5 | Spectrum plan to mentor **by 2027-01-31** (RFD900x, RC, Wi-Fi, NFC) | doc | — | 0.3 (Wi-Fi choice) | M (hard date) | S |
| 0.6 | Measure Orin memory/CPU/GPU headroom with camera + cuVSLAM + YOLO; try YOLO → TensorRT | `die_detector.py` (backend option), wiki 04 | B | — | M | M |
| 0.7 | Mentor questions: edge = laptop?; Akida "integration" criteria; over-flight as avoidance; wrong-colour read definition; clock start; "remain undetected" | wiki 13 ⚠️ items | — | — | resolves several H risks | S |

### Phase 1: foundations (Jan)

| WP | What | Files touched | Tests | Depends | Risk | Size |
|---|---|---|---|---|---|---|
| 1.1 | `uav_msgs` package: `Intent`, `SetIntent.srv`, `DieArray`, `NfcRead`, `ColorVote` | `ros2_ws/src/uav_msgs/` (new) | colcon build | — | L | S |
| 1.2 | Field frame + rectangular geofence + keep-outs + low-alt override | `uav_gnc/limits.py`, `uav_gnc/field.py` (new), `fc_commander.py`, `test_limits.py`, new `test_field.py` | U (corner cases, every start corner/orientation), S (fly at the fence, confirm clamp) | — | M | M |
| 1.3 | Detector publishes all dice; mission selects target; `fake_die` with several colours | `die_detector.py`, `fake_die.py`, `mission.launch.py`, `mission_node.py`, `test_die_geometry.py` | U, S (MVP 2 still passes), B | 1.1 | L | S-M |
| 1.4 | Appendix-B logger (vehicle ID param, start/end, discovery, all leader comms, NFC, transitions), JSONL with monotonic + wall time; time sync from laptop (chrony over the Wi-Fi) or log both clocks | `uav_mission/mission_log.py` (new), `start_mission.sh` | U (record format), S, B | 1.1 | M (no RTC) | S |
| 1.5 | Leader link + UI: text box, ack/clarify, NFC report display (message, tech, t+s), velocity | `uav_mission/leader_link.py` (new) + static page; launch | U (message framing), B over the real Wi-Fi | 0.3 | M | M |
| 1.6 | Intent: `intent_core.py` (validator + rules parser) first, then LLM wrapper (llama.cpp, grammar JSON) | `uav_mission/intent_core.py`, `intent_parser.py` (new), `test_intent_core.py` with **every rules-example phrase from §2.2** + off-palette colours + garbage | U, then B latency under load (with 0.6) | 1.1, 0.6 | M | M |

### Phase 2: competition mission core (Feb)

| WP | What | Files touched | Tests | Depends | Risk | Size |
|---|---|---|---|---|---|---|
| 2.1 | `competition` profile: intent-gated start, field-frame SEARCH (hints first, keep-outs skipped), APPROACH, CONFIRM, DESCEND, NFC_READ gate, RETURN, time budget, replan in any state | `mission_core.py`, `mission_node.py` (PeripheralCommander), `config/competition_c1.yaml` (+ c2/c3), `test_mission_core.py` | U: one test per §2.5 transition, incl. target change in each state, gate never open on non-confirmed die, SD abort / PILOT / FAILSAFE in every new state. S: C1, then C3 with mid-run change (fake dice + fake NFC) | 1.2, 1.3, 1.6 | **H** (largest change to flight code) | L |
| 2.2 | NFC module: MCU firmware (poll on enable, tech ID, NDEF read, UID debounce, LED/buzzer), `nfc_core.py` (NDEF/Text/URI parse, corrupt-input handling), `nfc_node.py` | firmware (new dir), `uav_mission/nfc_core.py`, `nfc_node.py`, `test_nfc_core.py` (fuzzed/corrupt NDEF, UTF-8/UTF-16 flag, empty, multi-record) | U, B: read every tag type (T2, T4-A, **T4-B**, T5) at measured range; characterization report | 0.3 | H (hardware + NFC-B) | L |
| 2.3 | Start-zone detector + ZONE_ALIGN + LAND, tape vs blue die by shape | `uav_mission/zone_detector.py` (new), `mission_core.py`, tests with recorded images | U, S (fake zone), B (tape on floor), F (measure ground-truth landing error vs footprint) | 2.1 | H (R-12 decides every challenge) | M |
| 2.4 | Akida colour voter (host per §3.3), feeding CONFIRM | `uav_mission/akida_color.py` (new), model pipeline (MetaTF) | U (vote logic), B (accuracy per colour incl. black on dark floor) | 0.3, 1.3 | H (hardware availability) | M-L |

### Phase 3: retrieval, obstacles, bonus (Mar)

| WP | What | Files touched | Tests | Depends | Risk | Size |
|---|---|---|---|---|---|---|
| 3.1 | Claw: GRASP / verify / RELEASE states, torque-limited servo on MCU, hover-throttle change with payload | `mission_core.py`, firmware, `nfc_node.py`, tests | U, S (fake claw), B (die unharmed, force), F (tethered/low first) | 2.1, 2.2, mech | H (downwash, CG) | L |
| 3.2 | Obstacle monitor: descent-column check (+ lateral planner only if required by 0.7) | `uav_mission/obstacle_monitor.py` (new), `mission_core.py` | U, B (boxes/cones/buckets), F | 0.7, 2.1 | M (L if lateral planner) | M (L) |
| 3.3 | C3 multi-tag: top-face reader, NFC_READ extra time | firmware, `mission_core.py` | U, B | 2.2 | M | M |
| 3.4 | Reconcile or delete `synapse-drone-claude-code` (start/abort/state/send-intent-text/snapshot only) | `packages/synapse-drone-claude-code/src/*.ts` | typecheck, manual | 1.5 | L | S |

### Phase 4: integration and rehearsal (late Mar → competition)

| WP | What | Tests | Size |
|---|---|---|---|
| 4.1 | Mock 13.7 m field with start-zone tape, 4 dice with real tags, obstacles; full C1/C2/C3 runs with a judge script of intents incl. off-palette colours | F, logged in wiki 08 | L |
| 4.2 | Qual Test video as early as possible (15 % + early-bird bonus) | per Qual doc (TODO) | M |
| 4.3 | Competition-day config drill: field size, start corner, north, time limit changed in < 5 min (§5 "code in a way that can be changed quickly") | B | S |

Critical path (est.): 0.3 procurement → 2.2 NFC module → 2.1 mission integration → 2.3 zone landing → 4.1 rehearsals.
Akida (0.3 → 2.4) is a parallel critical path because it doubles the score.

---

## 5. Top 10 schedule and technical risks

| # | Risk | Kind | Likelihood / impact | Mitigation |
|---|---|---|---|---|
| 1 | **Akida not integrated in time** (hardware via mentor, driver on JetPack 7 unknown) → score not doubled | schedule | M / **very H** (×2 on everything) | Order now (0.3); RPi eval-kit fallback by mid-Jan; pick a low-risk task (colour voter); confirm acceptance criteria with mentor |
| 2 | **NFC reader not working on all required techs** (esp. Type 4 over NFC-B, Type 5) or read range too short for the claw geometry | technical | M / H (NFC read is the core objective of every challenge) | Vendor stack (ST25R200 + RFAL); bench characterization early; read range drives `read_alt` and claw design |
| 3 | **Landing fully inside 1.524 m zone** fails: VIO drift over a 13.7 m field + footprint of a 15" quad with guards leaves little margin; blue die confused with blue tape | technical | M-H / H (no full credit without it, §3.4) | Field-frame RETURN + tape-based ZONE_ALIGN; measure ground truth early; know the exact airframe span (TODO) |
| 4 | **Wrong-colour NFC reads** (−10 each) from reads while passing over other dice or after a target change | technical | M / M | RF field off unless gated (§2.5); Akida + YOLO agreement; exclusion radius; intent seq check |
| 5 | **Orin compute/memory saturated**: GPU already 90-94 % busy; adding LLM/STT/zone/obstacle nodes starves cuVSLAM → VIO failsafe mid-run | technical | M-H / H | Measure (0.6); YOLO → TensorRT or Akida; LLM on CPU at low priority; acceptance: cuVSLAM ≥ 25 Hz during a replan |
| 6 | **Downwash vs foam die** at read/grasp height (400 g die under 15" props) pushes the die away or prevents the grasp; payload shifts hover/CG | technical | M / M (bonus + possibly NFC) | Tethered/bench test with a die before designing the claw; NFC readers that work at a safe height if possible |
| 7 | **Rules interpretation**: edge = laptop?, over-flight = avoidance?, what counts as a wrong-colour read, when the clock starts, "remain undetected"; plus Qual Test and region attachment still unreleased | schedule | H / M-H | Ask mentor now (0.7); keep these as config switches, not code paths |
| 8 | **Large mission_core change breaks flight-proven behaviour** (new states missing from `ALLOWED_MODES`/`GUIDED_FLIGHT`, failsafes skipped) | technical | M / H (safety) | New profile only; table-driven tests that every new state honours SD abort, PILOT, FAILSAFE, battery, time; SITL each state; props-off bench |
| 9 | **Kill switch fails the §5.2 test** (SD abort depends on the Orin; SF disarm drops the drone) | technical | L-M / H (safety, pass/fail) | Cube-native LAND switch, timed test in January (0.2) |
| 10 | **Team bandwidth / lead times**: NFC hardware, claw mechanics, Akida, LLM, logging, docs (matrix, test docs, spectrum plan, qual video) all land in Feb-Mar; parameters reverted silently twice already | schedule | H / H | Strict priority: (1) C1 NFC read + return to zone + Akida, (2) C3 replan, (3) obstacles C2, (4) retrieval bonus, (5) multi-tag; daily `check_cube_params.py`; cut the grasp first if late (it is a bonus) |

Priority logic behind #10 (from §7 weights, est. with BrainChip ×2): C3 is 35 % and needs replan + NFC + return; each
retrieval bonus is +15 (×2); a single beacon or wrong read costs 10. A reliable NFC read + correct return in all three
challenges is worth far more than the grasp bonus.

---

## Summary of the biggest gaps found in code (for quick reference)

- No intent/target input in the mission (`mission_core.py:130-150`); target colour fixed at launch (`die_detector.py:81`).
- Safety box is a circle around takeoff (`limits.py:15-29`), not the field; `min_alt` 0.5 m (`limits.py:26,54`) blocks NFC/grasp descent.
- Return = RTL to the arming point (`mission_core.py:422-426`), no tape alignment; ground-truth accuracy unknown.
- SD abort runs through Orin software (`rc_trigger_core.py:69-71`), so it cannot be the kill switch.
- Adding states without updating `ALLOWED_MODES` (`mission_core.py:55-56`) raises `KeyError` at `:252`.
- `synapse-drone-claude-code` calls non-existent `/drone/*` services with non-existent `uav_msgs` types, includes tools that
  fly the drone (contradicts README rule 4), and its `drone_abort` text says RTL while the real abort lands.
