# 07 Process, tests and repo hygiene audit

Audit date: 2026-12-12. Repo: the repo root, branch `minjae/experiment`
(HEAD `e54b1a4` = `main` after PR #20, plus uncommitted wiki/CLAUDE.md/AGENTS.md edits for the competition page).
Read-only audit: nothing in the repo was changed.

## Summary

- **Drone unit tests are healthy.** 98 pytest tests across `uav_gnc` (13), `uav_mission` (65) and `uav_vio` (20)
  all pass in 0.8 s without ROS. **But** they only pass once `pyyaml` is installed. With just pytest, numpy and
  scipy, 4 fail with `ModuleNotFoundError: yaml`. No `package.xml` declares that dependency.
- **The tests cover the pure-Python core well** (mission state machine, guidance, limits, VIO bridge gating,
  FC status, RC trigger, die geometry). **They cover nothing that talks to the Cube or to ROS**: `FcCommander`,
  all node wrappers, `die_detector`, `vio_mavros_bridge`, `die_tracking/`, the drone MCP TS package, shell
  checks and launch files.
- **There is no CI.** There is no `.github/` directory, so tests only run when someone remembers to run them.
- **SITL works and is well written up, but only on one machine.** It assumes the Orin's prebuilt `~/ardupilot`
  and `~/mav_venv`, has no build or pin instructions and no scripted pass/fail, and you judge each run by eye.
- **Doc drift is small but real.** The wiki is unusually good. The drift: the test count (79 vs 98), the repo
  URL, the branch model, changelog dates, a stale status row and a stale "Last updated", the wiki-check command
  not filtering on base `main`, and open PR #18 holding wiki updates (and a clashing "page 13") for 3 weeks.
- **Worst hygiene issue: 1,193 colcon build files are tracked at the repo root** (`build/`, `install/`, `log/`)
  for stale upstream `agenticros_*` packages. Next: about 21 MB of `.pt` weights (one byte-identical duplicate)
  and a `.deb` inside a TS package. No real secrets were found.
- **The process is strong for a student team:** a clear test → SITL → bench → fly loop, a wiki kept with each
  PR, pure-core / thin-wrapper design, dated flight logs, and explicit rules for agents. The main weakness is a
  bus factor of about 1: roughly 75 % of drone commits come from one shared `uav` account.

## Test inventory and results

### Test files (drone)

| Test file | Tests | Imports (source under test) |
|---|---|---|
| `ros2_ws/src/uav_gnc/test/test_guidance.py` | 7 | `uav_gnc.guidance`: `Pid`, `PidGains`, `PathFollower`, `CenterController`, `sweep_path` |
| `ros2_ws/src/uav_gnc/test/test_limits.py` | 6 | `uav_gnc.limits`: `Limits`, `clamp_hold`, `clamp_velocity` |
| `ros2_ws/src/uav_mission/test/test_mission_core.py` | 42 functions (most of the 65 collected, with parametrisation) | `uav_mission.mission_core` (`Mission`, `Params`, `Inputs`, `CommandGate`, states) and `uav_gnc.guidance`/`limits`, using a `FakeCopter` stand-in. Loads every mission YAML in `config/` |
| `ros2_ws/src/uav_mission/test/test_die_geometry.py` | 11 | `uav_mission.die_geometry`: `focal_px`, `height_from_die`, `image_to_body`, `pixel_to_offset`, `roll_pitch_from_quat` |
| `ros2_ws/src/uav_mission/test/test_rc_trigger_core.py` | 9 | `uav_mission.rc_trigger_core`: `RcTrigger`, `TriggerParams` |
| `ros2_ws/src/uav_vio/test/test_vio_bridge_core.py` | 10 | `uav_vio.vio_bridge_core`: `Bridge`, `GateParams`, `Sample`, `mount_transform`, `inv`, `se3`, `rotation_aligning` |
| `ros2_ws/src/uav_vio/test/test_fc_status_core.py` | 10 | `uav_vio.fc_status_core`: `FcStatus`, `aux_switch_position`, `source_set_from_rc`, `source_set_from_statustext`, `effective_source_set` |

Collected: uav_gnc 13, uav_mission 65, uav_vio 20 = **98**.

The following have **no tests**: `die_tracking/` (none), `packages/object-detection` (Python `detect.py`,
`train.py`, `prepare_dataset.py`, `export_roboflow.py` and TS `src/detector.ts`, `find-object.ts`: none), and
`packages/synapse-drone-claude-code` (TS: none, and the package has no `test` script).

### Run

Environment: venv `/private/tmp/claude-501/s/233614819840/scratchpad/venv_proc`, Python 3.13.2. Each package
was put on the path with `PYTHONPATH=ros2_ws/src/uav_gnc:ros2_ws/src/uav_mission:ros2_ws/src/uav_vio`.
No colcon and no ROS were installed.

| Run | Installed | Result |
|---|---|---|
| 1 | pytest, numpy, scipy (what the package.xml files imply) | **94 passed, 4 failed** |
| 2 | + pyyaml | **98 passed, 0 failed** (0.78 s) |

Run 1 failures, all in `uav_mission/test/test_mission_core.py`, all with the same cause:

```
test_square_3m_vio_config_flies_whole_square_on_vio_and_lands_at_start
test_vio_hold_shorter_than_square_config_timeout_does_not_failsafe
test_square_10m_fast_config_flies_corner_by_corner_at_each_speed_step
test_sweep_center_vio_config_finds_die_hovers_then_rtl_home
  test_mission_core.py:478 in _load_cfg: import yaml
  E   ModuleNotFoundError: No module named 'yaml'
```

Cause: `uav_mission/package.xml` has no `python3-yaml` test or exec dependency. The suite passes on the Orin
only because ROS provides PyYAML. The drone TS package was not typechecked because there is no `node_modules`,
and installing it would write into the repo.

## Coverage gaps (source with no tests), ranked by risk

1. **`uav_gnc/uav_gnc/fc_commander.py`, the only code that commands the Cube: no tests at all.** `Limits`
   is tested, but the code that applies it is not: `do_hold`/`do_velocity` clamping, `do_takeoff`
   (`min(alt, max_alt)`; a NaN altitude would pass `min()` unclamped), the `do_speed` floor and cap,
   `do_ekf_source`, the origin-not-set guards, and `_call` retry/accept logic. The hold, velocity and speed math
   is pure and could be pulled into a tested core, like `mission_core`. The node imports rclpy and mavros_msgs,
   so a test needs either that split or stub modules.
2. **`uav_mission/uav_mission/die_detector.py` (282 lines): untested.** It covers detection → target
   message, colour selection, the `min_height` gate, staleness and status. Only `die_geometry` is tested. This is
   the base for competition die/colour logic and the NFC wrong-colour (-10) rules.
3. **`uav_mission/uav_mission/mission_node.py` (216 lines): untested.** It maps ROS → `Inputs` and
   `Cmd` → `FcCommander`, QoS, start/abort services. SITL covers it by hand only.
4. **`uav_vio/uav_vio/vio_mavros_bridge.py`: untested** (frame stamping, transitions). Its core,
   `vio_bridge_core`, is tested.
5. `rc_trigger_node.py`, `fc_status_node.py`, `fake_die.py`, `bridge_replay_check.py`: thin wrappers or tools
   with no tests.
6. `packages/synapse-drone-claude-code/src/safety.ts` (altitude/navigation validation) and `tools.ts`: no
   tests. `safety.ts:17` still carries `TODO: ICD N3 — confirm altitude ceiling with GNC ... (target: Nov 6)`.
7. `die_tracking/track_dice.py`, `modules/control.py`, `modules/sim.py`: no tests, and it has its own MAVLink
   control path (see Hygiene).
8. `systemd/*.sh` checks and `launch/*.py`: no tests (a `bash -n` / `shellcheck` pass in CI would cost almost
   nothing).
9. Mission YAMLs are tested; `uav_vio/config/vio_bridge.yaml` is not loaded by any test.

## CI recommendation (described only, not created)

There is currently no CI: no `.github/workflows`, no other CI config.

A minimal, worthwhile CI is one GitHub Actions workflow run on PRs into `main` and on pushes to `main`, on
`ubuntu-latest`, with no ROS:

1. **Drone unit tests:** set up Python 3.12, `pip install pytest numpy scipy pyyaml`, then
   `PYTHONPATH=ros2_ws/src/uav_gnc:ros2_ws/src/uav_mission:ros2_ws/src/uav_vio pytest ros2_ws/src/uav_*/test`.
   It takes about 1 minute. Also add `python3-yaml` to `uav_mission/package.xml` so the Orin and CI agree.
2. **Lint, cheap:** `ruff check ros2_ws/src/uav_*` (or `python -m compileall`) and `shellcheck` on
   `ros2_ws/src/uav_mission/systemd/*.sh` and `sitl/`.
3. **Hygiene guard:** fail if `git ls-files build install log` is non-empty or a file over 10 MB is added.
4. **Wiki-currency guard** (automates the CLAUDE.md rule): fail a PR into `main` unless it touches
   `wiki/11-changelog.md`, or its description contains "No wiki change".

Later, as separate jobs:

5. `colcon build --packages-select uav_gnc uav_mission uav_vio` plus `colcon test` in the `ros:jazzy`
   container. This catches entry-point and package.xml mistakes.
6. `pnpm install && pnpm --filter @uav-nd/drone-claude-code typecheck`.
7. A nightly or manual SITL smoke run in a container: ArduCopter at tag `Copter-4.6.3`, scripted `rc.py`
   start, assert the state sequence and the landing distance from `rec.py` output.

Don't run the upstream `pnpm test` (about 50 TS test files for ground-robot code) as a gate for drone PRs.

## SITL

**Tooling:** `ros2_ws/src/uav_mission/sitl/` holds `README.md`, `sitl_gps_denied.parm`, `rc.py` (a fake
transmitter over UDP 5501, state in a gitignored `rc_state.json`) and `rec.py` (CSV/log recorder). The wiki
page is `wiki/06-simulation.md`.

**What's good:**
- It flies the real stack: MAVROS + `mission_node` + the ch6 trigger.
- GPS-denied, with SITL vicon as external nav.
- It is isolated on `ROS_DOMAIN_ID=42`.
- The commands are exact, including the abort and pilot-takeover checks.
- Gotchas are documented (SR0 rates, IMU settle time, kill by PID).
- Results are recorded with numbers in both 06 and 08.
- MVP 2 adds `fake_die` with hide/reappear.

**Reproducibility gaps:**
- **Orin-only paths:** `~/ardupilot`, `~/mav_venv`, `~/Documents/uav-nd/agenticROS-Drone/...`.
  `sim_vehicle.py --no-rebuild` assumes a prebuilt binary. Nothing in the repo says how to clone or build
  ArduPilot, or pins it to `Copter-4.6.3`, and there is no Docker image.
- **The mission-file change is a manual `sed`** into `/tmp` (`require_vio: false`). There is no checked-in SITL
  variant and no launch argument.
- **Pass/fail is judged by eye** from `ros2 topic echo` and `rec.py` CSVs. There are no assertions and no
  script that runs the start/abort/takeover sequence end to end.
- It needs 3 or 4 terminals and timed manual steps ("wait ~30 s", "centre throttle once it climbs").
- `sitl/README.md` only describes the 3 m square. Sweep/center steps are only in `wiki/06`.
- It shares the Orin with the flight stack. The rule "never run SITL while armed" is enforced only by
  procedure.

**Verdict:** a teammate who has the Orin can reproduce a run in about 15 minutes. Anyone else, or CI, cannot
without first rebuilding the Orin's environment. The highest-leverage fix is one script (or
`sitl/run_sitl_test.sh`) that starts SITL, `rc.py`, the launch and `rec.py`, sends the RC sequence and asserts
the state sequence and landing error, plus a pinned ArduPilot build note.

## Doc drift list

| # | Where | Wiki says | Reality |
|---|---|---|---|
| 1 | `wiki/10-development-process.md` §Tests | "79 tests as of 2026-11-22" | 98 tests (13 + 65 + 20) |
| 2 | `wiki/10` §Tests | Run tests after `source /opt/ros/jazzy/setup.bash && source install/setup.bash` ("uav_mission tests import uav_gnc") | Works without ROS using `PYTHONPATH`, but needs PyYAML, which no package declares |
| 3 | `wiki/10` §Branches, `wiki/02` §Branches | Features go on `mvp-mission` and are PR'd to `main` | MVP 2 went on `mvp-2-sweep-and-center` and `mvp-2-arducam-bench` (#19, #20). `origin/mvp-mission` is 7 behind / 3 ahead of `main`, and its PR #18 has been open since 2026-11-23 |
| 4 | `wiki/02-repo-map.md` | Repo `github.com/UAV-ND/agenticROS-Drone` | `gh` resolves `UAV-ND/RTX-AVC-agenticROS-Drone` (renamed). Hard-coded checkout path `~/Documents/uav-nd/agenticROS-Drone` in `sweep_center_vio.yaml:77`, `die_detector.py:37` (`DEFAULT_WEIGHTS`) and the SITL README breaks on a fresh clone under the new name |
| 5 | `wiki/README.md` status table | MVP 2: "detector not yet run on the Arducam" | #20 (merged 2026-12-04) bench-ran YOLO on the Arducam (no die in view). The row should say "bench-run, no real die yet" |
| 6 | `wiki/README.md` | "Last updated 2026-11-22", "Where things stand (2026-11-22)" | Content changed on 2026-12-03/04 (#19, #20) |
| 7 | `wiki/11-changelog.md` | #19 and #20 dated 2026-12-03 ("merge dates in UTC") | Merged 2026-12-04T04:43Z and 05:15Z |
| 8 | `wiki/11-changelog.md` 2026-11-19 | "drone-height die tracking in `die_tracking/` [#6, #8]" | #8 merged into `dice-tracking-sim`, not `main` (as did #15, its revert). Only #6 reached `main`. `wiki/12` states this correctly, so 11 and 12 disagree |
| 9 | CLAUDE.md, `wiki/10` wiki-check command | `gh pr list --state merged ...` compared with the changelog | The command doesn't filter `--base main`, so PRs merged into other branches (#8, #15) appear as "merged" and look like false positives |
| 10 | Open PR #18 (`mvp-mission`) | — | Holds unmerged wiki updates (fast-mission bench test passed, a `check_mission.sh` fix, flight-log row) and adds `wiki/13-fast-mission-testing.md`. That clashes with the local, uncommitted `wiki/13-competition.md` (both are "page 13"). `main`'s flight log lacks the fast-mission bench result |
| 11 | Local uncommitted changelog line | "[#TBD]" | Expected before the PR is opened, but it means the competition page isn't on `main` yet, and CLAUDE.md already imports it with `@wiki/13-competition.md` |
| 12 | `wiki/flight-day-checklist.md` | Covers the 3 m and 10 m squares only; "Not part of today: CV / die detection" | The next step in 12 is a props-off MVP 2 test with a real die. There is no checklist part for `sweep_center_vio` / `die_detector` |
| 13 | `wiki/02` drone MCP row, README rule 4 | Agents only start/abort missions and read status (noted in 12 as "not wired yet") | Confirmed: `packages/synapse-drone-claude-code/src/tools.ts` publishes to `/drone/takeoff`, `/drone/navigate`, `/drone/search`, ..., `/drone/status`. **No node in `ros2_ws` subscribes to any `/drone/*` topic**; nodes use `/uav/mission/start|abort|state` and `/uav/die/*`. Accurately flagged as an open item, but the tool set itself contradicts rule 4 |
| 14 | `wiki/02` die_tracking row | "the mission uses only its model `models/dice_v3.pt`" | True: the mission loads weights from `die_tracking/models/dice_v3.pt`, not from `packages/object-detection/models/`, which holds the same file (same git blob) |
| 15 | Root `CLAUDE.md` / `AGENTS.md` | Upstream ground-robot instructions (9 tools, `/cmd_vel`, namespace) | Known and flagged in 12. They also disagree with each other: `AGENTS.md` hard-codes robot namespace `3946b404-...`, `CLAUDE.md` says none |

Values checked that **match**:
- `Limits` fields `max_alt`/`max_radius`/`max_speed`/`max_vz` (README rule 3).
- `sweep_center_vio.yaml`: 7 × 7 m area (flight area inset to ±2.5 m), `center_hover_s: 30`, `vio_timeout_s: 1.5`,
  `max_radius: 7.0`.
- Bridge jump gate `max_speed: 7.0` (changelog #13).
- ROS domain 42.
- Every file the checklist references exists (`check_*.sh`, `select_mission.sh`, `install_services.sh`,
  `check_cube_params.py`, `cube_gps_denied.parm`).
- Every mission YAML listed in `wiki/02` exists.

## Hygiene findings (ranked)

1. **1,193 colcon build artifacts tracked at the repo root:** `build/` 822, `install/` 368, `log/` 3. They are
   for the pre-rename upstream `agenticros_msgs`, `agenticros_bringup` and `agenticros_explore` packages:
   compiled `.so` and `.o` files, CMake caches, Makefiles. That is 1,193 of 1,928 tracked files (62 %).
   `.gitignore` only covers `ros2_ws/build|install|log`, not the root. Fix: `git rm -r --cached build install log`
   and add `/build/`, `/install/`, `/log/` to `.gitignore`.
2. **Environment dumps in git:** `build/*/colcon_command_prefix_*.sh.env` (3 files) capture an upstream
   developer's full shell environment (USER, HOME, paths). No key/token/secret/password variable names were
   found (only names were checked), but environment dumps are a standing leak risk. They go away with fix 1.
3. **Model weights in git:** about 21 MB of a 24 MB pack:
   - `packages/object-detection/models/dice_v1.pt`, `dice_v2.pt`, `dice_v3.pt`
   - `die_tracking/models/dice_v3.pt`, byte-identical to the package copy (blob `714b8d6`)

   Keep one copy, point `die_detector` at it, and consider Git LFS or release assets before more versions
   accumulate.
4. **`packages/object-detection/cuda-keyring_1.1-1_all.deb`:** an NVIDIA apt keyring package committed inside
   a TS/Python package. It belongs in a setup script that downloads it.
5. **Duplicate or contradicting drone code:**
   - `die_tracking/track_dice.py` + `modules/control.py`: a standalone mission with its own pymavlink control
     (`arm_and_takeoff`, velocity commands). This **bypasses `uav_gnc.FcCommander`/`Limits`, against README
     rule 3**.
   - `die_tracking/modules/sim.py` duplicates the test `FakeCopter`; `control.py` duplicates
     `guidance.CenterController`.
   - The mission already reimplements the useful parts (`die_detector`, `die_geometry`).

   Recommendation: archive or delete `die_tracking/` once the model path moves, or label it "standalone
   bench tool, never on the drone".
6. **Drone MCP package disconnected** (`packages/synapse-drone-claude-code`): it publishes to `/drone/*`
   topics nobody subscribes to, and offers `drone_takeoff`/`drone_navigate`, which rule 4 forbids. It is dead
   code until it is remapped to `/uav/mission/*`.
7. **`.gitignore` gaps:**
   - Root build dirs (above).
   - `.roboflow_key` is ignored only in `packages/object-detection/.gitignore`, not at the root or in
     `die_tracking/`, though README rule 8 promises it is git-ignored everywhere.
   - No root ignore for `*.pt` / `runs/` / `*.bag` / `*.db3` / `*.mcap`, which a teammate could commit by
     accident from another folder.
8. **Stray root files:** `test.txt` (56 bytes; touched by teammate commits, including the #15 revert),
   `HEARTBEAT.md` and `SOUL.md` (upstream OpenClaw robot persona), and the `synapse` launcher script (upstream
   CLI).
9. **Upstream ground-robot code the drone does not use:** about 611 tracked files.
   - `packages/core`, `synapse-cli`, `synapse-openclaw`, `synapse-robot`, `synapse-claude-code`,
     `synapse-gemini`, `synapse-desktop`, `robot-eyes`.
   - `ros2_ws/src/synapse_*`: sim, bringup, follow_me, explore, msgs, agent, discovery, arm_moveit_config.
   - `docs/` (3.9 MB, mostly images), `examples/`, `docker/`.

   The drone needs only `@corebrum/core` + `ros-camera` (for the drone MCP package), if that package is kept.
   Drone-owned code is about 129 files. Recommendation: keep upstream for credit and merges, but list
   "ignore these" paths in `wiki/02`, or move upstream into `upstream/`, so agents don't load them.
10. **`AGENTS.md` vs `CLAUDE.md`:** about 270 vs 284 lines of near-duplicate upstream text that diverges (robot
    namespace, adapter wording, package list). Every rule now has to be edited twice (#17 did this). Consider a
    short drone-specific `AGENTS.md` that points to the wiki, with `CLAUDE.md` importing it.
11. **Secrets scan:** `git grep` for `sk-`, `ghp_`, `AKIA`, `AIza`, `xox[bp]-`, `hf_`, PEM private keys and
    `api_key|token|password = "<literal>"`. **No real secrets found.** The only hits are placeholders
    (`"your-k..."`) in `packages/synapse-gemini/README.md` and `packages/synapse-gemini/scripts/smoke-api.mjs`.
    `scripts/enable_passwordless_agent_sudo.sh` matched "password" by name only.
12. **Stale branches on origin:** `CV`, `drone-conversion`, `revert-8-Drone-height`, `script` (54 behind
    `main`, last commit 2026-11-11), `dice-tracking-sim` (its PR is closed), `drone-tools` (PR #3 open since
    2026-11-17, 41 behind `main`).

## History and conventions

- **Origin:** a fork of Corebrum Synapse (0.7.42). The upstream author has about 273 of 347 non-merge commits
  (March–October 2026). Drone work starts in early November 2026.
- **Drone contributors since 2026-11-01** (non-merge commits):
  - Shared `uav` account (the Orin; software lead's work): 33, all of `uav_vio`/`uav_gnc`/`uav_mission`,
    VIO tools and the wiki.
  - Dice detection (`packages/object-detection`): 3 commits.
  - Die tracking / height (`die_tracking/`): about 4 commits across 2 people.
  - Drone MCP tools: 1 (PR #2).
  - A few one-off commits.

  Merges are done from the `uavnd-hub` GitHub account (13 of 20 PRs). **Bus factor of about 1** for flight
  code, and commits from a shared account hide who wrote what.
- **Velocity:** 20 PRs in about 3 weeks (2026-11-12 → 2026-12-04), 18 merged, about 46 drone commits in
  November. Since 2026-12-04, nothing has been merged (local work on the competition page is uncommitted). The
  pace dropped sharply in December. Expected around exams, but the competition clock is running.
- **Branches:** feature branches named by milestone (`mvp-mission`, `mvp-2-sweep-and-center`,
  `mvp-2-arducam-bench`). Teammates use topic branches (`CV`, `Drone-height`, `drone-tools`,
  `dice-tracking-sim`). Personal experiment branch: `minjae/experiment`.
- **PRs:** merge commits (not squash). Descriptions follow "what / how / testing / not tested". The changelog
  `[#N]` is added in a follow-up commit on the same branch (commits like
  `wiki changelog: PR number for ... [#20]`).
- **Commits:** imperative, feature-named summaries, with test results in the body ("YOLO 10 Hz on GPU,
  cuVSLAM 29 Hz").
- **Incidents in the record:** #6 merged by mistake (left as is, recorded). #8 and #15 merged into a teammate
  branch rather than `main`. #9 closed unmerged. All three are explained in the wiki, which is good practice.

## Strengths

- **A clear, enforced safety loop:** unit tests → SITL (domain 42) → props-off bench → stepped flights. The
  3 m square flew right first time, and the flight log shows the bench and SITL steps actually happened.
- **Pure-core / thin-wrapper architecture** (`mission_core`, `vio_bridge_core`, `fc_status_core`,
  `rc_trigger_core`, `die_geometry`), so 98 tests run in under 1 s with no ROS. `FakeCopter` exercises whole
  missions, including the failsafe, abort, pilot takeover and die-lost paths.
- **Every mission YAML is loaded and flown in a test.** The rule "new mission file → new test" is written down
  and followed.
- **A single command path to the Cube** (`FcCommander` + `Limits`) and "the Jetson never writes parameters",
  both written as rules for agents and humans.
- **An excellent wiki:**
  - dated, numeric and kept with each PR (the changelog covers every merged PR, #1–#20);
  - honest open-items and known-issues lists;
  - lessons recorded from mistakes (wrong-PR merge, SG HIGH incident);
  - a 409-line printable flight-day checklist with switch tables and abort rules.
- **Data discipline:** numbered runs, per-boot logs, "never delete recorded data", analysis scripts kept next to
  flight data.
- **Secrets mostly well handled:** the Roboflow key is ignored, and no credentials were found in the tree.
