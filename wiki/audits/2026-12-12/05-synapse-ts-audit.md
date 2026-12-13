# 05 Synapse TypeScript audit

Read-only audit of the upstream Corebrum Synapse TS layer in `RTX-AVC-agenticROS-Drone` (branch `minjae/experiment`, 2026-12-12).
Nothing in the repo was edited. `node_modules` is absent and neither `pnpm` nor `tsc` is installed on this machine, so every check here is static (read the code, plus a small Python script that maps imports). Unknowns are marked TODO(verify).

## Summary

- **As written, the drone MCP package (`packages/synapse-drone-claude-code`) cannot drive the drone.** Its 13 tools call `/drone/*` actions and services with `uav_msgs/*` types. Neither exists: there is no `uav_msgs` package in `ros2_ws/src`. The real interface is `/uav/mission/start|abort` (`std_srvs/Trigger`) and `/uav/mission/state` (`std_msgs/String` JSON at 2 Hz) (`ros2_ws/src/uav_mission/uav_mission/mission_node.py:4-7`). The 2026-11-07 team decision (wiki 12) says agents only start, abort and read status. `drone_takeoff`, `drone_navigate`, `drone_pick_up` and similar tools go against that decision.
- **The Zenoh transport cannot call services or actions at all** (`packages/core/src/transport/zenoh/adapter.ts:269-285`), and it can only decode Twist, Image and CompressedImage (`cdr.ts:176-182`). On Zenoh, which the upstream `CLAUDE.md` says is this machine's default, only the snapshot tool works. Only `rosbridge` or `local` (rclnodejs) can carry `/uav/mission/*`.
- **The upstream MCP server (`synapse-claude-code`) is what `.mcp.json` registers today, and it is an unsafe direct-control path for a drone.** `ros2_service_call` and `ros2_param_set` have no gate at all, and `ros2_publish` only checks Twist messages. An agent could arm the drone, change its mode, write FC params or publish MAVROS setpoints without going through FcCommander.
- **Cloud dependence:** Claude Code, Codex and Gemini are all cloud LLMs, which rule R4 forbids during a run. The repo has no on-edge LLM host built in. The only local paths are documented ones: OpenClaw or Hermes pointed at Ollama (`docs/local-vlm.md`). The upstream NL "planner" is rule-based and tied to ground-robot verbs (`core/src/planner/index.ts:1-27`).
- **Recommendation:** keep a slimmed drone MCP package (4–5 tools: `mission_start`, `mission_abort`, `mission_state`, `mission_set_intent`, `snapshot`) over rosbridge bound to localhost, and do the intent validation on the Python side as well. Leave everything else out of the drone build.

## Package map

pnpm workspaces (`pnpm-workspace.yaml`: `packages/*`), pnpm 9.15.4, Node ≥20. ESM, TS strict, NodeNext. Every package's `tsconfig.json` extends `tsconfig.base.json`. There are **no TS project references**: build order comes from `pnpm -r` topological order, and dependents type-check against `@corebrum/core/dist` through workspace symlinks. Two patched deps: zenoh-ts 1.9.0 and rclnodejs 1.9.0 (`patches/`).

| Package | npm name | Workspace deps | Notable external deps | src LOC | Drone relevance |
|---|---|---|---|---|---|
| core | @corebrum/core | — | zenoh-ts, foxglove cdr/rosmsg, ws, zod; optional rclnodejs, node-datachannel | ~17.9k | Transports and config: **keep (partly)** |
| ros-camera | @corebrum/ros-camera | — | fzstd, pngjs | ~0.5k | Snapshot encoding: keep |
| object-detection | @corebrum/object-detection | core, ros-camera | onnxruntime-node, sharp; downloads YOLO from HuggingFace (`detector.ts:58`) | ~0.7k | Ground-robot rotate-and-scan: ignore |
| synapse-claude-code | @corebrum/claude-code | core, object-detection, ros-camera | MCP SDK, @huggingface/transformers, sharp | ~5.0k | Generic ROS MCP (40+ tools): **remove from drone** |
| synapse-drone-claude-code | @uav-nd/drone-claude-code | core, ros-camera | MCP SDK, zod (unused) | ~0.9k | Team's drone MCP: **keep and rewrite** |
| synapse-openclaw | @corebrum/openclaw | core, object-detection, ros-camera | OpenClaw plugin API | ~8.1k | Gateway, teleop HTTP: ignore (maybe the edge LLM host later) |
| synapse-gemini | @corebrum/gemini | core, object-detection, ros-camera | @google/genai (cloud) | ~3.6k | Cloud only, breaks R4: remove |
| synapse-cli | @corebrum/synapse | core | commander, execa, inquirer | ~18.3k | Ground-robot orchestrator: ignore |
| synapse-robot | @corebrum/robot | — | rclnodejs, serialport, canvas, node-datachannel, socket.io (cloud connect) | — | Ground-robot hardware: remove |
| synapse-desktop | @corebrum/desktop | — | werift, dbus-next (Corebrum Cloud remote desktop) | — | Remove |
| robot-eyes | @corebrum/eyes | — | ws | — | cmd_vel face display: remove |

**RosTransport** (`core/src/transport/transport.ts:25-77`): connect/disconnect/status, publish/subscribe(/Async), callService, sendActionGoal/cancelActionGoal, list topics/services/actions. `createTransport` (`transport/factory.ts:10`) dynamically imports one of four transports:

| Transport | Services | Actions | Arbitrary msg types | Notes |
|---|---|---|---|---|
| rosbridge | yes, 30 s timeout | yes, 120 s timeout | yes (JSON) | `cancelGoal` sends a fresh id, so it probably cancels nothing (finding 6) |
| local (rclnodejs) | yes, 5 s wait + timeout | yes | yes | Needs ROS sourced and native build; ideal on the Orin itself |
| zenoh | **no** (stub) | **no** (stub) | only Twist/Image/CompressedImage | Publish only encodes Twist |
| webrtc | — | — | — | Corebrum Cloud signalling; out of scope |

`TransportPool` (`core/src/transport-pool.ts`) caches one transport per robot key, joins concurrent connects, has a 15 s connect timeout, rebuilds stale entries, and attaches a zero-Twist `/cmd_vel` fail-safe.

## Drone MCP package deep-dive

Files: `src/index.ts` (stdio server), `src/tools.ts` (13 tool schemas plus one switch), `src/safety.ts` (soft bounds), `src/config.ts`, `src/transport.ts` (wraps `TransportPool`). No tests and no `test` script.

| Tool | Expects (ROS) | Input checks | Problem |
|---|---|---|---|
| drone_takeoff | action `/drone/takeoff` `uav_msgs/action/Takeoff` | 0.3 ≤ alt ≤ 10 m (hard-coded) | **Arms and takes off on one LLM call**, with no flag or confirmation (breaks wiki §9). The 10 m ceiling is hard-coded, not config, and is unrealistic indoors. The "3 m competition standard" in the description is invented |
| drone_navigate | action `/drone/navigate` | x, y finite | No geofence or field bounds. The frame is undefined. Goes against the start/abort-only decision |
| drone_search | action `/drone/search` | color enum | Same as above |
| drone_detect_dice | srv `/drone/detect_dice` | color enum | Doesn't exist. A read-only equivalent could come from `/uav/die/status` |
| drone_center_and_hover | action | color enum | Doesn't exist. Belongs inside the mission |
| drone_pick_up | action | none | Doesn't exist |
| drone_return_home | action | none | The description says "Equivalent to RTL". RTL with no GPS depends on the EKF origin/home: TODO(verify) |
| drone_change_route | srv `/drone/change_route` | color enum | Only maps to the C3 target swap. There is no intent channel today |
| drone_abort | cancels 5 actions, then srv `/drone/abort` | none | **Description says RTL; the real mission abort is LAND when airborne** (`mission_node.py:6`), so the LLM is told the wrong thing. Cancels are probably no-ops on rosbridge (finding 6) |
| drone_get_status | sub `/drone/status` `uav_msgs/msg/DroneStatus` | — | Should read `/uav/mission/state` (String JSON). Zenoh can't decode String |
| drone_take_snapshot | sub camera topic | camera enum, timeout | Default topic bug (finding 4) |
| drone_set_keepout | srv `/drone/set_keepout` type `SetKeeput` (typo, `tools.ts:570`) | finite, r > 0 | Doesn't exist |
| drone_set_search_hint | srv `/drone/set_search_hint` | finite, 0 ≤ conf ≤ 1 | Doesn't exist |

Safety: the package never publishes raw velocities, which is good. But `safety.ts` only checks inputs (finite numbers, color enum, altitude range). The real safety boundary has to stay in Python (`mission_core` + `FcCommander`). Arguments are cast with `as number`; non-numbers are caught incidentally by `Number.isFinite`. Labels have no length limit.

**How to change it to drive `/uav/mission/*`:**
1. Replace the 13 tools with: `mission_start` → `callService({service:"/uav/mission/start", type:"std_srvs/srv/Trigger"})`, returning `{success, message}` verbatim (it carries the preflight refusal reason); `mission_abort` → `/uav/mission/abort` (say "lands in place if airborne"); `mission_state` → subscribe once to `/uav/mission/state` `std_msgs/msg/String` and `JSON.parse` the `data`; keep `snapshot`.
2. Intent (target color, avoid regions, hints, abort/stealth) needs a **new Python-side interface**, because Trigger carries no arguments. Example: `/uav/mission/intent` taking a JSON string, validated by the mission node against the wiki §2 schema. Validate it in TS too (zod is already a dependency) so bad LLM output is refused before it is sent. The mission node must stay the authority: it accepts or refuses the intent in any state and logs the raw text plus the parsed intent (Appendix B).
3. Force `transport.mode` to `rosbridge` (localhost) or `local`, and fail fast if it is `zenoh`.
4. Set `robot.kind`/profile so the `/cmd_vel` fail-safe stays off (finding 5), or bypass `TransportPool` and call `createTransport` directly.
5. Add `node --test` unit tests for argument validation and result mapping, run them in SITL against the real mission node, then follow the usual path (CLAUDE.local.md).

## Reuse plan for the drone

| Item | Verdict | Why |
|---|---|---|
| MCP stdio server skeleton (`synapse-drone-claude-code/src/index.ts`) | **Keep** | Clean: stdout kept for JSON-RPC, EPIPE handled, lazy connect |
| `RosTransport` + rosbridge/local transports | **Keep** | Work for any type, including `std_srvs/Trigger` and `std_msgs/String` |
| Zenoh transport | **Ignore** for the drone | Has no services or actions. Fixing it means writing CDR codecs; not worth it |
| `TransportPool` | Keep with care, or replace with `createTransport` | Multi-robot features the drone doesn't need, plus the cmd_vel fail-safe |
| Config Zod schema (`core/src/config.ts`) | Keep the transport parts | Most fields (teleop, describer, skills, robots, hive) are ground-robot noise |
| ros-camera | Keep | Snapshot of the downward/forward camera is useful to the LLM and operator |
| Memory layer (`core/src/memory`, local JSON) | Ignore | Not needed for the mission. mem0 can fall back to OpenAI embeddings (cloud) |
| Mission runtime (`core/src/mission.ts`, registry, cancel/pause/transcript) | Ignore | The Python `mission_core` state machine owns the mission. Two state machines would conflict |
| NL planner (`core/src/planner`) | Ignore | Rule-based, ground-robot verbs. It does not meet R3 (LLM-based) |
| Safety (`core/src/safety.ts`) | Ignore | Twist clamps, planar workspace and cmd_vel e-stop; none fit a drone |
| Capabilities / skills marketplace / skill-refs | **Remove from drone build** | Network fetch from `skills.corebrum.com` and runs `pnpm`/builds (code execution) |
| synapse-claude-code, gemini, openclaw, cli, robot, desktop, eyes, object-detection | **Remove from drone build** | Unsafe direct paths, cloud LLM, or ground-robot-only |
| Edge LLM host | **Gap** | Nothing in-repo. Options: Hermes or OpenClaw with Ollama (documented in `docs/local-vlm.md`) loading the drone MCP, or a Python ROS node with llama.cpp and grammar-constrained JSON producing the wiki §2 intent. The Python node is the shorter path and skips TS entirely. TODO(verify): team choice, and Orin memory next to cuVSLAM/YOLO |

Drone build: `pnpm --filter @uav-nd/drone-claude-code... build` builds only core, ros-camera and the drone package. Don't use `pnpm -r build` on the Orin, because it pulls in native deps (rclnodejs, canvas, serialport, onnxruntime, sharp).

## Findings ranked

1. **[High, safety] Generic upstream MCP has ungated FC access** (registered in `.mcp.json`). `ros2_service_call` passes any service straight through (`packages/synapse-claude-code/src/tools.ts:1435-1447`), so `/mavros/cmd/arming`, `/mavros/set_mode` and `/mavros/param/set` are all reachable. `ros2_param_set` (`tools.ts:1485`) has no gate. `ros2_publish` only checks Twist and planar workspace (`core/src/safety.ts:232-242`), so TwistStamped/PoseStamped to `/mavros/setpoint_*` gets through. This bypasses FcCommander and the rule "Jetson never writes FC params". Fix: don't register it on drone machines; add a deny list (`/mavros/**`, `/uav/gnc/**`) if it must stay.
2. **[High, functional] Drone MCP targets a nonexistent interface** (`synapse-drone-claude-code/src/tools.ts:314-596` vs `mission_node.py:4-7`). It also contradicts the start/abort-only decision (wiki `12-open-items.md:14`).
3. **[High, functional] Zenoh transport has stub services and actions** (`core/src/transport/zenoh/adapter.ts:269-285`) and CDR only covers 3 types (`cdr.ts:176-182`). Every drone verb returns `success:false "not implemented"` over Zenoh.
4. **[Med, bug] Downward snapshot subscribes to `""`.** `robot.cameraTopic` defaults to `""` (`core/src/config.ts:180`), and `??` does not fall through on an empty string (`synapse-drone-claude-code/src/config.ts:50-53`). An empty env var has the same effect (`:51`, `:61`). Use `||`.
5. **[Med, safety] Ground-robot zero-Twist fail-safe fires in the drone graph.** The default `kind:"amr"` counts as a mobile base (`core/src/safety.ts:267-272`). The pool publishes `/cmd_vel` Twists on connect and disconnect (`transport-pool.ts:107-113, 156-162, 171-176`; `safety.ts:362-385`). Harmless only while nothing on the drone subscribes to `/cmd_vel` (true today per grep of `ros2_ws/src/uav_*`). TODO(verify) if a twist-mux or bridge is ever added.
6. **[Med, safety] Action cancel probably does nothing.** The rosbridge `cancelGoal` sends a new `id` instead of the goal's id (`core/src/transport/rosbridge/actions.ts:74-80`). A 120 s action timeout also leaves the goal running (`actions.ts:29`). So `drone_abort`'s cancels likely do nothing. TODO(verify) against the rosbridge_suite protocol.
7. **[Med, safety/spec] Misleading tool descriptions.** Abort is described as RTL, but the mission lands (`tools.ts:216` vs `mission_node.py:6`). Takeoff arms with no flag (`tools.ts:80-93`), and the altitude ceiling is hard-coded (`safety.ts:18`), against the rule that everything must be a runtime parameter.
8. **[Low] Typo** `uav_msgs/srv/SetKeeput` (`tools.ts:570`). zod is an unused dependency (`synapse-drone-claude-code/package.json`). The banner hard-codes "13 tools" (`index.ts:53`).
9. **[Low] Config is reloaded on every call, but the transport is not rebuilt** when transport settings change (`index.ts:71-72`; `transport.ts:4`). The transport is acquired before the tool name is checked (`tools.ts:301`), so even unknown tools trigger a connect.
10. **[Low] `subscribeOnce` refers to `sub` before it is assigned** if a transport calls the handler synchronously (`tools.ts:58-69`). It uses `subscribe` instead of `subscribeAsync`, so it can miss the first frame on Zenoh.
11. **[Low, maintainability] Runtime import cycle** `core/src/transport-pool.ts:45-57` → `./index.js` → re-exports `transport-pool.js` (`index.ts:346`). It is the only runtime cycle in core (script check). It is safe today because transport-pool only uses the imports lazily, but it is fragile. Import from `./config.js`, `./robots.js` and `./transport/factory.js` directly.
12. **[Low] Core tsconfig compiles `src/__tests__` into `dist`** (it includes `src/**/*`), so tests ship in the build.

## Security

- **Network exposure (matters for R4, no internet during runs):** rosbridge (`docker/docker-compose.yml:11`, `9090:9090`) and the Zenoh remote-api (`ws://…:10000`) expose the **whole ROS graph, unauthenticated**. Anyone on the LAN could call `/mavros/cmd/arming`. On the Orin, bind rosbridge to `127.0.0.1` (or use the `local` transport) and firewall 9090/10000. TODO(verify) how rosbridge is launched on the drone (it isn't in `uav_mission/launch`).
- **Outbound network at runtime:** skills marketplace `https://skills.corebrum.com/api` (`core/src/skill-refs.ts:31`), YOLO download from HuggingFace (`object-detection/src/detector.ts:58`), OWL-v2 model download (`synapse-claude-code/src/zero-shot/detector.ts`), Google STUN default (`config.ts:68`), mem0 OpenAI fallback, and cloud LLM adapters (Gemini, Claude, Codex). None of these belong in a competition run. The slimmed drone package touches none of them.
- **OpenClaw HTTP routes:** registered with `requireAuth:false, auth:"plugin"` (`synapse-openclaw/src/routes.ts:136-138`). TODO(verify) what `auth:"plugin"` enforces on the installed gateway version. `/config/save` accepts **GET** with a base64 payload (`routes.ts:260-262`, handler `:219`), and `/teleop/twist` accepts **GET** (`teleop/routes.ts:640-646`). Both are CSRF-able (a single `<img>` tag could trigger them). `/config.json` redacts only `webrtc.robotKey` (`routes.ts:54-61`), so `describer.apiKey`, memory/embedder keys and hive settings leak. robot-eyes binds to `127.0.0.1` (`robot-eyes/src/index.js:562`), which is good.
- **Command injection (CLI):** child processes use `spawn`/`execFileSync` with argv arrays in almost every place. One exception: `synapse eyes` builds a `bash -lc` string by quoting with `JSON.stringify` (`synapse-cli/src/commands/eyes.ts:161-181`, `util/env.ts:54-63`). Double quotes still let `$(...)` and backticks expand. The inputs are local paths, not user input, so the risk is low. `SYNAPSE_BIN` and `COREBRUM_SKILLS_APPROVE` env vars choose which binary runs (`core/src/skill-operator.ts:46-48, 129-131`); that is env-trust, which is acceptable.
- **Skill install from an agent:** `ros2_install_skill` / `ros2_create_skill` fetch code and run `pnpm install` and a build (`core/src/skill-refs.ts:213-219`). They are gated by `SKILL_GRANT_ENV`, an approve helper, or a TTY, and otherwise refused (`skill-operator.ts:35-44`). Under stdio MCP (no TTY) they refuse unless the helper exists. Acceptable, but another reason to keep synapse-claude-code off the drone.
- **Secrets:** config lives in plaintext `~/.synapse/config.json` / `~/.openclaw/openclaw.json`. There is no secret store. The drone package handles no secrets.

## Build health

- `node_modules` is **absent** at the root and in every package, and no `dist/` exists. `pnpm` and `tsc` are not installed (only `node v26` and `npx`). I did **not** run `pnpm install`: it needs the network, and an offline store was not found. TODO(verify): `pnpm install --frozen-lockfile && pnpm --filter @uav-nd/drone-claude-code... typecheck` on a networked machine.
- The lockfile includes `packages/synapse-drone-claude-code` (`pnpm-lock.yaml:189`), so the package is wired into the workspace. The MCP SDK resolves to 1.27.x / ^1.25 in the lock (the drone package asks for `^1.0.0`).
- Static read of the drone package: I found no obvious type errors. Imports match core's exports (`TransportPool`, `resolveRobot`, `parseConfig`, `cameraSnapshotFromPlainMessage`, `mimeTypeForSnapshotBase64`). The `as`/`??` precedence in `config.ts:52` compiles as intended.
- Import cycles: only `transport-pool.ts ↔ index.ts` in core (finding 11). Files never statically imported (types, plus transports and memory providers that are dynamically imported) are expected, not dead code.
- Dead weight for the drone: the ground-robot packages above. In the drone package: unused zod and 9 of 13 tools that would be deleted.
- Tests: core, claude-code, cli and gemini have `node --test` suites that run from `dist`. The drone package has none.

## Strengths

- A clean `RosTransport` interface with dynamically imported transports, so unused native deps are never loaded.
- Zod config with defaults everywhere, and per-robot transport overrides that fail fast on typos.
- `TransportPool`'s concurrency handling (shared in-flight connect, self-heal, 15 s connect timeout, drain on SIGINT/SIGTERM) is solid and unit-tested.
- The drone MCP was designed the right way: coarse verbs, no raw velocity, stdout kept for JSON-RPC, EPIPE-safe, logs to stderr, plain-text results the LLM can relay.
- Upstream already has an MCP-host story for local models (Hermes/OpenClaw + Ollama), and the skill installer refuses by default.
- ros-camera handles Image and CompressedImage robustly, and is reusable for operator snapshots.

---
Not checked: an actual `tsc`/`pnpm` build (no toolchain, no network); the remaining claude-code tools beyond publish/service/param; the internals of the OpenClaw gateway's `auth:"plugin"`; how rosbridge is launched on the Orin.
