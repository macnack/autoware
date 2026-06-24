# Teach & Repeat — Return To Home (RTH)

**Status:** Design / idea spec
**Date:** 2026-06-24
**Package:** `autoware_nav2_offroad` (+ `autoware_nav2_offroad_msgs`, `autoware_nav2_offroad_rviz_plugin`)
**Author:** Maciej Krupka

## 1. Goal

Add a **Teach & Repeat** capability to the off-road stack with a single concrete use case: **Return To Home (RTH)**.

- **Teach:** while the driver drives the vehicle manually, the system records the path it travels as a sequence of *breadcrumbs* (pose + timestamp). The first sample is stored as **home**.
- **Repeat (RTH):** on operator command, the vehicle autonomously drives back to **home** by retracing the taught corridor in reverse. Because the vehicle is facing away from home at the moment RTH is requested, the maneuver naturally begins with a **U-turn**.

This is the off-road analogue of a classic "return to launch" feature. It builds entirely on top of the existing `autoware_nav2_offroad` package and the Nav2 stack already integrated there.

## 2. Decisions captured during brainstorming

| Decision | Choice |
|----------|--------|
| Return strategy | **Retrace the taught breadcrumbs** (U-turn, then follow the recorded corridor back) — not free-plan, not reverse-gear. |
| Control interface | **RViz panel buttons** (backed by ROS services). |
| Persistence | **In-memory, single route.** Lost on restart. No disk format in v1. |
| Path execution | **Nav2 `NavigateThroughPoses`** — Nav2's own controller drives the return through the reversed waypoints. |
| Recorded data | **Pose + stamp only.** Velocity from `kinematic_state` is *not* recorded (the return velocity profile comes from Nav2). |
| Recorder placement | **New dedicated `route_recorder_node`** (single responsibility, unit-testable). |
| Abort / failure | **Safe-stop + hand back to operator** (revert to manual / on-road). No auto-retry in v1. |

### 2.1 Consequence of the `NavigateThroughPoses` choice (important)

`NavigateThroughPoses` means **Nav2's `controller_server` drives the vehicle directly**, emitting `/cmd_vel` (`geometry_msgs/Twist`). This deliberately **bypasses** the existing off-road trajectory pipeline that the rest of `autoware_nav2_offroad` is built around: `scenario_selector` OFFROAD routing, `velocity_smoother`, `planning_validator`, the `trajectory_mode_manager` handover, and the Autoware `trajectory_follower`. None of those participate in the return motion.

This is accepted for RTH. The arbitration for getting Nav2's command to the vehicle is described in §5.

## 3. Existing building blocks reused

| Block | Reuse |
|-------|-------|
| `/localization/kinematic_state` (`nav_msgs/Odometry`) | Pose source for breadcrumb recording (same topic the existing `offroad_goal_scenario.py` uses). |
| Nav2 stack (already brought up by `nav2_offroad.launch.xml`) | Planner + controller + lifecycle for the return. |
| `vehicle_cmd_gate` external/remote input (`input/external/control_cmd` as `autoware_control_msgs/Control`, plus external gear/turn-indicator/hazard inputs; selected when operation mode is `REMOTE`) | Path for Nav2's command to reach the vehicle without a new control mux. |
| `autoware_operation_mode_transition_manager` | Switch to `REMOTE` during RTH, back to autonomous/stop afterward. |
| `OffroadModePanel` (rviz) | Extended with Teach/Repeat buttons + status. |
| `ModeManagerCore` / `occupancy_grid_relay` core+node+gtest pattern | Template for the new `RouteRecorderCore`. |

## 4. New components

All follow the package's established **pure core + thin ROS node + gtest** pattern.

### 4.1 `RouteRecorderCore` (pure, ROS-free)
- Owns the in-memory breadcrumb buffer and `home` pose.
- **Drop policy:** append a new breadcrumb when, since the last one, the vehicle has moved ≥ `min_distance_m` **or** turned ≥ `min_heading_deg`. Keeps straights sparse and curves dense.
- `reverseAndFlip()`: produces the return waypoint list = breadcrumbs in reverse order, each heading rotated 180° so the vehicle drives **forward** along the corridor back to home.
- Edge cases: empty buffer, single-breadcrumb buffer (home == current), de-duplication of near-identical poses.
- Unit-tested with gtest (drop policy thresholds, reverse+flip correctness, degenerate routes).

### 4.2 `route_recorder_node` (ROS wrapper)
- **Subscribes:** `/localization/kinematic_state`.
- **Services** (all `std_srvs/Trigger` in v1):
  - `~/start_recording` — capture home, clear buffer, begin dropping breadcrumbs.
  - `~/stop_recording` — freeze the buffer.
  - `~/clear_route` — discard the route and home.
  - `~/return_home` — begin RTH (see §5).
  - `~/abort_return` — abort an in-progress RTH (safe-stop + revert).
- **Publishes:**
  - `~/status` (`TaughtRouteState`) — recording flag, breadcrumb_count, route_length_m, has_route, home_pose, return_active, return_result.
  - `~/debug` (`TaughtRouteDebug`), `~/events` (latched `std_msgs/String`), `~/markers` (`visualization_msgs/MarkerArray`) — observability suite, detailed in §9.

### 4.3 `nav2_navigate_through_poses_bridge` (new) + `cmd_vel_to_control_bridge` (new)
- **`nav2_navigate_through_poses_bridge`:** action client for Nav2 `NavigateThroughPoses`. On `return_home`, takes the reversed+flipped waypoint list and sends the goal. Tracks feedback/result; reports progress and terminal status (succeeded / aborted / canceled) back to `route_recorder_node`.
- **`cmd_vel_to_control_bridge`:** converts Nav2's `/cmd_vel` (`geometry_msgs/Twist`) → `autoware_control_msgs/Control`, publishing to `vehicle_cmd_gate`'s `input/external/control_cmd`. Steering angle from the bicycle model: `δ = atan(wheelbase · ω / v)` for `v ≠ 0`, with a defined zero-speed behavior (hold last steer). Also emits a forward `GearCommand` on the external gear input. Active only while RTH is in progress.

> These two may be implemented as one node or two; the split above reflects responsibilities (planning/driving action vs. command translation).

### 4.4 `autoware_nav2_offroad_msgs` additions
- `TaughtRouteState.msg`: `bool recording`, `uint32 breadcrumb_count`, `float64 route_length_m`, `bool has_route`, `geometry_msgs/Pose home_pose`, `bool return_active`, `uint8 return_result` (NONE/IN_PROGRESS/SUCCEEDED/ABORTED/FAILED).
- `TaughtRouteDebug.msg`: the machine-readable debug counterpart (see §9.3).
- Services start as `std_srvs/Trigger`; promote to custom srv only if a richer request/response is needed.

### 4.5 `OffroadModePanel` (rviz) extension
- Buttons: **Start Recording**, **Stop Recording**, **Clear Route**, **Return Home**, **Abort**.
- Status readout: recording state, breadcrumb count, route length, "home set?", return state/result.
- Buttons call the `route_recorder_node` services; status from `~/status`.

## 5. Return-To-Home control flow & arbitration

```
TEACH (manual driving, operation mode = LOCAL/manual):
  kinematic_state ──► route_recorder (drop policy) ──► breadcrumb buffer + home pose

RETURN HOME (operator presses Return Home):
  1. route_recorder.reverseAndFlip()              ──► return waypoint list
  2. operation mode ──► REMOTE                     (gate now accepts external command)
  3. nav2_navigate_through_poses_bridge            ──► Nav2 NavigateThroughPoses(waypoints)
  4. Nav2 controller ──► /cmd_vel
     cmd_vel_to_control_bridge ──► input/external/control_cmd (+ forward gear)
     vehicle_cmd_gate (REMOTE) ──► vehicle
  5. U-turn emerges: Nav2 plans/drives to the first reversed waypoint (heading flipped 180°)
  6. Arrival at home  ──► action SUCCEEDED ──► operation mode back to STOP/AUTONOMOUS;
                          return_active=false, return_result=SUCCEEDED

ABORT / FAILURE (operator abort, Nav2 abort, or no-progress timeout):
  cancel NavigateThroughPoses ──► safe-stop ──► operation mode back to manual/on-road
  return_active=false, return_result=ABORTED|FAILED; operator decides next step
```

**Arbitration principle:** RTH owns the vehicle only while operation mode is `REMOTE`. Entering REMOTE routes the Nav2-derived command through the gate; leaving REMOTE (on success or abort) returns control to the operator / on-road stack. No new control-command mux is introduced.

## 6. Nav2 configuration requirements

- The Nav2 **planner** must support reversing / non-circular Ackermann motion so the U-turn to the first flipped waypoint is plannable (e.g. Smac Hybrid-A*). The **controller** must follow such paths (e.g. Regulated Pure Pursuit or MPPI with reversing enabled).
- `NavigateThroughPoses` behavior tree must be the active BT for the navigation lifecycle used by RTH.
- Costmap source reuses the existing `occupancy_grid_source` selection (`free` | `perception`) already in `nav2_offroad.launch.xml`.

## 7. Safety

- RTH is **opt-in** and operator-triggered from the panel; never automatic.
- Pre-conditions checked before starting: a frozen route exists (`has_route`), recording is stopped, localization is healthy, Nav2 lifecycle is active.
- Abort is always available (panel button → cancel + safe-stop + revert to manual).
- On any Nav2 terminal failure or a no-progress timeout, the vehicle safe-stops and control is handed back to the operator (no auto-retry in v1).
- The `cmd_vel_to_control_bridge` only publishes while RTH is active and stops publishing immediately on abort/completion.

## 8. Testing

- **`RouteRecorderCore` gtest:** drop-policy distance/heading thresholds; reverse+flip heading correctness; empty/single-breadcrumb/degenerate routes; route_length computation.
- **Node smoke tests:** recording start/stop populates status; markers published; service responses.
- **Bridge tests:** Twist→Control conversion math (bicycle model, zero-speed); action goal construction from waypoint list.
- **Scenario script** mirroring `offroad_goal_scenario.py`: drive a short out-and-back in sim, record, trigger RTH, assert the vehicle returns within a position/heading tolerance of home and stops; capture the §9.6 rosbag for inspection.

## 9. Debugging & observability

Follows the conventions already established in `autoware_nav2_offroad` (see `DEBUGGING.md`): structured loggers, an events stream, a debug topic, RViz markers, an RViz status panel, and a rosbag preset. The Teach & Repeat feature plugs into all of these.

### 9.1 Loggers (RCLCPP, structured)
- **State transitions** logged at `INFO` on every change, with before→after: recording started/stopped, route cleared, home captured (with pose), RTH requested, operation-mode entered/left `REMOTE`, RTH succeeded/aborted/failed.
- **Per-breadcrumb** logged at `DEBUG` (rate-limited via `RCLCPP_DEBUG_THROTTLE`): index, pose, and which trigger fired (distance vs. heading).
- **Pre-condition failures** logged at `WARN` with the specific reason (no route, recording still active, localization unhealthy, Nav2 lifecycle inactive).
- **Nav2 action** feedback (distance remaining / current waypoint) logged at `DEBUG` throttled; terminal result at `INFO`/`ERROR`.
- **Bridge** logs at `WARN` (throttled) on zero-speed steering fallback or `v≈0` division guard, and at `ERROR` if `/cmd_vel` is stale while RTH is active.
- A node-wide `verbose`/`debug` parameter gates the high-rate `DEBUG` logs without rebuilding.

### 9.2 Events stream
- `route_recorder_node` publishes `~/events` (latched `std_msgs/String`, mirroring the mode manager's pattern): a human-readable line on every significant event (RECORDING_STARTED, HOME_SET, RECORDING_STOPPED, ROUTE_CLEARED, RTH_REQUESTED, REMOTE_ENGAGED, RTH_SUCCEEDED, RTH_ABORTED, RTH_FAILED). Each event is also emitted as an RCLCPP log so a single rosbag or console capture tells the whole story.

### 9.3 Debug topic
- `~/debug` (`TaughtRouteDebug.msg`, new in `autoware_nav2_offroad_msgs`): breadcrumb_count, route_length_m, distance_since_last_breadcrumb_m, heading_since_last_breadcrumb_deg, last_drop_trigger (DISTANCE/HEADING), return_active, current_waypoint_index, distance_to_home_m, cmd_vel_age_s, operation_mode. Intended for plotting (PlotJuggler / `ros2 topic echo`) and as the machine-readable counterpart to `~/events`.

### 9.4 RViz markers
- Extend `~/markers` (`visualization_msgs/MarkerArray`): the taught breadcrumb polyline, a distinct **home** marker, and during RTH the **reversed+flipped waypoint list** and the **current target waypoint** highlighted — so the planned return corridor and the U-turn are visible before and during execution.

### 9.5 RViz panel
- The `OffroadModePanel` status section (extended in §4.5) doubles as a live debug view: recording state, breadcrumb count, route length, home-set flag, RTH state/result, current waypoint, distance-to-home, and `cmd_vel` liveness — reusing the guard-panel layout already added for the mode manager.

### 9.6 Rosbag preset
- Extend `debug_record.launch.xml` with an RTH topic set: `~/status`, `~/debug`, `~/events`, `~/markers`, `/cmd_vel`, `input/external/control_cmd`, the Nav2 action feedback/status topics, `/localization/kinematic_state`, and the operation-mode state — a one-command capture for post-run analysis of a teach+return session.

### 9.7 Docs
- Add an RTH section to `DEBUGGING.md`: what each topic/log means, how to read a U-turn in the markers, common failure signatures (Nav2 abort, no-progress timeout, stale cmd_vel, pre-condition rejection), and the rosbag-replay workflow.

## 10. Out of scope (v1 / YAGNI)

- Disk persistence, named/multiple routes, route editing.
- Forward "repeat" of the taught path (only the reverse Return-To-Home is implemented).
- Loop closure / map-relative correction beyond what localization already provides.
- Auto-retry and automatic fallback triggering.
- Folding RTH into `autoware_scenario_selector` (the existing OFFROAD-goal scenario path is intentionally not used, since Nav2 drives directly).

## 11. Open implementation decisions (resolve in the plan)

1. **One node vs. two** for the Nav2 action client and the cmd_vel→Control bridge.
2. Exact **operation-mode transition** calls/services used to enter/leave `REMOTE`, and how they interact with `vehicle_cmd_gate` engage state.
3. **Zero-speed steering** behavior in the bridge during the U-turn (hold vs. command steer-in-place where the platform allows).
4. Default values for `min_distance_m` and `min_heading_deg` (drop policy), tuned in sim.
5. Whether `~/return_home` should accept an explicit route handle later (forward-compatibility with disk persistence).
