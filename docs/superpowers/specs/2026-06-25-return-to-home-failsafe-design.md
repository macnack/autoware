# Return-To-Home (comms-loss failsafe) — Design Spec

**Status:** Design / idea spec
**Date:** 2026-06-25
**Package:** `autoware_nav2_offroad` (+ `autoware_nav2_offroad_rviz_plugin`)
**Author:** Maciej Krupka

> **Scope note — this is NOT the Teach & Repeat feature.** A separate spec
> (`2026-06-24-teach-repeat-return-to-home-design.md`) covers recording a driven
> route and replaying it by retracing the breadcrumb corridor. **This** spec covers a
> distinct, smaller feature: an autonomous **return-to-home failsafe** that free-plans
> the *shortest path* back to a stored home pose over the SLAM map. The two share the
> off-road Nav2 stack but are independent features. The breadcrumb machinery built on
> `feat/teach-repeat-rth` belongs to Teach & Repeat, not to this RTH.

## 1. Goal & motivating scenario

The robot is driven (teleoperated) while a SLAM stack builds a map of the area. If the
operator connection is lost — or the operator chooses to — the robot must **autonomously
drive back to where it started**, taking the **shortest drivable path over the map it has
already built** (not retracing the path it drove out on).

So RTH = *"set the goal to home, let Nav2 plan the shortest path over the known map, and
drive it autonomously."* It reuses the existing single-goal off-road autonomous flow; the
only genuinely new infrastructure is **home capture**, a **SLAM-map costmap source**, and a
**manual trigger** (with an automatic comms-loss trigger deferred to backlog).

## 2. Decisions captured during brainstorming

| Decision | Choice |
|----------|--------|
| What RTH does | Free-plan the **shortest path** to the stored home pose over the **known (SLAM) map**. NOT a breadcrumb retrace. |
| Trigger (v1) | **Manual only** — a "Return Home" action/button. The automatic comms-loss watchdog is deferred to backlog. |
| Home capture | An explicit **"Set Home"** action captures the current ego pose as home (no auto-capture in v1). |
| Map source | An external **SLAM map topic** (`nav_msgs/OccupancyGrid`) wired into the Nav2 global-costmap static layer. |
| Node placement | A **dedicated `return_home_node`** (RTH is its own concern, separate from the Teach & Repeat recorder). |
| Drive | **Autonomous** — reuse the validated off-road single-goal pipeline (gate AUTO). |
| Comms signal | Deferred ("decide later") — designed as a configurable heartbeat topic + timeout when the watchdog lands. |

## 3. Reused building blocks (already implemented and sim-validated)

The off-road single-goal autonomous flow already drives the vehicle to one off-road goal:

```
/planning/offroad_goal (PoseStamped)
   → nav2_path_to_trajectory_bridge  (Nav2 ComputePathToPose + SmoothPath, SmacPlannerHybrid)
   → /nav2_offroad/planning/trajectory
   → scenario_selector (OFFROAD) → velocity_smoother → relay → /planning/trajectory
   → trajectory_follower → vehicle_cmd_gate (AUTO) → vehicle
```

RTH feeds a goal into this flow; everything downstream is reused unchanged. **SmacPlannerHybrid**
already produces the shortest *drivable* (car-like) path over the global costmap, which is
exactly the "shortest path over the known map" RTH needs.

The Nav2 global-costmap `static_layer.map_topic` is `/nav2_offroad/costmap/occupancy_grid`,
fed by whichever node `occupancy_grid_source` selects (`free` | `perception`) via the pure
`remapOccupancy` helper. RTH adds a third source: `slam`.

## 4. New components

### 4.1 `return_home_node` (dedicated, minimal)
- **Subscribes:** `/localization/kinematic_state` (`nav_msgs/Odometry`) — current ego pose.
- **Services:**
  - `~/set_home` (`std_srvs/srv/Trigger`) — capture the current ego pose as **home**. Rejects if ego pose is not yet available.
  - `~/return_home` (`std_srvs/srv/Trigger`) — publish the stored home pose onto `/planning/offroad_goal`, starting the off-road plan-and-drive to home. Rejects if no home is set.
  - `~/cancel_return` (`std_srvs/srv/Trigger`) — stop an in-progress return (publishes `/planning/offroad_cancel`, the existing off-road cancel; falls back to a safe stop).
- **Publishes:**
  - `~/status` (`ReturnHomeState.msg`, new) — `has_home`, `home_pose`, `returning`, `distance_to_home_m`, plus a `result` enum (NONE/IN_PROGRESS/REACHED/CANCELED).
  - `~/markers` (`visualization_msgs/MarkerArray`) — a **home** marker so the operator can see the stored home pose.
- **Reach detection:** RTH is "reached" when the vehicle stops within a threshold of home — reuse the existing `scenario_selector` off-road goal-reached logic (home is just an off-road goal), reflected back into `~/status`.
- Pure ROS-free logic (home capture validity, distance-to-home) lives in a small `ReturnHomeCore` with gtest, following the package's core+node pattern; the node is thin ROS I/O.

### 4.2 SLAM-map costmap source (`occupancy_grid_source:=slam`)
- Add a `slam` option to `nav2_offroad.launch.xml`'s `occupancy_grid_source` (today `free | perception`).
- A `slam_map_relay` relays the configured SLAM map topic (default `/map`, `nav_msgs/OccupancyGrid`) onto the costmap input `/nav2_offroad/costmap/occupancy_grid` (latched / `transient_local`). Implementable by **reusing the existing `occupancy_grid_relay` / `remapOccupancy` helper** (a thin relay node like `perception_occupancy_relay_node`), with `unknown_as_free = false` so unexplored cells stay unknown.
- The Nav2 global-costmap static layer keeps `track_unknown_space: true` so the planner routes **only over explored/known free space** — the robot will not plan a "shortest path" through unmapped area.
- A `slam_map_relay.param.yaml` config (input topic, latching, `unknown_as_free`).

### 4.3 RViz controls
- Extend `OffroadModePanel` with **Set Home** and **Return Home** (and **Cancel**) buttons + a status readout (home set?, returning?, distance-to-home, result), calling the `return_home_node` services and subscribing `~/status`. Mirrors the existing panel-extension pattern.

## 5. Data flow

```
DRIVE (teleop) + SLAM building a map:
   SLAM /map ──► slam_map_relay ──► /nav2_offroad/costmap/occupancy_grid ──► Nav2 global costmap
   operator drives manually; return_home_node tracks ego; "Set Home" captures home pose

RETURN HOME (operator presses Return Home; comms-loss auto-trigger = backlog):
   return_home_node: home_pose ──► /planning/offroad_goal
   ──► existing off-road flow plans SHORTEST path over the SLAM costmap and drives autonomously
   ──► vehicle stops at home ──► goal-reached ──► ~/status result = REACHED

CANCEL:
   ~/cancel_return ──► /planning/offroad_cancel ──► off-road latch clears / safe stop
```

## 6. Safety

- RTH is **opt-in / manual** in v1; never automatic until the comms watchdog (backlog) lands and is explicitly enabled.
- Pre-conditions checked before `return_home`: a home pose is set, localization is healthy, the Nav2 stack is active, and the costmap has a map (SLAM source publishing).
- The planner routes only over **known free space** (`track_unknown_space: true`) — it will not drive through unmapped area to shorten the path.
- Cancel is always available (panel button → off-road cancel + safe stop).
- Because RTH drives via the existing autonomous off-road pipeline, the vehicle must be in an engaged autonomous operation mode for motion; RTH publishing a goal does not by itself bypass the gate/engage. (For the future comms-loss failsafe, auto-engage is part of that backlog item.)

## 7. Testing

- **`ReturnHomeCore` gtest:** home capture/clear, has-home gating, distance-to-home computation, reach threshold.
- **`slam_map_relay`:** reuse/extend the existing `occupancy_grid_relay` tests for the SLAM in→out topic mapping and `unknown_as_free=false`.
- **Node smoke tests:** `set_home` then `return_home` publishes the home pose on `/planning/offroad_goal`; `return_home` without a home is rejected.
- **Scenario (sim):** in `planning_simulator navigation_mode:=nav2_offroad` with a SLAM map source, drive out, `set_home` at the start (or before driving), `return_home`, assert the vehicle plans a path over the map and stops within tolerance of home. Adapt `offroad_goal_scenario.py`.

## 8. Out of scope (v1) / backlog

- **Automatic comms-loss trigger** — a watchdog on a configurable operator-heartbeat topic + timeout that fires `return_home` (and, for a true failsafe, requests autonomous engage) when the link drops. This is the motivating scenario but is explicitly a follow-up; v1 ships the manual trigger and the home/map/plan machinery it needs.
- Auto-capture of home at mission/SLAM start (v1 uses an explicit **Set Home**).
- Multiple/named home poses; persistence across runs.
- **Dynamic-obstacle avoidance during the return — future requirement, not v1.** v1 plans
  over the static SLAM costmap only (no local costmap / no moving-obstacle reaction). A future
  version must avoid dynamic obstacles on the way home (local costmap + obstacle layers from a
  live sensing/perception source, and Nav2 controller/recovery behaviours). Tracked with
  `BACKLOG.md` item 4 (real-vehicle costmap / local costmap).
- Any change to the Teach & Repeat (breadcrumb-retrace) feature.

## 9. Open implementation decisions (resolve in the plan)

1. **SLAM map topic name** default (`/map` assumed) and message type confirmation (`nav_msgs/OccupancyGrid`); whether the relay also needs the map frame aligned to the Nav2 global frame.
2. Whether `set_home` should also support setting home from a passed pose (e.g. an RViz tool) rather than only "current ego pose."
3. Exact reach/are-we-home signal: reuse `scenario_selector`'s off-road goal-reached, vs. compute it in `return_home_node` from ego + home + a stopped check.
4. Whether `return_home_node` should request autonomous engage, or assume the operator/stack is already engaged (matters for the future comms-loss failsafe).
