# Teach & Repeat — Return To Home Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Let a driver record a manually-driven path, then autonomously drive back to the start ("Return To Home") by retracing the path in reverse via Nav2.

**Architecture:** A pure `RouteRecorderCore` (ROS-free, gtest) owns the breadcrumb buffer, the drop policy, and the reverse+flip transform. A `route_recorder_node` wraps it, hosts the operator services, and orchestrates the return. On return, the reversed+flipped waypoints are sent to a `nav2_navigate_through_poses_bridge` (Nav2 `NavigateThroughPoses` action client); Nav2's controller emits `/cmd_vel`, which a `cmd_vel_to_control_bridge` converts to `autoware_control_msgs/Control` on `vehicle_cmd_gate`'s external input, with operation mode switched to `REMOTE` for the duration. Abort/failure safe-stops and reverts to manual.

**Tech Stack:** C++17, ROS 2 (`rclcpp`, `rclcpp_action`), Nav2 (`nav2_msgs`), `autoware_control_msgs`, `autoware_vehicle_msgs`, `autoware_adapi_v1_msgs`, gtest, RViz (`rviz_common`/Qt).

## Global Constraints

- **Build/test only inside the `autoware` devcontainer**, never on the host (see project memory `docker-devcontainer-workflow`). All `colcon`/`ros2` commands below assume a shell inside the container with `source /opt/ros/$ROS_DISTRO/setup.bash` and `source install/setup.bash` already done.
- **Package root:** `src/launcher/autoware_launch/tier4_universe_launch/` (downstream `autoware_launch` checkout). The three packages are `autoware_nav2_offroad`, `autoware_nav2_offroad_msgs`, `autoware_nav2_offroad_rviz_plugin`. Work happens on branch `feat/nav2-offroad-launch-integration` (the active integration branch).
- **Copyright header** (verbatim, top of every new `.cpp`/`.hpp`): the Apache-2.0 block beginning `// Copyright 2026 Maciej Krupka maciej.krupka@put.poznan.pl` — copy it from `src/mode_manager_core.cpp`.
- **Namespace:** `autoware::nav2_offroad` for core/node C++; `autoware::nav2_offroad::rviz_plugin` for the panel.
- **Pattern:** pure logic → a `*_core` library with gtest; ROS I/O → a thin `*_node` executable. Mirror `mode_manager_core` / `trajectory_mode_manager_node`.
- **Lints:** `pre-commit run -a` must pass (clang-format, clang-tidy bits, cpplint, ament_copyright). New msg fields use `snake_case`; constants `UPPER_SNAKE`.
- **Reuse `Pose2d`** (`x`, `y`, `yaw`) from `autoware_nav2_offroad/mode_manager_core.hpp` for core geometry — do not redefine it.
- **v1 scope:** in-memory single route; no disk persistence; reverse-only (no forward repeat). Do not add features beyond this plan.

Per-task build (incremental):
```bash
colcon build --symlink-install --packages-up-to autoware_nav2_offroad_msgs autoware_nav2_offroad autoware_nav2_offroad_rviz_plugin
```
Per-task gtest:
```bash
colcon test --packages-select autoware_nav2_offroad --ctest-args -R <test_name> && colcon test-result --verbose
```

---

### Task 1: Messages (`TaughtRouteState`, `TaughtRouteDebug`)

**Files:**
- Create: `autoware_nav2_offroad_msgs/msg/TaughtRouteState.msg`
- Create: `autoware_nav2_offroad_msgs/msg/TaughtRouteDebug.msg`
- Modify: `autoware_nav2_offroad_msgs/CMakeLists.txt`
- Modify: `autoware_nav2_offroad_msgs/package.xml`

**Interfaces:**
- Produces: `autoware_nav2_offroad_msgs/msg/TaughtRouteState`, `autoware_nav2_offroad_msgs/msg/TaughtRouteDebug` (consumed by Tasks 3, 6, 7).

- [ ] **Step 1: Write `TaughtRouteState.msg`**

```
# Operator-facing state of the teach & return-to-home feature.
std_msgs/Header header

bool recording
uint32 breadcrumb_count
float64 route_length_m
bool has_route
geometry_msgs/Pose home_pose
bool return_active

# return_result
uint8 NONE=0
uint8 IN_PROGRESS=1
uint8 SUCCEEDED=2
uint8 ABORTED=3
uint8 FAILED=4
uint8 return_result
```

- [ ] **Step 2: Write `TaughtRouteDebug.msg`**

```
# Machine-readable debug counterpart (plotting / rosbag).
std_msgs/Header header

uint32 breadcrumb_count
float64 route_length_m
float64 distance_since_last_breadcrumb_m
float64 heading_since_last_breadcrumb_deg

# last_drop_trigger
uint8 TRIGGER_NONE=0
uint8 TRIGGER_DISTANCE=1
uint8 TRIGGER_HEADING=2
uint8 last_drop_trigger

bool return_active
uint32 current_waypoint_index
float64 distance_to_home_m
float64 cmd_vel_age_s
string operation_mode
```

- [ ] **Step 3: Register the messages and add `geometry_msgs` + `std_msgs`**

In `CMakeLists.txt`, add to `rosidl_generate_interfaces` the two new `msg/...` lines and extend `DEPENDENCIES`:

```cmake
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TrajectoryModeState.msg"
  "msg/TrajectoryModeDebug.msg"
  "msg/TaughtRouteState.msg"
  "msg/TaughtRouteDebug.msg"
  "srv/ChangeTrajectoryMode.srv"
  DEPENDENCIES
  builtin_interfaces
  geometry_msgs
  std_msgs
)
```

In `package.xml`, add after the `builtin_interfaces` depend:

```xml
  <depend>geometry_msgs</depend>
  <depend>std_msgs</depend>
```

- [ ] **Step 4: Build and verify the messages generate**

Run:
```bash
colcon build --symlink-install --packages-select autoware_nav2_offroad_msgs
source install/setup.bash
ros2 interface show autoware_nav2_offroad_msgs/msg/TaughtRouteState
```
Expected: build succeeds; the message definition prints with all fields.

- [ ] **Step 5: Commit**

```bash
git add autoware_nav2_offroad_msgs/
git commit -m "feat(nav2_offroad_msgs): add TaughtRouteState and TaughtRouteDebug for return-to-home"
```

---

### Task 2: `RouteRecorderCore` (pure logic, TDD)

**Files:**
- Create: `autoware_nav2_offroad/include/autoware_nav2_offroad/route_recorder_core.hpp`
- Create: `autoware_nav2_offroad/src/route_recorder_core.cpp`
- Create: `autoware_nav2_offroad/test/test_route_recorder_core.cpp`
- Modify: `autoware_nav2_offroad/CMakeLists.txt`

**Interfaces:**
- Consumes: `autoware::nav2_offroad::Pose2d` from `mode_manager_core.hpp`.
- Produces (used by Tasks 3, 6):
  - `struct RecorderParams { double min_distance_m{0.5}; double min_heading_deg{10.0}; };`
  - `enum class DropTrigger { NONE=0, DISTANCE=1, HEADING=2 };`
  - class `RouteRecorderCore` with:
    - `explicit RouteRecorderCore(RecorderParams params);`
    - `void startRecording(const Pose2d & home);`
    - `void stopRecording();`
    - `void clear();`
    - `DropTrigger offer(const Pose2d & pose);` — returns the trigger that fired (or `NONE`); only appends while `recording()`.
    - `bool recording() const;`
    - `bool hasRoute() const;` — `!recording() && breadcrumbCount() >= 2`.
    - `std::size_t breadcrumbCount() const;`
    - `double routeLengthM() const;`
    - `Pose2d home() const;`
    - `const std::vector<Pose2d> & breadcrumbs() const;`
    - `std::vector<Pose2d> reverseAndFlip() const;` — breadcrumbs reversed, each `yaw += M_PI` normalized to (-pi, pi]; empty if `!hasRoute()`.
    - `double distanceSinceLast() const;`
    - `double headingSinceLastDeg() const;`

- [ ] **Step 1: Write the failing tests**

`test/test_route_recorder_core.cpp`:

```cpp
// Copyright 2026 Maciej Krupka maciej.krupka@put.poznan.pl
// ... (full Apache-2.0 header copied from src/mode_manager_core.cpp)
#include "autoware_nav2_offroad/route_recorder_core.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

namespace
{
using autoware::nav2_offroad::DropTrigger;
using autoware::nav2_offroad::Pose2d;
using autoware::nav2_offroad::RecorderParams;
using autoware::nav2_offroad::RouteRecorderCore;

RouteRecorderCore makeRec()
{
  RecorderParams p;
  p.min_distance_m = 1.0;
  p.min_heading_deg = 30.0;
  return RouteRecorderCore(p);
}

TEST(RouteRecorderCore, NoBreadcrumbsBeforeStart)
{
  auto rec = makeRec();
  EXPECT_EQ(rec.offer({5.0, 5.0, 0.0}), DropTrigger::NONE);
  EXPECT_EQ(rec.breadcrumbCount(), 0u);
  EXPECT_FALSE(rec.recording());
}

TEST(RouteRecorderCore, StartCapturesHomeAsFirstBreadcrumb)
{
  auto rec = makeRec();
  rec.startRecording({1.0, 2.0, 0.0});
  EXPECT_TRUE(rec.recording());
  EXPECT_EQ(rec.breadcrumbCount(), 1u);
  EXPECT_DOUBLE_EQ(rec.home().x, 1.0);
  EXPECT_DOUBLE_EQ(rec.home().y, 2.0);
}

TEST(RouteRecorderCore, DistanceTriggerDropsBreadcrumb)
{
  auto rec = makeRec();
  rec.startRecording({0.0, 0.0, 0.0});
  EXPECT_EQ(rec.offer({0.5, 0.0, 0.0}), DropTrigger::NONE);  // < 1.0 m
  EXPECT_EQ(rec.breadcrumbCount(), 1u);
  EXPECT_EQ(rec.offer({1.2, 0.0, 0.0}), DropTrigger::DISTANCE);  // >= 1.0 m
  EXPECT_EQ(rec.breadcrumbCount(), 2u);
}

TEST(RouteRecorderCore, HeadingTriggerDropsBreadcrumb)
{
  auto rec = makeRec();
  rec.startRecording({0.0, 0.0, 0.0});
  // Same spot, yaw change > 30 deg.
  EXPECT_EQ(rec.offer({0.0, 0.0, 0.6}), DropTrigger::HEADING);  // 0.6 rad ~ 34 deg
  EXPECT_EQ(rec.breadcrumbCount(), 2u);
}

TEST(RouteRecorderCore, RouteLengthSumsSegments)
{
  auto rec = makeRec();
  rec.startRecording({0.0, 0.0, 0.0});
  rec.offer({2.0, 0.0, 0.0});
  rec.offer({2.0, 3.0, 0.0});
  rec.stopRecording();
  EXPECT_NEAR(rec.routeLengthM(), 5.0, 1e-9);
}

TEST(RouteRecorderCore, HasRouteRequiresStopAndTwoBreadcrumbs)
{
  auto rec = makeRec();
  rec.startRecording({0.0, 0.0, 0.0});
  rec.offer({2.0, 0.0, 0.0});
  EXPECT_FALSE(rec.hasRoute());  // still recording
  rec.stopRecording();
  EXPECT_TRUE(rec.hasRoute());
}

TEST(RouteRecorderCore, ReverseAndFlipReversesOrderAndFlipsYaw)
{
  auto rec = makeRec();
  rec.startRecording({0.0, 0.0, 0.0});
  rec.offer({2.0, 0.0, 0.0});
  rec.offer({4.0, 0.0, 0.0});
  rec.stopRecording();
  const auto wp = rec.reverseAndFlip();
  ASSERT_EQ(wp.size(), 3u);
  EXPECT_DOUBLE_EQ(wp.front().x, 4.0);   // starts at the far end
  EXPECT_DOUBLE_EQ(wp.back().x, 0.0);    // ends at home
  EXPECT_NEAR(std::abs(wp.front().yaw), M_PI, 1e-9);  // flipped 180 deg
}

TEST(RouteRecorderCore, ReverseAndFlipEmptyWithoutRoute)
{
  auto rec = makeRec();
  rec.startRecording({0.0, 0.0, 0.0});
  EXPECT_TRUE(rec.reverseAndFlip().empty());  // only home, not stopped
}

TEST(RouteRecorderCore, ClearResetsEverything)
{
  auto rec = makeRec();
  rec.startRecording({0.0, 0.0, 0.0});
  rec.offer({2.0, 0.0, 0.0});
  rec.stopRecording();
  rec.clear();
  EXPECT_EQ(rec.breadcrumbCount(), 0u);
  EXPECT_FALSE(rec.hasRoute());
  EXPECT_FALSE(rec.recording());
}
```

- [ ] **Step 2: Add the header**

`include/autoware_nav2_offroad/route_recorder_core.hpp`:

```cpp
// Copyright 2026 Maciej Krupka maciej.krupka@put.poznan.pl
// ... (full Apache-2.0 header)
#ifndef AUTOWARE_NAV2_OFFROAD__ROUTE_RECORDER_CORE_HPP_
#define AUTOWARE_NAV2_OFFROAD__ROUTE_RECORDER_CORE_HPP_

#include "autoware_nav2_offroad/mode_manager_core.hpp"  // Pose2d

#include <cstddef>
#include <vector>

namespace autoware::nav2_offroad
{
struct RecorderParams
{
  double min_distance_m{0.5};
  double min_heading_deg{10.0};
};

enum class DropTrigger { NONE = 0, DISTANCE = 1, HEADING = 2 };

class RouteRecorderCore
{
public:
  explicit RouteRecorderCore(RecorderParams params);

  void startRecording(const Pose2d & home);
  void stopRecording();
  void clear();
  DropTrigger offer(const Pose2d & pose);

  bool recording() const { return recording_; }
  bool hasRoute() const;
  std::size_t breadcrumbCount() const { return breadcrumbs_.size(); }
  double routeLengthM() const;
  Pose2d home() const { return home_; }
  const std::vector<Pose2d> & breadcrumbs() const { return breadcrumbs_; }
  std::vector<Pose2d> reverseAndFlip() const;
  double distanceSinceLast() const { return distance_since_last_m_; }
  double headingSinceLastDeg() const { return heading_since_last_deg_; }

private:
  RecorderParams params_;
  bool recording_{false};
  Pose2d home_{};
  std::vector<Pose2d> breadcrumbs_{};
  double distance_since_last_m_{0.0};
  double heading_since_last_deg_{0.0};
};
}  // namespace autoware::nav2_offroad
#endif  // AUTOWARE_NAV2_OFFROAD__ROUTE_RECORDER_CORE_HPP_
```

- [ ] **Step 3: Run tests to verify they fail to compile/link**

Run:
```bash
colcon build --symlink-install --packages-select autoware_nav2_offroad
```
Expected: FAIL — `route_recorder_core.cpp` not yet present / undefined symbols.

- [ ] **Step 4: Implement `route_recorder_core.cpp`**

```cpp
// Copyright 2026 Maciej Krupka maciej.krupka@put.poznan.pl
// ... (full Apache-2.0 header)
#include "autoware_nav2_offroad/route_recorder_core.hpp"

#include <cmath>

namespace autoware::nav2_offroad
{
namespace
{
double normalizeAngle(double a)
{
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a <= -M_PI) a += 2.0 * M_PI;
  return a;
}
}  // namespace

RouteRecorderCore::RouteRecorderCore(RecorderParams params) : params_(params) {}

void RouteRecorderCore::startRecording(const Pose2d & home)
{
  breadcrumbs_.clear();
  home_ = home;
  breadcrumbs_.push_back(home);
  recording_ = true;
  distance_since_last_m_ = 0.0;
  heading_since_last_deg_ = 0.0;
}

void RouteRecorderCore::stopRecording() { recording_ = false; }

void RouteRecorderCore::clear()
{
  breadcrumbs_.clear();
  home_ = Pose2d{};
  recording_ = false;
  distance_since_last_m_ = 0.0;
  heading_since_last_deg_ = 0.0;
}

DropTrigger RouteRecorderCore::offer(const Pose2d & pose)
{
  if (!recording_ || breadcrumbs_.empty()) return DropTrigger::NONE;
  const auto & last = breadcrumbs_.back();
  const double d = std::hypot(pose.x - last.x, pose.y - last.y);
  const double dyaw_deg = std::abs(normalizeAngle(pose.yaw - last.yaw)) * 180.0 / M_PI;
  distance_since_last_m_ = d;
  heading_since_last_deg_ = dyaw_deg;
  if (d >= params_.min_distance_m) {
    breadcrumbs_.push_back(pose);
    distance_since_last_m_ = 0.0;
    heading_since_last_deg_ = 0.0;
    return DropTrigger::DISTANCE;
  }
  if (dyaw_deg >= params_.min_heading_deg) {
    breadcrumbs_.push_back(pose);
    distance_since_last_m_ = 0.0;
    heading_since_last_deg_ = 0.0;
    return DropTrigger::HEADING;
  }
  return DropTrigger::NONE;
}

bool RouteRecorderCore::hasRoute() const { return !recording_ && breadcrumbs_.size() >= 2; }

double RouteRecorderCore::routeLengthM() const
{
  double sum = 0.0;
  for (std::size_t i = 1; i < breadcrumbs_.size(); ++i) {
    sum += std::hypot(
      breadcrumbs_[i].x - breadcrumbs_[i - 1].x, breadcrumbs_[i].y - breadcrumbs_[i - 1].y);
  }
  return sum;
}

std::vector<Pose2d> RouteRecorderCore::reverseAndFlip() const
{
  std::vector<Pose2d> out;
  if (!hasRoute()) return out;
  out.reserve(breadcrumbs_.size());
  for (auto it = breadcrumbs_.rbegin(); it != breadcrumbs_.rend(); ++it) {
    out.push_back({it->x, it->y, normalizeAngle(it->yaw + M_PI)});
  }
  return out;
}
}  // namespace autoware::nav2_offroad
```

- [ ] **Step 5: Wire the library and test into `CMakeLists.txt`**

Add the library (after the `mode_manager_core` library block):
```cmake
add_library(autoware_nav2_offroad_route_recorder_core
  src/route_recorder_core.cpp
)
target_include_directories(autoware_nav2_offroad_route_recorder_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
```
Add to the `install(TARGETS ...)` list: `autoware_nav2_offroad_route_recorder_core`.
Add the gtest inside `if(BUILD_TESTING)`:
```cmake
  ament_add_gtest(test_route_recorder_core
    test/test_route_recorder_core.cpp
  )
  if(TARGET test_route_recorder_core)
    target_link_libraries(test_route_recorder_core
      autoware_nav2_offroad_route_recorder_core
    )
    target_include_directories(test_route_recorder_core PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
    )
  endif()
```

- [ ] **Step 6: Run tests to verify they pass**

Run:
```bash
colcon build --symlink-install --packages-select autoware_nav2_offroad
colcon test --packages-select autoware_nav2_offroad --ctest-args -R test_route_recorder_core
colcon test-result --verbose
```
Expected: all `RouteRecorderCore` tests PASS.

- [ ] **Step 7: Commit**

```bash
git add autoware_nav2_offroad/include autoware_nav2_offroad/src autoware_nav2_offroad/test autoware_nav2_offroad/CMakeLists.txt
git commit -m "feat(nav2_offroad): add RouteRecorderCore (breadcrumb buffer, drop policy, reverse+flip)"
```

---

### Task 3: `route_recorder_node` — recording subset

Implements teach-phase only: subscribe to ego, host start/stop/clear services, publish status/debug/events/markers. `return_home`/`abort_return` are added in Task 6.

**Files:**
- Create: `autoware_nav2_offroad/src/route_recorder_node.cpp`
- Modify: `autoware_nav2_offroad/CMakeLists.txt`
- Modify: `autoware_nav2_offroad/package.xml`
- Create: `autoware_nav2_offroad/config/route_recorder.param.yaml`

**Interfaces:**
- Consumes: `RouteRecorderCore` (Task 2), `TaughtRouteState`/`TaughtRouteDebug` (Task 1).
- Produces (used by Tasks 6, 7):
  - Services: `~/start_recording`, `~/stop_recording`, `~/clear_route` (`std_srvs/srv/Trigger`).
  - Topics: `~/status` (`TaughtRouteState`), `~/debug` (`TaughtRouteDebug`), `~/events` (`std_msgs/String`, transient_local depth 10), `~/markers` (`visualization_msgs/MarkerArray`).
  - Subscribes: `~/input/kinematic_state` remapped to `/localization/kinematic_state` (`nav_msgs/Odometry`).
  - Member helpers (referenced in Task 6): `publishStatus()`, `publishEvent(const std::string & event)`, `RouteRecorderCore core_`, `bool ego_valid_`, `Pose2d ego_pose_`.

- [ ] **Step 1: Write the param file**

`config/route_recorder.param.yaml`:
```yaml
/**:
  ros__parameters:
    min_distance_m: 0.5
    min_heading_deg: 10.0
    publish_rate_hz: 10.0
    verbose: false
```

- [ ] **Step 2: Implement the node (recording subset)**

`src/route_recorder_node.cpp` (key structure — full file):

```cpp
// Copyright 2026 Maciej Krupka maciej.krupka@put.poznan.pl
// ... (full Apache-2.0 header)
#include "autoware_nav2_offroad/route_recorder_core.hpp"

#include <rclcpp/rclcpp.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <autoware_nav2_offroad_msgs/msg/taught_route_debug.hpp>
#include <autoware_nav2_offroad_msgs/msg/taught_route_state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <memory>
#include <string>

namespace autoware::nav2_offroad
{
class RouteRecorderNode : public rclcpp::Node
{
public:
  RouteRecorderNode()
  : Node("route_recorder"),
    core_(RecorderParams{
      declare_parameter<double>("min_distance_m", 0.5),
      declare_parameter<double>("min_heading_deg", 10.0)})
  {
    verbose_ = declare_parameter<bool>("verbose", false);
    const double rate = declare_parameter<double>("publish_rate_hz", 10.0);

    sub_ego_ = create_subscription<nav_msgs::msg::Odometry>(
      "~/input/kinematic_state", rclcpp::QoS(1),
      std::bind(&RouteRecorderNode::onEgo, this, std::placeholders::_1));

    pub_status_ = create_publisher<autoware_nav2_offroad_msgs::msg::TaughtRouteState>(
      "~/status", rclcpp::QoS(1));
    pub_debug_ = create_publisher<autoware_nav2_offroad_msgs::msg::TaughtRouteDebug>(
      "~/debug", rclcpp::QoS(1));
    pub_events_ = create_publisher<std_msgs::msg::String>(
      "~/events", rclcpp::QoS(10).transient_local());
    pub_markers_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "~/markers", rclcpp::QoS(1));

    srv_start_ = create_service<std_srvs::srv::Trigger>(
      "~/start_recording", std::bind(&RouteRecorderNode::onStart, this,
        std::placeholders::_1, std::placeholders::_2));
    srv_stop_ = create_service<std_srvs::srv::Trigger>(
      "~/stop_recording", std::bind(&RouteRecorderNode::onStop, this,
        std::placeholders::_1, std::placeholders::_2));
    srv_clear_ = create_service<std_srvs::srv::Trigger>(
      "~/clear_route", std::bind(&RouteRecorderNode::onClear, this,
        std::placeholders::_1, std::placeholders::_2));

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate),
      std::bind(&RouteRecorderNode::onTimer, this));
  }

private:
  void onEgo(nav_msgs::msg::Odometry::ConstSharedPtr msg)
  {
    ego_valid_ = true;
    ego_pose_.x = msg->pose.pose.position.x;
    ego_pose_.y = msg->pose.pose.position.y;
    ego_pose_.yaw = tf2::getYaw(msg->pose.pose.orientation);
    last_ego_quat_ = msg->pose.pose.orientation;
    if (core_.recording()) {
      const auto trig = core_.offer(ego_pose_);
      last_trigger_ = trig;
      if (trig != DropTrigger::NONE && verbose_) {
        RCLCPP_DEBUG(get_logger(), "breadcrumb %zu dropped (%s)", core_.breadcrumbCount(),
          trig == DropTrigger::DISTANCE ? "distance" : "heading");
      }
    }
  }

  void onStart(const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr res)
  {
    if (!ego_valid_) { res->success = false; res->message = "no ego pose"; return; }
    core_.startRecording(ego_pose_);
    home_quat_ = last_ego_quat_;
    publishEvent("RECORDING_STARTED");
    publishEvent("HOME_SET");
    RCLCPP_INFO(get_logger(), "recording started; home=(%.2f, %.2f)", ego_pose_.x, ego_pose_.y);
    res->success = true; res->message = "recording";
  }

  void onStop(const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr res)
  {
    core_.stopRecording();
    publishEvent("RECORDING_STOPPED");
    RCLCPP_INFO(get_logger(), "recording stopped; %zu breadcrumbs, %.1f m",
      core_.breadcrumbCount(), core_.routeLengthM());
    res->success = true; res->message = "stopped";
  }

  void onClear(const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr res)
  {
    core_.clear();
    publishEvent("ROUTE_CLEARED");
    res->success = true; res->message = "cleared";
  }

  void onTimer() { publishStatus(); publishDebug(); publishMarkers(); }

  void publishEvent(const std::string & event)
  {
    std_msgs::msg::String m; m.data = event; pub_events_->publish(m);
    RCLCPP_INFO(get_logger(), "[event] %s", event.c_str());
  }

  void publishStatus()
  {
    autoware_nav2_offroad_msgs::msg::TaughtRouteState s;
    s.header.stamp = now();
    s.recording = core_.recording();
    s.breadcrumb_count = static_cast<uint32_t>(core_.breadcrumbCount());
    s.route_length_m = core_.routeLengthM();
    s.has_route = core_.hasRoute();
    s.home_pose.position.x = core_.home().x;
    s.home_pose.position.y = core_.home().y;
    s.home_pose.orientation = home_quat_;
    s.return_active = return_active_;        // false until Task 6
    s.return_result = return_result_;        // NONE until Task 6
    pub_status_->publish(s);
  }

  void publishDebug()
  {
    autoware_nav2_offroad_msgs::msg::TaughtRouteDebug d;
    d.header.stamp = now();
    d.breadcrumb_count = static_cast<uint32_t>(core_.breadcrumbCount());
    d.route_length_m = core_.routeLengthM();
    d.distance_since_last_breadcrumb_m = core_.distanceSinceLast();
    d.heading_since_last_breadcrumb_deg = core_.headingSinceLastDeg();
    d.last_drop_trigger = static_cast<uint8_t>(last_trigger_);
    d.return_active = return_active_;
    pub_debug_->publish(d);
  }

  void publishMarkers();  // breadcrumb LINE_STRIP + home SPHERE; see Step 3.

  // core + state
  RouteRecorderCore core_;
  bool verbose_{false};
  bool ego_valid_{false};
  Pose2d ego_pose_{};
  geometry_msgs::msg::Quaternion last_ego_quat_{};
  geometry_msgs::msg::Quaternion home_quat_{};
  DropTrigger last_trigger_{DropTrigger::NONE};
  bool return_active_{false};
  uint8_t return_result_{0};  // TaughtRouteState::NONE

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_ego_;
  rclcpp::Publisher<autoware_nav2_offroad_msgs::msg::TaughtRouteState>::SharedPtr pub_status_;
  rclcpp::Publisher<autoware_nav2_offroad_msgs::msg::TaughtRouteDebug>::SharedPtr pub_debug_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_events_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_start_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_stop_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_clear_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace autoware::nav2_offroad

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<autoware::nav2_offroad::RouteRecorderNode>());
  rclcpp::shutdown();
  return 0;
}
```

- [ ] **Step 3: Implement `publishMarkers()`**

Append the definition (inside the class or out-of-line). Frame `map`:
```cpp
void RouteRecorderNode::publishMarkers()
{
  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker line;
  line.header.frame_id = "map";
  line.header.stamp = now();
  line.ns = "breadcrumbs";
  line.id = 0;
  line.type = visualization_msgs::msg::Marker::LINE_STRIP;
  line.action = visualization_msgs::msg::Marker::ADD;
  line.scale.x = 0.2;
  line.color.g = 1.0; line.color.a = 1.0;
  for (const auto & b : core_.breadcrumbs()) {
    geometry_msgs::msg::Point p; p.x = b.x; p.y = b.y; line.points.push_back(p);
  }
  arr.markers.push_back(line);

  visualization_msgs::msg::Marker home;
  home.header = line.header;
  home.ns = "home"; home.id = 1;
  home.type = visualization_msgs::msg::Marker::SPHERE;
  home.action = core_.breadcrumbCount() > 0 ? visualization_msgs::msg::Marker::ADD
                                            : visualization_msgs::msg::Marker::DELETE;
  home.pose.position.x = core_.home().x;
  home.pose.position.y = core_.home().y;
  home.scale.x = home.scale.y = home.scale.z = 0.8;
  home.color.r = 1.0; home.color.b = 1.0; home.color.a = 1.0;
  arr.markers.push_back(home);
  pub_markers_->publish(arr);
}
```
(If defined out-of-line, move the inline `publishMarkers();` declaration accordingly; otherwise inline it in the class body.)

- [ ] **Step 4: Wire executable into `CMakeLists.txt` and deps into `package.xml`**

`CMakeLists.txt`:
```cmake
add_executable(route_recorder_node
  src/route_recorder_node.cpp
)
target_link_libraries(route_recorder_node
  autoware_nav2_offroad_route_recorder_core
)
target_include_directories(route_recorder_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
ament_target_dependencies(route_recorder_node
  autoware_nav2_offroad_msgs
  geometry_msgs
  nav_msgs
  rclcpp
  std_msgs
  std_srvs
  tf2
  tf2_geometry_msgs
  visualization_msgs
)
```
Add `route_recorder_node` to `install(TARGETS ...)`.

`package.xml` — confirm these `<depend>` entries exist (add any missing): `nav_msgs`, `std_msgs`, `std_srvs`, `geometry_msgs`, `tf2`, `tf2_geometry_msgs`, `visualization_msgs`, `autoware_nav2_offroad_msgs`.

- [ ] **Step 5: Build**

Run:
```bash
colcon build --symlink-install --packages-up-to autoware_nav2_offroad
```
Expected: build succeeds.

- [ ] **Step 6: Smoke test (recording)**

In one shell run the node; in another drive the topic and call services:
```bash
ros2 run autoware_nav2_offroad route_recorder_node --ros-args \
  -r ~/input/kinematic_state:=/localization/kinematic_state &
# feed two poses
ros2 topic pub -r 5 /localization/kinematic_state nav_msgs/msg/Odometry \
  "{header: {frame_id: map}, pose: {pose: {position: {x: 0.0, y: 0.0}, orientation: {w: 1.0}}}}" &
ros2 service call /route_recorder/start_recording std_srvs/srv/Trigger
ros2 topic echo --once /route_recorder/status
ros2 service call /route_recorder/stop_recording std_srvs/srv/Trigger
ros2 topic echo --once /route_recorder/events
pkill -f route_recorder_node; pkill -f "topic pub"
```
Expected: `status` shows `recording: true` then `has_route: true`; `events` carries `RECORDING_STARTED`. (Per project memory: always `pkill` stray nodes after a smoke test.)

- [ ] **Step 7: Commit**

```bash
git add autoware_nav2_offroad/src/route_recorder_node.cpp autoware_nav2_offroad/config/route_recorder.param.yaml autoware_nav2_offroad/CMakeLists.txt autoware_nav2_offroad/package.xml
git commit -m "feat(nav2_offroad): add route_recorder_node (teach-phase recording + observability)"
```

---

### Task 4: `cmd_vel_to_control_bridge` (bicycle-model core + node)

**Files:**
- Create: `autoware_nav2_offroad/include/autoware_nav2_offroad/cmd_vel_to_control.hpp`
- Create: `autoware_nav2_offroad/src/cmd_vel_to_control.cpp`
- Create: `autoware_nav2_offroad/test/test_cmd_vel_to_control.cpp`
- Create: `autoware_nav2_offroad/src/cmd_vel_to_control_bridge_node.cpp`
- Modify: `autoware_nav2_offroad/CMakeLists.txt`, `package.xml`
- Create: `autoware_nav2_offroad/config/cmd_vel_to_control.param.yaml`

**Interfaces:**
- Produces (used by Task 6):
  - `struct BicycleParams { double wheelbase_m{2.7}; double max_steer_rad{0.6}; double min_speed_for_steer_mps{0.1}; };`
  - `struct ControlOut { double velocity_mps; double steering_tire_angle_rad; };`
  - `ControlOut twistToControl(double v_mps, double omega_radps, const BicycleParams & p, double last_steer_rad);`
  - Node enable/disable via `~/enable` (`std_srvs/srv/SetBool`); publishes `autoware_control_msgs/Control` on `~/output/control_cmd` and `autoware_vehicle_msgs/GearCommand` on `~/output/gear_cmd`; subscribes `~/input/cmd_vel` (`geometry_msgs/Twist`).

- [ ] **Step 1: Write the failing tests**

`test/test_cmd_vel_to_control.cpp`:
```cpp
// Copyright 2026 Maciej Krupka maciej.krupka@put.poznan.pl
// ... (Apache-2.0 header)
#include "autoware_nav2_offroad/cmd_vel_to_control.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace
{
using autoware::nav2_offroad::BicycleParams;
using autoware::nav2_offroad::twistToControl;

TEST(TwistToControl, StraightLineZeroSteer)
{
  BicycleParams p;
  const auto c = twistToControl(2.0, 0.0, p, 0.0);
  EXPECT_DOUBLE_EQ(c.velocity_mps, 2.0);
  EXPECT_NEAR(c.steering_tire_angle_rad, 0.0, 1e-9);
}

TEST(TwistToControl, BicycleModelSteer)
{
  BicycleParams p; p.wheelbase_m = 2.0;
  // delta = atan(L * omega / v) = atan(2 * 0.5 / 2.0) = atan(0.5)
  const auto c = twistToControl(2.0, 0.5, p, 0.0);
  EXPECT_NEAR(c.steering_tire_angle_rad, std::atan(0.5), 1e-9);
}

TEST(TwistToControl, ClampsToMaxSteer)
{
  BicycleParams p; p.wheelbase_m = 2.0; p.max_steer_rad = 0.3;
  const auto c = twistToControl(0.5, 5.0, p, 0.0);
  EXPECT_NEAR(c.steering_tire_angle_rad, 0.3, 1e-9);
}

TEST(TwistToControl, ZeroSpeedHoldsLastSteer)
{
  BicycleParams p; p.min_speed_for_steer_mps = 0.1;
  const auto c = twistToControl(0.0, 1.0, p, 0.25);
  EXPECT_DOUBLE_EQ(c.steering_tire_angle_rad, 0.25);  // holds last
  EXPECT_DOUBLE_EQ(c.velocity_mps, 0.0);
}
}  // namespace
```

- [ ] **Step 2: Header**

`include/autoware_nav2_offroad/cmd_vel_to_control.hpp`:
```cpp
// Copyright 2026 Maciej Krupka maciej.krupka@put.poznan.pl
// ... (Apache-2.0 header)
#ifndef AUTOWARE_NAV2_OFFROAD__CMD_VEL_TO_CONTROL_HPP_
#define AUTOWARE_NAV2_OFFROAD__CMD_VEL_TO_CONTROL_HPP_

namespace autoware::nav2_offroad
{
struct BicycleParams
{
  double wheelbase_m{2.7};
  double max_steer_rad{0.6};
  double min_speed_for_steer_mps{0.1};
};
struct ControlOut
{
  double velocity_mps{0.0};
  double steering_tire_angle_rad{0.0};
};
ControlOut twistToControl(
  double v_mps, double omega_radps, const BicycleParams & p, double last_steer_rad);
}  // namespace autoware::nav2_offroad
#endif  // AUTOWARE_NAV2_OFFROAD__CMD_VEL_TO_CONTROL_HPP_
```

- [ ] **Step 3: Run to verify fail**

Run: `colcon build --symlink-install --packages-select autoware_nav2_offroad`
Expected: FAIL — `cmd_vel_to_control.cpp` undefined.

- [ ] **Step 4: Implement `cmd_vel_to_control.cpp`**

```cpp
// Copyright 2026 Maciej Krupka maciej.krupka@put.poznan.pl
// ... (Apache-2.0 header)
#include "autoware_nav2_offroad/cmd_vel_to_control.hpp"

#include <algorithm>
#include <cmath>

namespace autoware::nav2_offroad
{
ControlOut twistToControl(
  double v_mps, double omega_radps, const BicycleParams & p, double last_steer_rad)
{
  ControlOut out;
  out.velocity_mps = v_mps;
  if (std::abs(v_mps) < p.min_speed_for_steer_mps) {
    out.steering_tire_angle_rad = last_steer_rad;  // avoid divide-by-~0; hold
    return out;
  }
  double delta = std::atan(p.wheelbase_m * omega_radps / v_mps);
  delta = std::clamp(delta, -p.max_steer_rad, p.max_steer_rad);
  out.steering_tire_angle_rad = delta;
  return out;
}
}  // namespace autoware::nav2_offroad
```

- [ ] **Step 5: Implement the bridge node**

`src/cmd_vel_to_control_bridge_node.cpp` (full file): subscribe `~/input/cmd_vel`, when enabled publish `Control` + forward `GearCommand`; track `last_steer_`. Key body:
```cpp
// Copyright 2026 Maciej Krupka maciej.krupka@put.poznan.pl
// ... (Apache-2.0 header)
#include "autoware_nav2_offroad/cmd_vel_to_control.hpp"

#include <rclcpp/rclcpp.hpp>

#include <autoware_control_msgs/msg/control.hpp>
#include <autoware_vehicle_msgs/msg/gear_command.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <memory>

namespace autoware::nav2_offroad
{
class CmdVelToControlBridge : public rclcpp::Node
{
public:
  CmdVelToControlBridge() : Node("cmd_vel_to_control_bridge")
  {
    params_.wheelbase_m = declare_parameter<double>("wheelbase_m", 2.7);
    params_.max_steer_rad = declare_parameter<double>("max_steer_rad", 0.6);
    params_.min_speed_for_steer_mps = declare_parameter<double>("min_speed_for_steer_mps", 0.1);

    pub_ctrl_ = create_publisher<autoware_control_msgs::msg::Control>(
      "~/output/control_cmd", rclcpp::QoS(1));
    pub_gear_ = create_publisher<autoware_vehicle_msgs::msg::GearCommand>(
      "~/output/gear_cmd", rclcpp::QoS(1));
    sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "~/input/cmd_vel", rclcpp::QoS(1),
      std::bind(&CmdVelToControlBridge::onCmdVel, this, std::placeholders::_1));
    srv_enable_ = create_service<std_srvs::srv::SetBool>(
      "~/enable", std::bind(&CmdVelToControlBridge::onEnable, this,
        std::placeholders::_1, std::placeholders::_2));
  }

private:
  void onEnable(const std_srvs::srv::SetBool::Request::SharedPtr req,
    std_srvs::srv::SetBool::Response::SharedPtr res)
  {
    enabled_ = req->data;
    if (!enabled_) last_steer_ = 0.0;
    res->success = true;
    RCLCPP_INFO(get_logger(), "bridge %s", enabled_ ? "ENABLED" : "DISABLED");
  }

  void onCmdVel(geometry_msgs::msg::Twist::ConstSharedPtr msg)
  {
    if (!enabled_) return;
    const auto c = twistToControl(msg->linear.x, msg->angular.z, params_, last_steer_);
    last_steer_ = c.steering_tire_angle_rad;
    autoware_control_msgs::msg::Control ctrl;
    ctrl.stamp = now();
    ctrl.longitudinal.velocity = static_cast<float>(c.velocity_mps);
    ctrl.lateral.steering_tire_angle = static_cast<float>(c.steering_tire_angle_rad);
    pub_ctrl_->publish(ctrl);
    autoware_vehicle_msgs::msg::GearCommand gear;
    gear.stamp = ctrl.stamp;
    gear.command = autoware_vehicle_msgs::msg::GearCommand::DRIVE;
    pub_gear_->publish(gear);
  }

  BicycleParams params_;
  bool enabled_{false};
  double last_steer_{0.0};
  rclcpp::Publisher<autoware_control_msgs::msg::Control>::SharedPtr pub_ctrl_;
  rclcpp::Publisher<autoware_vehicle_msgs::msg::GearCommand>::SharedPtr pub_gear_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr srv_enable_;
};
}  // namespace autoware::nav2_offroad

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<autoware::nav2_offroad::CmdVelToControlBridge>());
  rclcpp::shutdown();
  return 0;
}
```

- [ ] **Step 6: Param file**

`config/cmd_vel_to_control.param.yaml`:
```yaml
/**:
  ros__parameters:
    wheelbase_m: 2.7
    max_steer_rad: 0.6
    min_speed_for_steer_mps: 0.1
```
> Note: set `wheelbase_m` to match the active `vehicle_info`. Wire it from the vehicle params in Task 8's launch file.

- [ ] **Step 7: CMake + package.xml**

`CMakeLists.txt`: add library `autoware_nav2_offroad_cmd_vel_to_control` (src `cmd_vel_to_control.cpp`, public include) to targets + install; add executable `cmd_vel_to_control_bridge_node` linking that library with `ament_target_dependencies(... autoware_control_msgs autoware_vehicle_msgs geometry_msgs rclcpp std_srvs)`; add gtest `test_cmd_vel_to_control` linking the library. Add `cmd_vel_to_control_bridge_node` + library to `install(TARGETS ...)`.
`package.xml`: add `<depend>autoware_control_msgs</depend>` (verify `autoware_vehicle_msgs`, `geometry_msgs`, `std_srvs` already present).

- [ ] **Step 8: Build + test**

Run:
```bash
colcon build --symlink-install --packages-up-to autoware_nav2_offroad
colcon test --packages-select autoware_nav2_offroad --ctest-args -R test_cmd_vel_to_control
colcon test-result --verbose
```
Expected: `TwistToControl` tests PASS.

- [ ] **Step 9: Commit**

```bash
git add autoware_nav2_offroad/include autoware_nav2_offroad/src autoware_nav2_offroad/test autoware_nav2_offroad/config autoware_nav2_offroad/CMakeLists.txt autoware_nav2_offroad/package.xml
git commit -m "feat(nav2_offroad): add cmd_vel_to_control bridge (Twist -> Control via bicycle model)"
```

---

### Task 5: `nav2_navigate_through_poses_bridge` (Nav2 action client)

**Files:**
- Create: `autoware_nav2_offroad/src/nav2_navigate_through_poses_bridge_node.cpp`
- Modify: `autoware_nav2_offroad/CMakeLists.txt`, `package.xml`

**Interfaces:**
- Consumes: a waypoint list on `~/input/waypoints` (`geometry_msgs/PoseArray`, frame `map`), a `~/cancel` (`std_srvs/srv/Trigger`).
- Produces (used by Task 6):
  - On receipt of a non-empty `PoseArray`, sends Nav2 `nav2_msgs::action::NavigateThroughPoses` to the action server `navigate_through_poses`.
  - Publishes `~/feedback/current_waypoint_index` (`std_msgs/UInt32`) and `~/result` (`std_msgs/UInt8`: 0=NONE, 1=ACTIVE, 2=SUCCEEDED, 3=ABORTED, 4=CANCELED) — these map onto Task 6's `return_result`.

- [ ] **Step 1: Implement the action-client node**

`src/nav2_navigate_through_poses_bridge_node.cpp` (full file). Core logic:
```cpp
// Copyright 2026 Maciej Krupka maciej.krupka@put.poznan.pl
// ... (Apache-2.0 header)
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <geometry_msgs/msg/pose_array.hpp>
#include <nav2_msgs/action/navigate_through_poses.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <memory>

namespace autoware::nav2_offroad
{
using NavThroughPoses = nav2_msgs::action::NavigateThroughPoses;
using GoalHandle = rclcpp_action::ClientGoalHandle<NavThroughPoses>;

class NavThroughPosesBridge : public rclcpp::Node
{
public:
  NavThroughPosesBridge() : Node("nav2_navigate_through_poses_bridge")
  {
    client_ = rclcpp_action::create_client<NavThroughPoses>(this, "navigate_through_poses");
    pub_idx_ = create_publisher<std_msgs::msg::UInt32>("~/feedback/current_waypoint_index", 1);
    pub_result_ = create_publisher<std_msgs::msg::UInt8>("~/result", rclcpp::QoS(1).transient_local());
    sub_wp_ = create_subscription<geometry_msgs::msg::PoseArray>(
      "~/input/waypoints", rclcpp::QoS(1),
      std::bind(&NavThroughPosesBridge::onWaypoints, this, std::placeholders::_1));
    srv_cancel_ = create_service<std_srvs::srv::Trigger>(
      "~/cancel", std::bind(&NavThroughPosesBridge::onCancel, this,
        std::placeholders::_1, std::placeholders::_2));
  }

private:
  void publishResult(uint8_t r) { std_msgs::msg::UInt8 m; m.data = r; pub_result_->publish(m); }

  void onWaypoints(geometry_msgs::msg::PoseArray::ConstSharedPtr msg)
  {
    if (msg->poses.empty()) return;
    if (!client_->wait_for_action_server(std::chrono::seconds(5))) {
      RCLCPP_ERROR(get_logger(), "navigate_through_poses server unavailable");
      publishResult(3);  // ABORTED
      return;
    }
    NavThroughPoses::Goal goal;
    for (const auto & p : msg->poses) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = msg->header;  // frame map
      ps.pose = p;
      goal.poses.push_back(ps);
    }
    rclcpp_action::Client<NavThroughPoses>::SendGoalOptions opts;
    opts.feedback_callback =
      [this](GoalHandle::SharedPtr, const std::shared_ptr<const NavThroughPoses::Feedback> fb) {
        std_msgs::msg::UInt32 m;
        m.data = static_cast<uint32_t>(fb->number_of_poses_remaining);
        pub_idx_->publish(m);
      };
    opts.result_callback = [this](const GoalHandle::WrappedResult & r) {
      switch (r.code) {
        case rclcpp_action::ResultCode::SUCCEEDED: publishResult(2); break;
        case rclcpp_action::ResultCode::CANCELED: publishResult(4); break;
        default: publishResult(3); break;  // ABORTED
      }
    };
    publishResult(1);  // ACTIVE
    client_->async_send_goal(goal, opts);
    RCLCPP_INFO(get_logger(), "sent NavigateThroughPoses with %zu poses", goal.poses.size());
  }

  void onCancel(const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr res)
  {
    client_->async_cancel_all_goals();
    res->success = true; res->message = "cancel requested";
  }

  rclcpp_action::Client<NavThroughPoses>::SharedPtr client_;
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr pub_idx_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr pub_result_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr sub_wp_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_cancel_;
};
}  // namespace autoware::nav2_offroad

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<autoware::nav2_offroad::NavThroughPosesBridge>());
  rclcpp::shutdown();
  return 0;
}
```

- [ ] **Step 2: CMake + package.xml**

`CMakeLists.txt`: add executable `nav2_navigate_through_poses_bridge_node` with `ament_target_dependencies(... geometry_msgs nav2_msgs rclcpp rclcpp_action std_msgs std_srvs)`; add to `install(TARGETS ...)`.
`package.xml`: verify `nav2_msgs`, `rclcpp_action`, `std_msgs` present (add if missing).

- [ ] **Step 3: Build**

Run: `colcon build --symlink-install --packages-up-to autoware_nav2_offroad`
Expected: build succeeds.

- [ ] **Step 4: Smoke test (no server → ABORTED)**

```bash
ros2 run autoware_nav2_offroad nav2_navigate_through_poses_bridge_node &
ros2 topic pub --once /nav2_navigate_through_poses_bridge/input/waypoints geometry_msgs/msg/PoseArray \
  "{header: {frame_id: map}, poses: [{position: {x: 1.0}, orientation: {w: 1.0}}]}"
ros2 topic echo --once /nav2_navigate_through_poses_bridge/result
pkill -f nav2_navigate_through_poses_bridge_node
```
Expected: with no Nav2 running, `~/result` publishes `3` (ABORTED) after the 5 s server wait.

- [ ] **Step 5: Commit**

```bash
git add autoware_nav2_offroad/src/nav2_navigate_through_poses_bridge_node.cpp autoware_nav2_offroad/CMakeLists.txt autoware_nav2_offroad/package.xml
git commit -m "feat(nav2_offroad): add NavigateThroughPoses bridge (Nav2 action client)"
```

---

### Task 6: Return-To-Home orchestration in `route_recorder_node`

Wires `return_home`/`abort_return`: build waypoints, publish to Task 5's bridge, switch operation mode to `REMOTE`, enable Task 4's bridge; on Task 5's `~/result`, revert operation mode and disable the bridge; reflect everything in status/events/debug.

**Files:**
- Modify: `autoware_nav2_offroad/src/route_recorder_node.cpp`

**Interfaces:**
- Consumes: `RouteRecorderCore::reverseAndFlip()` (Task 2); Task 5 topics `~/result` (`std_msgs/UInt8`), `~/feedback/current_waypoint_index`; Task 4 `~/enable` (`SetBool`); ADAPI operation-mode services `/api/operation_mode/change_to_remote` and `/api/operation_mode/change_to_stop` (`autoware_adapi_v1_msgs/srv/ChangeOperationMode`).
- Produces: sets `return_active_` / `return_result_` already published by `publishStatus()` (Task 3); publishes waypoints on `~/output/waypoints` (`geometry_msgs/PoseArray`).

- [ ] **Step 1: Add return-flow members, publishers, clients, services to the node**

Add includes: `geometry_msgs/msg/pose_array.hpp`, `std_msgs/msg/u_int8.hpp`, `std_msgs/msg/u_int32.hpp`, `std_srvs/srv/set_bool.hpp`, `autoware_adapi_v1_msgs/srv/change_operation_mode.hpp`, `<tf2/LinearMath/Quaternion.h>`.
Add members:
```cpp
rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pub_waypoints_;
rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sub_nav_result_;
rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr sub_nav_idx_;
rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr cli_bridge_enable_;
rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedPtr cli_to_remote_;
rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedPtr cli_to_stop_;
rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_return_;
rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_abort_;
uint32_t current_waypoint_index_{0};
```
Construct them in the constructor:
```cpp
pub_waypoints_ = create_publisher<geometry_msgs::msg::PoseArray>("~/output/waypoints", rclcpp::QoS(1).transient_local());
sub_nav_result_ = create_subscription<std_msgs::msg::UInt8>("~/input/nav_result", rclcpp::QoS(1).transient_local(),
  std::bind(&RouteRecorderNode::onNavResult, this, std::placeholders::_1));
sub_nav_idx_ = create_subscription<std_msgs::msg::UInt32>("~/input/nav_waypoint_index", rclcpp::QoS(1),
  [this](std_msgs::msg::UInt32::ConstSharedPtr m){ current_waypoint_index_ = m->data; });
cli_bridge_enable_ = create_client<std_srvs::srv::SetBool>("~/cmd_vel_bridge/enable");
cli_to_remote_ = create_client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>("/api/operation_mode/change_to_remote");
cli_to_stop_ = create_client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>("/api/operation_mode/change_to_stop");
srv_return_ = create_service<std_srvs::srv::Trigger>("~/return_home",
  std::bind(&RouteRecorderNode::onReturnHome, this, std::placeholders::_1, std::placeholders::_2));
srv_abort_ = create_service<std_srvs::srv::Trigger>("~/abort_return",
  std::bind(&RouteRecorderNode::onAbort, this, std::placeholders::_1, std::placeholders::_2));
```

- [ ] **Step 2: Implement `onReturnHome` with pre-condition checks**

```cpp
void RouteRecorderNode::onReturnHome(const std_srvs::srv::Trigger::Request::SharedPtr,
  std_srvs::srv::Trigger::Response::SharedPtr res)
{
  if (return_active_) { res->success = false; res->message = "return already active"; return; }
  if (!core_.hasRoute()) { res->success = false; res->message = "no route (record & stop first)";
    RCLCPP_WARN(get_logger(), "return_home rejected: no route"); return; }

  geometry_msgs::msg::PoseArray pa;
  pa.header.frame_id = "map";
  pa.header.stamp = now();
  for (const auto & p : core_.reverseAndFlip()) {
    geometry_msgs::msg::Pose pose;
    pose.position.x = p.x; pose.position.y = p.y;
    tf2::Quaternion q; q.setRPY(0, 0, p.yaw);
    pose.orientation = tf2::toMsg(q);
    pa.poses.push_back(pose);
  }
  pub_waypoints_->publish(pa);

  auto enable = std::make_shared<std_srvs::srv::SetBool::Request>(); enable->data = true;
  cli_bridge_enable_->async_send_request(enable);
  cli_to_remote_->async_send_request(
    std::make_shared<autoware_adapi_v1_msgs::srv::ChangeOperationMode::Request>());

  return_active_ = true;
  return_result_ = autoware_nav2_offroad_msgs::msg::TaughtRouteState::IN_PROGRESS;
  publishEvent("RTH_REQUESTED");
  publishEvent("REMOTE_ENGAGED");
  RCLCPP_INFO(get_logger(), "return-to-home started: %zu waypoints", pa.poses.size());
  res->success = true; res->message = "returning home";
}
```

- [ ] **Step 3: Implement `onNavResult` (terminal handling) and `onAbort`**

```cpp
void RouteRecorderNode::onNavResult(std_msgs::msg::UInt8::ConstSharedPtr m)
{
  if (!return_active_) return;
  if (m->data == 1u) return;  // ACTIVE, keep going
  finishReturn(m->data == 2u
    ? autoware_nav2_offroad_msgs::msg::TaughtRouteState::SUCCEEDED
    : autoware_nav2_offroad_msgs::msg::TaughtRouteState::FAILED);
}

void RouteRecorderNode::onAbort(const std_srvs::srv::Trigger::Request::SharedPtr,
  std_srvs::srv::Trigger::Response::SharedPtr res)
{
  if (!return_active_) { res->success = false; res->message = "no active return"; return; }
  // cancel handled by the bridge's ~/cancel; we drive the safe revert here.
  finishReturn(autoware_nav2_offroad_msgs::msg::TaughtRouteState::ABORTED);
  res->success = true; res->message = "aborted";
}

void RouteRecorderNode::finishReturn(uint8_t result)
{
  auto disable = std::make_shared<std_srvs::srv::SetBool::Request>(); disable->data = false;
  cli_bridge_enable_->async_send_request(disable);
  cli_to_stop_->async_send_request(
    std::make_shared<autoware_adapi_v1_msgs::srv::ChangeOperationMode::Request>());
  return_active_ = false;
  return_result_ = result;
  publishEvent(result == autoware_nav2_offroad_msgs::msg::TaughtRouteState::SUCCEEDED
    ? "RTH_SUCCEEDED"
    : (result == autoware_nav2_offroad_msgs::msg::TaughtRouteState::ABORTED ? "RTH_ABORTED"
                                                                            : "RTH_FAILED"));
  RCLCPP_INFO(get_logger(), "return-to-home finished: result=%u", result);
}
```
Declare `void onReturnHome(...)`, `void onNavResult(...)`, `void onAbort(...)`, `void finishReturn(uint8_t)` in the class. Update `publishDebug()` to set `d.current_waypoint_index = current_waypoint_index_;`.

- [ ] **Step 4: Add deps to CMake + package.xml**

`ament_target_dependencies(route_recorder_node ...)` — add `autoware_adapi_v1_msgs`.
`package.xml` — add `<depend>autoware_adapi_v1_msgs</depend>`.

- [ ] **Step 5: Build**

Run: `colcon build --symlink-install --packages-up-to autoware_nav2_offroad`
Expected: build succeeds.

- [ ] **Step 6: Smoke test (return rejected without route; accepted with route)**

```bash
ros2 run autoware_nav2_offroad route_recorder_node --ros-args \
  -r ~/input/kinematic_state:=/localization/kinematic_state \
  -r ~/input/nav_result:=/nav2_navigate_through_poses_bridge/result &
# no route yet:
ros2 service call /route_recorder/return_home std_srvs/srv/Trigger   # expect success:false "no route"
pkill -f route_recorder_node
```
Expected: `return_home` returns `success: false, message: "no route ..."`. (Full end-to-end is exercised in Task 8's scenario.)

- [ ] **Step 7: Commit**

```bash
git add autoware_nav2_offroad/src/route_recorder_node.cpp autoware_nav2_offroad/CMakeLists.txt autoware_nav2_offroad/package.xml
git commit -m "feat(nav2_offroad): wire return-to-home orchestration (waypoints + REMOTE opmode + bridge enable)"
```

---

### Task 7: RViz panel — Teach & Repeat controls

**Files:**
- Modify: `autoware_nav2_offroad_rviz_plugin/src/offroad_mode_panel.hpp`
- Modify: `autoware_nav2_offroad_rviz_plugin/src/offroad_mode_panel.cpp`
- Modify: `autoware_nav2_offroad_rviz_plugin/package.xml` (verify `autoware_nav2_offroad_msgs`, `std_srvs` deps)

**Interfaces:**
- Consumes: `route_recorder` services (`~/start_recording`, `~/stop_recording`, `~/clear_route`, `~/return_home`, `~/abort_return` as `std_srvs/Trigger`) and `/route_recorder/status` (`TaughtRouteState`).

- [ ] **Step 1: Add buttons, a status label, slots, and a client helper to the header**

In `offroad_mode_panel.hpp`, add to `private Q_SLOTS:`:
```cpp
  void onStartRecording();
  void onStopRecording();
  void onClearRoute();
  void onReturnHome();
  void onAbortReturn();
```
Add to `private:`:
```cpp
  void callTrigger(const std::string & service);
  void onRouteStatus(autoware_nav2_offroad_msgs::msg::TaughtRouteState::ConstSharedPtr msg);
  QPushButton * start_rec_button_;
  QPushButton * stop_rec_button_;
  QPushButton * clear_route_button_;
  QPushButton * return_home_button_;
  QPushButton * abort_return_button_;
  QLabel * teach_status_label_;
  rclcpp::Subscription<autoware_nav2_offroad_msgs::msg::TaughtRouteState>::SharedPtr route_status_sub_;
```
Add include `#include <autoware_nav2_offroad_msgs/msg/taught_route_state.hpp>`.

- [ ] **Step 2: Build the widgets and wire signals in `onInitialize()`**

In `offroad_mode_panel.cpp`, in the layout setup, add a "Teach & Repeat" group with the five buttons and `teach_status_label_`, then connect:
```cpp
connect(start_rec_button_, &QPushButton::clicked, this, &OffroadModePanel::onStartRecording);
connect(stop_rec_button_, &QPushButton::clicked, this, &OffroadModePanel::onStopRecording);
connect(clear_route_button_, &QPushButton::clicked, this, &OffroadModePanel::onClearRoute);
connect(return_home_button_, &QPushButton::clicked, this, &OffroadModePanel::onReturnHome);
connect(abort_return_button_, &QPushButton::clicked, this, &OffroadModePanel::onAbortReturn);
route_status_sub_ = node_->create_subscription<autoware_nav2_offroad_msgs::msg::TaughtRouteState>(
  "/route_recorder/status", rclcpp::QoS(1),
  std::bind(&OffroadModePanel::onRouteStatus, this, std::placeholders::_1));
```
(Use the same `node_` / `RosNodeAbstraction` the panel already uses for its existing service calls.)

- [ ] **Step 3: Implement slots, `callTrigger`, and `onRouteStatus`**

```cpp
void OffroadModePanel::callTrigger(const std::string & service)
{
  auto client = node_->create_client<std_srvs::srv::Trigger>(service);
  if (!client->wait_for_service(std::chrono::milliseconds(200))) {
    RCLCPP_WARN(node_->get_logger(), "service %s unavailable", service.c_str());
    return;
  }
  client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
}
void OffroadModePanel::onStartRecording() { callTrigger("/route_recorder/start_recording"); }
void OffroadModePanel::onStopRecording()  { callTrigger("/route_recorder/stop_recording"); }
void OffroadModePanel::onClearRoute()     { callTrigger("/route_recorder/clear_route"); }
void OffroadModePanel::onReturnHome()     { callTrigger("/route_recorder/return_home"); }
void OffroadModePanel::onAbortReturn()    { callTrigger("/route_recorder/abort_return"); }

void OffroadModePanel::onRouteStatus(
  autoware_nav2_offroad_msgs::msg::TaughtRouteState::ConstSharedPtr msg)
{
  const char * rr[] = {"NONE", "IN_PROGRESS", "SUCCEEDED", "ABORTED", "FAILED"};
  teach_status_label_->setText(QString::fromStdString(
    std::string(msg->recording ? "REC " : "idle ") +
    std::to_string(msg->breadcrumb_count) + " bc, " +
    std::to_string(static_cast<int>(msg->route_length_m)) + " m | RTH:" +
    rr[msg->return_result < 5 ? msg->return_result : 0]));
}
```
Add `#include <std_srvs/srv/trigger.hpp>` to the `.cpp`.

- [ ] **Step 4: Build**

Run: `colcon build --symlink-install --packages-up-to autoware_nav2_offroad_rviz_plugin`
Expected: build succeeds; plugin registers (no pluginlib changes — same `OffroadModePanel` class).

- [ ] **Step 5: Commit**

```bash
git add autoware_nav2_offroad_rviz_plugin/
git commit -m "feat(nav2_offroad_rviz): add teach & return-to-home controls to OffroadModePanel"
```

---

### Task 8: Launch, scenario script, rosbag preset, docs

**Files:**
- Create: `autoware_nav2_offroad/launch/teach_repeat.launch.xml`
- Modify: `autoware_nav2_offroad/launch/debug_record.launch.xml`
- Create: `autoware_nav2_offroad/scripts/return_home_scenario.py`
- Modify: `autoware_nav2_offroad/CMakeLists.txt` (install the script + launch)
- Modify: `autoware_nav2_offroad/DEBUGGING.md`, `autoware_nav2_offroad/README.md`

**Interfaces:**
- Consumes all prior tasks' nodes/topics/services.

- [ ] **Step 1: Write the launch file**

`launch/teach_repeat.launch.xml` — bring up the three new nodes with remaps that connect them and to the vehicle stack:
```xml
<launch>
  <arg name="vehicle_wheelbase_m" default="2.7"/>
  <node pkg="autoware_nav2_offroad" exec="route_recorder_node" name="route_recorder" output="screen">
    <param from="$(find-pkg-share autoware_nav2_offroad)/config/route_recorder.param.yaml"/>
    <remap from="~/input/kinematic_state" to="/localization/kinematic_state"/>
    <remap from="~/output/waypoints" to="/nav2_navigate_through_poses_bridge/input/waypoints"/>
    <remap from="~/input/nav_result" to="/nav2_navigate_through_poses_bridge/result"/>
    <remap from="~/input/nav_waypoint_index" to="/nav2_navigate_through_poses_bridge/feedback/current_waypoint_index"/>
    <remap from="~/cmd_vel_bridge/enable" to="/cmd_vel_to_control_bridge/enable"/>
  </node>

  <node pkg="autoware_nav2_offroad" exec="nav2_navigate_through_poses_bridge_node"
        name="nav2_navigate_through_poses_bridge" output="screen"/>

  <node pkg="autoware_nav2_offroad" exec="cmd_vel_to_control_bridge_node"
        name="cmd_vel_to_control_bridge" output="screen">
    <param from="$(find-pkg-share autoware_nav2_offroad)/config/cmd_vel_to_control.param.yaml"/>
    <param name="wheelbase_m" value="$(var vehicle_wheelbase_m)"/>
    <remap from="~/input/cmd_vel" to="/cmd_vel"/>
    <remap from="~/output/control_cmd" to="/control/command/external/control_cmd"/>
    <remap from="~/output/gear_cmd" to="/control/command/external/gear_cmd"/>
  </node>
</launch>
```
> The two external-command remaps must match `vehicle_cmd_gate`'s `input/external/control_cmd` / `input/external/gear_cmd` after the gate's own remapping — confirm the absolute topic names in the active `control.launch.xml` and adjust if they differ. This is open decision #2 in the spec.

- [ ] **Step 2: Extend the rosbag preset**

In `debug_record.launch.xml`, add these topics to the recorded set:
```
/route_recorder/status
/route_recorder/debug
/route_recorder/events
/route_recorder/markers
/cmd_vel
/control/command/external/control_cmd
/nav2_navigate_through_poses_bridge/result
/nav2_navigate_through_poses_bridge/feedback/current_waypoint_index
/localization/kinematic_state
/api/operation_mode/state
```

- [ ] **Step 3: Write the scenario script**

`scripts/return_home_scenario.py` — adapt `offroad_goal_scenario.py`: initialize pose, drive a short out path by publishing kinematic_state or using the sim's manual drive, call `start_recording`, drive forward ~20 m, call `stop_recording`, call `return_home`, then wait until `/route_recorder/status.return_result == SUCCEEDED` (or timeout) and print position/heading error to home. Reuse the `yaw_from_quat`, `norm_angle`, odom-subscription helpers verbatim from `offroad_goal_scenario.py`. Service calls use `std_srvs/srv/Trigger`; status read from `autoware_nav2_offroad_msgs/msg/TaughtRouteState`.

- [ ] **Step 4: Install script + launch in CMake**

In `install(PROGRAMS ...)` add `scripts/return_home_scenario.py`. The `install(DIRECTORY launch ...)` already covers the new launch file.

- [ ] **Step 5: Document in `DEBUGGING.md` and `README.md`**

Add a "Teach & Repeat / Return-To-Home" section to `README.md` (the teach→stop→return workflow, the launch command, the RViz buttons) and to `DEBUGGING.md` (what `~/status`/`~/debug`/`~/events` mean, reading the U-turn in `~/markers`, failure signatures: Nav2 ABORTED, no route rejection, stale cmd_vel; the `debug_record` replay workflow).

- [ ] **Step 6: Build + full-package test**

Run:
```bash
colcon build --symlink-install --packages-up-to autoware_nav2_offroad autoware_nav2_offroad_rviz_plugin
colcon test --packages-select autoware_nav2_offroad
colcon test-result --verbose
pre-commit run -a
```
Expected: build clean; all package gtests pass (existing + `test_route_recorder_core` + `test_cmd_vel_to_control`); pre-commit clean.

- [ ] **Step 7: End-to-end sim check (manual)**

In the planning simulator with `navigation_mode:=nav2_offroad`, launch `teach_repeat.launch.xml`, run `return_home_scenario.py`, and confirm the vehicle U-turns and drives back to within tolerance of home; capture the `debug_record` bag. (Per project memory: `pkill` stray ROS nodes afterward.)

- [ ] **Step 8: Commit**

```bash
git add autoware_nav2_offroad/launch autoware_nav2_offroad/scripts autoware_nav2_offroad/CMakeLists.txt autoware_nav2_offroad/DEBUGGING.md autoware_nav2_offroad/README.md
git commit -m "feat(nav2_offroad): teach_repeat launch, return-home scenario, rosbag preset, docs"
```

---

## Self-Review notes (spec coverage)

- Spec §4.1 RouteRecorderCore → Task 2. §4.2 route_recorder_node → Tasks 3 + 6. §4.3 both bridges → Tasks 4 (cmd_vel) + 5 (NavigateThroughPoses). §4.4 msgs → Task 1. §4.5 panel → Task 7.
- §5 control flow & REMOTE arbitration → Task 6 (opmode change_to_remote/stop + bridge enable) + Task 8 launch remaps.
- §6 Nav2 config (hybrid planner / NavigateThroughPoses BT) → runtime/launch concern; flagged in Task 8 Step 1 note and spec open-decision #2. Not a code task in this package.
- §7 safety (opt-in, pre-conditions, abort, bridge only active during RTH) → Task 6 (`hasRoute` check, abort, finishReturn disables bridge) + Task 4 (`enabled_` gate).
- §8 testing → Tasks 2 & 4 gtest; Tasks 3/5/6 smoke; Task 8 scenario + full test + pre-commit.
- §9 debugging/observability → Task 3 (events/debug/status/markers, verbose logs) + Task 8 (rosbag preset, DEBUGGING.md).
- §10 out-of-scope respected (no disk persistence, reverse-only). §11 open decisions surfaced in Task 4 (zero-speed steer), Task 8 (one-vs-two nodes kept as two; opmode topic names; wheelbase wiring).
