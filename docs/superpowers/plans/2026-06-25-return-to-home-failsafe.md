# Return-To-Home (comms-loss failsafe) — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** On a manual "Return Home" trigger, autonomously free-plan the shortest drivable path to a stored home pose over the SLAM map and drive it via the existing off-road single-goal pipeline.

**Architecture:** A dedicated `return_home_node` (thin ROS wrapper over a pure `ReturnHomeCore`) captures home on `~/set_home`, and on `~/return_home` publishes the home pose onto `/planning/offroad_goal` — which the already-validated off-road flow (`nav2_path_to_trajectory_bridge` → `scenario_selector` OFFROAD → follower → gate AUTO, with `SmacPlannerHybrid`) turns into a shortest-path drive home. A new `occupancy_grid_source:=slam` feeds the SLAM map into the Nav2 global costmap so planning happens over the known area. RViz buttons drive the services. Manual trigger only in v1; the comms-loss watchdog is backlog.

**Tech Stack:** C++17, ROS 2 (`rclcpp`), Nav2, `nav_msgs/OccupancyGrid`, `geometry_msgs/PoseStamped`, `std_msgs/Bool`, gtest, RViz (`rviz_common`/Qt).

## Global Constraints

- **Build/test only inside the `autoware` devcontainer**, never the host. All `colcon`/`ros2` commands run as `docker exec autoware bash -lc 'cd /workspace && source /opt/ros/humble/setup.bash && [source install/setup.bash] && <cmd>'`.
- **Package root:** `src/launcher/autoware_launch/tier4_universe_launch/` — packages `autoware_nav2_offroad`, `autoware_nav2_offroad_msgs`, `autoware_nav2_offroad_rviz_plugin`.
- **Branch:** this is a **separate feature** from Teach & Repeat. Implement on a new branch **`feat/return-to-home`** cut from the validated single-goal base **`feat/offroad-smac-planner`** (NOT from `feat/teach-repeat-rth`). Confirm the branch with the human before the first task. `git add` only each task's files; never `git add -A`.
- **Copyright header** (verbatim, top of every new `.cpp`/`.hpp`): the Apache-2.0 block beginning `// Copyright 2026 Maciej Krupka maciej.krupka@put.poznan.pl` — copy from `src/mode_manager_core.cpp`.
- **Namespace:** `autoware::nav2_offroad` (core/node), `autoware::nav2_offroad::rviz_plugin` (panel).
- **Pattern:** pure logic → `*_core` library + gtest; ROS I/O → thin `*_node`. Mirror `mode_manager_core` / `occupancy_grid_relay`.
- **Reuse `Pose2d`** (`x`,`y`,`yaw`) from `mode_manager_core.hpp` — do not redefine.
- **Existing facts (verified):** `/planning/offroad_goal` is `geometry_msgs/PoseStamped`; `/planning/offroad_cancel` is `std_msgs/Bool`; the Nav2 global-costmap `static_layer.map_topic` is `/nav2_offroad/costmap/occupancy_grid`; `perception_occupancy_relay_node` is a generic OccupancyGrid relay with params `input_topic`/`output_topic`/`unknown_as_free`.
- **v1 scope:** manual trigger; static SLAM costmap only (no dynamic-obstacle avoidance — that is a named future requirement, spec §8). Do not build the comms watchdog.
- **Lints:** `pre-commit run -a` must pass.

Per-task build / test:
```bash
colcon build --symlink-install --packages-up-to autoware_nav2_offroad_msgs autoware_nav2_offroad autoware_nav2_offroad_rviz_plugin
colcon test --packages-select autoware_nav2_offroad --ctest-args -R <test_name> && colcon test-result --verbose
```

---

### Task 1: `ReturnHomeState.msg`

**Files:**
- Create: `autoware_nav2_offroad_msgs/msg/ReturnHomeState.msg`
- Modify: `autoware_nav2_offroad_msgs/CMakeLists.txt`

**Interfaces:**
- Produces: `autoware_nav2_offroad_msgs/msg/ReturnHomeState` (consumed by Tasks 3, 5).

- [ ] **Step 1: Write `ReturnHomeState.msg`**

```
# Operator-facing state of the return-to-home failsafe.
std_msgs/Header header

bool has_home
geometry_msgs/Pose home_pose
bool returning
float64 distance_to_home_m

# result
uint8 NONE=0
uint8 IN_PROGRESS=1
uint8 REACHED=2
uint8 CANCELED=3
uint8 result
```

- [ ] **Step 2: Register the message**

In `autoware_nav2_offroad_msgs/CMakeLists.txt`, add `"msg/ReturnHomeState.msg"` to the `rosidl_generate_interfaces(...)` list. `geometry_msgs` and `std_msgs` are already in `DEPENDENCIES` (added for the teach&repeat msgs); if this msgs package is on a branch without them, add `geometry_msgs` + `std_msgs` to both `DEPENDENCIES` and `package.xml` `<depend>`.

- [ ] **Step 3: Build and verify**

Run:
```bash
docker exec autoware bash -lc 'cd /workspace && source /opt/ros/humble/setup.bash && colcon build --symlink-install --packages-select autoware_nav2_offroad_msgs && source install/setup.bash && ros2 interface show autoware_nav2_offroad_msgs/msg/ReturnHomeState'
```
Expected: build succeeds; all fields print.

- [ ] **Step 4: Commit**

```bash
git add autoware_nav2_offroad_msgs/
git commit -m "feat(nav2_offroad_msgs): add ReturnHomeState for the return-to-home failsafe"
```

---

### Task 2: `ReturnHomeCore` (pure logic, TDD)

**Files:**
- Create: `autoware_nav2_offroad/include/autoware_nav2_offroad/return_home_core.hpp`
- Create: `autoware_nav2_offroad/src/return_home_core.cpp`
- Create: `autoware_nav2_offroad/test/test_return_home_core.cpp`
- Modify: `autoware_nav2_offroad/CMakeLists.txt`

**Interfaces:**
- Consumes: `autoware::nav2_offroad::Pose2d` from `mode_manager_core.hpp`.
- Produces (used by Task 3):
  - `struct ReturnHomeParams { double reached_distance_m{1.0}; double stopped_velocity_mps{0.1}; };`
  - class `ReturnHomeCore`:
    - `explicit ReturnHomeCore(ReturnHomeParams params);`
    - `void setHome(const Pose2d & home);`
    - `void clearHome();`
    - `bool hasHome() const;`
    - `Pose2d home() const;`
    - `double distanceToHome(const Pose2d & ego) const;` — `hypot(ego-home)`, `0.0` if `!hasHome()`.
    - `bool isHomeReached(const Pose2d & ego, double velocity_mps) const;` — `hasHome() && distance<=reached_distance_m && |velocity|<=stopped_velocity_mps`.

- [ ] **Step 1: Write the failing tests**

`test/test_return_home_core.cpp`:
```cpp
// Copyright 2026 Maciej Krupka maciej.krupka@put.poznan.pl
// ... (full Apache-2.0 header copied from src/mode_manager_core.cpp)
#include "autoware_nav2_offroad/return_home_core.hpp"

#include <gtest/gtest.h>

namespace
{
using autoware::nav2_offroad::Pose2d;
using autoware::nav2_offroad::ReturnHomeCore;
using autoware::nav2_offroad::ReturnHomeParams;

ReturnHomeCore makeCore()
{
  ReturnHomeParams p;
  p.reached_distance_m = 1.0;
  p.stopped_velocity_mps = 0.1;
  return ReturnHomeCore(p);
}

TEST(ReturnHomeCore, NoHomeByDefault)
{
  auto c = makeCore();
  EXPECT_FALSE(c.hasHome());
  EXPECT_DOUBLE_EQ(c.distanceToHome({5.0, 5.0, 0.0}), 0.0);
  EXPECT_FALSE(c.isHomeReached({0.0, 0.0, 0.0}, 0.0));
}

TEST(ReturnHomeCore, SetHomeStoresPose)
{
  auto c = makeCore();
  c.setHome({1.0, 2.0, 0.5});
  EXPECT_TRUE(c.hasHome());
  EXPECT_DOUBLE_EQ(c.home().x, 1.0);
  EXPECT_DOUBLE_EQ(c.home().y, 2.0);
}

TEST(ReturnHomeCore, ClearHomeResets)
{
  auto c = makeCore();
  c.setHome({1.0, 2.0, 0.0});
  c.clearHome();
  EXPECT_FALSE(c.hasHome());
}

TEST(ReturnHomeCore, DistanceToHomeIsEuclidean)
{
  auto c = makeCore();
  c.setHome({0.0, 0.0, 0.0});
  EXPECT_NEAR(c.distanceToHome({3.0, 4.0, 0.0}), 5.0, 1e-9);
}

TEST(ReturnHomeCore, IsHomeReachedNeedsCloseAndStopped)
{
  auto c = makeCore();
  c.setHome({0.0, 0.0, 0.0});
  EXPECT_TRUE(c.isHomeReached({0.5, 0.0, 0.0}, 0.05));   // close + stopped
  EXPECT_FALSE(c.isHomeReached({5.0, 0.0, 0.0}, 0.05));  // far
  EXPECT_FALSE(c.isHomeReached({0.5, 0.0, 0.0}, 1.0));   // moving
}
```

- [ ] **Step 2: Add the header**

`include/autoware_nav2_offroad/return_home_core.hpp`:
```cpp
// Copyright 2026 Maciej Krupka maciej.krupka@put.poznan.pl
// ... (full Apache-2.0 header)
#ifndef AUTOWARE_NAV2_OFFROAD__RETURN_HOME_CORE_HPP_
#define AUTOWARE_NAV2_OFFROAD__RETURN_HOME_CORE_HPP_

#include "autoware_nav2_offroad/mode_manager_core.hpp"  // Pose2d

namespace autoware::nav2_offroad
{
struct ReturnHomeParams
{
  double reached_distance_m{1.0};
  double stopped_velocity_mps{0.1};
};

class ReturnHomeCore
{
public:
  explicit ReturnHomeCore(ReturnHomeParams params) : params_(params) {}

  void setHome(const Pose2d & home)
  {
    home_ = home;
    has_home_ = true;
  }
  void clearHome()
  {
    has_home_ = false;
    home_ = Pose2d{};
  }
  bool hasHome() const { return has_home_; }
  Pose2d home() const { return home_; }
  double distanceToHome(const Pose2d & ego) const;
  bool isHomeReached(const Pose2d & ego, double velocity_mps) const;

private:
  ReturnHomeParams params_;
  bool has_home_{false};
  Pose2d home_{};
};
}  // namespace autoware::nav2_offroad
#endif  // AUTOWARE_NAV2_OFFROAD__RETURN_HOME_CORE_HPP_
```

- [ ] **Step 3: Run tests to verify they fail (RED)**

Run:
```bash
docker exec autoware bash -lc 'cd /workspace && source /opt/ros/humble/setup.bash && colcon build --symlink-install --packages-select autoware_nav2_offroad'
```
Expected: FAIL — `return_home_core.cpp` missing / `distanceToHome`,`isHomeReached` undefined.

- [ ] **Step 4: Implement `return_home_core.cpp`**

```cpp
// Copyright 2026 Maciej Krupka maciej.krupka@put.poznan.pl
// ... (full Apache-2.0 header)
#include "autoware_nav2_offroad/return_home_core.hpp"

#include <cmath>

namespace autoware::nav2_offroad
{
double ReturnHomeCore::distanceToHome(const Pose2d & ego) const
{
  if (!has_home_) return 0.0;
  return std::hypot(ego.x - home_.x, ego.y - home_.y);
}

bool ReturnHomeCore::isHomeReached(const Pose2d & ego, double velocity_mps) const
{
  if (!has_home_) return false;
  return distanceToHome(ego) <= params_.reached_distance_m &&
         std::abs(velocity_mps) <= params_.stopped_velocity_mps;
}
}  // namespace autoware::nav2_offroad
```

- [ ] **Step 5: Wire library + gtest into `CMakeLists.txt`**

Add (after the `mode_manager_core` library block):
```cmake
add_library(autoware_nav2_offroad_return_home_core
  src/return_home_core.cpp
)
target_include_directories(autoware_nav2_offroad_return_home_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
```
Add `autoware_nav2_offroad_return_home_core` to `install(TARGETS ...)`.
Inside `if(BUILD_TESTING)`:
```cmake
  ament_add_gtest(test_return_home_core
    test/test_return_home_core.cpp
  )
  if(TARGET test_return_home_core)
    target_link_libraries(test_return_home_core
      autoware_nav2_offroad_return_home_core
    )
    target_include_directories(test_return_home_core PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
    )
  endif()
```

- [ ] **Step 6: Run tests to verify they pass (GREEN)**

Run:
```bash
docker exec autoware bash -lc 'cd /workspace && source /opt/ros/humble/setup.bash && colcon build --symlink-install --packages-select autoware_nav2_offroad && colcon test --packages-select autoware_nav2_offroad --ctest-args -R test_return_home_core && colcon test-result --verbose'
```
Expected: all 5 `ReturnHomeCore` tests PASS.

- [ ] **Step 7: Commit**

```bash
git add autoware_nav2_offroad/include autoware_nav2_offroad/src autoware_nav2_offroad/test autoware_nav2_offroad/CMakeLists.txt
git commit -m "feat(nav2_offroad): add ReturnHomeCore (home capture, distance, reach check)"
```

---

### Task 3: `return_home_node`

**Files:**
- Create: `autoware_nav2_offroad/src/return_home_node.cpp`
- Create: `autoware_nav2_offroad/config/return_home.param.yaml`
- Modify: `autoware_nav2_offroad/CMakeLists.txt`, `package.xml`

**Interfaces:**
- Consumes: `ReturnHomeCore` (Task 2), `ReturnHomeState` (Task 1).
- Produces (used by Task 5):
  - Services `~/set_home`, `~/return_home`, `~/cancel_return` (`std_srvs/srv/Trigger`).
  - Topics `~/status` (`ReturnHomeState`), `~/markers` (`MarkerArray`).
  - Publishes the home pose on `goal_topic` (`/planning/offroad_goal`, `PoseStamped`) and a `true` `std_msgs/Bool` on `cancel_topic` (`/planning/offroad_cancel`).
  - Subscribes `~/input/kinematic_state` → `/localization/kinematic_state`.

- [ ] **Step 1: Param file**

`config/return_home.param.yaml`:
```yaml
/**:
  ros__parameters:
    reached_distance_m: 1.0
    stopped_velocity_mps: 0.1
    goal_topic: /planning/offroad_goal
    cancel_topic: /planning/offroad_cancel
    publish_rate_hz: 10.0
```

- [ ] **Step 2: Implement the node (full file)**

`src/return_home_node.cpp`:
```cpp
// Copyright 2026 Maciej Krupka maciej.krupka@put.poznan.pl
// ... (full Apache-2.0 header)
#include "autoware_nav2_offroad/return_home_core.hpp"

#include <rclcpp/rclcpp.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <autoware_nav2_offroad_msgs/msg/return_home_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <memory>
#include <string>

namespace autoware::nav2_offroad
{
using StateMsg = autoware_nav2_offroad_msgs::msg::ReturnHomeState;

class ReturnHomeNode : public rclcpp::Node
{
public:
  ReturnHomeNode()
  : Node("return_home"),
    core_(ReturnHomeParams{
      declare_parameter<double>("reached_distance_m", 1.0),
      declare_parameter<double>("stopped_velocity_mps", 0.1)})
  {
    goal_topic_ = declare_parameter<std::string>("goal_topic", "/planning/offroad_goal");
    cancel_topic_ = declare_parameter<std::string>("cancel_topic", "/planning/offroad_cancel");
    const double rate = declare_parameter<double>("publish_rate_hz", 10.0);

    sub_ego_ = create_subscription<nav_msgs::msg::Odometry>(
      "~/input/kinematic_state", rclcpp::QoS(1),
      std::bind(&ReturnHomeNode::onEgo, this, std::placeholders::_1));
    pub_goal_ = create_publisher<geometry_msgs::msg::PoseStamped>(goal_topic_, rclcpp::QoS(1));
    pub_cancel_ = create_publisher<std_msgs::msg::Bool>(cancel_topic_, rclcpp::QoS(1));
    pub_status_ = create_publisher<StateMsg>("~/status", rclcpp::QoS(1));
    pub_markers_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/markers", rclcpp::QoS(1));

    srv_set_home_ = create_service<std_srvs::srv::Trigger>(
      "~/set_home", std::bind(&ReturnHomeNode::onSetHome, this,
        std::placeholders::_1, std::placeholders::_2));
    srv_return_ = create_service<std_srvs::srv::Trigger>(
      "~/return_home", std::bind(&ReturnHomeNode::onReturnHome, this,
        std::placeholders::_1, std::placeholders::_2));
    srv_cancel_ = create_service<std_srvs::srv::Trigger>(
      "~/cancel_return", std::bind(&ReturnHomeNode::onCancel, this,
        std::placeholders::_1, std::placeholders::_2));

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate), std::bind(&ReturnHomeNode::onTimer, this));
  }

private:
  void onEgo(nav_msgs::msg::Odometry::ConstSharedPtr msg)
  {
    ego_valid_ = true;
    ego_.x = msg->pose.pose.position.x;
    ego_.y = msg->pose.pose.position.y;
    ego_.yaw = tf2::getYaw(msg->pose.pose.orientation);
    ego_vel_ = msg->twist.twist.linear.x;
    last_ego_quat_ = msg->pose.pose.orientation;
  }

  void onSetHome(const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr res)
  {
    if (!ego_valid_) { res->success = false; res->message = "no ego pose"; return; }
    core_.setHome(ego_);
    home_quat_ = last_ego_quat_;
    RCLCPP_INFO(get_logger(), "home set at (%.2f, %.2f)", ego_.x, ego_.y);
    res->success = true; res->message = "home set";
  }

  void onReturnHome(const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr res)
  {
    if (!core_.hasHome()) {
      RCLCPP_WARN(get_logger(), "return_home rejected: no home set");
      res->success = false; res->message = "no home set"; return;
    }
    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "map";
    goal.header.stamp = now();
    goal.pose.position.x = core_.home().x;
    goal.pose.position.y = core_.home().y;
    goal.pose.orientation = home_quat_;
    pub_goal_->publish(goal);
    returning_ = true;
    result_ = StateMsg::IN_PROGRESS;
    RCLCPP_INFO(get_logger(), "returning home -> %s", goal_topic_.c_str());
    res->success = true; res->message = "returning home";
  }

  void onCancel(const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr res)
  {
    if (!returning_) { res->success = false; res->message = "not returning"; return; }
    std_msgs::msg::Bool b; b.data = true; pub_cancel_->publish(b);
    returning_ = false;
    result_ = StateMsg::CANCELED;
    RCLCPP_INFO(get_logger(), "return canceled");
    res->success = true; res->message = "canceled";
  }

  void onTimer()
  {
    if (returning_ && ego_valid_ && core_.isHomeReached(ego_, ego_vel_)) {
      returning_ = false;
      result_ = StateMsg::REACHED;
      RCLCPP_INFO(get_logger(), "home reached");
    }
    publishStatus();
    publishMarkers();
  }

  void publishStatus()
  {
    StateMsg s;
    s.header.stamp = now();
    s.has_home = core_.hasHome();
    s.home_pose.position.x = core_.home().x;
    s.home_pose.position.y = core_.home().y;
    s.home_pose.orientation = home_quat_;
    s.returning = returning_;
    s.distance_to_home_m = ego_valid_ ? core_.distanceToHome(ego_) : 0.0;
    s.result = result_;
    pub_status_->publish(s);
  }

  void publishMarkers()
  {
    visualization_msgs::msg::MarkerArray arr;
    visualization_msgs::msg::Marker home;
    home.header.frame_id = "map";
    home.header.stamp = now();
    home.ns = "home"; home.id = 0;
    home.type = visualization_msgs::msg::Marker::SPHERE;
    home.action = core_.hasHome() ? visualization_msgs::msg::Marker::ADD
                                  : visualization_msgs::msg::Marker::DELETE;
    home.pose.position.x = core_.home().x;
    home.pose.position.y = core_.home().y;
    home.scale.x = home.scale.y = home.scale.z = 0.8;
    home.color.r = 1.0; home.color.b = 1.0; home.color.a = 1.0;
    arr.markers.push_back(home);
    pub_markers_->publish(arr);
  }

  ReturnHomeCore core_;
  std::string goal_topic_, cancel_topic_;
  bool ego_valid_{false};
  Pose2d ego_{};
  double ego_vel_{0.0};
  geometry_msgs::msg::Quaternion last_ego_quat_{};
  geometry_msgs::msg::Quaternion home_quat_{};
  bool returning_{false};
  uint8_t result_{0};  // ReturnHomeState::NONE

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_ego_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_goal_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_cancel_;
  rclcpp::Publisher<StateMsg>::SharedPtr pub_status_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_set_home_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_return_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_cancel_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace autoware::nav2_offroad

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<autoware::nav2_offroad::ReturnHomeNode>());
  rclcpp::shutdown();
  return 0;
}
```

- [ ] **Step 3: Wire executable + deps**

`CMakeLists.txt`:
```cmake
add_executable(return_home_node
  src/return_home_node.cpp
)
target_link_libraries(return_home_node
  autoware_nav2_offroad_return_home_core
)
target_include_directories(return_home_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
ament_target_dependencies(return_home_node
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
Add `return_home_node` to `install(TARGETS ...)`. Confirm `package.xml` has `<depend>` for all of the above (most already present from the mode manager / recorder work; add any missing).

- [ ] **Step 4: Build**

Run:
```bash
docker exec autoware bash -lc 'cd /workspace && source /opt/ros/humble/setup.bash && colcon build --symlink-install --packages-up-to autoware_nav2_offroad'
```
Expected: build succeeds.

- [ ] **Step 5: Smoke test**

```bash
docker exec autoware bash -lc 'cd /workspace && source /opt/ros/humble/setup.bash && source install/setup.bash && \
  ros2 run autoware_nav2_offroad return_home_node --ros-args -r /return_home/input/kinematic_state:=/localization/kinematic_state & sleep 3; \
  ros2 service call /return_home/return_home std_srvs/srv/Trigger; \
  ros2 topic pub --once /localization/kinematic_state nav_msgs/msg/Odometry "{header: {frame_id: map}, pose: {pose: {position: {x: 7.0, y: 0.0}, orientation: {w: 1.0}}}}"; sleep 1; \
  ros2 service call /return_home/set_home std_srvs/srv/Trigger; \
  ros2 service call /return_home/return_home std_srvs/srv/Trigger; \
  ros2 topic echo --once /planning/offroad_goal; \
  pkill -f return_home_node; pkill -f "topic pub"'
```
Expected: first `return_home` (no home) → `success: false, "no home set"`; after `set_home`, `return_home` → `success: true` and `/planning/offroad_goal` shows the home pose `(7.0, 0.0)`. pkill afterward (project rule).

- [ ] **Step 6: Commit**

```bash
git add autoware_nav2_offroad/src/return_home_node.cpp autoware_nav2_offroad/config/return_home.param.yaml autoware_nav2_offroad/CMakeLists.txt autoware_nav2_offroad/package.xml
git commit -m "feat(nav2_offroad): add return_home_node (set_home/return_home/cancel + offroad_goal trigger)"
```

---

### Task 4: SLAM map costmap source (`occupancy_grid_source:=slam`)

**Files:**
- Create: `autoware_nav2_offroad/config/slam_map_relay.param.yaml`
- Modify: `autoware_nav2_offroad/launch/nav2_offroad.launch.xml`
- Modify: `autoware_nav2_offroad/config/nav2_offroad.param.yaml`

**Interfaces:**
- Reuses the existing `perception_occupancy_relay_node` executable (generic OccupancyGrid relay) — no new node.

- [ ] **Step 1: SLAM relay param file**

`config/slam_map_relay.param.yaml`:
```yaml
/**:
  ros__parameters:
    # External SLAM occupancy grid (nav_msgs/OccupancyGrid). Override input_topic if your
    # SLAM stack publishes elsewhere.
    input_topic: /map
    # Latched topic the Nav2 costmap StaticLayer subscribes to.
    output_topic: /nav2_offroad/costmap/occupancy_grid
    # Keep unknown (-1) as unknown so the planner only routes over explored/known free space.
    unknown_as_free: false
```

- [ ] **Step 2: Add the `slam` source to the launch file**

In `launch/nav2_offroad.launch.xml`, extend the `occupancy_grid_source` description and add the slam param arg + node (mirror the `perception` branch):
```xml
<arg name="occupancy_grid_source" default="free" description="free | perception | slam"/>
<arg name="slam_relay_param_file" default="$(find-pkg-share autoware_nav2_offroad)/config/slam_map_relay.param.yaml"/>
```
```xml
<node pkg="autoware_nav2_offroad" exec="perception_occupancy_relay_node" name="slam_map_relay" output="screen"
      if="$(eval '&quot;$(var occupancy_grid_source)&quot;==&quot;slam&quot;')">
  <param from="$(var slam_relay_param_file)"/>
</node>
```

- [ ] **Step 3: Ensure the global costmap tracks unknown space**

In `config/nav2_offroad.param.yaml`, under the `global_costmap` `static_layer`, ensure `track_unknown_space: true` (add it if absent) so RTH does not plan through unmapped area. Leave the `free` source behavior unchanged (a fully-free map has no unknown cells).

- [ ] **Step 4: Build + launch-parse check**

Run:
```bash
docker exec autoware bash -lc 'cd /workspace && source /opt/ros/humble/setup.bash && colcon build --symlink-install --packages-select autoware_nav2_offroad && source install/setup.bash && ros2 launch autoware_nav2_offroad nav2_offroad.launch.xml occupancy_grid_source:=slam --show-args >/dev/null && echo LAUNCH_PARSE_OK'
```
Expected: `LAUNCH_PARSE_OK` (the `slam` source is accepted and the relay arg resolves).

- [ ] **Step 5: Smoke test the relay maps `/map` → costmap input**

```bash
docker exec autoware bash -lc 'cd /workspace && source /opt/ros/humble/setup.bash && source install/setup.bash && \
  ros2 run autoware_nav2_offroad perception_occupancy_relay_node --ros-args -p input_topic:=/map -p output_topic:=/nav2_offroad/costmap/occupancy_grid -p unknown_as_free:=false & sleep 2; \
  ros2 topic pub --once /map nav_msgs/msg/OccupancyGrid "{header: {frame_id: map}, info: {width: 2, height: 1, resolution: 1.0}, data: [0, -1]}"; sleep 1; \
  ros2 topic echo --once /nav2_offroad/costmap/occupancy_grid; \
  pkill -f perception_occupancy_relay_node; pkill -f "topic pub"'
```
Expected: the echoed grid on `/nav2_offroad/costmap/occupancy_grid` has `data: [0, -1]` (unknown preserved). pkill afterward.

- [ ] **Step 6: Commit**

```bash
git add autoware_nav2_offroad/config/slam_map_relay.param.yaml autoware_nav2_offroad/launch/nav2_offroad.launch.xml autoware_nav2_offroad/config/nav2_offroad.param.yaml
git commit -m "feat(nav2_offroad): add occupancy_grid_source:=slam (SLAM map -> Nav2 global costmap)"
```

---

### Task 5: RViz panel — Set Home / Return Home / Cancel

**Files:**
- Modify: `autoware_nav2_offroad_rviz_plugin/src/offroad_mode_panel.hpp`
- Modify: `autoware_nav2_offroad_rviz_plugin/src/offroad_mode_panel.cpp`

**Interfaces:**
- Consumes: `return_home_node` services (`/return_home/{set_home,return_home,cancel_return}`, `std_srvs/Trigger`) and `/return_home/status` (`ReturnHomeState`).

- [ ] **Step 1: Header additions**

In `offroad_mode_panel.hpp`, add include `#include <autoware_nav2_offroad_msgs/msg/return_home_state.hpp>`. Add to `private Q_SLOTS:`:
```cpp
  void onSetHome();
  void onReturnHomeClicked();
  void onCancelReturn();
```
Add to `private:`:
```cpp
  void callReturnHomeTrigger(const std::string & service);
  void onReturnHomeStatus(autoware_nav2_offroad_msgs::msg::ReturnHomeState::ConstSharedPtr msg);
  QPushButton * set_home_button_;
  QPushButton * return_home_button_;
  QPushButton * cancel_return_button_;
  QLabel * rth_status_label_;
  rclcpp::Subscription<autoware_nav2_offroad_msgs::msg::ReturnHomeState>::SharedPtr rth_status_sub_;
```

- [ ] **Step 2: Widgets + wiring in the constructor / `onInitialize`**

In `offroad_mode_panel.cpp`, add a "Return To Home" group with the three buttons and `rth_status_label_`, then:
```cpp
connect(set_home_button_, &QPushButton::clicked, this, &OffroadModePanel::onSetHome);
connect(return_home_button_, &QPushButton::clicked, this, &OffroadModePanel::onReturnHomeClicked);
connect(cancel_return_button_, &QPushButton::clicked, this, &OffroadModePanel::onCancelReturn);
```
In `onInitialize` (where the existing subscriptions are created, using the same node handle):
```cpp
rth_status_sub_ = node_->create_subscription<autoware_nav2_offroad_msgs::msg::ReturnHomeState>(
  "/return_home/status", rclcpp::QoS(1),
  std::bind(&OffroadModePanel::onReturnHomeStatus, this, std::placeholders::_1));
```
(Use the panel's existing `node_` / `rviz_ros_node_.lock()->get_raw_node()` handle — do not create a second node.)

- [ ] **Step 3: Implement slots + helper + status callback**

```cpp
void OffroadModePanel::callReturnHomeTrigger(const std::string & service)
{
  auto client = node_->create_client<std_srvs::srv::Trigger>(service);
  if (!client->wait_for_service(std::chrono::milliseconds(200))) {
    RCLCPP_WARN(node_->get_logger(), "service %s unavailable", service.c_str());
    return;
  }
  client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
}
void OffroadModePanel::onSetHome() { callReturnHomeTrigger("/return_home/set_home"); }
void OffroadModePanel::onReturnHomeClicked() { callReturnHomeTrigger("/return_home/return_home"); }
void OffroadModePanel::onCancelReturn() { callReturnHomeTrigger("/return_home/cancel_return"); }

void OffroadModePanel::onReturnHomeStatus(
  autoware_nav2_offroad_msgs::msg::ReturnHomeState::ConstSharedPtr msg)
{
  const char * rr[] = {"NONE", "IN_PROGRESS", "REACHED", "CANCELED"};
  rth_status_label_->setText(QString::fromStdString(
    std::string(msg->has_home ? "home set" : "no home") +
    (msg->returning ? " | RETURNING" : "") +
    " | " + QString::number(msg->distance_to_home_m, 'f', 1).toStdString() + " m | " +
    rr[msg->result < 4 ? msg->result : 0]));
}
```
Ensure `#include <std_srvs/srv/trigger.hpp>` is present in the `.cpp` (it is already, from the existing controls).

- [ ] **Step 4: Build + plugin registration check**

Run:
```bash
docker exec autoware bash -lc 'cd /workspace && source /opt/ros/humble/setup.bash && colcon build --symlink-install --packages-up-to autoware_nav2_offroad_rviz_plugin && source install/setup.bash && ros2 pkg prefix autoware_nav2_offroad_rviz_plugin'
```
Expected: build succeeds; package prefix prints (plugin .so + plugin_description installed). Do not launch RViz.

- [ ] **Step 5: Commit**

```bash
git add autoware_nav2_offroad_rviz_plugin/
git commit -m "feat(nav2_offroad_rviz): add Set Home / Return Home / Cancel controls to OffroadModePanel"
```

---

### Task 6: Launch wiring, scenario script, docs

**Files:**
- Modify: `autoware_nav2_offroad/launch/nav2_offroad.launch.xml` (launch `return_home_node`)
- Create: `autoware_nav2_offroad/scripts/return_home_failsafe_scenario.py`
- Modify: `autoware_nav2_offroad/CMakeLists.txt` (install the script)
- Modify: `autoware_nav2_offroad/README.md`, `autoware_nav2_offroad/BACKLOG.md`

**Interfaces:** consumes all prior tasks.

- [ ] **Step 1: Launch `return_home_node` in the nav2_offroad launch**

In `launch/nav2_offroad.launch.xml`, add an arg and node:
```xml
<arg name="launch_return_home" default="true"/>
<arg name="return_home_param_file" default="$(find-pkg-share autoware_nav2_offroad)/config/return_home.param.yaml"/>
```
```xml
<node pkg="autoware_nav2_offroad" exec="return_home_node" name="return_home" output="screen"
      if="$(var launch_return_home)">
  <param from="$(var return_home_param_file)"/>
  <remap from="~/input/kinematic_state" to="/localization/kinematic_state"/>
</node>
```

- [ ] **Step 2: Scenario script**

`scripts/return_home_failsafe_scenario.py` — adapt `scripts/offroad_goal_scenario.py` (reuse `yaw_from_quat`, `norm_angle`, the odom subscription and initial-pose publish). Flow: init pose at home → call `/return_home/set_home` → drive the vehicle out (publish a goal / drive manually) → call `/return_home/return_home` → wait until `/return_home/status.result == REACHED` (2) or timeout → print final position/heading error to the recorded home. Apache-2.0 header. Service calls use `std_srvs/srv/Trigger`; status read from `autoware_nav2_offroad_msgs/msg/ReturnHomeState`.

- [ ] **Step 3: Install the script**

In `CMakeLists.txt` `install(PROGRAMS ...)`, add `scripts/return_home_failsafe_scenario.py`.

- [ ] **Step 4: Docs**

In `README.md`, add a **Return-To-Home (failsafe)** section: what it is (free-plan shortest path to home over the SLAM map; manual trigger in v1, comms-loss watchdog is backlog), the `occupancy_grid_source:=slam` option, the `set_home`/`return_home`/`cancel_return` services + RViz buttons, and that it reuses the off-road single-goal autonomous flow (distinct from Teach & Repeat). In `BACKLOG.md`, add an item for the **automatic comms-loss watchdog** (configurable heartbeat topic + timeout → auto `return_home` + autonomous engage) and cross-reference the dynamic-obstacle-avoidance future requirement (existing item 4).

- [ ] **Step 5: Build + full package test + lint**

Run:
```bash
docker exec autoware bash -lc 'cd /workspace && source /opt/ros/humble/setup.bash && colcon build --symlink-install --packages-up-to autoware_nav2_offroad autoware_nav2_offroad_rviz_plugin && colcon test --packages-select autoware_nav2_offroad && colcon test-result --verbose'
docker exec autoware bash -lc 'cd /workspace/src/launcher/autoware_launch && pre-commit run --files <changed files> || true'
```
Expected: build clean; full package gtests pass (existing + `test_return_home_core`); pre-commit clean (or note if pre-commit is absent in the container).

- [ ] **Step 6: End-to-end sim check (manual)**

In `planning_simulator navigation_mode:=nav2_offroad occupancy_grid_source:=slam` with a SLAM map source publishing `/map`: `set_home`, drive out, `return_home`, confirm the vehicle plans a path over the map and stops within tolerance of home (run `return_home_failsafe_scenario.py`). Note as "needs full sim" if not runnable headless. `pkill` stray nodes afterward.

- [ ] **Step 7: Commit**

```bash
git add autoware_nav2_offroad/launch autoware_nav2_offroad/scripts autoware_nav2_offroad/CMakeLists.txt autoware_nav2_offroad/README.md autoware_nav2_offroad/BACKLOG.md
git commit -m "feat(nav2_offroad): launch return_home_node, RTH failsafe scenario + docs"
```

---

## Self-Review notes (spec coverage)

- Spec §4.1 `return_home_node` → Tasks 2 (core) + 3 (node). §4.2 SLAM costmap source → Task 4. §4.3 RViz controls → Task 5. Msg → Task 1.
- §5 data flow (set_home → return_home publishes `/planning/offroad_goal`; cancel publishes `/planning/offroad_cancel` Bool; reach via core) → Task 3.
- §6 safety (has-home gate, plan only over known space via `track_unknown_space`, cancel) → Tasks 3 + 4.
- §7 testing → Task 2 gtest, Task 3 smoke, Task 6 scenario + full test.
- §8 out-of-scope respected: NO comms watchdog, NO dynamic-obstacle avoidance built; both recorded in BACKLOG (Task 6 Step 4).
- §9 open decisions surfaced: SLAM topic default `/map` (Task 4 param, overridable), reach computed in core (Task 2/3), autonomous engage left to the operator/stack in v1 (noted in README, Task 6) — the engage-on-return question is part of the deferred comms-loss failsafe.
- Reuse honored: SLAM source reuses `perception_occupancy_relay_node`; drive reuses the off-road single-goal pipeline; no Teach & Repeat code touched.
