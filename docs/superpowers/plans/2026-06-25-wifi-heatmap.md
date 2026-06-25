# WiFi Signal-Strength Heatmap Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build an Autoware package family that samples onboard WiFi RSSI, accumulates it into a localized heatmap that persists across runs, and emits it both for visualization and as planning cost, with geo-referenced OpenStreetMap export.

**Architecture:** Three deliverable units mirroring the `autoware_nav2_offroad` pattern: a messages package; a `autoware_wifi_heatmap` package containing a pure ROS-free `HeatmapCore` (Welford accumulation + auto-grow + exact merge), a `wifi_sensor_node` (RSSI source), a `heatmap_mapper_node` (pose-synced mapping, persistence, cost output, GeoJSON export service), and a `WifiSignalLayer` `costmap_2d` plugin. Geo-export is a service on the mapper (no separate node). The pure core uses its own grid arrays for testability and trivial growth/merge; `grid_map` is used only at the node boundary for `grid_map_msgs/GridMap` publishing and rosbag persistence.

**Tech Stack:** ROS 2 Humble, C++17, ament_cmake, gtest, `grid_map_core`/`grid_map_ros`/`grid_map_msgs`, `nav2_costmap_2d` + `pluginlib`, `autoware_geography_utils`, `autoware_map_msgs`, `nav_msgs`, `tf2_ros`.

## Global Constraints

- **Package location:** all packages live in the `autoware_launch` checkout at `src/launcher/autoware_launch/tier4_universe_launch/`, alongside the `autoware_nav2_offroad` family.
- **Naming:** package family `autoware_wifi_heatmap`; C++ namespace `autoware::wifi_heatmap`; version `0.50.0`; maintainer `Maciej Krupka <maciej.krupka@put.poznan.pl>`; license `Apache License 2.0`.
- **Build/test ONLY inside the `autoware` devcontainer**, never the host. Every build/test command in this plan runs inside the container shell with `source /opt/ros/$ROS_DISTRO/setup.bash` already done.
- **ROS distro:** humble (default). C++ standard 17.
- **TDD:** pure logic (`HeatmapCore`, `proc_wireless` parser, `toGeoJson`) is written test-first with `ament_add_gtest`. Nodes get build + runtime smoke verification.
- **Lint:** every package depends on `autoware_lint_common` via `ament_lint_auto`; code must pass `ament_copyright` — each package needs a `LICENSE` (Apache-2.0 text) and a `CONTRIBUTING.md` containing the exact `apache2_contributing.txt` template text (the "See <url>" form fails `ament_copyright`).
- **Copyright header** on every source/header file:
  ```cpp
  // Copyright 2026 Maciej Krupka
  //
  // Licensed under the Apache License, Version 2.0 (the "License");
  // you may not use this file except in compliance with the License.
  // You may obtain a copy of the License at
  //
  //     http://www.apache.org/licenses/LICENSE-2.0
  //
  // Unless required by applicable law or agreed to in writing, software
  // distributed under the License is distributed on an "AS IS" BASIS,
  // WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
  // See the License for the specific language governing permissions and
  // limitations under the License.
  ```
- **Include-guard style:** `AUTOWARE__WIFI_HEATMAP__<FILE>_HPP_` (double underscore after namespace), matching Autoware's `ros-include-guard` hook.

## File Structure

```
src/launcher/autoware_launch/tier4_universe_launch/
├── autoware_wifi_heatmap_msgs/
│   ├── package.xml
│   ├── CMakeLists.txt
│   ├── LICENSE
│   ├── CONTRIBUTING.md
│   └── msg/WifiMeasurement.msg
└── autoware_wifi_heatmap/
    ├── package.xml
    ├── CMakeLists.txt
    ├── LICENSE
    ├── CONTRIBUTING.md
    ├── README.md
    ├── wifi_signal_layer_plugin.xml          # pluginlib manifest
    ├── include/autoware/wifi_heatmap/
    │   ├── heatmap_core.hpp                   # pure: geometry, Welford, grow, merge, cost
    │   ├── proc_wireless_parser.hpp           # pure: /proc/net/wireless parser
    │   ├── geo_export.hpp                     # pure: toGeoJson(core, projection_fn)
    │   ├── grid_map_io.hpp                    # core <-> grid_map::GridMap, bag save/load
    │   └── wifi_signal_layer.hpp              # costmap_2d::Layer plugin
    ├── src/
    │   ├── heatmap_core.cpp
    │   ├── proc_wireless_parser.cpp
    │   ├── geo_export.cpp
    │   ├── grid_map_io.cpp
    │   ├── wifi_sensor_node.cpp               # main()
    │   ├── heatmap_mapper_node.cpp            # main()
    │   └── wifi_signal_layer.cpp
    ├── test/
    │   ├── test_heatmap_core.cpp
    │   ├── test_proc_wireless_parser.cpp
    │   ├── test_geo_export.cpp
    │   └── test_grid_map_io.cpp
    ├── config/wifi_heatmap.param.yaml
    └── launch/wifi_heatmap.launch.xml
```

---

## Task 1: Messages package (`autoware_wifi_heatmap_msgs`)

**Files:**
- Create: `.../autoware_wifi_heatmap_msgs/msg/WifiMeasurement.msg`
- Create: `.../autoware_wifi_heatmap_msgs/package.xml`
- Create: `.../autoware_wifi_heatmap_msgs/CMakeLists.txt`
- Create: `.../autoware_wifi_heatmap_msgs/LICENSE` (Apache-2.0 full text)
- Create: `.../autoware_wifi_heatmap_msgs/CONTRIBUTING.md` (apache2_contributing.txt template text)

**Interfaces:**
- Produces: `autoware_wifi_heatmap_msgs/msg/WifiMeasurement` with fields `std_msgs/Header header`, `float32 signal_dbm`, `float32 link_quality`, `float32 frequency_mhz`, `string bssid`, `string ssid`.

- [ ] **Step 1: Create `msg/WifiMeasurement.msg`**

```
std_msgs/Header header
float32 signal_dbm
float32 link_quality
float32 frequency_mhz
string bssid
string ssid
```

- [ ] **Step 2: Create `package.xml`**

```xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>autoware_wifi_heatmap_msgs</name>
  <version>0.50.0</version>
  <description>Messages for the autoware_wifi_heatmap signal-strength mapping package</description>
  <maintainer email="maciej.krupka@put.poznan.pl">Maciej Krupka</maintainer>
  <license>Apache License 2.0</license>

  <buildtool_depend>ament_cmake</buildtool_depend>
  <buildtool_depend>rosidl_default_generators</buildtool_depend>

  <depend>builtin_interfaces</depend>
  <depend>std_msgs</depend>

  <exec_depend>rosidl_default_runtime</exec_depend>

  <test_depend>ament_lint_auto</test_depend>
  <test_depend>autoware_lint_common</test_depend>

  <member_of_group>rosidl_interface_packages</member_of_group>

  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
```

- [ ] **Step 3: Create `CMakeLists.txt`**

```cmake
cmake_minimum_required(VERSION 3.14)
project(autoware_wifi_heatmap_msgs)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/WifiMeasurement.msg"
  DEPENDENCIES std_msgs builtin_interfaces
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package()
```

> Note: `ament_cmake_auto` + `rosidl_generate_interfaces` is the canonical msgs pattern. Add `<buildtool_depend>ament_cmake_auto</buildtool_depend>` is implied via `autoware_cmake`; keep `ament_cmake` as above since this package only generates interfaces.

- [ ] **Step 4: Create `LICENSE` and `CONTRIBUTING.md`**

Copy the `LICENSE` file verbatim from `../autoware_nav2_offroad/LICENSE`. Copy `CONTRIBUTING.md` verbatim from `../autoware_nav2_offroad/CONTRIBUTING.md` (it already contains the exact `apache2_contributing.txt` template text that passes `ament_copyright`).

```bash
cp ../autoware_nav2_offroad/LICENSE .
cp ../autoware_nav2_offroad/CONTRIBUTING.md .
```

- [ ] **Step 5: Build the package**

Run (in container, from `/workspace`):
```bash
colcon build --symlink-install --packages-select autoware_wifi_heatmap_msgs
```
Expected: `Finished <<< autoware_wifi_heatmap_msgs` with no errors; `install/autoware_wifi_heatmap_msgs/...` contains the generated `WifiMeasurement` headers.

- [ ] **Step 6: Verify the message is generated**

Run:
```bash
source install/setup.bash
ros2 interface show autoware_wifi_heatmap_msgs/msg/WifiMeasurement
```
Expected: prints the six fields.

- [ ] **Step 7: Commit**

```bash
git add src/launcher/autoware_launch/tier4_universe_launch/autoware_wifi_heatmap_msgs
git commit -m "feat(wifi_heatmap): add autoware_wifi_heatmap_msgs with WifiMeasurement"
```

---

## Task 2: `HeatmapCore` — geometry, Welford accumulation, auto-grow

This task also scaffolds the `autoware_wifi_heatmap` package (package.xml, CMakeLists with the test target, LICENSE/CONTRIBUTING) because the core's test needs it.

**Files:**
- Create: `.../autoware_wifi_heatmap/package.xml`
- Create: `.../autoware_wifi_heatmap/CMakeLists.txt`
- Create: `.../autoware_wifi_heatmap/LICENSE`, `CONTRIBUTING.md`
- Create: `.../autoware_wifi_heatmap/include/autoware/wifi_heatmap/heatmap_core.hpp`
- Create: `.../autoware_wifi_heatmap/src/heatmap_core.cpp`
- Test: `.../autoware_wifi_heatmap/test/test_heatmap_core.cpp`

**Interfaces:**
- Produces: the `autoware::wifi_heatmap::HeatmapCore` class and its support types. Full public surface (used by Tasks 4, 7, 8, 9):

```cpp
namespace autoware::wifi_heatmap
{
enum class AccumulationMode { Welford, Ema };

struct CoreConfig
{
  double resolution = 1.0;       // meters per cell, > 0
  double rssi_min_dbm = -90.0;   // maps to cost 100
  double rssi_max_dbm = -40.0;   // maps to cost 0
  AccumulationMode accumulation = AccumulationMode::Welford;
  double ema_alpha = 0.3;        // used only in Ema mode, (0,1]
  double growth_margin = 10.0;   // meters added on each grow
};

struct GridGeometry
{
  double resolution;
  double origin_x;  // world X of the lower-left corner of cell (col=0)
  double origin_y;  // world Y of the lower-left corner of cell (row=0)
  int cols;         // X extent in cells
  int rows;         // Y extent in cells
};

class HeatmapCore
{
public:
  explicit HeatmapCore(const CoreConfig & config);

  // Update the cell containing (x,y); grows the grid if (x,y) is outside.
  // Returns false (no-op) if signal_dbm is NaN/inf. stamp is seconds.
  bool addSample(double x, double y, double signal_dbm, double stamp);

  // Merge another core's accumulated stats (must share resolution). Grows to the union.
  void mergeFrom(const HeatmapCore & other);

  // Row-major layers, size cols*rows, index = row*cols + col.
  // Empty cells: meanLayer()=NaN, countLayer()=0, m2Layer()=0, lastStampLayer()=0.
  const std::vector<float> & meanLayer() const;
  const std::vector<float> & countLayer() const;
  const std::vector<float> & m2Layer() const;
  const std::vector<float> & lastStampLayer() const;

  double stddevAt(int col, int row) const;           // 0 if count < 2
  std::vector<int8_t> toCostGrid() const;            // [0,100], -1 unknown

  const GridGeometry & geometry() const;
  const CoreConfig & config() const;

  bool worldToIndex(double x, double y, int & col, int & row) const;  // false if outside
  void indexToWorldCenter(int col, int row, double & x, double & y) const;

  // Build a core directly from layer arrays (used when loading persisted maps, Task 8).
  static HeatmapCore fromLayers(
    const CoreConfig & config, const GridGeometry & geom,
    const std::vector<float> & mean, const std::vector<float> & count,
    const std::vector<float> & m2, const std::vector<float> & last_stamp);
};
}  // namespace autoware::wifi_heatmap
```

Geometry rule (locked here, relied on by merge): the grid origin is always **snapped to the resolution lattice** — `origin_x = floor(min_x / resolution) * resolution` — so any two cores with the same resolution have cell boundaries that align, making merge a pure index shift.

- [ ] **Step 1: Write the failing test** — `test/test_heatmap_core.cpp`

```cpp
// Copyright 2026 Maciej Krupka  (full Apache header omitted here for brevity in the plan;
// include the full 13-line header from Global Constraints in the real file)
#include "autoware/wifi_heatmap/heatmap_core.hpp"

#include <gtest/gtest.h>

#include <cmath>

using autoware::wifi_heatmap::AccumulationMode;
using autoware::wifi_heatmap::CoreConfig;
using autoware::wifi_heatmap::HeatmapCore;

namespace
{
CoreConfig make_config()
{
  CoreConfig c;
  c.resolution = 1.0;
  c.growth_margin = 5.0;
  return c;
}
}  // namespace

TEST(HeatmapCore, SingleSampleSetsMeanAndCount)
{
  HeatmapCore core(make_config());
  ASSERT_TRUE(core.addSample(2.5, 3.5, -50.0, 1.0));

  int col = -1;
  int row = -1;
  ASSERT_TRUE(core.worldToIndex(2.5, 3.5, col, row));
  const int idx = row * core.geometry().cols + col;
  EXPECT_FLOAT_EQ(core.meanLayer()[idx], -50.0F);
  EXPECT_FLOAT_EQ(core.countLayer()[idx], 1.0F);
  EXPECT_FLOAT_EQ(core.lastStampLayer()[idx], 1.0F);
}

TEST(HeatmapCore, WelfordRunningMeanAndVariance)
{
  HeatmapCore core(make_config());
  // Three samples into the SAME cell: -40, -50, -60  -> mean -50, sample stddev 10.
  core.addSample(0.5, 0.5, -40.0, 1.0);
  core.addSample(0.5, 0.5, -50.0, 2.0);
  core.addSample(0.5, 0.5, -60.0, 3.0);

  int col = -1;
  int row = -1;
  ASSERT_TRUE(core.worldToIndex(0.5, 0.5, col, row));
  const int idx = row * core.geometry().cols + col;
  EXPECT_FLOAT_EQ(core.meanLayer()[idx], -50.0F);
  EXPECT_FLOAT_EQ(core.countLayer()[idx], 3.0F);
  EXPECT_NEAR(core.stddevAt(col, row), 10.0, 1e-6);  // sample stddev (n-1)
  EXPECT_FLOAT_EQ(core.lastStampLayer()[idx], 3.0F);  // most recent stamp wins
}

TEST(HeatmapCore, RejectsNonFiniteSignal)
{
  HeatmapCore core(make_config());
  EXPECT_FALSE(core.addSample(0.0, 0.0, std::nan(""), 1.0));
  EXPECT_FALSE(core.addSample(0.0, 0.0, std::numeric_limits<double>::infinity(), 1.0));
}

TEST(HeatmapCore, GrowsToIncludeOutsidePoint)
{
  HeatmapCore core(make_config());
  core.addSample(0.5, 0.5, -50.0, 1.0);
  const int cols0 = core.geometry().cols;

  // Far point forces a grow; existing data must be preserved at its world location.
  core.addSample(40.5, 40.5, -70.0, 2.0);
  EXPECT_GT(core.geometry().cols, cols0);

  int c0 = -1;
  int r0 = -1;
  ASSERT_TRUE(core.worldToIndex(0.5, 0.5, c0, r0));
  EXPECT_FLOAT_EQ(core.meanLayer()[r0 * core.geometry().cols + c0], -50.0F);

  int c1 = -1;
  int r1 = -1;
  ASSERT_TRUE(core.worldToIndex(40.5, 40.5, c1, r1));
  EXPECT_FLOAT_EQ(core.meanLayer()[r1 * core.geometry().cols + c1], -70.0F);
}

TEST(HeatmapCore, OriginSnappedToResolutionLattice)
{
  CoreConfig c = make_config();
  c.resolution = 2.0;
  HeatmapCore core(c);
  core.addSample(3.3, 7.9, -50.0, 1.0);
  // origin snapped to multiples of 2.0 and <= sample minus nothing-special.
  EXPECT_DOUBLE_EQ(std::fmod(core.geometry().origin_x, 2.0), 0.0);
  EXPECT_DOUBLE_EQ(std::fmod(core.geometry().origin_y, 2.0), 0.0);
}
```

- [ ] **Step 2: Create the package skeleton so the test can build**

`package.xml`:
```xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>autoware_wifi_heatmap</name>
  <version>0.50.0</version>
  <description>WiFi signal-strength heatmap mapping, cost output and OSM export for Autoware</description>
  <maintainer email="maciej.krupka@put.poznan.pl">Maciej Krupka</maintainer>
  <license>Apache License 2.0</license>

  <buildtool_depend>ament_cmake</buildtool_depend>

  <depend>autoware_geography_utils</depend>
  <depend>autoware_map_msgs</depend>
  <depend>autoware_wifi_heatmap_msgs</depend>
  <depend>geographic_msgs</depend>
  <depend>geometry_msgs</depend>
  <depend>grid_map_core</depend>
  <depend>grid_map_msgs</depend>
  <depend>grid_map_ros</depend>
  <depend>nav2_costmap_2d</depend>
  <depend>nav_msgs</depend>
  <depend>pluginlib</depend>
  <depend>rclcpp</depend>
  <depend>std_msgs</depend>
  <depend>std_srvs</depend>
  <depend>tf2</depend>
  <depend>tf2_geometry_msgs</depend>
  <depend>tf2_ros</depend>

  <test_depend>ament_lint_auto</test_depend>
  <test_depend>ament_cmake_gtest</test_depend>
  <test_depend>autoware_lint_common</test_depend>

  <export>
    <build_type>ament_cmake</build_type>
    <costmap_2d plugin="${prefix}/wifi_signal_layer_plugin.xml" />
  </export>
</package>
```

`CMakeLists.txt` (this task adds only the core lib + its test; later tasks extend it):
```cmake
cmake_minimum_required(VERSION 3.14)
project(autoware_wifi_heatmap)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)

add_library(heatmap_core
  src/heatmap_core.cpp
)
target_include_directories(heatmap_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

install(TARGETS heatmap_core
  EXPORT export_${PROJECT_NAME}
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_heatmap_core test/test_heatmap_core.cpp)
  if(TARGET test_heatmap_core)
    target_link_libraries(test_heatmap_core heatmap_core)
    target_include_directories(test_heatmap_core PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endif()
endif()

ament_package()
```

Copy `LICENSE` and `CONTRIBUTING.md` from `../autoware_nav2_offroad/` (as in Task 1, Step 4).

- [ ] **Step 3: Create the header** — `include/autoware/wifi_heatmap/heatmap_core.hpp`

Include the full Apache header, then the `#ifndef AUTOWARE__WIFI_HEATMAP__HEATMAP_CORE_HPP_` guard, then the exact public interface from the **Interfaces** block above. Add the private members:
```cpp
  CoreConfig config_;
  GridGeometry geom_{};
  std::vector<float> mean_;
  std::vector<float> count_;
  std::vector<float> m2_;
  std::vector<float> last_stamp_;

  void ensureCapacity(double x, double y);  // grow so (x,y) is inside
  void reallocate(const GridGeometry & new_geom);  // copy old layers into a larger grid
```
Include `<vector>`, `<cstdint>`.

- [ ] **Step 4: Run the test to verify it fails**

Run:
```bash
colcon build --symlink-install --packages-select autoware_wifi_heatmap
```
Expected: FAIL — linker/compile error, `heatmap_core.cpp` does not yet define the methods.

- [ ] **Step 5: Implement `heatmap_core.cpp`**

```cpp
// (full Apache header)
#include "autoware/wifi_heatmap/heatmap_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace autoware::wifi_heatmap
{
namespace
{
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

double snap_down(double v, double res) { return std::floor(v / res) * res; }
double snap_up(double v, double res) { return std::ceil(v / res) * res; }
}  // namespace

HeatmapCore::HeatmapCore(const CoreConfig & config) : config_(config)
{
  geom_.resolution = config_.resolution;
  geom_.origin_x = 0.0;
  geom_.origin_y = 0.0;
  geom_.cols = 0;
  geom_.rows = 0;
}

bool HeatmapCore::worldToIndex(double x, double y, int & col, int & row) const
{
  if (geom_.cols == 0 || geom_.rows == 0) {
    return false;
  }
  col = static_cast<int>(std::floor((x - geom_.origin_x) / geom_.resolution));
  row = static_cast<int>(std::floor((y - geom_.origin_y) / geom_.resolution));
  return col >= 0 && col < geom_.cols && row >= 0 && row < geom_.rows;
}

void HeatmapCore::indexToWorldCenter(int col, int row, double & x, double & y) const
{
  x = geom_.origin_x + (col + 0.5) * geom_.resolution;
  y = geom_.origin_y + (row + 0.5) * geom_.resolution;
}

void HeatmapCore::reallocate(const GridGeometry & new_geom)
{
  std::vector<float> nmean(static_cast<size_t>(new_geom.cols) * new_geom.rows, kNaN);
  std::vector<float> ncount(nmean.size(), 0.0F);
  std::vector<float> nm2(nmean.size(), 0.0F);
  std::vector<float> nstamp(nmean.size(), 0.0F);

  for (int r = 0; r < geom_.rows; ++r) {
    for (int c = 0; c < geom_.cols; ++c) {
      const int old_idx = r * geom_.cols + c;
      // world->new index via origin offset (resolutions equal, lattices aligned)
      const int nc = c + static_cast<int>(std::lround((geom_.origin_x - new_geom.origin_x) / geom_.resolution));
      const int nr = r + static_cast<int>(std::lround((geom_.origin_y - new_geom.origin_y) / geom_.resolution));
      const int nidx = nr * new_geom.cols + nc;
      nmean[nidx] = mean_[old_idx];
      ncount[nidx] = count_[old_idx];
      nm2[nidx] = m2_[old_idx];
      nstamp[nidx] = last_stamp_[old_idx];
    }
  }
  geom_ = new_geom;
  mean_ = std::move(nmean);
  count_ = std::move(ncount);
  m2_ = std::move(nm2);
  last_stamp_ = std::move(nstamp);
}

void HeatmapCore::ensureCapacity(double x, double y)
{
  const double res = geom_.resolution;
  if (geom_.cols == 0) {
    GridGeometry g;
    g.resolution = res;
    g.origin_x = snap_down(x - config_.growth_margin, res);
    g.origin_y = snap_down(y - config_.growth_margin, res);
    const double max_x = snap_up(x + config_.growth_margin, res);
    const double max_y = snap_up(y + config_.growth_margin, res);
    g.cols = std::max(1, static_cast<int>(std::lround((max_x - g.origin_x) / res)));
    g.rows = std::max(1, static_cast<int>(std::lround((max_y - g.origin_y) / res)));
    geom_ = g;
    mean_.assign(static_cast<size_t>(g.cols) * g.rows, kNaN);
    count_.assign(mean_.size(), 0.0F);
    m2_.assign(mean_.size(), 0.0F);
    last_stamp_.assign(mean_.size(), 0.0F);
    return;
  }
  int col = 0;
  int row = 0;
  if (worldToIndex(x, y, col, row)) {
    return;
  }
  const double cur_max_x = geom_.origin_x + geom_.cols * res;
  const double cur_max_y = geom_.origin_y + geom_.rows * res;
  GridGeometry g = geom_;
  g.origin_x = std::min(geom_.origin_x, snap_down(x - config_.growth_margin, res));
  g.origin_y = std::min(geom_.origin_y, snap_down(y - config_.growth_margin, res));
  const double new_max_x = std::max(cur_max_x, snap_up(x + config_.growth_margin, res));
  const double new_max_y = std::max(cur_max_y, snap_up(y + config_.growth_margin, res));
  g.cols = static_cast<int>(std::lround((new_max_x - g.origin_x) / res));
  g.rows = static_cast<int>(std::lround((new_max_y - g.origin_y) / res));
  reallocate(g);
}

bool HeatmapCore::addSample(double x, double y, double signal_dbm, double stamp)
{
  if (!std::isfinite(signal_dbm)) {
    return false;
  }
  ensureCapacity(x, y);
  int col = 0;
  int row = 0;
  worldToIndex(x, y, col, row);
  const int idx = row * geom_.cols + col;

  if (count_[idx] < 0.5F) {
    mean_[idx] = static_cast<float>(signal_dbm);
    count_[idx] = 1.0F;
    m2_[idx] = 0.0F;
  } else if (config_.accumulation == AccumulationMode::Welford) {
    const double n = count_[idx] + 1.0;
    const double delta = signal_dbm - mean_[idx];
    const double new_mean = mean_[idx] + delta / n;
    m2_[idx] += static_cast<float>(delta * (signal_dbm - new_mean));
    mean_[idx] = static_cast<float>(new_mean);
    count_[idx] = static_cast<float>(n);
  } else {  // Ema
    mean_[idx] = static_cast<float>(
      config_.ema_alpha * signal_dbm + (1.0 - config_.ema_alpha) * mean_[idx]);
    count_[idx] += 1.0F;
  }
  last_stamp_[idx] = static_cast<float>(stamp);
  return true;
}

double HeatmapCore::stddevAt(int col, int row) const
{
  const int idx = row * geom_.cols + col;
  if (count_[idx] < 1.5F) {
    return 0.0;
  }
  return std::sqrt(m2_[idx] / (count_[idx] - 1.0F));
}

const std::vector<float> & HeatmapCore::meanLayer() const { return mean_; }
const std::vector<float> & HeatmapCore::countLayer() const { return count_; }
const std::vector<float> & HeatmapCore::m2Layer() const { return m2_; }
const std::vector<float> & HeatmapCore::lastStampLayer() const { return last_stamp_; }
const GridGeometry & HeatmapCore::geometry() const { return geom_; }
const CoreConfig & HeatmapCore::config() const { return config_; }

// mergeFrom, toCostGrid, fromLayers are added in Tasks 3 and 4.
}  // namespace autoware::wifi_heatmap
```

> For this task, add temporary throwaway stub definitions returning empty/identity for `mergeFrom`, `toCostGrid`, and `fromLayers` so the library links, OR declare them but leave the implementations for Tasks 3/4. Simplest: implement them now exactly as Tasks 3 and 4 specify and fold those tasks' code in. To keep tasks independently reviewable, this task declares them in the header but provides minimal definitions: `void HeatmapCore::mergeFrom(const HeatmapCore &) {}`, `std::vector<int8_t> HeatmapCore::toCostGrid() const { return {}; }`, and a `fromLayers` that constructs via the private members. These are replaced in Tasks 3/4.

- [ ] **Step 6: Run the test to verify it passes**

Run:
```bash
colcon build --symlink-install --packages-select autoware_wifi_heatmap \
  && colcon test --packages-select autoware_wifi_heatmap --ctest-args -R test_heatmap_core \
  && colcon test-result --verbose
```
Expected: `test_heatmap_core` — all 5 tests PASS, 0 failures.

- [ ] **Step 7: Commit**

```bash
git add src/launcher/autoware_launch/tier4_universe_launch/autoware_wifi_heatmap
git commit -m "feat(wifi_heatmap): HeatmapCore Welford accumulation with auto-grow"
```

---

## Task 3: `HeatmapCore::mergeFrom` — exact parallel-Welford merge

**Files:**
- Modify: `.../src/heatmap_core.cpp` (replace the `mergeFrom` stub; add `fromLayers`)
- Test: `.../test/test_heatmap_core.cpp` (append cases)

**Interfaces:**
- Consumes: `HeatmapCore` public API from Task 2.
- Produces: working `mergeFrom(const HeatmapCore & other)` and `fromLayers(...)` (signatures from Task 2's Interfaces block).

- [ ] **Step 1: Append failing tests** to `test/test_heatmap_core.cpp`

```cpp
TEST(HeatmapCore, MergeEqualsDirectAccumulation)
{
  CoreConfig cfg;
  cfg.resolution = 1.0;
  cfg.growth_margin = 5.0;

  // Reference: all six samples into one core.
  HeatmapCore ref(cfg);
  const double xs[] = {0.5, 0.5, 0.5, 0.5, 0.5, 0.5};
  const double vs[] = {-40, -50, -60, -45, -55, -65};
  for (int i = 0; i < 6; ++i) {
    ref.addSample(xs[i], 0.5, vs[i], i + 1);
  }

  // Two partial cores merged.
  HeatmapCore a(cfg);
  HeatmapCore b(cfg);
  for (int i = 0; i < 3; ++i) {
    a.addSample(0.5, 0.5, vs[i], i + 1);
  }
  for (int i = 3; i < 6; ++i) {
    b.addSample(0.5, 0.5, vs[i], i + 1);
  }
  a.mergeFrom(b);

  int c = -1;
  int r = -1;
  ASSERT_TRUE(ref.worldToIndex(0.5, 0.5, c, r));
  const int ridx = r * ref.geometry().cols + c;
  int c2 = -1;
  int r2 = -1;
  ASSERT_TRUE(a.worldToIndex(0.5, 0.5, c2, r2));
  const int aidx = r2 * a.geometry().cols + c2;

  EXPECT_NEAR(a.countLayer()[aidx], ref.countLayer()[ridx], 1e-4);
  EXPECT_NEAR(a.meanLayer()[aidx], ref.meanLayer()[ridx], 1e-3);
  EXPECT_NEAR(a.stddevAt(c2, r2), ref.stddevAt(c, r), 1e-3);
}

TEST(HeatmapCore, MergeGrowsToUnionAndKeepsDisjointCells)
{
  CoreConfig cfg;
  cfg.resolution = 1.0;
  cfg.growth_margin = 2.0;

  HeatmapCore a(cfg);
  a.addSample(0.5, 0.5, -50.0, 1.0);
  HeatmapCore b(cfg);
  b.addSample(20.5, 0.5, -70.0, 1.0);
  a.mergeFrom(b);

  int ca = -1;
  int ra = -1;
  ASSERT_TRUE(a.worldToIndex(0.5, 0.5, ca, ra));
  EXPECT_FLOAT_EQ(a.meanLayer()[ra * a.geometry().cols + ca], -50.0F);
  int cb = -1;
  int rb = -1;
  ASSERT_TRUE(a.worldToIndex(20.5, 0.5, cb, rb));
  EXPECT_FLOAT_EQ(a.meanLayer()[rb * a.geometry().cols + cb], -70.0F);
}
```

- [ ] **Step 2: Run to verify failure**

Run:
```bash
colcon build --symlink-install --packages-select autoware_wifi_heatmap \
  && colcon test --packages-select autoware_wifi_heatmap --ctest-args -R test_heatmap_core \
  && colcon test-result --verbose
```
Expected: the two new tests FAIL (stub `mergeFrom` does nothing).

- [ ] **Step 3: Implement `mergeFrom` and `fromLayers`** in `heatmap_core.cpp` (replace the stubs)

```cpp
HeatmapCore HeatmapCore::fromLayers(
  const CoreConfig & config, const GridGeometry & geom,
  const std::vector<float> & mean, const std::vector<float> & count,
  const std::vector<float> & m2, const std::vector<float> & last_stamp)
{
  HeatmapCore core(config);
  core.geom_ = geom;
  core.mean_ = mean;
  core.count_ = count;
  core.m2_ = m2;
  core.last_stamp_ = last_stamp;
  return core;
}

void HeatmapCore::mergeFrom(const HeatmapCore & other)
{
  if (other.geom_.cols == 0) {
    return;
  }
  // Grow self to cover both extents by feeding the other's corner positions.
  ensureCapacity(other.geom_.origin_x + 0.5 * geom_.resolution,
                 other.geom_.origin_y + 0.5 * geom_.resolution);
  ensureCapacity(
    other.geom_.origin_x + (other.geom_.cols - 0.5) * geom_.resolution,
    other.geom_.origin_y + (other.geom_.rows - 0.5) * geom_.resolution);

  for (int r = 0; r < other.geom_.rows; ++r) {
    for (int c = 0; c < other.geom_.cols; ++c) {
      const int oidx = r * other.geom_.cols + c;
      const float ocount = other.count_[oidx];
      if (ocount < 0.5F) {
        continue;
      }
      double wx = 0.0;
      double wy = 0.0;
      other.indexToWorldCenter(c, r, wx, wy);
      int sc = 0;
      int sr = 0;
      worldToIndex(wx, wy, sc, sr);
      const int sidx = sr * geom_.cols + sc;

      if (count_[sidx] < 0.5F) {
        mean_[sidx] = other.mean_[oidx];
        count_[sidx] = ocount;
        m2_[sidx] = other.m2_[oidx];
        last_stamp_[sidx] = other.last_stamp_[oidx];
        continue;
      }
      // Parallel-Welford merge.
      const double na = count_[sidx];
      const double nb = ocount;
      const double n = na + nb;
      const double delta = static_cast<double>(other.mean_[oidx]) - mean_[sidx];
      const double new_mean = mean_[sidx] + delta * nb / n;
      const double new_m2 =
        static_cast<double>(m2_[sidx]) + other.m2_[oidx] + delta * delta * na * nb / n;
      mean_[sidx] = static_cast<float>(new_mean);
      m2_[sidx] = static_cast<float>(new_m2);
      count_[sidx] = static_cast<float>(n);
      last_stamp_[sidx] = std::max(last_stamp_[sidx], other.last_stamp_[oidx]);
    }
  }
}
```

- [ ] **Step 4: Run to verify pass**

Run the same command as Step 2. Expected: all `test_heatmap_core` tests PASS.

- [ ] **Step 5: Commit**

```bash
git add -A && git commit -m "feat(wifi_heatmap): exact parallel-Welford mergeFrom + fromLayers"
```

---

## Task 4: `HeatmapCore::toCostGrid` — RSSI → cost mapping

**Files:**
- Modify: `.../src/heatmap_core.cpp` (replace the `toCostGrid` stub)
- Test: `.../test/test_heatmap_core.cpp` (append)

**Interfaces:**
- Produces: `std::vector<int8_t> toCostGrid() const` — row-major, same size/order as the layers. Cost `100*(rssi_max - mean)/(rssi_max - rssi_min)` clamped to `[0,100]`; empty cells → `-1`.

- [ ] **Step 1: Append failing test**

```cpp
TEST(HeatmapCore, CostGridMapsRssiLinearlyWeakIsHigh)
{
  CoreConfig cfg;
  cfg.resolution = 1.0;
  cfg.rssi_min_dbm = -90.0;  // -> cost 100
  cfg.rssi_max_dbm = -40.0;  // -> cost 0
  cfg.growth_margin = 1.0;
  HeatmapCore core(cfg);

  core.addSample(0.5, 0.5, -40.0, 1.0);   // strong -> cost 0
  core.addSample(2.5, 0.5, -90.0, 1.0);   // weak   -> cost 100
  core.addSample(4.5, 0.5, -65.0, 1.0);   // mid    -> cost 50

  const auto cost = core.toCostGrid();
  auto cost_at = [&](double x, double y) {
    int c = -1;
    int r = -1;
    core.worldToIndex(x, y, c, r);
    return cost[r * core.geometry().cols + c];
  };
  EXPECT_EQ(cost_at(0.5, 0.5), 0);
  EXPECT_EQ(cost_at(2.5, 0.5), 100);
  EXPECT_EQ(cost_at(4.5, 0.5), 50);

  // An untouched cell is unknown (-1).
  int c = -1;
  int r = -1;
  ASSERT_TRUE(core.worldToIndex(1.5, 0.5, c, r));
  EXPECT_EQ(cost[r * core.geometry().cols + c], -1);
}
```

- [ ] **Step 2: Run to verify failure** (same build+test command as Task 3 Step 2). Expected: new test FAILS.

- [ ] **Step 3: Implement `toCostGrid`** (replace stub)

```cpp
std::vector<int8_t> HeatmapCore::toCostGrid() const
{
  std::vector<int8_t> cost(mean_.size(), static_cast<int8_t>(-1));
  const double span = config_.rssi_max_dbm - config_.rssi_min_dbm;
  for (size_t i = 0; i < mean_.size(); ++i) {
    if (count_[i] < 0.5F) {
      continue;
    }
    double c = 100.0;
    if (std::abs(span) > 1e-9) {
      c = 100.0 * (config_.rssi_max_dbm - mean_[i]) / span;
    }
    c = std::clamp(c, 0.0, 100.0);
    cost[i] = static_cast<int8_t>(std::lround(c));
  }
  return cost;
}
```

- [ ] **Step 4: Run to verify pass.** Expected: all `test_heatmap_core` PASS.

- [ ] **Step 5: Commit**

```bash
git add -A && git commit -m "feat(wifi_heatmap): toCostGrid RSSI-to-cost mapping (weak=high)"
```

---

## Task 5: `/proc/net/wireless` parser

**Files:**
- Create: `.../include/autoware/wifi_heatmap/proc_wireless_parser.hpp`
- Create: `.../src/proc_wireless_parser.cpp`
- Modify: `.../CMakeLists.txt` (add `proc_wireless_parser` lib + test target)
- Test: `.../test/test_proc_wireless_parser.cpp`

**Interfaces:**
- Produces:
```cpp
namespace autoware::wifi_heatmap
{
struct WirelessSample
{
  double link_quality;  // raw "Quality link" column (e.g. 70)
  double signal_dbm;    // "Quality level" column in dBm (e.g. -40)
};
// Parse the text of /proc/net/wireless for a given interface (e.g. "wlan0").
// Returns std::nullopt if the interface line is absent or malformed.
std::optional<WirelessSample> parseProcWireless(
  const std::string & content, const std::string & interface);
}  // namespace autoware::wifi_heatmap
```

- [ ] **Step 1: Write the failing test** — `test/test_proc_wireless_parser.cpp`

```cpp
// (full Apache header)
#include "autoware/wifi_heatmap/proc_wireless_parser.hpp"

#include <gtest/gtest.h>

using autoware::wifi_heatmap::parseProcWireless;

namespace
{
// Real-world shape of /proc/net/wireless (two header lines + data lines).
const char * kSample =
  "Inter-| sta-|   Quality        |   Discarded packets               | Missed | WE\n"
  " face | tus | link level noise |  nwid  crypt   frag  retry   misc | beacon | 22\n"
  " wlan0: 0000   70.  -40.  -256        0      0      0      0      0        0\n"
  " eth0: 0000   55.  -60.  -256        0      0      0      0      0        0\n";
}  // namespace

TEST(ProcWirelessParser, ParsesSignalAndQualityForInterface)
{
  const auto s = parseProcWireless(kSample, "wlan0");
  ASSERT_TRUE(s.has_value());
  EXPECT_DOUBLE_EQ(s->link_quality, 70.0);
  EXPECT_DOUBLE_EQ(s->signal_dbm, -40.0);
}

TEST(ProcWirelessParser, PicksTheRequestedInterface)
{
  const auto s = parseProcWireless(kSample, "eth0");
  ASSERT_TRUE(s.has_value());
  EXPECT_DOUBLE_EQ(s->signal_dbm, -60.0);
}

TEST(ProcWirelessParser, ReturnsNulloptForMissingInterface)
{
  EXPECT_FALSE(parseProcWireless(kSample, "wlan9").has_value());
}

TEST(ProcWirelessParser, ReturnsNulloptForGarbage)
{
  EXPECT_FALSE(parseProcWireless("not a wireless file", "wlan0").has_value());
}
```

- [ ] **Step 2: Add the lib + test target to `CMakeLists.txt`**

Add after the `heatmap_core` library block:
```cmake
add_library(proc_wireless_parser
  src/proc_wireless_parser.cpp
)
target_include_directories(proc_wireless_parser PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
```
Add `proc_wireless_parser` to the `install(TARGETS ...)` list. Add inside `BUILD_TESTING`:
```cmake
  ament_add_gtest(test_proc_wireless_parser test/test_proc_wireless_parser.cpp)
  if(TARGET test_proc_wireless_parser)
    target_link_libraries(test_proc_wireless_parser proc_wireless_parser)
    target_include_directories(test_proc_wireless_parser PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endif()
```

- [ ] **Step 3: Run to verify failure** (build only — link error). Expected: FAIL.

- [ ] **Step 4: Implement** `proc_wireless_parser.cpp`

```cpp
// (full Apache header)
#include "autoware/wifi_heatmap/proc_wireless_parser.hpp"

#include <sstream>
#include <string>

namespace autoware::wifi_heatmap
{
std::optional<WirelessSample> parseProcWireless(
  const std::string & content, const std::string & interface)
{
  std::istringstream stream(content);
  std::string line;
  const std::string key = interface + ":";
  while (std::getline(stream, line)) {
    const auto pos = line.find(key);
    if (pos == std::string::npos) {
      continue;
    }
    // Everything after "<iface>:" -> status, quality, level, noise, ...
    std::istringstream ls(line.substr(pos + key.size()));
    std::string status;
    std::string quality;
    std::string level;
    if (!(ls >> status >> quality >> level)) {
      return std::nullopt;
    }
    auto strip = [](std::string v) {
      if (!v.empty() && v.back() == '.') {
        v.pop_back();
      }
      return v;
    };
    try {
      WirelessSample s;
      s.link_quality = std::stod(strip(quality));
      s.signal_dbm = std::stod(strip(level));
      return s;
    } catch (const std::exception &) {
      return std::nullopt;
    }
  }
  return std::nullopt;
}
}  // namespace autoware::wifi_heatmap
```
Header includes `<optional>`, `<string>`.

- [ ] **Step 5: Run to verify pass.** Expected: 4 tests PASS.

- [ ] **Step 6: Commit**

```bash
git add -A && git commit -m "feat(wifi_heatmap): pure /proc/net/wireless parser"
```

---

## Task 6: `wifi_sensor_node`

**Files:**
- Create: `.../src/wifi_sensor_node.cpp`
- Modify: `.../CMakeLists.txt` (executable)
- (No unit test — backend reads a live file; verified by build + runtime smoke with the mock backend.)

**Interfaces:**
- Consumes: `parseProcWireless` (Task 5), `autoware_wifi_heatmap_msgs/msg/WifiMeasurement` (Task 1).
- Produces: executable `wifi_sensor_node` publishing `~/measurement` (`WifiMeasurement`) at `sample_rate_hz`.
- Params: `interface` (string, default `wlan0`), `sample_rate_hz` (double, default `2.0`), `backend` (string, `proc_wireless`|`mock`), `proc_path` (string, default `/proc/net/wireless`), `quality_max` (double, default `70.0`, used to normalize `link_quality` to 0–100), `mock_signal_dbm` (double, default `-55.0`, used by the `mock` backend).

- [ ] **Step 1: Implement the node**

```cpp
// (full Apache header)
#include "autoware/wifi_heatmap/proc_wireless_parser.hpp"

#include <rclcpp/rclcpp.hpp>

#include <autoware_wifi_heatmap_msgs/msg/wifi_measurement.hpp>

#include <chrono>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>

namespace autoware::wifi_heatmap
{
class WifiSensorNode : public rclcpp::Node
{
public:
  WifiSensorNode() : Node("wifi_sensor_node")
  {
    interface_ = declare_parameter<std::string>("interface", "wlan0");
    backend_ = declare_parameter<std::string>("backend", "proc_wireless");
    proc_path_ = declare_parameter<std::string>("proc_path", "/proc/net/wireless");
    quality_max_ = declare_parameter<double>("quality_max", 70.0);
    mock_signal_dbm_ = declare_parameter<double>("mock_signal_dbm", -55.0);
    const double rate = declare_parameter<double>("sample_rate_hz", 2.0);

    pub_ = create_publisher<autoware_wifi_heatmap_msgs::msg::WifiMeasurement>("~/measurement", 10);
    const auto period = std::chrono::duration<double>(1.0 / std::max(rate, 0.1));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&WifiSensorNode::onTimer, this));
  }

private:
  void onTimer()
  {
    autoware_wifi_heatmap_msgs::msg::WifiMeasurement msg;
    msg.header.stamp = now();
    msg.header.frame_id = interface_;

    if (backend_ == "mock") {
      msg.signal_dbm = static_cast<float>(mock_signal_dbm_);
      msg.link_quality = 100.0F;
    } else {
      std::ifstream f(proc_path_);
      if (!f) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "cannot open %s", proc_path_.c_str());
        return;
      }
      std::stringstream ss;
      ss << f.rdbuf();
      const auto s = parseProcWireless(ss.str(), interface_);
      if (!s) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "no wireless data for %s", interface_.c_str());
        return;
      }
      msg.signal_dbm = static_cast<float>(s->signal_dbm);
      msg.link_quality =
        static_cast<float>(std::clamp(100.0 * s->link_quality / std::max(quality_max_, 1.0), 0.0, 100.0));
    }
    pub_->publish(msg);
  }

  std::string interface_;
  std::string backend_;
  std::string proc_path_;
  double quality_max_{70.0};
  double mock_signal_dbm_{-55.0};
  rclcpp::Publisher<autoware_wifi_heatmap_msgs::msg::WifiMeasurement>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace autoware::wifi_heatmap

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<autoware::wifi_heatmap::WifiSensorNode>());
  rclcpp::shutdown();
  return 0;
}
```
Add `#include <algorithm>` for `std::clamp`/`std::max`.

- [ ] **Step 2: Add to `CMakeLists.txt`**

```cmake
find_package(rclcpp REQUIRED)
find_package(autoware_wifi_heatmap_msgs REQUIRED)

add_executable(wifi_sensor_node src/wifi_sensor_node.cpp)
target_link_libraries(wifi_sensor_node proc_wireless_parser)
target_include_directories(wifi_sensor_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(wifi_sensor_node rclcpp autoware_wifi_heatmap_msgs)
```
Add `wifi_sensor_node` to `install(TARGETS ... DESTINATION lib/${PROJECT_NAME})`.

- [ ] **Step 3: Build**

```bash
colcon build --symlink-install --packages-up-to autoware_wifi_heatmap
```
Expected: success.

- [ ] **Step 4: Runtime smoke (mock backend)**

```bash
source install/setup.bash
ros2 run autoware_wifi_heatmap wifi_sensor_node --ros-args -p backend:=mock -p sample_rate_hz:=5.0 &
sleep 2
ros2 topic echo --once /wifi_sensor_node/measurement
kill %1; pkill -f wifi_sensor_node || true
```
Expected: one `WifiMeasurement` with `signal_dbm: -55.0`, `link_quality: 100.0`.

- [ ] **Step 5: Commit**

```bash
git add -A && git commit -m "feat(wifi_heatmap): wifi_sensor_node with proc_wireless and mock backends"
```

---

## Task 7: `toGeoJson` — geo-referenced export (pure)

**Files:**
- Create: `.../include/autoware/wifi_heatmap/geo_export.hpp`
- Create: `.../src/geo_export.cpp`
- Modify: `.../CMakeLists.txt` (lib + test)
- Test: `.../test/test_geo_export.cpp`

**Interfaces:**
- Consumes: `HeatmapCore` (Task 2).
- Produces:
```cpp
namespace autoware::wifi_heatmap
{
struct LatLon { double lat; double lon; };
using ProjectionFn = std::function<LatLon(double x, double y)>;
// GeoJSON FeatureCollection: one Point feature per populated cell, at the cell
// center projected to lat/lon, with properties {rssi, count, stddev}.
std::string toGeoJson(const HeatmapCore & core, const ProjectionFn & project);
}  // namespace autoware::wifi_heatmap
```
GeoJSON coordinate order is `[lon, lat]` (RFC 7946).

- [ ] **Step 1: Write the failing test** — `test/test_geo_export.cpp`

```cpp
// (full Apache header)
#include "autoware/wifi_heatmap/geo_export.hpp"
#include "autoware/wifi_heatmap/heatmap_core.hpp"

#include <gtest/gtest.h>

#include <string>

using autoware::wifi_heatmap::CoreConfig;
using autoware::wifi_heatmap::HeatmapCore;
using autoware::wifi_heatmap::LatLon;
using autoware::wifi_heatmap::toGeoJson;

TEST(GeoExport, EmitsFeaturePerPopulatedCellWithProjectedCoords)
{
  CoreConfig cfg;
  cfg.resolution = 1.0;
  cfg.growth_margin = 1.0;
  HeatmapCore core(cfg);
  core.addSample(0.5, 0.5, -50.0, 1.0);

  // Known affine "projection": lon = x*0.001, lat = y*0.001 + 50.
  auto proj = [](double x, double y) {
    return LatLon{y * 0.001 + 50.0, x * 0.001};
  };
  const std::string json = toGeoJson(core, proj);

  EXPECT_NE(json.find("\"FeatureCollection\""), std::string::npos);
  EXPECT_NE(json.find("\"rssi\""), std::string::npos);
  EXPECT_NE(json.find("\"count\""), std::string::npos);
  // Cell center (0.5,0.5) -> [lon=0.0005, lat=50.0005]; check lon then lat substrings.
  EXPECT_NE(json.find("0.0005"), std::string::npos);
  EXPECT_NE(json.find("50.0005"), std::string::npos);
}

TEST(GeoExport, EmptyMapIsEmptyFeatureCollection)
{
  CoreConfig cfg;
  HeatmapCore core(cfg);
  auto proj = [](double, double) { return LatLon{0.0, 0.0}; };
  const std::string json = toGeoJson(core, proj);
  EXPECT_NE(json.find("\"features\""), std::string::npos);
  EXPECT_NE(json.find("[]"), std::string::npos);  // no features
}
```

- [ ] **Step 2: Add lib + test target to `CMakeLists.txt`** (same pattern as Task 5 — `geo_export` library linking `heatmap_core`, and `test_geo_export` linking both). Add `geo_export` to install list.

- [ ] **Step 3: Run to verify failure.** Expected: FAIL (link error).

- [ ] **Step 4: Implement** `geo_export.cpp`

```cpp
// (full Apache header)
#include "autoware/wifi_heatmap/geo_export.hpp"

#include <iomanip>
#include <sstream>

namespace autoware::wifi_heatmap
{
std::string toGeoJson(const HeatmapCore & core, const ProjectionFn & project)
{
  const auto & geom = core.geometry();
  const auto & mean = core.meanLayer();
  const auto & count = core.countLayer();

  std::ostringstream os;
  os << std::setprecision(10);
  os << "{\"type\":\"FeatureCollection\",\"features\":[";
  bool first = true;
  for (int r = 0; r < geom.rows; ++r) {
    for (int c = 0; c < geom.cols; ++c) {
      const int idx = r * geom.cols + c;
      if (count[idx] < 0.5F) {
        continue;
      }
      double x = 0.0;
      double y = 0.0;
      core.indexToWorldCenter(c, r, x, y);
      const LatLon ll = project(x, y);
      if (!first) {
        os << ",";
      }
      first = false;
      os << "{\"type\":\"Feature\",\"geometry\":{\"type\":\"Point\","
         << "\"coordinates\":[" << ll.lon << "," << ll.lat << "]},"
         << "\"properties\":{\"rssi\":" << mean[idx]
         << ",\"count\":" << static_cast<long>(count[idx])
         << ",\"stddev\":" << core.stddevAt(c, r) << "}}";
    }
  }
  os << "]}";
  return os.str();
}
}  // namespace autoware::wifi_heatmap
```
Header includes `<functional>`, `<string>` and `#include "autoware/wifi_heatmap/heatmap_core.hpp"`.

- [ ] **Step 5: Run to verify pass.** Expected: 2 tests PASS.

- [ ] **Step 6: Commit**

```bash
git add -A && git commit -m "feat(wifi_heatmap): pure GeoJSON export with injectable projection"
```

---

## Task 8: grid_map conversion + rosbag persistence round-trip

**Files:**
- Create: `.../include/autoware/wifi_heatmap/grid_map_io.hpp`
- Create: `.../src/grid_map_io.cpp`
- Modify: `.../CMakeLists.txt` (lib + test)
- Test: `.../test/test_grid_map_io.cpp`

**Interfaces:**
- Consumes: `HeatmapCore` (Tasks 2–4).
- Produces:
```cpp
namespace autoware::wifi_heatmap
{
// Convert core -> grid_map::GridMap with layers
// {"rssi_mean","count","rssi_m2","last_stamp"}, frame_id set by caller.
grid_map::GridMap toGridMap(const HeatmapCore & core, const std::string & frame_id);

// Rebuild a HeatmapCore from a GridMap previously produced by toGridMap.
HeatmapCore fromGridMap(const grid_map::GridMap & gm, const CoreConfig & config);

// Persistence (uses grid_map_ros bag helpers).
bool saveMap(const HeatmapCore & core, const std::string & path, const std::string & frame_id);
std::optional<HeatmapCore> loadMap(const std::string & path, const CoreConfig & config);
}  // namespace autoware::wifi_heatmap
```

> Conversion detail: grid_map's position convention differs from this core (grid_map centers the map at `getPosition()` with x pointing to the first row). The implementer must map core cell `(col,row)` ↔ grid_map index consistently; the round-trip test below is the contract — make it pass, exact values for `count`/`m2` preserved.

- [ ] **Step 1: Write the failing round-trip test** — `test/test_grid_map_io.cpp`

```cpp
// (full Apache header)
#include "autoware/wifi_heatmap/grid_map_io.hpp"
#include "autoware/wifi_heatmap/heatmap_core.hpp"

#include <gtest/gtest.h>

#include <cstdio>
#include <string>

using autoware::wifi_heatmap::CoreConfig;
using autoware::wifi_heatmap::HeatmapCore;

namespace
{
HeatmapCore make_populated()
{
  CoreConfig cfg;
  cfg.resolution = 1.0;
  cfg.growth_margin = 2.0;
  HeatmapCore core(cfg);
  core.addSample(0.5, 0.5, -40.0, 1.0);
  core.addSample(0.5, 0.5, -60.0, 2.0);  // cell with count=2, m2!=0
  core.addSample(5.5, 3.5, -70.0, 3.0);
  return core;
}
}  // namespace

TEST(GridMapIo, GridMapRoundTripPreservesStats)
{
  const HeatmapCore core = make_populated();
  const auto gm = autoware::wifi_heatmap::toGridMap(core, "map");
  const HeatmapCore back = autoware::wifi_heatmap::fromGridMap(gm, core.config());

  for (double x : {0.5, 5.5}) {
    const double y = (x < 1.0) ? 0.5 : 3.5;
    int c0 = -1;
    int r0 = -1;
    int c1 = -1;
    int r1 = -1;
    ASSERT_TRUE(core.worldToIndex(x, y, c0, r0));
    ASSERT_TRUE(back.worldToIndex(x, y, c1, r1));
    EXPECT_FLOAT_EQ(
      back.meanLayer()[r1 * back.geometry().cols + c1],
      core.meanLayer()[r0 * core.geometry().cols + c0]);
    EXPECT_FLOAT_EQ(
      back.countLayer()[r1 * back.geometry().cols + c1],
      core.countLayer()[r0 * core.geometry().cols + c0]);
  }
}

TEST(GridMapIo, BagSaveLoadRoundTrip)
{
  const HeatmapCore core = make_populated();
  const std::string path = std::string(std::getenv("TEST_TMPDIR") ? std::getenv("TEST_TMPDIR") : "/tmp") +
                           "/wifi_heatmap_test_map";
  ASSERT_TRUE(autoware::wifi_heatmap::saveMap(core, path, "map"));
  const auto loaded = autoware::wifi_heatmap::loadMap(path, core.config());
  ASSERT_TRUE(loaded.has_value());

  int c0 = -1;
  int r0 = -1;
  int c1 = -1;
  int r1 = -1;
  ASSERT_TRUE(core.worldToIndex(0.5, 0.5, c0, r0));
  ASSERT_TRUE(loaded->worldToIndex(0.5, 0.5, c1, r1));
  EXPECT_FLOAT_EQ(
    loaded->countLayer()[r1 * loaded->geometry().cols + c1],
    core.countLayer()[r0 * core.geometry().cols + c0]);
}
```

- [ ] **Step 2: Add lib + test target to `CMakeLists.txt`**

```cmake
find_package(grid_map_core REQUIRED)
find_package(grid_map_ros REQUIRED)

add_library(grid_map_io src/grid_map_io.cpp)
target_include_directories(grid_map_io PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(grid_map_io heatmap_core)
ament_target_dependencies(grid_map_io grid_map_core grid_map_ros)
```
Add `grid_map_io` to install list. In `BUILD_TESTING`:
```cmake
  ament_add_gtest(test_grid_map_io test/test_grid_map_io.cpp)
  if(TARGET test_grid_map_io)
    target_link_libraries(test_grid_map_io grid_map_io)
    target_include_directories(test_grid_map_io PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    ament_target_dependencies(test_grid_map_io grid_map_core grid_map_ros)
  endif()
```

- [ ] **Step 3: Run to verify failure.** Expected: FAIL.

- [ ] **Step 4: Implement** `grid_map_io.cpp`

```cpp
// (full Apache header)
#include "autoware/wifi_heatmap/grid_map_io.hpp"

#include <grid_map_core/grid_map_core.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>

#include <limits>
#include <string>
#include <vector>

namespace autoware::wifi_heatmap
{
namespace
{
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
}

grid_map::GridMap toGridMap(const HeatmapCore & core, const std::string & frame_id)
{
  const auto & g = core.geometry();
  grid_map::GridMap gm({"rssi_mean", "count", "rssi_m2", "last_stamp"});
  gm.setFrameId(frame_id);
  // Length and center position (center = origin + extent/2).
  const double len_x = g.cols * g.resolution;
  const double len_y = g.rows * g.resolution;
  gm.setGeometry(grid_map::Length(len_x, len_y), g.resolution,
                 grid_map::Position(g.origin_x + len_x / 2.0, g.origin_y + len_y / 2.0));

  for (int r = 0; r < g.rows; ++r) {
    for (int c = 0; c < g.cols; ++c) {
      const int idx = r * g.cols + c;
      double wx = 0.0;
      double wy = 0.0;
      core.indexToWorldCenter(c, r, wx, wy);
      grid_map::Index gi;
      if (!gm.getIndex(grid_map::Position(wx, wy), gi)) {
        continue;
      }
      gm.at("rssi_mean", gi) = core.meanLayer()[idx];
      gm.at("count", gi) = core.countLayer()[idx];
      gm.at("rssi_m2", gi) = core.m2Layer()[idx];
      gm.at("last_stamp", gi) = core.lastStampLayer()[idx];
    }
  }
  return gm;
}

HeatmapCore fromGridMap(const grid_map::GridMap & gm, const CoreConfig & config)
{
  const auto size = gm.getSize();
  const auto len = gm.getLength();
  const auto pos = gm.getPosition();
  GridGeometry geom;
  geom.resolution = gm.getResolution();
  geom.cols = static_cast<int>(std::lround(len.x() / geom.resolution));
  geom.rows = static_cast<int>(std::lround(len.y() / geom.resolution));
  geom.origin_x = pos.x() - len.x() / 2.0;
  geom.origin_y = pos.y() - len.y() / 2.0;

  std::vector<float> mean(static_cast<size_t>(geom.cols) * geom.rows, kNaN);
  std::vector<float> count(mean.size(), 0.0F);
  std::vector<float> m2(mean.size(), 0.0F);
  std::vector<float> stamp(mean.size(), 0.0F);

  HeatmapCore tmp(config);  // for index<->world helpers on the new geometry
  // Build directly from layers; iterate grid_map cells, map to core (col,row) by world center.
  for (grid_map::GridMapIterator it(gm); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    gm.getPosition(*it, p);
    const int col = static_cast<int>(std::floor((p.x() - geom.origin_x) / geom.resolution));
    const int row = static_cast<int>(std::floor((p.y() - geom.origin_y) / geom.resolution));
    if (col < 0 || col >= geom.cols || row < 0 || row >= geom.rows) {
      continue;
    }
    const int idx = row * geom.cols + col;
    mean[idx] = gm.at("rssi_mean", *it);
    count[idx] = gm.at("count", *it);
    m2[idx] = gm.at("rssi_m2", *it);
    stamp[idx] = gm.at("last_stamp", *it);
  }
  (void)size;
  return HeatmapCore::fromLayers(config, geom, mean, count, m2, stamp);
}

bool saveMap(const HeatmapCore & core, const std::string & path, const std::string & frame_id)
{
  const auto gm = toGridMap(core, frame_id);
  return grid_map::GridMapRosConverter::saveToBag(gm, path, "wifi_heatmap");
}

std::optional<HeatmapCore> loadMap(const std::string & path, const CoreConfig & config)
{
  grid_map::GridMap gm;
  if (!grid_map::GridMapRosConverter::loadFromBag(path, "wifi_heatmap", gm)) {
    return std::nullopt;
  }
  return fromGridMap(gm, config);
}
}  // namespace autoware::wifi_heatmap
```
Header includes `<grid_map_core/grid_map_core.hpp>`, `<optional>`, `<string>`, and the core header.

> If `saveToBag`/`loadFromBag` signatures differ in the installed `grid_map_ros` version, adapt the two persistence calls only — the conversion functions and their tests are the stable contract. Verify the exact signature with `grep -r "saveToBag" /opt/ros/$ROS_DISTRO/include/grid_map_ros`.

- [ ] **Step 5: Run to verify pass.** Expected: both tests PASS.

- [ ] **Step 6: Commit**

```bash
git add -A && git commit -m "feat(wifi_heatmap): grid_map conversion and rosbag persistence"
```

---

## Task 9: `heatmap_mapper_node`

**Files:**
- Create: `.../src/heatmap_mapper_node.cpp`
- Modify: `.../CMakeLists.txt` (executable)
- (Verified by build + runtime smoke with mock sensor; the math is already unit-tested.)

**Interfaces:**
- Consumes: `HeatmapCore`, `toGridMap`, `saveMap`/`loadMap`, `toGeoJson` (Tasks 2–8), `WifiMeasurement`, `autoware::geography_utils::project_reverse`.
- Produces: executable `heatmap_mapper_node`.
- Topics: sub `~/measurement` (`WifiMeasurement`), sub `/localization/kinematic_state` (`nav_msgs/Odometry`), sub `/map/map_projector_info` (`autoware_map_msgs/MapProjectorInfo`, transient_local); pub `~/grid_map` (`grid_map_msgs/GridMap`, latched), pub `~/cost_map` (`nav_msgs/OccupancyGrid`, latched).
- Services: `~/save_map`, `~/reset` (`std_srvs/Trigger`); `~/export` (`std_srvs/Trigger` — writes GeoJSON to `export_path`).
- Params: `resolution_m`(1.0), `rssi_min_dbm`(-90), `rssi_max_dbm`(-40), `accumulation`("welford"|"ema"), `ema_alpha`(0.3), `growth_margin_m`(10.0), `frame_id`("map"), `pose_source`("odom"|"tf"), `tf_target_frame`("base_link"), `max_pose_age_s`(0.5), `map_load_path`(""), `map_save_path`(""), `export_path`("/tmp/wifi_heatmap.geojson"), `publish_period_s`(1.0). `planning_mode` is consumed in launch (Task 11), not here — the node always publishes `~/cost_map`; the plugin (Task 10) is an alternative consumer.

- [ ] **Step 1: Implement the node** (full file)

```cpp
// (full Apache header)
#include "autoware/wifi_heatmap/geo_export.hpp"
#include "autoware/wifi_heatmap/grid_map_io.hpp"
#include "autoware/wifi_heatmap/heatmap_core.hpp"

#include <autoware/geography_utils/projection.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <autoware_map_msgs/msg/map_projector_info.hpp>
#include <autoware_wifi_heatmap_msgs/msg/wifi_measurement.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

namespace autoware::wifi_heatmap
{
class HeatmapMapperNode : public rclcpp::Node
{
public:
  HeatmapMapperNode() : Node("heatmap_mapper_node")
  {
    CoreConfig cfg;
    cfg.resolution = declare_parameter<double>("resolution_m", 1.0);
    cfg.rssi_min_dbm = declare_parameter<double>("rssi_min_dbm", -90.0);
    cfg.rssi_max_dbm = declare_parameter<double>("rssi_max_dbm", -40.0);
    cfg.accumulation = declare_parameter<std::string>("accumulation", "welford") == "ema"
                         ? AccumulationMode::Ema
                         : AccumulationMode::Welford;
    cfg.ema_alpha = declare_parameter<double>("ema_alpha", 0.3);
    cfg.growth_margin = declare_parameter<double>("growth_margin_m", 10.0);

    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    pose_source_ = declare_parameter<std::string>("pose_source", "odom");
    tf_target_frame_ = declare_parameter<std::string>("tf_target_frame", "base_link");
    max_pose_age_s_ = declare_parameter<double>("max_pose_age_s", 0.5);
    map_save_path_ = declare_parameter<std::string>("map_save_path", "");
    export_path_ = declare_parameter<std::string>("export_path", "/tmp/wifi_heatmap.geojson");
    const std::string load_path = declare_parameter<std::string>("map_load_path", "");
    const double publish_period = declare_parameter<double>("publish_period_s", 1.0);

    core_ = std::make_unique<HeatmapCore>(cfg);
    if (!load_path.empty()) {
      if (auto loaded = loadMap(load_path, cfg)) {
        core_->mergeFrom(*loaded);
        RCLCPP_INFO(get_logger(), "loaded existing heatmap from %s", load_path.c_str());
      } else {
        RCLCPP_WARN(get_logger(), "could not load heatmap from %s (starting empty)", load_path.c_str());
      }
    }

    meas_sub_ = create_subscription<autoware_wifi_heatmap_msgs::msg::WifiMeasurement>(
      "~/measurement", 50,
      std::bind(&HeatmapMapperNode::onMeasurement, this, std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/localization/kinematic_state", 50,
      std::bind(&HeatmapMapperNode::onOdom, this, std::placeholders::_1));
    rclcpp::QoS tl_qos(1);
    tl_qos.transient_local();
    proj_sub_ = create_subscription<autoware_map_msgs::msg::MapProjectorInfo>(
      "/map/map_projector_info", tl_qos,
      [this](autoware_map_msgs::msg::MapProjectorInfo::SharedPtr m) { projector_ = *m; });

    rclcpp::QoS latched(1);
    latched.transient_local();
    grid_pub_ = create_publisher<grid_map_msgs::msg::GridMap>("~/grid_map", latched);
    cost_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("~/cost_map", latched);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    save_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/save_map", std::bind(&HeatmapMapperNode::onSave, this, std::placeholders::_1, std::placeholders::_2));
    reset_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/reset", std::bind(&HeatmapMapperNode::onReset, this, std::placeholders::_1, std::placeholders::_2));
    export_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/export", std::bind(&HeatmapMapperNode::onExport, this, std::placeholders::_1, std::placeholders::_2));

    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(publish_period)),
      std::bind(&HeatmapMapperNode::publishMaps, this));
  }

private:
  void onOdom(nav_msgs::msg::Odometry::SharedPtr msg) { last_odom_ = *msg; }

  bool currentPose(double & x, double & y)
  {
    if (pose_source_ == "tf") {
      try {
        const auto tf = tf_buffer_->lookupTransform(frame_id_, tf_target_frame_, tf2::TimePointZero);
        const double age = (now() - rclcpp::Time(tf.header.stamp)).seconds();
        if (age > max_pose_age_s_) {
          return false;
        }
        x = tf.transform.translation.x;
        y = tf.transform.translation.y;
        return true;
      } catch (const std::exception &) {
        return false;
      }
    }
    if (!last_odom_) {
      return false;
    }
    const double age = (now() - rclcpp::Time(last_odom_->header.stamp)).seconds();
    if (age > max_pose_age_s_) {
      return false;
    }
    x = last_odom_->pose.pose.position.x;
    y = last_odom_->pose.pose.position.y;
    return true;
  }

  void onMeasurement(autoware_wifi_heatmap_msgs::msg::WifiMeasurement::SharedPtr msg)
  {
    double x = 0.0;
    double y = 0.0;
    if (!currentPose(x, y)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "dropping sample: pose stale/unavailable");
      return;
    }
    std::lock_guard<std::mutex> lk(mtx_);
    core_->addSample(x, y, msg->signal_dbm, rclcpp::Time(msg->header.stamp).seconds());
  }

  void publishMaps()
  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (core_->geometry().cols == 0) {
      return;
    }
    auto gm = toGridMap(*core_, frame_id_);
    auto gm_msg = grid_map::GridMapRosConverter::toMessage(gm);
    gm_msg->header.stamp = now();
    grid_pub_->publish(*gm_msg);

    nav_msgs::msg::OccupancyGrid cost;
    cost.header.stamp = now();
    cost.header.frame_id = frame_id_;
    cost.info.resolution = core_->geometry().resolution;
    cost.info.width = core_->geometry().cols;
    cost.info.height = core_->geometry().rows;
    cost.info.origin.position.x = core_->geometry().origin_x;
    cost.info.origin.position.y = core_->geometry().origin_y;
    cost.info.origin.orientation.w = 1.0;
    cost.data = core_->toCostGrid();
    cost_pub_->publish(cost);
  }

  void onSave(const std_srvs::srv::Trigger::Request::SharedPtr,
              std_srvs::srv::Trigger::Response::SharedPtr res)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (map_save_path_.empty()) {
      res->success = false;
      res->message = "map_save_path is empty";
      return;
    }
    res->success = saveMap(*core_, map_save_path_, frame_id_);
    res->message = res->success ? ("saved to " + map_save_path_) : "save failed";
  }

  void onReset(const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr res)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    *core_ = HeatmapCore(core_->config());
    res->success = true;
    res->message = "heatmap cleared";
  }

  void onExport(const std_srvs::srv::Trigger::Request::SharedPtr,
                std_srvs::srv::Trigger::Response::SharedPtr res)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (!projector_) {
      res->success = false;
      res->message = "no /map/map_projector_info received yet";
      return;
    }
    if (projector_->projector_type == "local") {
      res->success = false;
      res->message = "projector is 'local' (no global anchor): geo-export disabled";
      return;
    }
    const auto proj = *projector_;
    auto fn = [&proj](double x, double y) {
      geometry_msgs::msg::Point p;
      p.x = x;
      p.y = y;
      const auto geo = autoware::geography_utils::project_reverse(p, proj);
      return LatLon{geo.latitude, geo.longitude};
    };
    const std::string json = toGeoJson(*core_, fn);
    std::ofstream f(export_path_);
    if (!f) {
      res->success = false;
      res->message = "cannot open " + export_path_;
      return;
    }
    f << json;
    res->success = true;
    res->message = "exported GeoJSON to " + export_path_;
  }

  std::unique_ptr<HeatmapCore> core_;
  std::mutex mtx_;
  std::string frame_id_;
  std::string pose_source_;
  std::string tf_target_frame_;
  double max_pose_age_s_{0.5};
  std::string map_save_path_;
  std::string export_path_;
  std::optional<nav_msgs::msg::Odometry> last_odom_;
  std::optional<autoware_map_msgs::msg::MapProjectorInfo> projector_;

  rclcpp::Subscription<autoware_wifi_heatmap_msgs::msg::WifiMeasurement>::SharedPtr meas_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<autoware_map_msgs::msg::MapProjectorInfo>::SharedPtr proj_sub_;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr grid_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr cost_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr export_srv_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace autoware::wifi_heatmap

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<autoware::wifi_heatmap::HeatmapMapperNode>());
  rclcpp::shutdown();
  return 0;
}
```
Add `#include <chrono>`.

- [ ] **Step 2: Add to `CMakeLists.txt`**

```cmake
find_package(autoware_geography_utils REQUIRED)
find_package(autoware_map_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(grid_map_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(heatmap_mapper_node src/heatmap_mapper_node.cpp)
target_link_libraries(heatmap_mapper_node heatmap_core geo_export grid_map_io)
target_include_directories(heatmap_mapper_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(heatmap_mapper_node
  autoware_geography_utils autoware_map_msgs autoware_wifi_heatmap_msgs
  geometry_msgs grid_map_msgs grid_map_ros nav_msgs rclcpp std_srvs tf2_ros)
```
Add `heatmap_mapper_node` to the install `TARGETS` list.

- [ ] **Step 3: Build**

```bash
colcon build --symlink-install --packages-up-to autoware_wifi_heatmap
```
Expected: success.

- [ ] **Step 4: Runtime smoke (mock sensor → map → cost grid)**

```bash
source install/setup.bash
# fake a static identity odom so samples are accepted
ros2 topic pub -r 10 /localization/kinematic_state nav_msgs/msg/Odometry \
  '{header: {frame_id: map}, pose: {pose: {position: {x: 1.0, y: 2.0}}}}' &
ros2 run autoware_wifi_heatmap wifi_sensor_node --ros-args -p backend:=mock &
ros2 run autoware_wifi_heatmap heatmap_mapper_node \
  --ros-args -r ~/measurement:=/wifi_sensor_node/measurement -p max_pose_age_s:=1000.0 &
sleep 4
ros2 topic echo --once /heatmap_mapper_node/cost_map | head -20
ros2 service call /heatmap_mapper_node/save_map std_srvs/srv/Trigger
kill %1 %2 %3; pkill -f heatmap_mapper_node; pkill -f wifi_sensor_node || true
```
Expected: `cost_map` has non-empty `data` with a `0` cost cell near the sampled position; save service returns `success: false` (no path set) — acceptable, proves wiring. Re-run with `-p map_save_path:=/tmp/m.bag` to see `success: true`.

> **Gotcha (from nav2_offroad):** stray background ROS nodes in the container publish to global topics — always `pkill` the test nodes afterward.

- [ ] **Step 5: Commit**

```bash
git add -A && git commit -m "feat(wifi_heatmap): heatmap_mapper_node (pose-synced mapping, cost, persistence, GeoJSON export)"
```

---

## Task 10: `WifiSignalLayer` costmap_2d plugin

**Files:**
- Create: `.../include/autoware/wifi_heatmap/wifi_signal_layer.hpp`
- Create: `.../src/wifi_signal_layer.cpp`
- Create: `.../wifi_signal_layer_plugin.xml`
- Modify: `.../CMakeLists.txt` (plugin shared lib + pluginlib export)

**Interfaces:**
- Consumes: the mapper's `~/cost_map` (`nav_msgs/OccupancyGrid`).
- Produces: a `nav2_costmap_2d::Layer` named `autoware::wifi_heatmap::WifiSignalLayer`, registered with pluginlib so Nav2 can load it as a costmap layer.
- Plugin params (under the layer's namespace): `cost_map_topic` (default `/heatmap_mapper_node/cost_map`), `max_cost` (default `253`), `enabled` (default `true`).

- [ ] **Step 1: Create the plugin header** — `wifi_signal_layer.hpp`

```cpp
// (full Apache header)
#ifndef AUTOWARE__WIFI_HEATMAP__WIFI_SIGNAL_LAYER_HPP_
#define AUTOWARE__WIFI_HEATMAP__WIFI_SIGNAL_LAYER_HPP_

#include <nav2_costmap_2d/layer.hpp>
#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/occupancy_grid.hpp>

#include <memory>
#include <string>

namespace autoware::wifi_heatmap
{
class WifiSignalLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override;
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw, double * min_x, double * min_y,
    double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j) override;
  void reset() override {}
  bool isClearable() override { return false; }

private:
  void onCostMap(nav_msgs::msg::OccupancyGrid::SharedPtr msg) { latest_ = msg; }

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_;
  std::string cost_map_topic_;
  int max_cost_{253};
};
}  // namespace autoware::wifi_heatmap

#endif  // AUTOWARE__WIFI_HEATMAP__WIFI_SIGNAL_LAYER_HPP_
```

- [ ] **Step 2: Create the plugin manifest** — `wifi_signal_layer_plugin.xml`

```xml
<library path="wifi_signal_layer">
  <class type="autoware::wifi_heatmap::WifiSignalLayer" base_class_type="nav2_costmap_2d::Layer">
    <description>Adds WiFi weak-signal cost from the wifi heatmap cost_map topic.</description>
  </class>
</library>
```

- [ ] **Step 3: Implement** `wifi_signal_layer.cpp`

```cpp
// (full Apache header)
#include "autoware/wifi_heatmap/wifi_signal_layer.hpp"

#include <pluginlib/class_list_macros.hpp>

#include <algorithm>

namespace autoware::wifi_heatmap
{
void WifiSignalLayer::onInitialize()
{
  auto node = node_.lock();
  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("cost_map_topic", rclcpp::ParameterValue(std::string("/heatmap_mapper_node/cost_map")));
  declareParameter("max_cost", rclcpp::ParameterValue(253));
  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".cost_map_topic", cost_map_topic_);
  node->get_parameter(name_ + ".max_cost", max_cost_);

  rclcpp::QoS qos(1);
  qos.transient_local();
  sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
    cost_map_topic_, qos,
    std::bind(&WifiSignalLayer::onCostMap, this, std::placeholders::_1));
  current_ = true;
}

void WifiSignalLayer::updateBounds(
  double, double, double, double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!latest_) {
    return;
  }
  const double ox = latest_->info.origin.position.x;
  const double oy = latest_->info.origin.position.y;
  const double w = latest_->info.width * latest_->info.resolution;
  const double h = latest_->info.height * latest_->info.resolution;
  *min_x = std::min(*min_x, ox);
  *min_y = std::min(*min_y, oy);
  *max_x = std::max(*max_x, ox + w);
  *max_y = std::max(*max_y, oy + h);
}

void WifiSignalLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master, int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_ || !latest_) {
    return;
  }
  for (int j = min_j; j < max_j; ++j) {
    for (int i = min_i; i < max_i; ++i) {
      double wx = 0.0;
      double wy = 0.0;
      master.mapToWorld(i, j, wx, wy);
      const int col = static_cast<int>((wx - latest_->info.origin.position.x) / latest_->info.resolution);
      const int row = static_cast<int>((wy - latest_->info.origin.position.y) / latest_->info.resolution);
      if (col < 0 || row < 0 || col >= static_cast<int>(latest_->info.width) ||
          row >= static_cast<int>(latest_->info.height)) {
        continue;
      }
      const int8_t v = latest_->data[row * latest_->info.width + col];
      if (v < 0) {
        continue;  // unknown -> leave master cost untouched
      }
      const unsigned char cost = static_cast<unsigned char>(v * max_cost_ / 100);
      const unsigned char old = master.getCost(i, j);
      if (old == nav2_costmap_2d::NO_INFORMATION || cost > old) {
        master.setCost(i, j, cost);
      }
    }
  }
}
}  // namespace autoware::wifi_heatmap

PLUGINLIB_EXPORT_CLASS(autoware::wifi_heatmap::WifiSignalLayer, nav2_costmap_2d::Layer)
```

- [ ] **Step 4: Add to `CMakeLists.txt`**

```cmake
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)

add_library(wifi_signal_layer SHARED src/wifi_signal_layer.cpp)
target_include_directories(wifi_signal_layer PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(wifi_signal_layer nav2_costmap_2d pluginlib nav_msgs rclcpp)
pluginlib_export_plugin_description_file(nav2_costmap_2d wifi_signal_layer_plugin.xml)
```
Add `wifi_signal_layer` to install `TARGETS`. Also `install(FILES wifi_signal_layer_plugin.xml DESTINATION share/${PROJECT_NAME})`.

- [ ] **Step 5: Build and verify the plugin is discoverable**

```bash
colcon build --symlink-install --packages-up-to autoware_wifi_heatmap
source install/setup.bash
ros2 plugin list nav2_costmap_2d::Layer 2>/dev/null | grep WifiSignalLayer \
  || rospack plugins --attrib=plugin nav2_costmap_2d 2>/dev/null | grep wifi_signal_layer \
  || echo "verify via: ament_index check for costmap_2d plugins"
```
Expected: build succeeds; the class `autoware::wifi_heatmap::WifiSignalLayer` is registered (the `pluginlib_export_plugin_description_file` + `<costmap_2d plugin=...>` export in `package.xml` make it loadable by Nav2). If `ros2 plugin list` is unavailable, confirm `install/autoware_wifi_heatmap/share/ament_index/resource_index/nav2_costmap_2d__pluginlib__plugin/autoware_wifi_heatmap` exists.

- [ ] **Step 6: Commit**

```bash
git add -A && git commit -m "feat(wifi_heatmap): WifiSignalLayer costmap_2d plugin"
```

---

## Task 11: Launch, config, README, and full workspace verification

**Files:**
- Create: `.../launch/wifi_heatmap.launch.xml`
- Create: `.../config/wifi_heatmap.param.yaml`
- Create: `.../README.md`
- Modify: `.../CMakeLists.txt` (`install(DIRECTORY launch config ...)`)

**Interfaces:**
- Consumes: both nodes (Tasks 6, 9) and the plugin (Task 10).
- Produces: a single launch entry point with a `planning_mode` arg (`topic`|`plugin`|`off`) selecting how the cost is consumed.

- [ ] **Step 1: Create `config/wifi_heatmap.param.yaml`**

```yaml
/**:
  ros__parameters:
    # sensor
    interface: wlan0
    sample_rate_hz: 2.0
    backend: proc_wireless          # proc_wireless | mock
    quality_max: 70.0
    # mapper
    resolution_m: 1.0
    rssi_min_dbm: -90.0
    rssi_max_dbm: -40.0
    accumulation: welford           # welford | ema
    ema_alpha: 0.3
    growth_margin_m: 10.0
    frame_id: map
    pose_source: odom               # odom | tf
    tf_target_frame: base_link
    max_pose_age_s: 0.5
    map_load_path: ""
    map_save_path: ""
    export_path: /tmp/wifi_heatmap.geojson
    publish_period_s: 1.0
```

- [ ] **Step 2: Create `launch/wifi_heatmap.launch.xml`**

```xml
<launch>
  <arg name="param_file" default="$(find-pkg-share autoware_wifi_heatmap)/config/wifi_heatmap.param.yaml"/>
  <arg name="backend" default="proc_wireless"/>
  <arg name="pose_source" default="odom"/>
  <arg name="planning_mode" default="topic" description="topic | plugin | off"/>
  <arg name="map_load_path" default=""/>
  <arg name="map_save_path" default=""/>

  <node pkg="autoware_wifi_heatmap" exec="wifi_sensor_node" name="wifi_sensor_node" output="screen">
    <param from="$(var param_file)"/>
    <param name="backend" value="$(var backend)"/>
  </node>

  <node pkg="autoware_wifi_heatmap" exec="heatmap_mapper_node" name="heatmap_mapper_node" output="screen">
    <param from="$(var param_file)"/>
    <param name="pose_source" value="$(var pose_source)"/>
    <param name="map_load_path" value="$(var map_load_path)"/>
    <param name="map_save_path" value="$(var map_save_path)"/>
    <remap from="~/measurement" to="/wifi_sensor_node/measurement"/>
  </node>
</launch>
```

> `planning_mode` is documented here and consumed by the *integrator's* costmap config: `topic` = a downstream costmap StaticLayer subscribes to `/heatmap_mapper_node/cost_map`; `plugin` = add `autoware::wifi_heatmap::WifiSignalLayer` to the Nav2 costmap `plugins:` list; `off` = mapping/viz only. The arg is surfaced for documentation and future wiring into the nav2_offroad costmaps (done in launch/config, not in this package's code).

- [ ] **Step 3: Create `README.md`**

Write a README documenting: purpose, the three deliverables, topics/services/params table (copy from Tasks 6/9/10), the two planning modes, how to run (`ros2 launch autoware_wifi_heatmap wifi_heatmap.launch.xml backend:=mock`), how to save (`ros2 service call /heatmap_mapper_node/save_map std_srvs/srv/Trigger`) and export (`~/export`), how to view the GeoJSON on an OpenStreetMap basemap (drag into geojson.io / a Leaflet map / QGIS), and the container-only build note.

- [ ] **Step 4: Ensure launch/config install** in `CMakeLists.txt`

```cmake
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
```

- [ ] **Step 5: Full build + all tests**

```bash
colcon build --symlink-install --packages-up-to autoware_wifi_heatmap
colcon test --packages-select autoware_wifi_heatmap autoware_wifi_heatmap_msgs
colcon test-result --verbose
```
Expected: build clean; all gtest suites (`test_heatmap_core`, `test_proc_wireless_parser`, `test_geo_export`, `test_grid_map_io`) pass with 0 failures; lint tests pass.

- [ ] **Step 6: Launch smoke (mock end-to-end)**

```bash
source install/setup.bash
ros2 launch autoware_wifi_heatmap wifi_heatmap.launch.xml backend:=mock pose_source:=odom &
ros2 topic pub -r 10 /localization/kinematic_state nav_msgs/msg/Odometry \
  '{header: {frame_id: map}, pose: {pose: {position: {x: 3.0, y: 4.0}}}}' &
sleep 5
ros2 topic hz /heatmap_mapper_node/cost_map &
sleep 3
ros2 topic echo --once /heatmap_mapper_node/grid_map | head -5
pkill -f wifi_heatmap; pkill -f heatmap_mapper_node; pkill -f wifi_sensor_node
pkill -f "topic pub"; pkill -f "topic hz" || true
```
Expected: `cost_map` and `grid_map` both publishing; no crashes.

- [ ] **Step 7: Run pre-commit on the new files**

```bash
pre-commit run --files $(git diff --name-only HEAD~10 | grep autoware_wifi_heatmap) || true
```
Fix any clang-format / cpplint / ros-include-guard / copyright findings, rebuild, rerun the relevant gtest.

- [ ] **Step 8: Commit**

```bash
git add -A && git commit -m "feat(wifi_heatmap): launch, config, README and workspace verification"
```

---

## Self-Review

**Spec coverage** (each spec section → task):
- §1 Purpose (B live + C planning) → Tasks 9 (live grid/cost pubs) + 10 (plugin) + 11 (planning_mode).
- §3 Architecture (3 nodes + plugin; export folded into mapper) → Tasks 6, 9, 10 (export service in 9, no separate node — documented deviation, allowed by spec "(or a service in the mapper)").
- §4 Data model (`WifiMeasurement`, 4 GridMap layers) → Tasks 1, 8.
- §5 Welford + parallel-merge + EMA → Tasks 2, 3 (EMA in 2's `addSample`).
- §6 Persistence (grid_map rosbag, load+merge) → Tasks 8, 9.
- §7 Geo-referencing (`project_reverse`, MGRS/local guard) + GeoJSON (+GeoTIFF optional) → Tasks 7, 9. **GeoTIFF deferred** — spec marks it optional/param-gated; not in v1 tasks. Noted gap, acceptable per spec.
- §8 Nodes/interfaces (topics/params/services, staleness gate, cost mapping) → Tasks 6, 9, 10.
- §9 Testing → unit tests in Tasks 2–8; smoke in 6, 9, 11.
- §10 Dependencies → declared in Task 2 `package.xml`.
- §11 Container-only/humble → Global Constraints + Task 11 README.

**Placeholder scan:** the only intentional "implement in later task" stubs are in Task 2 Step 5 (`mergeFrom`/`toCostGrid`/`fromLayers`), explicitly replaced in Tasks 3/4 with full code. No `TODO`/`TBD` in delivered code.

**Type consistency:** `HeatmapCore` signatures (`addSample`, `mergeFrom`, `toCostGrid`, `fromLayers`, `worldToIndex`, `indexToWorldCenter`, layer accessors), `WirelessSample`, `LatLon`/`ProjectionFn`, `toGeoJson`, `toGridMap`/`fromGridMap`/`saveMap`/`loadMap` are defined once (Tasks 2/5/7/8) and used with matching names/types in Tasks 6/9/10.

**Known adaptation points** (flagged inline, not placeholders): grid_map's `saveToBag`/`loadFromBag` signature (Task 8) and the `ros2 plugin list` verification command (Task 10) may vary by installed version — the surrounding tests are the contract.
