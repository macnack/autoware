# WiFi Signal-Strength Heatmap — Design Spec

**Date:** 2026-06-25
**Status:** Approved design, ready for implementation planning

## 1. Purpose

A localization-coupled mapping package that builds a map of WiFi signal strength
as an Autoware robot drives. Two coupled goals:

- **(B) Live operational awareness** — maintain a running heatmap of signal
  strength so the robot/operator can see weak-signal zones in real time.
- **(C) Comms-aware autonomy** — feed the heatmap back into planning so the
  robot can prefer well-connected routes (weak signal → high cost).

Plus geo-referenced **OpenStreetMap export** so the accumulated coverage map can
be viewed/shared on a real-world basemap.

The map is a **long-lived asset**: it loads on startup, accumulates across
multiple survey runs, and saves back.

## 2. Scope & non-goals

In scope (v1):
- Sampling RSSI from the robot's **own onboard WiFi adapter** (single connected
  link).
- Accumulating samples into a `grid_map` keyed by localized pose.
- Persistence (load + accumulate + save) across runs.
- Cost-grid output **and** a `costmap_2d` plugin, selectable by launch param.
- Geo-referenced GeoJSON export (GeoTIFF optional).

Out of scope (v1, noted for later):
- Multi-AP / per-BSSID maps and dedicated scanning-radio backends (the
  `WifiMeasurement` msg carries `bssid`/`ssid` to keep the door open).
- Automatic re-planning logic — the package only *emits* cost; wiring into a
  planner is done in launch/config.
- 3D / multi-floor maps.

## 3. Architecture

Three-node pipeline + a costmap plugin (the "pure core + thin node wrapper"
pattern used in `autoware_nav2_offroad`):

```
                       /map/map_projector_info
                                 │
 adapter ──▶ wifi_sensor_node ──▶ ~/measurement ──▶ heatmap_mapper_node ──▶ ~/grid_map  (viz)
 (/proc/net/wireless)                              ▲                    └──▶ ~/cost_map  (planning, mode A)
                       /localization/kinematic_state │                    └──▶ save/load rosbag (persistence)
                                                                          │
                                                          geo_export_node ─▶ GeoJSON / GeoTIFF (OSM)
                                                                          │
                                                  WifiSignalLayer (costmap_2d plugin, mode B)
```

### Packages

- `autoware_wifi_heatmap` — `wifi_sensor_node`, `heatmap_mapper_node`,
  `geo_export_node`, the pure `HeatmapCore` lib, and the `WifiSignalLayer`
  costmap plugin.
- `autoware_wifi_heatmap_msgs` — `WifiMeasurement.msg`.

## 4. Data model

### `WifiMeasurement.msg`

```
std_msgs/Header header     # stamp = sample time
float32 signal_dbm         # RSSI in dBm (e.g. -55.0)
float32 link_quality       # 0–100, normalized
float32 frequency_mhz
string  bssid              # AP MAC (for later multi-AP extension)
string  ssid
```

### GridMap layers (canonical map)

| Layer | Meaning |
|-------|---------|
| `rssi_mean` | running mean signal (dBm) per cell |
| `count` | number of samples that fell in the cell |
| `rssi_m2` | Welford sum-of-squares (→ variance/stddev on demand) |
| `last_stamp` | most recent sample time (recency/decay & staleness viz) |

The grid auto-grows as the robot drives into new area (no need to know survey
extent up front). Configurable initial bounds and `resolution_m`.

## 5. Accumulation math — Welford, per cell

Each measurement updates exactly one cell in O(1):

```
count     += 1
delta      = signal_dbm - rssi_mean
rssi_mean += delta / count
rssi_m2   += delta * (signal_dbm - rssi_mean)
```

Numerically stable, and — key for accumulate-across-runs — two saved maps merge
**exactly** via the parallel-Welford merge over overlapping cells:

```
n  = nA + nB
δ  = meanB - meanA
mean = meanA + δ * nB / n
M2   = M2A + M2B + δ² * nA * nB / n
```

Optional `ema` accumulation mode (param) favors recent samples when the RF
environment is non-stationary.

`HeatmapCore` is **pure C++, no ROS**: it takes `(x, y, signal, stamp)` and
mutates grid layers. Everything in this section is unit-testable with plain
gtest.

## 6. Persistence

- **Canonical format: grid_map rosbag** (`GridMapRosConverter::saveToBag` /
  `loadFromBag`). Round-trips all layers exactly, including `count` and
  `rssi_m2` required by the merge. Lossy raster formats are **export-only**,
  never the save format.
- Startup: if `map_load_path` exists, load and merge incoming samples into it
  (parallel-Welford).
- Save: on `~/save_map` service call, optionally on shutdown / periodically, to
  `map_save_path`.
- Persistence (exact, internal) is deliberately separate from export (lossy, for
  humans) — different files, different jobs.

## 7. Geo-referencing & OSM export

- Subscribe to **`/map/map_projector_info`** (`autoware_map_msgs/MapProjectorInfo`)
  — the same projector Autoware localization uses (MGRS / LocalCartesianUTM /
  TransverseMercator / local).
- Convert each cell's `map`-frame (x, y) → (lat, lon) via
  **`autoware_geography_utils`**, consistent with the HD map.
- If the projector is `local` (no global anchor), geo-export is **disabled with
  a clear warning** — no fabricated coordinates.

**`geo_export_node`**, triggered by `~/export` service:
- **Primary: GeoJSON** — a `FeatureCollection`, one feature per populated cell
  (square polygon or point) with `{rssi, count, stddev}` properties. Drops onto
  an OpenStreetMap basemap in Leaflet / Foxglove / QGIS, no heavy deps.
- **Optional: GeoTIFF** — georeferenced raster of `rssi_mean`, param-gated, only
  if GDAL is present. Default off.

## 8. Nodes & interfaces

### `wifi_sensor_node`

- **v1 backend `proc_wireless`:** parse `/proc/net/wireless` (link quality +
  signal dBm for the active interface). No root, no extra libs; the parser is a
  pure function over the file text.
- **`mock` backend:** read measurements from a topic/file → whole C-path testable
  with no WiFi hardware.
- Backend is an interface; `nl80211`/`iw` or a scanning backend can be added
  later.
- Params: `interface` (`wlan0`), `sample_rate_hz`, `backend`
  (`proc_wireless`|`mock`).
- Pub: `~/measurement` (`WifiMeasurement`).

### `heatmap_mapper_node`

| Dir | Topic / Service | Type |
|-----|-----------------|------|
| sub | `~/measurement` | `WifiMeasurement` |
| sub | `/localization/kinematic_state` | `nav_msgs/Odometry` (primary) |
| sub | TF `map → <frame>` | optional pose source |
| pub | `~/grid_map` | `grid_map_msgs/GridMap` |
| pub | `~/cost_map` | `nav_msgs/OccupancyGrid` (planning mode A) |
| srv | `~/save_map` / `~/export` / `~/reset` | trigger-style |

- **Pose source** `pose_source` = `odom` (default, `/localization/kinematic_state`)
  or `tf` (configurable frames, e.g. antenna).
- **Staleness gate:** drop samples when localization is stale/unhealthy
  (`max_pose_age_s`, covariance gate) so bad poses don't pollute the map.
- **Cost mapping:** `rssi_mean` linearly mapped `[rssi_min_dbm, rssi_max_dbm]`
  (e.g. −90…−40) → cost `[100, 0]` (weak = high cost); empty cells → `-1`
  (unknown).
- Params: `resolution_m`, bounds/auto-grow, `rssi_min_dbm`/`rssi_max_dbm`,
  `frame_id`, `pose_source`, `max_pose_age_s`, `accumulation`
  (`welford`|`ema`), `map_load_path`, `map_save_path`, `planning_mode`
  (`topic`|`plugin`|`off`).

### `WifiSignalLayer` (planning mode B)

- A `costmap_2d::Layer` plugin (pluginlib-registered) that reads the heatmap and
  writes cost into Nav2's layered costmap directly.
- `planning_mode` selects `topic` (A) vs `plugin` (B) vs `off`; wired in launch,
  same pattern as `occupancy_grid_source` in nav2_offroad.

### Launch

`wifi_heatmap.launch.xml` brings up both nodes with args for the above.
Integration into nav2_offroad costmaps is done in launch/config, not code.

## 9. Testing (TDD)

- `HeatmapCore`: Welford correctness vs reference, exact parallel-merge, cell
  indexing, auto-grow, cost mapping, staleness gate.
- `proc_wireless` parser: golden sample strings.
- Geo conversion: golden MGRS/UTM origin + cell offset → known lat/lon.
- Persistence: rosbag save → load → merge round-trip equals direct accumulation.
- Node smoke tests + a mock-backend end-to-end (measurement → grid → cost_map).

## 10. Dependencies

- `grid_map` (grid_map_core, grid_map_ros, grid_map_msgs).
- `autoware_geography_utils`, `autoware_map_msgs`.
- `nav2_costmap_2d` + `pluginlib` (for `WifiSignalLayer`).
- `nav_msgs`, `geometry_msgs`, `tf2_ros`.
- Optional: GDAL (GeoTIFF export only).

## 11. Build / test environment

Built and tested **only inside the `autoware` devcontainer**, never the host
(per project workflow). ROS distro: humble (default).
