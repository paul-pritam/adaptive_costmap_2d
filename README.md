# Adaptive Costmap 2D (`adaptive_costmap_2d`)

A C++20 block-sparse and multi-resolution 2D spatial grid library, Nav2 costmap layer plugin, and standalone SLAM mapping node for ROS 2 (tested on ROS 2 Jazzy Jalisco).

`adaptive_costmap_2d` replaces monolithic flat 2D occupancy buffers with 64-bit hashed spatial directories backed by cache-aligned `16x16` cell tiles (`SparseGrid2D<16>`) and adaptive Quadtree Level-of-Detail compression (`MultiResGrid2D<4>`), while preserving Karto-compliant probabilistic occupancy tracking and full-beam dynamic obstacle clearance.

---

## Visual Overview (RViz2)

### 1. Live LiDAR Raytracing & Multi-Resolution Leaf Subdivision
Zoomed RViz2 view showing live 360-degree LaserScan rays traversing open concrete in coarse cyan `0.80 m` macro-tiles and subdividing down to emerald and red `0.05 m` leaf cells along obstacle boundaries.

![Mega Warehouse Close-Up RViz View](docs/images/mega_warehouse_sparse_raster.png)

### 2. Mega Distribution Hub (`120 m x 80 m`)
Full RViz2 view running live Gazebo Harmonic simulation with Nav2 costmaps and `AdaptiveMappingNode` streaming `/adaptive_map/sparse_blocks`. Open warehouse aisles collapse into coarse tiles while pallet racks retain crisp `0.05 m` obstacle geometry.

![Mega Warehouse Full RViz View](docs/images/mega_warehouse_sparse_screen.png)

### 3. Large Logistics Park (`250 m x 200 m`)
Multi-aisle logistics park mapped cleanly with zero rotational wall doubling, allocating heap blocks only in traversed corridors and shelving rows.

![Logistics Park Full RViz View](docs/images/logistics_park_sparse_screen.png)

---

## Why This Project Exists

Standard 2D robotics stacks allocate contiguous dense arrays scaled to the entire bounding box:

* **Nav2 `nav2_costmap_2d`**: allocates `Width x Height x 1 byte` per layer. A `1,000 m x 1,000 m` facility at `0.05 m` resolution (`20,000 x 20,000` cells) requires `381.47 MB` for a single layer (`>1.1 GB` across static, obstacle, and inflation layers).
* **OpenKarto / SLAM Toolbox `karto::OccupancyGrid`**: allocates **9 bytes per cell** (`1B` occupancy state + `4B` pass counter + `4B` hit counter). The same `1 km x 1 km` bounding box requires **`~3.35 GB`** of contiguous heap memory, and over 90% of a typical warehouse floor is empty or unexplored void.
* **Why 3D Octrees / Pointer Quadtrees Underperform in 2D**: traversing 8 to 16 pointer indirections per cell lookup destroys L1/L2 CPU cache locality during high-rate 2D LiDAR raycasting.

### Design Trade-offs & Engineering Decisions

* **Two-Level Paged Spatial Hash (`SparseGrid2D<16>`):** Combines a 64-bit MurmurHash3 spatial directory with contiguous `16x16` cell tiles (`SparseBlock<16>`, `2,368` bytes, `alignas(64)`). Unexplored space consumes zero heap bytes, while explored tiles support flat array indexing with cache-line alignment to avoid multi-thread false sharing.
* **OctoGrid 2D Quadtree LOD (`MultiResGrid2D<4>`):** Complements fixed blocks when extreme memory compression is needed against 1-byte/cell costmaps. Open floor (`Depth 4 = 0.80 m`) compresses 256 cells into a single coarse leaf and recursively subdivides down to `0.05 m` only along walls, cutting RAM by **79.1% – 85.9%** against flat 1-byte grids.
* **OpenKarto Integer Ratio Over Floating Log-Odds:** Floating-point log-odds clamps (`[-5.0, +5.0]`) accumulate drift and lock dynamic obstacles in place when occluded. Tracking exact integer `passes` and `hits` per cell allows dynamic obstacles (like parked forklifts) to dissolve cleanly back to `FREE (0)` via pass dilution once they move away.
* **Block-Leaping Hierarchical DDA:** During raycasting, uniform empty tiles are stepped across in tile-boundary jumps rather than evaluating every intermediate cell.

---

## Architecture

```
World Coordinates (wx, wy)
         │
         ▼
Block Key ((bx << 32) | by) ──► MurmurHash3 64-bit ──► std::unordered_map
                                                               │
                 ┌─────────────────────────────────────────────┴─────────────────────────────────────────────┐
                 ▼                                                                                           ▼
    [ SparseBlock<16> ] (2,368 B, alignas(64))                                                 [ QuadNode LOD Tree ] (MaxDepth = 4)
    ├── cells[256]   (uint8_t cost: 0 / 254 / 255)                                             ├── Depth 4: 0.80m uniform open floor
    ├── passes[256]  (uint32_t laser traversals)                                               ├── Depth 1..3: boundary transition
    └── hits[256]    (uint32_t obstacle hits)                                                  └── Depth 0: 0.05m exact lethal cell
                 │                                                                                           │
                 ▼                                                                                           ▼
   SparseKartoGrid (karto::Grid drop-in) & AdaptiveCostmapLayer                              BlockVisualizer (/adaptive_map/sparse_blocks)
```

### Probabilistic Dynamic Clearance Model

Each cell tracks cumulative beam traversals (`passes`) and endpoint reflections (`hits`):

$$P(\text{occ}) = \frac{\text{hits}}{\text{passes}}$$

$$\text{CellState}(x, y) = \begin{cases}
\text{FREE } (0), & \text{if } \text{passes} \ge M \text{ and } \frac{\text{hits}}{\text{passes}} < \theta_{\text{occ}} \\
\text{OCCUPIED } (100), & \text{if } \frac{\text{hits}}{\text{passes}} \ge \theta_{\text{occ}} \\
\text{UNKNOWN } (-1), & \text{otherwise}
\end{cases}$$

With defaults $M = 2$ (`min_pass_through`) and $\theta_{\text{occ}} = 0.10$ (`occupancy_threshold`), a transient obstacle hit 5 times ($\text{hits}=5, \text{passes}=5$) clears mathematically back to `FREE (0)` after 46 unobstructed laser passes ($\frac{5}{51} \approx 0.098 < 0.10$), provided raymarching traverses full beam range without early obstacle-stopping.

---

## Empirical Benchmarks

### 1. Multi-Resolution Quadtree Microbenchmark (`benchmark_multires_lod`)
Measured directly with `C++20 -O3` at `0.05 m` resolution against a flat 1-byte/cell `Costmap2D` allocation:

| Facility Scale | Dimensions | Grid Cells | Dense Costmap (1B/cell) | OctoGrid 2D (`MultiResGrid2D<4>`) | Heap RAM Reduction | Raycast Latency |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Small Facility** | `50 m x 50 m` | `1,000 x 1,000` | `0.95 MB` | **`0.13 MB`** | **85.9%** | `0.00 us` |
| **Medium Warehouse** | `200 m x 200 m` | `4,000 x 4,000` | `15.26 MB` | **`2.27 MB`** | **85.1%** | `0.00 us` |
| **Logistics Hub** | `500 m x 500 m` | `10,000 x 10,000` | `95.37 MB` | **`18.38 MB`** | **80.7%** | `0.00 us` |
| **Megafacility** | `1,000 m x 1,000 m` | `20,000 x 20,000` | `381.47 MB` | **`79.61 MB`** | **79.1%** | `0.00 us` |

*(Note: `SparseBlock<16>` stores `9` bytes/cell—cost, passes, hits—totalling `2,368` bytes per `16x16` tile so it achieves maximum compression against 9-byte/cell Karto grids in real trajectories; for dense uniform racks against 1-byte costmaps, `MultiResGrid2D<4>` provides the highest compression ratio.)*

### 2. Live Gazebo + SLAM Toolbox Facility Navigation Runs
Measured during closed-loop ROS 2 Jazzy + Gazebo Harmonic AMR runs comparing OpenKarto dense occupancy grids (`9` bytes/cell) against block-sparse storage:

| Facility Environment | Bounding World Size | Dense Karto Heap RAM | Sparse Heap RAM | Measured Reduction | Mapped Floor Area |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Small Warehouse** | `30 m x 20 m` | `2.35 MB` | **`0.05 MB`** | **98.03%** | `244.7 m²` |
| **Mega Distribution Hub** | `120 m x 80 m` | `34.31 MB` | **`0.76 MB`** | **97.79%** | `4,472.6 m²` |
| **Logistics Park** | `250 m x 200 m` | `43.29 MB` | **`0.21 MB`** | **99.52%** | `1,152.0 m²` |
| **1km Megafacility** | `500 m x 500 m` | `222.33 MB` | **`0.69 MB`** | **99.69%** | `3,957.8 m²` |

---

## Prerequisites

* **OS & ROS 2:** Ubuntu 24.04 (Noble) with ROS 2 Jazzy Jalisco
* **Compiler:** GCC / Clang with C++20 support, CMake 3.20+, `colcon`
* **ROS 2 Dependencies:** `rclcpp`, `nav2_costmap_2d`, `nav2_util`, `pluginlib`, `geometry_msgs`, `sensor_msgs`, `nav_msgs`, `visualization_msgs`, `tf2_ros`, `tf2_geometry_msgs`
* **Optional:** `karto_sdk` (`/opt/ros/jazzy/include/karto_sdk`) for `SparseKartoGrid` Karto types

---

## Building & Testing

```bash
source /opt/ros/jazzy/setup.bash
cd ~/bcr_ws
colcon build --packages-select adaptive_costmap_2d --cmake-args -DCMAKE_BUILD_TYPE=Release
```

Run all 31 GoogleTest unit and plugin-loading tests:

```bash
source install/setup.bash
colcon test --packages-select adaptive_costmap_2d
colcon test-result --verbose

# Or invoke binaries directly:
./build/adaptive_costmap_2d/test_sparse_grid       # 26 tests
./build/adaptive_costmap_2d/test_multi_res_grid    # 4 tests
./build/adaptive_costmap_2d/test_plugin_loading    # 1 test
```

Run standalone empirical benchmarks:

```bash
./build/adaptive_costmap_2d/benchmark_multires_lod
./build/adaptive_costmap_2d/benchmark_memory_and_speed
```

---

## Configuration & Usage

### 1. Nav2 Costmap2D Plugin (`adaptive_costmap_2d::AdaptiveCostmapLayer`)
Register the plugin in your `nav2_params.yaml`:

```yaml
global_costmap:
  global_costmap:
    ros__parameters:
      plugins: ["static_layer", "adaptive_obstacle_layer", "inflation_layer"]
      adaptive_obstacle_layer:
        plugin: "adaptive_costmap_2d::AdaptiveCostmapLayer"
        enabled: true
        topic: "/scan"
        track_unknown_space: false
        combination_method: 1
```

### 2. Standalone Probabilistic & LOD Mapping Node (`adaptive_mapping_node`)

```bash
ros2 run adaptive_costmap_2d adaptive_mapping_node --ros-args \
  -p scan_topic:=/bcr_bot_1/scan \
  -p global_frame:=map \
  -p resolution:=0.05 \
  -p enable_multires_lod:=true \
  -p min_pass_through:=2 \
  -p occupancy_threshold:=0.10 \
  -p max_raytrace_clear_range:=16.0
```

Published topics:
* `/adaptive_map/map` (`nav_msgs/msg/OccupancyGrid`, `Transient Local` QoS)
* `/adaptive_map/sparse_blocks` (`visualization_msgs/msg/MarkerArray`)

---

## Project Structure

```
adaptive_costmap_2d/
├── CMakeLists.txt
├── package.xml
├── plugins/
│   └── adaptive_costmap_plugins.xml         # Nav2 pluginlib XML descriptor
├── include/adaptive_costmap_2d/
│   ├── adaptive_costmap_layer.hpp           # nav2_costmap_2d::Layer plugin header
│   ├── sparse_block.hpp                     # 64-byte aligned 16x16 probabilistic tile
│   ├── sparse_grid_2d.hpp                   # 64-bit hashed block grid & DDA raytracer
│   ├── multi_res_quadtree.hpp               # Depth-4 adaptive QuadNode LOD structure
│   ├── multi_res_grid_2d.hpp                # Hierarchical OctoGrid 2D spatial container
│   ├── karto_sparse_grid.hpp                # Drop-in OpenKarto / SLAM Toolbox adapter
│   └── block_visualizer.hpp                 # RViz2 wireframe & telemetry marker builder
├── src/
│   ├── adaptive_costmap_layer.cpp           # Nav2 layer lifecycle & costmap projection
│   └── adaptive_mapping_node.cpp            # Standalone ROS 2 sparse/LOD mapping node
├── benchmark/
│   ├── benchmark_memory_and_speed.cpp       # SparseGrid2D synthetic throughput test
│   └── benchmark_multires_lod.cpp           # OctoGrid 2D multi-scale RAM & latency benchmark
├── test/
│   ├── test_sparse_grid.cpp                 # Storage, alignment, Karto & clearance tests (26)
│   ├── test_multi_res_grid.cpp              # Quadtree subdivision & decay tests (4)
│   └── test_plugin_loading.cpp              # Nav2 pluginlib dynamic loading test (1)
└── docs/
    ├── MULTIRES_LOD_BENCHMARK_REPORT.md     # Detailed multi-resolution LOD study
    └── images/                              # Cropped RViz2 verification captures
```

---

## License

This project is licensed under the Apache 2.0 License.
