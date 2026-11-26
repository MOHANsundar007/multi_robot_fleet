# multi_robot_fleet

Autonomous warehouse fleet on **ROS 2 Humble + Gazebo Classic 11 + Nav2**. 3–5 TurtleBot3 Waffles
receive delivery tasks and complete them on their own: task allocation (greedy, Hungarian or auction),
collision-free navigation with a shared obstacle layer, zone-reservation traffic control, a simulated
battery with auto-charging, failure re-allocation, CSV metrics and a live web dashboard.

```bash
ros2 launch fleet_bringup fleet.launch.py num_robots:=3 strategy:=hungarian
```

![fleet demo](docs/demo.gif)

*5 robots, Hungarian allocation, recorded from a Gazebo run (about 5 min of sim time, sped up).
Lines are each robot's live Nav2 plan; a red aisle is reserved by the robot inside it.*

---

## Architecture

```mermaid
flowchart LR
  subgraph SIM["Gazebo Classic 11"]
    W["warehouse.world (20 x 15 m)"] --- R1["robot1"] & RN["robotN"]
  end
  MS["map_server: /map (shared)"] --> N1 & N2
  subgraph NS1["namespace /robot1"]
    N1["Nav2: AMCL, planner, MPPI controller, BT navigator"] --> A1["robot_agent"]
  end
  subgraph NS2["namespace /robotN"]
    N2["Nav2 ..."] --> A2["robot_agent"]
  end
  R1 -->|"scan, odom, tf"| N1
  RN -->|"scan, odom, tf"| N2
  TG["task_generator"] -->|"SubmitTask"| FM
  FM["fleet_manager: queue, allocation, traffic, battery, metrics"]
  FM -->|"ExecuteTask action"| A1 & A2
  A1 & A2 -->|"RobotStatus 2 Hz"| FM
  FM -->|"ComputePathToPose (cost matrix)"| N1 & N2
  FM -->|"traffic_hold"| A1 & A2
  PO["peer_obstacle_publisher"] -->|"fleet_peers cloud"| N1 & N2
  FM -->|"/fleet/status, /fleet/tasks, /fleet/markers"| RV["RViz"] & RB["rosbridge"]
  RB --> UI["Web dashboard"]
```

**TF tree:** one global `/tf` with prefixed frames:
`map → robotN/odom → robotN/base_footprint → robotN/base_link → …`.
Each AMCL publishes its own `map → robotN/odom`, so there are no conflicts and RViz shows the whole
fleet in one fixed frame.

**Task lifecycle:** `PENDING → ASSIGNED → IN_PROGRESS → COMPLETED`.
On failure, timeout or a lost robot the task goes back to `PENDING`. After `max_retries` it becomes `FAILED`.
Robot states: `IDLE, TO_PICKUP, LOADING, TO_DROP, UNLOADING, TO_CHARGER, CHARGING, ERROR`.

## Workspace

```
multi_amr/
├── Dockerfile, docker-compose.yml, docker/entrypoint.sh
├── .github/workflows/ci.yml
├── docs/results_{3,5}robots/          benchmark plots + tables (generated)
└── fleet_ws/src/
    ├── fleet_interfaces/    msg Task, TaskList, RobotStatus, FleetStatus · srv SubmitTask, CancelTask · action ExecuteTask
    ├── fleet_description/   turtlebot3_waffle_fleet.urdf.xacro (namespaced Gazebo plugins, coloured deck)
    ├── fleet_gazebo/        warehouse_layout.yaml (single source of truth), generate_warehouse.py, world, spawn launch
    ├── fleet_navigation/    nav2_base.yaml template, controller_{mppi,dwb}.yaml, slam_toolbox.yaml, maps/warehouse.{pgm,yaml}
    ├── fleet_manager/       allocation.py, traffic.py, battery.py, task_queue.py, metrics.py, path_cost.py,
    │                        fleet_manager_node, robot_agent_node, task_generator_node, peer_obstacle_publisher,
    │                        offline_benchmark, compare_strategies, test/
    ├── fleet_dashboard/     dashboard_server (HTTP) + web/ (roslibjs UI)
    └── fleet_bringup/       fleet.launch.py, mapping.launch.py, fleet_rviz.py, config/*.yaml
```

### The warehouse

20 × 15 m hall (origin at the centre) with 8 shelf rows (4.5 × 1 m) and a 2 m cross aisle.
It has **6 pickup stations** (P1–P6, west racks), **4 drop stations** (D1–D4, east conveyors) and
**3 charging docks** (C1–C3, north wall). The four 1.4 m aisles between shelf rows are
**reservation zones** with capacity 1.
Everything is defined in `fleet_gazebo/config/warehouse_layout.yaml`. To change the layout, edit it and run:

```bash
python3 fleet_ws/src/fleet_gazebo/scripts/generate_warehouse.py   # rewrites world + map
```

## Setup

Tested on Ubuntu 22.04 with ROS 2 Humble (desktop).

```bash
sudo apt update && sudo apt install -y \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-nav2-mppi-controller \
  ros-humble-gazebo-ros-pkgs ros-humble-turtlebot3-description ros-humble-slam-toolbox \
  ros-humble-rosbridge-suite ros-humble-xacro ros-humble-teleop-twist-keyboard \
  python3-colcon-common-extensions python3-numpy python3-scipy python3-matplotlib \
  python3-yaml python3-pytest
```

The equivalent with rosdep:

```bash
cd fleet_ws && rosdep install --from-paths src --ignore-src -y --rosdistro humble
```

Build:

```bash
cd fleet_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install && source install/setup.bash
```

## Run

| What | Command |
|---|---|
| Full demo (Gazebo + RViz + dashboard) | `ros2 launch fleet_bringup fleet.launch.py num_robots:=3 strategy:=hungarian` |
| 5 robots, auction, headless | `ros2 launch fleet_bringup fleet.launch.py num_robots:=5 strategy:=auction headless:=true` |
| Lighter controller | `... controller:=dwb` |
| Euclidean instead of Nav2 costs | `... cost_model:=euclidean` |
| No random tasks | `... generate_tasks:=false` |
| Docker (headless + dashboard) | `docker compose up fleet` |
| Docker with GUI | `xhost +local:docker && docker compose up fleet-gui` |

Dashboard: **http://localhost:8080**. It needs `ros-humble-rosbridge-suite`. Without it, the launch
logs a message and skips the dashboard.

Interacting from the CLI:

```bash
ros2 service call /fleet/submit_task fleet_interfaces/srv/SubmitTask "{pickup_station: P2, drop_station: D3, priority: 4}"
```

```bash
ros2 service call /fleet/cancel_task fleet_interfaces/srv/CancelTask "{task_id: T0004}"
```

```bash
ros2 param set /fleet_manager strategy auction
```

```bash
ros2 service call /robot2/simulate_failure std_srvs/srv/SetBool "{data: true}"
```

```bash
ros2 topic echo /fleet/status
```

The `simulate_failure` call above shows re-allocation in action.

### Regenerating the map with slam_toolbox

The shipped `warehouse.pgm` is rasterised from the layout file, so it matches the world exactly. To build
the map with SLAM instead:

```bash
ros2 launch fleet_bringup mapping.launch.py
```

```bash
ros2 run fleet_bringup mapping_autopilot.py      # drives every corridor and aisle (or teleop below)
```

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/robot1/cmd_vel
```

```bash
ros2 run nav2_map_server map_saver_cli -f ~/warehouse_slam --ros-args -p use_sim_time:=true
```

Then launch with `map:=$HOME/warehouse_slam.yaml`.

A map produced this way ships as `fleet_navigation/maps/warehouse_slam.yaml`: one autopilot lap of
about 10 minutes. 81% of its occupied cells lie within 10 cm of the true geometry, and it shares the world
frame, so the layout file still applies. Use it with
`map:=$(ros2 pkg prefix fleet_navigation)/share/fleet_navigation/maps/warehouse_slam.yaml`.

![generated vs SLAM map](docs/map_comparison.png)

## How it works

**Allocation** (`fleet_manager/allocation.py`, pure Python, unit tested). Allocation runs every 2 s over the idle robots and pending tasks:

* **greedy**: tasks in priority order; each one takes the nearest feasible robot.
* **hungarian**: `scipy.optimize.linear_sum_assignment` on a robot × top-K-task matrix. Each cost is the
  **Nav2 `ComputePathToPose` path length** (`use_start=true`), minus a priority bonus and an age bonus.
* **auction**: a sequential single-item auction. Busy robots may also bid: their remaining work plus the
  trip from their drop-off. A robot about to finish nearby can therefore win a task, which is queued on it.

A battery feasibility check (task + carry + trip to the nearest dock must leave a 10% reserve) filters every assignment.

**Traffic** (`traffic.py`). The four narrow aisles are capacity-1 zones. A robot whose Nav2 plan
enters a zone within 1.2 m requests it. Contending requests are granted by task priority, then waiting
time. Losers get `traffic_hold` (the agent cancels its Nav2 goal and resumes when released). Each yield
counts as a conflict.
Cycles in the wait-for graph (deadlocks) are broken by priority. A hold longer than 45 s is released as a safety valve.

**Shared obstacle layer.** The LDS-01 sits above the other Waffles' chassis, so lasers barely see
other robots. `peer_obstacle_publisher` publishes every *other* robot's footprint as a point cloud into
each robot's local costmap (`fleet_peers` source). The robot's own laser ray-tracing clears stale marks.

**Battery.** Charge drains 0.5 %/m of odometry plus a small idle drain. Below 20%, or when a robot
cannot afford any pending task, it goes to the nearest free dock (2 %/s until 95%). Below 5% during a
task, the task is aborted and re-allocated.

**Failure handling.** Missing status for 10 s, an `ERROR` state, a rejected goal, a Nav2 failure or a
300 s task timeout each re-queue the task (up to 3 retries).

### Recording the demo GIF

```bash
ros2 run fleet_manager record_demo --ros-args -p use_sim_time:=true -p duration_s:=300.0 \
  -p "robot_names:=[robot1,robot2,robot3,robot4,robot5]" -p out:=demo.jsonl
```

```bash
ros2 run fleet_manager render_demo demo.jsonl -o docs/demo.gif --every 3
```

The recorder snapshots robot poses, states, batteries, Nav2 plans and tasks at 2 Hz while the
simulation runs (headless works). The renderer replays them on the warehouse map.

## Metrics and evaluation

Every run writes `~/.ros/fleet_metrics/<strategy>_<N>r_<time>/`:
`tasks.csv` (wait / execution / completion time, distance, retries), `robots.csv` (idle / busy /
charging / error time, distance, tasks, charges), `conflicts.csv` and `summary.json`.

```bash
ros2 run fleet_manager compare_strategies ~/.ros/fleet_metrics/*   # plots + markdown table
```

Running Gazebo three times for an hour is slow, so `offline_benchmark` replays the same seeded task stream through
the **same** allocation, traffic, battery and metrics code. It uses a kinematic robot model and A* on
the warehouse map in place of Nav2:

```bash
ros2 run fleet_manager offline_benchmark --robots 3 --duration 3600 --seeds 1 2 3 4 5
```

```bash
ros2 run fleet_manager compare_strategies --root ~/.ros/fleet_benchmark --out docs/results_3robots
```

### Results (offline benchmark, 1 h simulated, 5 seeds; batches of N tasks every 180 s)

**3 robots**

| Strategy | Tasks completed | Throughput (tasks/min) | Mean completion time (s) | Distance / task (m) | Idle / robot (s) | Conflicts |
|---|---|---|---|---|---|---|
| greedy | 50.4 | 0.84 | 380.2 | 38.26 | 45.6 | 16.4 |
| **hungarian** | **51.8** | **0.86** | **365.4** | **37.53** | 46.5 | **11.4** |
| auction | 50.6 | 0.84 | 394.5 | 38.01 | 71.7 | 13.8 |

**5 robots**

| Strategy | Tasks completed | Throughput (tasks/min) | Mean completion time (s) | Distance / task (m) | Idle / robot (s) | Conflicts |
|---|---|---|---|---|---|---|
| greedy | 82.6 | 1.38 | 353.0 | 38.08 | 54.3 | 41.0 |
| **hungarian** | **84.4** | **1.41** | **347.4** | **37.32** | 54.6 | **40.0** |
| auction | 81.8 | 1.36 | 411.1 | 37.88 | 89.1 | 46.6 |

![strategy comparison](docs/results_3robots/strategy_comparison.png)

How to read these: Hungarian is consistently best, but only by a few percent. In this layout most of
the distance is the loaded pickup-to-drop leg, which is identical for every strategy, so only the empty
approach leg can be optimised. Auction queues tasks on busy robots, which raises idle time and
completion time when the task stream is bursty. It does well when a busy robot is genuinely closer than
any idle one. The fleet runs near saturation at this load, so completion times include queueing.
These are offline numbers. Gazebo runs write the same CSVs and can be compared with the same script.

### Gazebo verification run (5 robots, Hungarian, Nav2 costs, ~15 min simulated)

| Tasks completed | Failed | Throughput | Mean completion | Distance / task | Traffic yields | Charges | Planner fallbacks |
|---|---|---|---|---|---|---|---|
| 18 | 0 | 1.19 tasks/min | 238 s | 44.4 m | 2 (aisle_SW, aisle_NE) | 5 (every robot) | 0 |

Distance per task is higher than offline (44 m vs 38 m) because Nav2 paths keep clear of obstacles and
recoveries add manoeuvres. Throughput sits close to the offline 5-robot figure (1.41 tasks/min over 1 h).

## Tests and CI

```bash
cd fleet_ws && colcon test --packages-select fleet_manager fleet_dashboard && colcon test-result --verbose
```

The suite has 35 tests: allocation (including the classic greedy-versus-optimal counter-example), traffic (yield,
priority, timeout, deadlock), queue, battery, metrics, dashboard payloads, flake8 and pep257.
GitHub Actions (`.github/workflows/ci.yml`) installs dependencies with rosdep, builds with colcon, runs the
tests, validates the URDF and uploads an offline benchmark as an artifact.

## Common issues

| Symptom | Cause / fix |
|---|---|
| `gzserver: process has died [exit code 255]` | A previous Gazebo is still running (port 11345). Run `pkill -9 gzserver gzclient` and relaunch. |
| Robots invisible in Gazebo (meshes missing) | `GAZEBO_MODEL_PATH` must contain the parent of `turtlebot3_description`'s share. `warehouse_sim.launch.py` appends it. Check `echo $GAZEBO_MODEL_PATH`. |
| `Timed out waiting for transform map -> robotN/base_footprint` | AMCL has no map or scan yet. Nav2 starts `nav_start_delay` (8 s) after the robots spawn, so increase it on slow machines: `nav_start_delay:=15.0`. |
| Nav2 parameters ignored (wrong frames, `base_link` errors) | Parameters must be nested under the namespace (`robot1: amcl: ros__parameters:`). `robot_navigation.launch.py` renders the template that way. Don't pass `nav2_base.yaml` directly. |
| TF jumps / robots teleporting in RViz | Two nodes are publishing the same frame. Never remap `/tf` into the namespace in only *some* nodes: either every node uses global `/tf` with prefixed frames (this project) or every node uses `/<ns>/tf`. |
| `RobotModel: No transform from [base_link]` in RViz | Set *TF Prefix* to `robotN` on the RobotModel display (the generated config does this). |
| Robots stall facing each other in an aisle | Expected handling: one robot gets `HOLD` (traffic control). If both are already inside a zone, the hold timeout (45 s) and Nav2 recoveries resolve it. Lower `traffic_max_hold_s` to make it faster. |
| High CPU with 5 robots | MPPI ×5 is heavy. Use `controller:=dwb` or `headless:=true`. |
| Docker: `Service /spawn_entity unavailable` | gzserver blocks while querying the online model database. The entrypoint sets `GAZEBO_MODEL_DATABASE_URI=""`. Keep that if you change the image. |
| `colcon test` fails with `No module named '_pytest.scope'` | A pip-installed `anyio` in `~/.local` conflicts with the system pytest. Run `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 colcon test` or `pip uninstall anyio`. |
| Dashboard shows "disconnected" | Install `ros-humble-rosbridge-suite`. The page expects rosbridge on port 9090 of the same host. |
| RViz `GLSL link result` error on the map | A harmless warning on some NVIDIA drivers. The map still renders. |

## License

Apache-2.0
