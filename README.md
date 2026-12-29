# F1TENTH (PP, VP, & CFP)

Benchmarking and integrating standalone geometric/curvature-aware steering controllers—**Pure Pursuit (PP)**, **Vector Pursuit (VP)**, and **CF-Pursuit (CFP)**—into an ETH F1TENTH ROS 2 Humble simulation stack on the **Spa** track.

## Table of Contents

- [Overview & Controller Comparison](#overview--controller-comparison)
- [Environment & Architecture](#environment--architecture)
- [Repository Layout](#repository-layout)
- [Setup & Build Commands](#setup--build-commands)
- [Controller Implementation Reference](#controller-implementation-reference)
- [Running Time Trials & Headless Benchmarking](#running-time-trials--headless-benchmarking)
- [Hyperparameter Tuning Guide](#hyperparameter-tuning-guide)
- [Key ROS 2 Topics](#key-ros-2-topics)
- [Challenges Faced & Solutions](#challenges-faced--solutions)

---

## Overview & Controller Comparison

All three controllers compute Ackermann steering commands from a lookahead target, differing in how they handle orientation, curvature transitions, and lookahead scaling:

| Controller | Mode Flag | Core Mechanics | Strengths | Trade-offs |
| :--- | :--- | :--- | :--- | :--- |
| **Pure Pursuit (PP)** | `PP` | Circular-arc position tracking to $(x, y)$ lookahead point | Simple, deterministic baseline; forgiving defaults | Cuts corners early on sharp hairpins; can exit wide |
| **Vector Pursuit (VP)** | `VP` | Adds desired path orientation/heading feedback (`k_heading`) | Tighter corner alignment and reduced cut-through | Sensitive to noisy waypoint headings or high `k_heading` |
| **CF-Pursuit (CFP)** | `CFP` | Clothoid-inspired curvature gain and dynamic lookahead shrinking | Adapts across straights vs. tight bends | More curvature/gain parameters to balance |

---

## Environment & Architecture

- **OS & Shell:** WSL2 running Ubuntu 22.04 with the `f1tenth` Python environment
- **Middleware:** ROS 2 Humble (`colcon` workspace at `~/ws`)
- **Simulation Stack:** `stack_master`, `controller`, `f1tenth_gym_ros` (`sim:=true`, `racecar_version:=SIM`, `map_name:=spa`, `use_sim_time:=true`)
- **Reference Test Hardware:** Surface Laptop Go (Intel Core i5-1035G1, 8GB RAM)
- **Control Hub:** `controller_manager.py` initializes and routes `MAP`, `PP`, `VP`, `CFP`, and `FTG` modes, publishes `/drive` and RViz markers, and exposes dynamic `l1_params.yaml` parameters.

---

## Repository Layout

```text
~/ws/src/race_stack/
├── base_system/f110_simulator/f1tenth_gym_ros/launch/
│   └── gym_bridge_launch.py
└── control/controller/controller/
    ├── controller_manager.py
    ├── map.py
    ├── pp.py
    ├── vector_pursuit.py      # Standalone VP controller
    ├── cf_pursuit.py          # Standalone CFP controller
    └── ftg.py
```

---

## Setup & Build Commands

1. Place `vector_pursuit.py` and `cf_pursuit.py` alongside `pp.py` and `map.py` in `~/ws/src/race_stack/control/controller/controller/`, and verify:

   ```bash
   ls ~/ws/src/race_stack/control/controller/controller/
   ```

2. Update `controller_manager.py` to import and route `VP` and `CFP` (see [Controller Implementation Reference](#controller-implementation-reference)).

3. Build the `controller` package with symlinked Python installs and source the overlay:

   ```bash
   cd ~/ws
   colcon build --packages-select controller --symlink-install
   source ~/ws/install/setup.bash
   ```

---

## Controller Implementation Reference

### `controller_manager.py` Integration Snippets

```python
from controller.map import MAP_Controller
from controller.pp import PP_Controller
from controller.vector_pursuit import VectorPursuit_Controller
from controller.cf_pursuit import CFPursuit_Controller
from controller.ftg import FTG_Controller
```

```python
if self.mode == "MAP":
    self.get_logger().info("Initializing MAP controller")
    self.init_map_controller()
    self.prioritize_dyn = self.l1_params["prioritize_dyn"]
elif self.mode == "PP":
    self.get_logger().info("Initializing PP controller")
    self.init_pp_controller()
    self.prioritize_dyn = self.l1_params["prioritize_dyn"]
elif self.mode == "VP":
    self.get_logger().info("Initializing Vector Pursuit (VP) controller")
    self.init_vp_controller()
    self.prioritize_dyn = self.l1_params["prioritize_dyn"]
elif self.mode == "CFP":
    self.get_logger().info("Initializing CF-Pursuit (CFP) controller")
    self.init_cfp_controller()
    self.prioritize_dyn = self.l1_params["prioritize_dyn"]
elif self.mode == "FTG":
    self.get_logger().info("Initializing FTG controller")
    self.init_ftg_controller()
    self.prioritize_dyn = False
else:
    self.get_logger().error(f"Invalid mode: {self.mode}")
    return
```

```python
def cfp_cycle(self):
    speed, acceleration, jerk, steering_angle, L1_point, L1_distance, idx_nearest_waypoint = self.cfp_controller.main_loop(
        self.state, self.position_in_map, self.waypoint_array_in_map,
        self.speed_now, self.opponent, self.position_in_map_frenet,
        self.acc_now, self.track_length)
    self.set_lookahead_marker(L1_point, 100)
    self.visualize_steering(steering_angle)
    self.visualize_trailing_opponent()
    self.l1_pub.publish(Point(x=float(idx_nearest_waypoint), y=L1_distance))

    self.waypoint_safety_counter += 1
    if self.waypoint_safety_counter >= self.rate / self.state_machine_rate * 10:
        self.get_logger().warning("[controller_manager] Received no local wpnts. STOPPING!!")
        speed = 0
        steering_angle = 0
    return speed, steering_angle
```

```python
def control_loop(self):
    if self.mode == "MAP":
        speed, steer = self.map_cycle()
    elif self.mode == "PP":
        speed, steer = self.pp_cycle()
    elif self.mode == "VP":
        speed, steer = self.vp_cycle()
    elif self.mode == "CFP":
        speed, steer = self.cfp_cycle()
    elif self.mode == "FTG":
        speed, steer = self.ftg_cycle()
    else:
        speed, steer = 0.0, 0.0

    ack_msg = AckermannDriveStamped()
    ack_msg.header.stamp = self.get_clock().now().to_msg()
    ack_msg.header.frame_id = 'base_link'
    ack_msg.drive.steering_angle = steer
    ack_msg.drive.speed = speed
    self.drive_pub.publish(ack_msg)
```

### VP Steering Damping Snippet (`vector_pursuit.py`)

```python
k_heading = 0.15
steering_angle = np.arctan(
    2 * self.wheelbase * np.sin(eta + k_heading * heading_error) / L1_distance
)
```

### CFP Core Curvature & Lookahead Snippet (`cf_pursuit.py`)

```python
local_curv = abs(self.waypoint_array_in_map[la_idx, 5])
clothoid_gain = 1.0 + min(0.3, local_curv * 1.5)
base_steering = np.arctan(2 * self.wheelbase * np.sin(eta) / L1_distance)
steering_angle = base_steering * clothoid_gain
```

```python
L1_distance = self.q_l1 + self.speed_now * self.m_l1
if not np.isnan(self.curvature_waypoints):
    curvature_penalty = np.clip(self.curvature_waypoints * 4.0, 0.0, 0.5)
    L1_distance *= 1.0 - curvature_penalty
```

---

## Running Time Trials & Headless Benchmarking

Launch with GUI (for visual debugging):

```bash
ros2 launch stack_master time_trials_launch.xml sim:=true racecar_version:=SIM map_name:=spa use_sim_time:=true ctrl_algo:=VP
```

Launch headless (recommended for lap-time consistency on resource-constrained laptops):

```bash
ros2 launch stack_master time_trials_launch.xml sim:=true racecar_version:=SIM map_name:=spa use_sim_time:=true ctrl_algo:=VP rviz:=false
```

Record a rosbag for offline analysis:

```bash
ros2 bag record -o vp_spa_headless /drive /state_estimation/odom /car_state/frenet/odom /local_waypoints
```

---

## Hyperparameter Tuning Guide

1. **Lookahead envelope (`q_l1`, `m_l1`, `t_clip_min`, `t_clip_max`):** Establish clean baseline tracking before pushing speed.
2. **Speed & error compensation (`speed_lookahead`, `speed_lookahead_for_steer`, `lat_err_coeff`):** Balance entry braking with mid-corner stability.
3. **Controller-specific gains:** Tune `k_heading` in VP and curvature lookahead/clothoid scaling in CFP.
4. **Steering post-processing:** Adjust `acc_scaler_for_steer`, `dec_scaler_for_steer`, `start_scale_speed`, `end_scale_speed`, `downscale_factor`, and the per-tick steering rate `threshold`.

---

## Key ROS 2 Topics

- **Controller outputs:** `/drive`, `/steering`, `/lookahead_point`, `/trailing_opponent_marker`, `/my_waypoints`, `/l1_distance`, `/trailing/gap_data`
- **Controller inputs:** `/state`, `/global_waypoints`, `/local_waypoints`, `/perception/obstacles`, `/state_estimation/odom`, `/car_state/frenet/odom`, `/scan`, `/vesc/sensors/imu/raw`
- **Inspection commands:**

  ```bash
  ros2 topic list -t
  ros2 node info /controller
  ```

---

## Challenges Faced & Solutions

| Challenge | Root Cause | Solution |
| :--- | :--- | :--- |
| `ModuleNotFoundError: No module named 'controller.vector_pursuit'` | New controller module was missing from the package source tree or not indexed in the install space | Placed `vector_pursuit.py` alongside `pp.py`/`map.py` and ran `colcon build --packages-select controller --symlink-install` + `source ~/ws/install/setup.bash` |
| Rapid wall crash in early VP runs | Unscaled/aggressive `heading_error` feedback caused over-steering on sharp orientation shifts | Damped heading feedback with `k_heading = 0.15` inside `np.arctan(2 * wheelbase * np.sin(eta + k_heading * heading_error) / L1_distance)` |
| Car stationary on `CFP` launch | Missing or stale `CFP` routing in `controller_manager.py` or un-rebuilt package | Verified `import`, `init_cfp_controller()`, `cfp_cycle()`, and `control_loop()` branches, rebuilt `controller`, and checked `[controller-1]` startup logs |
| Wild lap-time swings (e.g., 46s, 55s, 93s) | RTF drops and CPU/WSL2 throttling on an 8GB Surface Laptop Go | Closed heavy background apps, monitored warnings, and moved benchmarking runs to headless mode (`rviz:=false`) |
| Confusion over rebuilding `controller` for launch/sim edits | ROS 2 executes installed package artifacts rather than raw edits everywhere | Rebuilt `controller` whenever adding modules or updating manager/package registrations, and re-sourced `install/setup.bash` |
