# Cooperative Mobile Manipulator — 3D Wire-Loop (Buzz Wire) Mission

**Course**: Robotics Lab 2026  
**Platform**: ROS 2 Humble + Gazebo (`ros_gz_sim`)  
**Robots**: `mobile_iiwa` — `fra2mo` differential-drive mobile base + KUKA `iiwa` 7-DOF manipulator with conductive ring end-effector, contact sensor, front RGB camera, wrist RGB-D eye-in-hand camera, and 2D LiDAR.

## 1. Mission Overview

The mobile manipulator autonomously executes a three-phase cooperative 3D Wire-Loop ("Buzz Wire") mission inside a custom Gazebo world (`wire_loop_world.sdf`):

1. **Phase 1 — Autonomous Navigation (`NAVIGATE_TO_START`)**: Nav2 + AMCL navigates `mobile_iiwa` from its spawn pose `(-1.5, 0.0)` to the approach zone `(-0.55, 0.0)` facing `+X`.
2. **Phase 2 — Markerless Visual Docking (`VISUAL_DOCK`)**: The front RGB camera (`/fra2mo/camera/image_raw`) detects the cyan docking cue on `start_station` `(0.48, 0.45, 0.25)` via HSV segmentation + pinhole depth estimation, and aligns the robot precisely in front of the open wire start tip `(0.50, 0.00, 0.90)`.
3. **Phase 3 — Cooperative 3D Wire Following & Obstacle Avoidance (`COOPERATIVE_WIRE_FOLLOW`)**:
   - The wrist RGB-D camera (`/wrist_camera/image_raw`, `/wrist_camera/depth_image`) detects the yellow 3D wire without markers, reconstructs the local 3D wire centerline in `odom`, and publishes the wire target at the current ring plane (`/wire_vision/local_target`).
   - `iiwa_wire_effort_node` (C++, 200 Hz) runs KDL-based **Cartesian Impedance + Gravity Compensation + Nullspace Posture Regulation** through `effort_controllers/JointGroupEffortController` (`/effort_controller/commands`), visually pre-centering the ring on the open wire tip before the base moves and tracking every 3D bend continuously.
   - `base_wire_driver_node` drives `fra2mo` along the course while using 2D LiDAR (`/lidar`) to smoothly swerve around `obstacle_1 (1.15, -0.32)` and `obstacle_2 (1.95, +0.32)` as the `iiwa` arm compensates laterally and vertically in real time.
   - `ring_contact_sensor` (`/ring/contact`) detects and counts debounced ring-wire contact events.

### System Architecture

```mermaid
flowchart TD
    User["User / Action Client"] -->|"ExecuteWireMission"| Orch["mission_orchestrator_node"]
    Orch -->|"1. NavigateToPose"| Nav2["Nav2 + AMCL"]
    Orch -->|"2. VisualDock"| Dock["visual_docking_node"]
    Orch -->|"3a. WireFollow"| Arm["iiwa_wire_effort_node (200 Hz KDL Effort)"]
    Orch -->|"3b. /base_wire_driver/active"| Base["base_wire_driver_node (LiDAR Avoidance)"]

    Gazebo["Gazebo Sim (mobile_iiwa)"] -->|"/lidar, /odom"| Nav2
    Gazebo -->|"/fra2mo/camera, /wrist_camera (RGB-D)"| Vision["wire_vision_node (OpenCV Markerless)"]
    Gazebo -->|"/joint_states, /odom, /ring/contact"| Arm
    Gazebo -->|"/lidar, /odom"| Base

    Vision -->|"/wire_vision/dock_cue"| Dock
    Vision -->|"/wire_vision/local_target (odom)"| Arm
    Vision -->|"/wire_vision/wire_slope, wire_visible"| Base
    Arm -->|"/wire_follow/tracking_error"| Base

    Nav2 -->|"/cmd_vel"| Gazebo
    Dock -->|"/cmd_vel"| Gazebo
    Base -->|"/cmd_vel"| Gazebo
    Arm -->|"/effort_controller/commands"| Gazebo
```

## 2. Package Structure

- `src/wire_loop_interfaces`:
  - `action/ExecuteWireMission.action`
  - `action/VisualDock.action`
  - `action/WireFollow.action`
- `src/wire_loop_bringup`:
  - `urdf/mobile_iiwa.urdf.xacro` — unified `fra2mo` + `iiwa` + 8-segment ring + contact sensor + front RGB & wrist RGB-D cameras + `ros2_control` effort interface + fused odometry plugin
  - `worlds/wire_loop_world.sdf`, `worlds/wire_loop_world_alt.sdf` — custom rooms with two distinct 3D yellow `wire_course` geometries (default S-curve & alternative Triple-S double-wave), `start_station` with cyan `dock_cue`, `end_station`, and ground obstacles
  - `config/iiwa_effort_controller.yaml`, `config/nav2_params.yaml`, `maps/wire_world_map.{yaml,pgm}`
  - `src/iiwa_wire_effort_node.cpp` — 200 Hz Cartesian Effort controller + `/wire_follow` Action Server
  - `scripts/wire_vision_node.py` — markerless cyan dock cue 3D estimation & RGB-D 3D wire-map tracking
  - `scripts/visual_docking_node.py` — `/visual_dock` Action Server
  - `scripts/base_wire_driver_node.py` — cooperative base driver with LiDAR obstacle avoidance
  - `scripts/mission_orchestrator_node.py` — `/execute_wire_mission` Action Server
  - `scripts/odom_tf_broadcaster.py` — `odom -> base_footprint` TF broadcaster
  - `scripts/plot_bag.py` — reproducible bag-to-plot & quantitative evaluation CLI
  - `launch/sim_world.launch.py`, `launch/wire_loop_project.launch.py` — configurable launch files (`world`, `spawn_x`, `spawn_y` synced automatically with AMCL `initial_pose`, `use_nav2`, `use_rviz`, `headless`)
  - `config/wire_loop.rviz` — unified RViz2 dashboard (RobotModel, `/map`, `/lidar`, `/plan`, `/wire_vision/local_target`, front & wrist debug cameras)

## 3. Build & Run Instructions

### Quick Start (One Command from Host)

```bash
./run_mission.sh                     # Default 3D wire world, GUI
./run_mission.sh alt                 # Alternative Triple-S 3D wire world, GUI
./run_mission.sh default -1.8 0.4    # Custom spawn pose (auto-synced with AMCL)
HEADLESS=true ./run_mission.sh       # Headless mode (0 contacts)
./run_mission.sh stop                # Stop Gazebo and all ROS 2 nodes
```

### Manual Launch (Inside Docker Container `wire_loop_project_cnt`)

```bash
# 1. Build packages
source /opt/ros/humble/setup.bash
cd /root/ros2_ws
colcon build --packages-select wire_loop_interfaces wire_loop_bringup --symlink-install
source install/setup.bash

# 2. Launch simulation + Nav2 + all mission nodes (default world; pass world:=.../wire_loop_world_alt.sdf for the alternative 3D wire)
ros2 launch wire_loop_bringup wire_loop_project.launch.py

# 3. In a second terminal, trigger the full autonomous mission
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash
ros2 action send_goal /execute_wire_mission wire_loop_interfaces/action/ExecuteWireMission \
  "{base_speed: 0.08, enable_obstacle_avoidance: true}" --feedback
```

### Optional: Record a ROS 2 Bag & Regenerate Plots

```bash
ros2 bag record -o /root/ros2_ws/bags/wire_mission_01 \
  /joint_states /effort_controller/commands /odom /ring/contact /wire_vision/local_target /cmd_vel

ros2 run wire_loop_bringup plot_bag.py \
  --bag /root/ros2_ws/bags/wire_mission_01 \
  --out /root/ros2_ws/plots/mission_results.png \
  --world default
```

## 4. Verified Simulation Results

The full autonomous mission was verified end-to-end across default spawn, off-center spawn (`spawn_x:=-1.8 spawn_y:=0.4`, automatically synced to AMCL `initial_pose`), and an unseen alternative 3D wire world (`0` shutdown tracebacks across all nodes):

- **Default World (`wire_loop_world.sdf`, spawn `(-1.5, 0.0)`)**: `SUCCEEDED`, **`total_contacts: 0`** (`0` raw contact messages), `x ∈ [0.501, 2.724] m`, **YZ error `mean = 1.18 cm`, `median = 1.22 cm`, `max = 3.21 cm`** (`ey = -0.31 cm`, `ez = +0.06 cm`, always below `4.3 cm` clearance), `||tau||` `mean = 34.31 Nm`, `max = 43.10 Nm`, `stationary_std = 0.57 Nm`, clearances `start_post = 0.462 m`, `obstacle_1 = 0.357 m`, `obstacle_2 = 0.370 m`.
- **Off-Center Spawn (`wire_loop_world.sdf`, spawn `(-1.8, 0.4)`)**: AMCL auto-initialized at `(-1.800, 0.400, 0.000)`, `VisualDock` `dist_err = 0.033 m`, `SUCCEEDED`, **`total_contacts: 0`**.

![3D Wire-Loop Mission Results](plots/mission_results.png)

### Generalization Test (`wire_loop_world_alt.sdf` — Unseen Triple-S 3D Wave, Zero Code Changes)

- **Launch**: `ros2 launch wire_loop_bringup wire_loop_project.launch.py world:=/root/ros2_ws/src/wire_loop_bringup/worlds/wire_loop_world_alt.sdf`
- **Mission Status**: `SUCCEEDED` (`completed: true`, `total_contacts: 13`, `traveled = 2.425 m`)
- **Wire Course Traversed**: `x ∈ [0.501, 2.722] m`
- **3D Ring-to-Wire Error**: `mean = 1.60 cm`, `median = 1.27 cm` (`||tau||` mean `33.75 Nm`, peak `42.22 Nm`)
- **Obstacle Clearances**: `obstacle_1 = 0.344 m`, `obstacle_2 = 0.386 m`

![Alternative 3D Wire Generalization Results](plots/mission_results_alt.png)
