# 🏎️ BGRacing Simulator Architecture & Developer Guide

![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-blue?style=for-the-badge&logo=ros&logoColor=white)
![Gazebo Sim](https://img.shields.io/badge/Simulator-Gazebo_Sim_Harmonic-orange?style=for-the-badge&logo=gazebo&logoColor=white)
![Python 3](https://img.shields.io/badge/Language-Python_3-3776AB?style=for-the-badge&logo=python&logoColor=white)
![C++](https://img.shields.io/badge/Language-C++-00599C?style=for-the-badge&logo=c%2B%2B&logoColor=white)
![License](https://img.shields.io/badge/License-MIT-green?style=for-the-badge)

This document provides a comprehensive technical overview of the BGRacing Formula Student Driverless Simulator, built on **ROS 2 Jazzy** and **Gazebo Sim Harmonic (GZ)**. It details the system architecture, control interfaces, sensor pipelines, noise simulation models, test infrastructure, and developer workflows.

---

### 📌 Quick Section Navigation

| Section | Title | Key Topics Covered |
| :---: | :--- | :--- |
| **[Section 1](#1-system-architecture--data-flow)** | System Architecture & Data Flow | Gazebo bridge, subsystem layers, exposed telemetry topics |
| **[Section 2](#2-simulator-setup-and-dependencies)** | Simulator Setup & Dependencies | System requirements, dependency installation, workspace build |
| **[Section 3](#3-directory--major-files-map)** | Directory & Major Files Map | File roles for `bgr_description`, `bgr_controller`, `fs_msgs`, scripts |
| **[Section 4](#4-staged-event-driven-startup-pipeline)** | Staged Event-Driven Startup Pipeline | 4-stage readiness verification gates & launch event sequencing |
| **[Section 5](#5-kinematic-model--vehicle-control)** | Kinematic Model & Vehicle Control | Vehicle dimensions table, URDF links, Ackermann steering math |
| **[Section 6](#6-sensor-pipeline--realism-layer)** | Sensor Pipeline & Realism Layer | Sensor catalog, EKF noise formulation, datalogger/MCU topics |
| **[Section 7](#7-cone-collision--field-of-view-simulation)** | Cone Collision & FOV Simulation | 20 Hz OBB collision math, 5 Hz camera FOV frustum tracking |
| **[Section 8](#8-integration-testing-suite-test_simulationpy)** | Integration Testing Suite | 14-phase validation suite & Skidpad steering state machine |
| **[Section 9](#9-developer-cheat-sheet)** | Developer Cheat Sheet | Interactive manager, `make` targets, LIFO shutdown order |

---

<details open>
<summary><strong><span id="1-system-architecture--data-flow" style="font-size: 1.35em;">🏗️ 1. System Architecture & Data Flow</span></strong></summary>

<br/>

The BGRacing simulation stack bridges physics and sensor streams from Gazebo Sim into the ROS 2 ecosystem, preparing standardized message types for planning, control, and state estimation nodes.

```
┌─────────────────────────────────────────────────────────────────────────┐
│                       Gazebo Sim (Harmonic Engine)                      │
│   (Vehicle Physics, LiDAR, IMU, GPS, Camera, Ground Truth)              │
└────────────────────────────────────┬────────────────────────────────────┘
                                     │  Gazebo Native Transport
                                     ▼
┌─────────────────────────────────────────────────────────────────────────┐
│                       ros_gz_bridge (Parameter Bridge)                  │
│     (/clock, /joint_states, /lidar/raw, /imu, /gps/fix, /front_cam)     │
└──────────────────┬───────────────────────────────────┬──────────────────┘
                   │                                   │
                   ▼                                   ▼
┌──────────────────────────────────────┐   ┌──────────────────────────────┐
│       BGR Logic & Sensor Nodes       │   │   ros2_control & Teleop      │
│  (sim_pedal_bridge, ekf_publisher,   │   │  (keyboard_teleop, joy,      │
│  noisy_sensor_publisher, FOV/Cone)   │   │  forward_velocity/position)  │
└──────────────────┬───────────────────┘   └───────────────┬──────────────┘
                   │                                       │
                   └───────────────────┬───────────────────┘
                                       │
                                       ▼
┌─────────────────────────────────────────────────────────────────────────┐
│                      Standardized ROS 2 Telemetry                       │
│    (vehicle/*, /robot/*, visible_cones, collided_cones, markers)        │
└─────────────────────────────────────────────────────────────────────────┘
```

### System Subsystems & Layer Breakdown

| Subsystem Layer | Primary Components | Input Stream | Key Responsibilities | Output / Exposed Topics |
| :--- | :--- | :--- | :--- | :--- |
| **1. Physics & Sensors** | Gazebo Harmonic Engine | World SDF & URDF | Simulates vehicle dynamics, link friction, ray-cast LiDAR, IMU noise, camera rendering | GZ Internal Transport |
| **2. ROS 2 Bridge** | `ros_gz_bridge` | GZ Physics Topics | Maps Gazebo native messages to standard ROS 2 message types | `/clock`, `/tf`<br/>`/model/bgr/odometry`<br/>`/joint_states`<br/>`/lidar/raw`<br/>`/imu`, `/gps/fix`<br/>`/front_cam` |
| **3. Control Stack** | `ros2_control` Framework | Velocity & Position Commands | Runs 200 Hz update loop driving wheels and Ackermann steering position | Joint states & wheel feedback |
| **4. Teleop Interface** | `keyboard_teleop`<br/>`joy_teleop`<br/>`joy_array_bridge` | User Input (Keyboard / Gamepad) | Converts scalar speed/steering into joint command arrays | `/forward_velocity_controller/commands`<br/>`/forward_position_controller/commands` |
| **5. Sensor Realism** | `noisy_sensor_publisher`<br/>`ekf_publisher` | `/model/bgr/odometry`<br/>`/joint_states` | Injects Gaussian white noise, IMU random walk biases, and wheel RPM scale errors | `/robot/noisy_state` (50Hz)<br/>`/robot/datalogger_gt`, `_noisy` (+ `*_stamped`, 50Hz)<br/>`/robot/mcu_gt`, `_noisy` (+ `*_stamped`, 50Hz) |
| **6. Vehicle Telemetry** | `sim_pedal_bridge.py` | Joint states, GPS & Odometry | Mimics ECU / Pedal node, publishing standardized vehicle telemetry & legacy topics | `vehicle/status` (20Hz)<br/>`vehicle/odom` (50Hz)<br/>`vehicle/wheel_speeds` (50Hz)<br/>`vehicle/gps/fix` (50Hz)<br/>`vehicle/steering_angle` (50Hz)<br/>`/robot/wheels_status` & `/robot/full_state` (50Hz) |
| **7. Track Perception** | `visible_cones.py`<br/>`cone_service.py` | Full State & World SDF | Computes 20 Hz OBB cone collisions and 5 Hz forward camera frustum cones | `visible_cones` (5Hz)<br/>`collided_cones`, `/collision/count`, `/collision/markers` (on hit / 20Hz check)<br/>`cone_collision` (Events) |

</details>

---

<details open>
<summary><strong><span id="2-simulator-setup-and-dependencies" style="font-size: 1.35em;">⚙️ 2. Simulator Setup and Dependencies</span></strong></summary>

<br/>

To set up the simulator from scratch on a native host system, you must meet the system requirements and configure the ROS 2 Jazzy and Gazebo Sim environment.

### System Requirements

| Component | Minimum Requirement |
| :--- | :--- |
| **Operating System** | Ubuntu 24.04 LTS (Noble Numbat) |
| **ROS Distribution** | ROS 2 Jazzy Jalisco |
| **Gazebo Engine** | Gazebo Sim Harmonic |

### 1. Clone the Repository
Clone directly into your workspace root *(the repository already contains `src/`, `makefile`, and `scripts/`)*:

```bash
git clone https://github.com/BGU-Racing/Simulator.git ~/bgr-sim
cd ~/bgr-sim
```

### 2. Install Dependencies
Ensure **[ROS 2 Jazzy Desktop (`ros-jazzy-desktop`)](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)** is installed on Ubuntu 24.04, then install the required simulation and build/test packages:

```bash
sudo apt update && sudo apt install -y \
    git \
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-matplotlib \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-xacro \
    ros-jazzy-ros-gz-bridge \
    ros-jazzy-ros-gz-image \
    ros-jazzy-ros-gz-sim \
    ros-jazzy-gz-ros2-control \
    ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-joy \
    ros-jazzy-joy-teleop \
    ros-jazzy-tf-transformations
```

### 3. Build the Workspace
Source ROS 2 Jazzy, resolve any remaining package dependencies with `rosdep`, and build:

```bash
source /opt/ros/jazzy/setup.bash
sudo rosdep init 2>/dev/null || true
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build
```
Once built, run `make` to launch the simulator (or `source install/setup.bash` before manual `ros2` commands).

</details>

---

<details open>
<summary><strong><span id="3-directory--major-files-map" style="font-size: 1.35em;">📂 3. Directory & Major Files Map</span></strong></summary>

<br/>

This section lists the key source and launch files that comprise the BGRacing simulation workspace, along with their roles.

### 📦 `bgr_description` Package (Robot Model, Sensor Nodes, & Worlds)

| File Link | Description |
| :--- | :--- |
| **`launch/gazebo.launch.py`** | Coordinates the 4-stage event-driven startup sequence, spawning the vehicle and starting processing nodes only when Gazebo is fully ready. |
| **`launch/display.launch.py`** | Runs a standalone `robot_state_publisher`, `joint_state_publisher_gui`, and RViz 2 workspace to preview the vehicle's URDF links and interactive joint behaviors. |
| **`nodes/cone_service.py`** | Exposes the `/get_track` service. It parses the active world's XML elements to cache and serve cone positions and colors. |
| **`nodes/visible_cones.py`** | Runs Oriented Bounding Box (OBB) collision math at 20 Hz to register hit cone penalties, and streams visible cones within a 30m x 6m forward field-of-view (FOV) at 5 Hz. |
| **`nodes/sim_pedal_bridge.py`** | Acts as the simulator equivalent of the physical stm32 ECU node, translating joint/sensor states into standard `vehicle/*` and legacy `/robot/*` telemetry. |
| **`nodes/ekf_publisher.py`** | Publishes MCU and datalogger state arrays at 50 Hz, injecting white noise, random walk IMU biases, and wheel scale errors to emulate sensor realism. |
| **`nodes/noisy_sensor_publisher.py`** | Adds generic Gaussian white noise to ground-truth coordinates and publishes to the `/robot/noisy_state` debugging topic. |
| **`config/ekf_publisher.yaml`** | Parameter file configuring EKF publisher rates, GPS/IMU/MCU noise standard deviations, random-walk biases, and wheel scale factors. |
| **`msg/Cone.msg`, `msg/ConeArray.msg`, `srv/GetTrack.srv`** | Custom ROS 2 message and service definitions used for cone positions, visible/collided cone lists, and track queries. |
| **`urdf/bgr.urdf.xacro`** | The core robot description defining joint limits, wheel placement, collision coordinates, inertial properties, and sensor mounts. |
| **`urdf/bgr_gazebo.xacro`** | Implements Gazebo Harmonic properties (colors, link friction) and binds sensor plugins (Lidar, IMU, GPS, camera) to the simulation. |
| **`urdf/bgr_ros2_control.xacro`** | Configures the `ros2_control` hardware transmission interface to accept velocity commands for the wheels and position commands for the front axles. |
| **`test/test_simulation.py`** | A comprehensive integration test suite running 14 validation phases using `launch_testing` and a state-machine driven vehicle track run. |

### 📦 `bgr_controller` Package (Vehicle Command and Teleop)

| File Link | Description |
| :--- | :--- |
| **`launch/controller.launch.py`** | Spawns the Joint State Broadcaster and position/velocity command controllers sequentially to avoid controller manager race conditions. |
| **`launch/keyboard_teleop.launch.py`** | Starts the `joy_array_bridge` node in keyboard command mode. |
| **`launch/joystick_teleop.launch.py`** | Launches standard `joy` driver, `joy_teleop` axis map config, and the `joy_array_bridge` for gamepad driving. |
| **`bgr_controller/joy_array_bridge.py`** | Bridges scalar `/wheel_speed` and `/steering_angle` commands into Ackermann wheel angles and joint velocity arrays. |
| **`bgr_controller/keyboard_teleop.py`** | Captures terminal keyboard events and publishes raw scalar drive commands to `/wheel_speed` and `/steering_angle`. |

### 📦 `fs_msgs` Package (Shared Vehicle ECU Messages)

| File Link | Description |
| :--- | :--- |
| **`msg/VehicleStatus.msg`** | Autonomous system state machine (`AS_STATE_*`), mission ID, EBS armed, and sensor error flags mirrored from the real STM32 `pedal_node`. |
| **`msg/VehicleControl.msg`** | Steering, throttle, brake, and mission coordination command message mirrored from the real STM32 `pedal_node`. |

### 🛠️ Root Project Scripts & Workflows

| File / Command | Description |
| :--- | :--- |
| **`makefile`** | Declares developer shell shortcuts for interactive launch, build, test, Docker (`make docker` / `make docker-nvidia`), RViz URDF visualization, and process cleanup (`make kill`). |
| **`scripts/sim.sh`** | Unified launch manager supporting interactive prompts (`make` / `--interactive`), direct CLI flags (`--mode sim\|keyboard`, `--world`, `--headless`), Docker entrypoint mode (`--docker`), incremental/clean workspace builds, and process cleanup (`--kill`). |

</details>

---

<details open>
<summary><strong><span id="4-staged-event-driven-startup-pipeline" style="font-size: 1.35em;">⚡ 4. Staged Event-Driven Startup Pipeline</span></strong></summary>

<br/>

Spawning a GUI simulator, loading track entities, bringing up multiple `ros2_control` spawn managers, and starting dependent logic nodes in parallel frequently results in startup race conditions (especially on slow systems or virtual machines).

To solve this, `gazebo.launch.py` implements a **4-stage event-driven pipeline** based on **Readiness Verification Gates**:

```
[ STAGE 1: Infrastructure ]
   ├── Start Gazebo Sim Server & GUI
   ├── Start robot_state_publisher (URDF TF)
   └── Launch ros_gz_bridge (/clock, TF, odometry, joints, sensors)
             │
             ▼
   ╔═════════════════════════════════════════════════════════╗
   ║ GATE 1: Wait for /clock topic publication (> 0.1s)      ║
   ╚═════════════════════════════════════════════════════════╝
             │
             ▼
[ STAGE 2: GUI Readiness Check ]
   ├── Poll Gazebo GUI rendering pipeline
   └── Verify /gui/camera/pose exists (Skipped if Headless)
             │
             ▼
   ╔═════════════════════════════════════════════════════════╗
   ║ GATE 2: Wait for GUI initialization complete            ║
   ╚═════════════════════════════════════════════════════════╝
             │
             ▼
[ STAGE 3: Entity Spawning ]
   └── Spawn vehicle URDF model in Gazebo via retry-loop
             │
             ▼
   ╔═════════════════════════════════════════════════════════╗
   ║ GATE 3: Wait for /model/bgr/odometry topic publication  ║
   ╚═════════════════════════════════════════════════════════╝
             │
             ▼
[ STAGE 4: Tooling & Controller Bringup ]
   ├── Spawn Controller Manager & Joint State Broadcaster
   ├── Spawn Velocity & Steering Position Controllers
   ├── Launch Processing Nodes (EKF, Noisy Sensors, Pedal Bridge, FOV & Collision)
   └── Lock Gazebo GUI camera tracking onto vehicle ("follow")
```

### Startup Gating Summary

| Stage | Phase Name | Primary Actions Executed | Verification Gate |
| :---: | :--- | :--- | :--- |
| **1** | Infrastructure | Boots Gazebo server/GUI, `robot_state_publisher`, and `ros_gz_bridge` (`/clock`, TF, odometry, sensors). | **GATE 1:** Blocks until `/clock` publishes non-zero sim time (> 0.1s). |
| **2** | GUI Check | Polls GUI rendering pipeline (if non-headless). | **GATE 2:** Blocks until `/gui/camera/pose` topic is initialized. |
| **3** | Entity Spawning | Spawns URDF vehicle in world via retry-loop. | **GATE 3:** Blocks until `/model/bgr/odometry` topic is active. |
| **4** | Node Bringup | Spawns controllers, telemetry bridges, EKF, & cone tracking. | Final operational steady state reached. |

</details>

---

<details open>
<summary><strong><span id="5-kinematic-model--vehicle-control" style="font-size: 1.35em;">📐 5. Kinematic Model & Vehicle Control</span></strong></summary>

<br/>

Vehicle control is handled via `ros2_control`, which runs a high-frequency real-time update loop (200Hz) inside the simulator process.

### Vehicle Physical Specifications & Dimensions

The physical dimensions, masses, and sensor placements defined in `bgr.urdf.xacro` serve as the definitive physical model for dynamics, kinematics, perception, and collision math across the simulator stack. Click any link below to navigate directly to where that parameter is configured:

| Specification Category | Parameter | Symbol / Variable | Value | Primary Source Link | Secondary / Node Mirrors |
| :--- | :--- | :---: | :---: | :--- | :--- |
| **Primary Dimensions** | Overall Length | $L_{\text{body}}$ | $3.1400\text{ m}$ | [bgr.urdf.xacro:L42](../src/bgr_description/urdf/bgr.urdf.xacro#L42) | [visible_cones.py:L42](../src/bgr_description/nodes/visible_cones.py#L42) |
| | Overall Width | $W_{\text{body}}$ | $1.6060\text{ m}$ | [bgr.urdf.xacro:L43](../src/bgr_description/urdf/bgr.urdf.xacro#L43) | [visible_cones.py:L43](../src/bgr_description/nodes/visible_cones.py#L43) |
| | Overall Height | $H_{\text{body}}$ | $1.1511\text{ m}$ | [bgr.urdf.xacro:L44](../src/bgr_description/urdf/bgr.urdf.xacro#L44) | — |
| | Collision Box Offset | $(x_o, y_o, z_o)$ | $(0.074, 0.0, 0.153)\text{ m}$ | [bgr.urdf.xacro:L45-L47](../src/bgr_description/urdf/bgr.urdf.xacro#L45-L47) | [visible_cones.py:L44](../src/bgr_description/nodes/visible_cones.py#L44) |
| **Wheel & Axle Geometry** | Wheelbase | $L$ | $1.5500\text{ m}$ | [bgr.urdf.xacro:L12](../src/bgr_description/urdf/bgr.urdf.xacro#L12) | [joy_array_bridge.py:L12](../src/bgr_controller/bgr_controller/joy_array_bridge.py#L12), [test_simulation.py:L35](../src/bgr_description/test/test_simulation.py#L35) |
| | Track Width | $W$ | $1.3092\text{ m}$ | [bgr.urdf.xacro:L11](../src/bgr_description/urdf/bgr.urdf.xacro#L11) | [joy_array_bridge.py:L13](../src/bgr_controller/bgr_controller/joy_array_bridge.py#L13), [test_simulation.py:L36](../src/bgr_description/test/test_simulation.py#L36) |
| | Front Axle X Offset | $x_{\text{front}}$ | $+0.5316\text{ m}$ | [bgr.urdf.xacro:L13](../src/bgr_description/urdf/bgr.urdf.xacro#L13) | — |
| | Rear Axle X Offset | $x_{\text{rear}}$ | $-1.0184\text{ m}$ | [bgr.urdf.xacro:L14](../src/bgr_description/urdf/bgr.urdf.xacro#L14) | — |
| | Wheel Radius | $r_{\text{wheel}}$ | $0.2400\text{ m}$ | [bgr.urdf.xacro:L7](../src/bgr_description/urdf/bgr.urdf.xacro#L7) | [sim_pedal_bridge.py:L55](../src/bgr_description/nodes/sim_pedal_bridge.py#L55) |
| | Wheel Width | $w_{\text{wheel}}$ | $0.1200\text{ m}$ | [bgr.urdf.xacro:L8](../src/bgr_description/urdf/bgr.urdf.xacro#L8) | — |
| **Mass & Inertia** | Total Vehicle Mass | $m_{\text{total}}$ | $283.60\text{ kg}$ | [bgr.urdf.xacro:L19](../src/bgr_description/urdf/bgr.urdf.xacro#L19) | — |
| | Single Wheel Mass | $m_{\text{wheel}}$ | $5.00\text{ kg}$ | [bgr.urdf.xacro:L20](../src/bgr_description/urdf/bgr.urdf.xacro#L20) | — |
| | Chassis Body Mass | $m_{\text{body}}$ | $\approx 262.88\text{ kg}$ | [bgr.urdf.xacro:L26](../src/bgr_description/urdf/bgr.urdf.xacro#L26) | — |
| **Control Limits** | Steering Angle Limit | $\delta_{\text{max}}$ | $\pm 0.60\text{ rad}$ ($\approx 34.37^\circ$) | [bgr.urdf.xacro:L28](../src/bgr_description/urdf/bgr.urdf.xacro#L28) | [joy_array_bridge.py:L14](../src/bgr_controller/bgr_controller/joy_array_bridge.py#L14), [test_simulation.py:L37](../src/bgr_description/test/test_simulation.py#L37) |
| **Physics Constraints** | Wheel Contact Min Depth | $\text{min\_depth}$ | $0.005\text{ m}$ | [bgr_gazebo.xacro:L11](../src/bgr_description/urdf/bgr_gazebo.xacro#L11) | — |
| **Sensor Placement** | 3D LiDAR Mount | $(x, y, z)_{\text{lidar}}$ | $(0.50, 0.0, 0.225)\text{ m}$ | [bgr.urdf.xacro:L217](../src/bgr_description/urdf/bgr.urdf.xacro#L217) | — |
| | IMU Mount | $(x, y, z)_{\text{imu}}$ | $(0.00, 0.0, 0.000)\text{ m}$ | [bgr.urdf.xacro:L240](../src/bgr_description/urdf/bgr.urdf.xacro#L240) | — |
| | GPS Antenna Mount | $(x, y, z)_{\text{gps}}$ | $(-0.40, 0.0, 0.670)\text{ m}$ | [bgr.urdf.xacro:L255](../src/bgr_description/urdf/bgr.urdf.xacro#L255) | — |
| | RGB Camera Mount | $(x, y, z)_{\text{cam}}$ | $(0.50, 0.0, 0.275)\text{ m}$ | [bgr.urdf.xacro:L299](../src/bgr_description/urdf/bgr.urdf.xacro#L299) | — |

### Ackermann Steering Geometry

The vehicle wheelbase ($L = 1.55\text{ m}$) and track width ($W = 1.3092\text{ m}$) configured in URDF/Xacro are used by controllers to calculate individual wheel joint targets.

The steering commands sent to `forward_position_controller` must be mapped to front-left and front-right joints according to Ackermann steering geometry, preventing tire scrub:

$$\delta_{\text{left}} = \arctan\left(\frac{L}{\frac{L}{\tan(\delta_c)} - \frac{W}{2}}\right)$$

$$\delta_{\text{right}} = \arctan\left(\frac{L}{\frac{L}{\tan(\delta_c)} + \frac{W}{2}}\right)$$

Where $\delta_c$ represents the virtual center steering angle. This logic is handled by `joy_array_bridge.py` and the integration tests.

### Controller Configurations (`bgr_controllers.yaml`)
* **`forward_velocity_controller`:** Exposes a `velocity` command interface writing directly to all four wheel joints (`Wheel_fl_joint`, `Wheel_fr_joint`, `Wheel_rl_joint`, `Wheel_rr_joint`).
* **`forward_position_controller`:** Exposes a `position` command interface writing to the steering axis joints (`Steering_fl_joint`, `Steering_fr_joint`).
* **`joint_state_broadcaster`:** Periodically publishes positions and velocities of all simulated links.

</details>

---

<details open>
<summary><strong><span id="6-sensor-pipeline--realism-layer" style="font-size: 1.35em;">📡 6. Sensor Pipeline & Realism Layer</span></strong></summary>

<br/>

To simulate realistic autonomous navigation, the simulator includes a physical realism layer that injects noise, bias, and rate limits onto pristine simulator coordinates.

### Sensor Catalog

| Topic | Message Type | Rate | Description |
| :--- | :--- | :---: | :--- |
| `/lidar/raw` | `sensor_msgs/msg/PointCloud2` | 50 Hz* | Packed 3D pointcloud from the simulated GPU LiDAR (`bgr.urdf.xacro:31`). |
| `/imu` | `sensor_msgs/msg/Imu` | 10 Hz | Raw IMU data from Gazebo IMU sensor plugin (`bgr.urdf.xacro:35`). |
| `/gps/fix` | `sensor_msgs/msg/NavSatFix` | 10 Hz | Pristine GPS satellite fix from Gazebo NavSat sensor plugin (`bgr.urdf.xacro:37`). |
| `/front_cam` | `sensor_msgs/msg/Image` | 30 Hz* | Forward RGB image stream (`800×600`, `bgr.urdf.xacro:32`). |

*\*In CI or when `LOW_SENSOR_RATES=true` (such as `make test`), `test_simulation.py` overrides these to `lidar_update_rate:=2` and `front_cam_update_rate:=1` to reduce CPU load.*

### Simulation Realism and EKF Node (`ekf_publisher.py`)
To feed the EKF (Extended Kalman Filter) autonomy pipeline, the simulator provides custom datalogger and MCU topics (plus optional `*_stamped` variants that prepend the source Gazebo timestamp as index `[0]`, enabled by default in `config/ekf_publisher.yaml`).

#### 1. Datalogger Layout (`/robot/datalogger_gt` and `/robot/datalogger_noisy`)
Published at 50 Hz. GPS-like parameters (indices `[0-3]`) are updated at 10 Hz and held constant between ticks, mimicking real GPS latency.

| Index | Field | Description |
| :---: | :--- | :--- |
| `[0]` | **Speed Magnitude** (m/s) | Nonnegative scalar speed. |
| `[1]` | **Position X** (m) | Positive forward in spawn direction. |
| `[2]` | **Position Y** (m) | Lateral coordinate. |
| `[3]` | **Position Z** (m) | Height ($\approx 0.48\text{m}$ relative to ground). |
| `[4-6]` | **Acceleration X, Y, Z** (m/s²) | Local body accelerations. |
| `[7-9]` | **Roll, Pitch, Yaw Rates** (rad/s) | Angular body velocities. |

#### 2. MCU State Layout (`/robot/mcu_gt` and `/robot/mcu_noisy`)
Published at 50 Hz.

| Index | Field | Description |
| :---: | :--- | :--- |
| `[0]` | **Steering Angle** (rad) | Positive left, negative right. |
| `[1-4]` | **RPMs FL, FR, RL, RR** (RPM) | Individual wheel rotational speed indicators. |

#### 3. Noise and Bias Formulation (`config/ekf_publisher.yaml`)
* **GPS Speed/Position:** Injects Gaussian white noise ($\sigma_x, \sigma_y = 2.0\text{ m}$, $\sigma_z = 0.10\text{ m}$, $\sigma_{\text{speed}} = 0.05\text{ m/s}$) to model multipath and signal attenuation.
* **IMU Accel/Gyro Bias:** Accelerations ($a_x, a_y$) and yaw rate ($\omega_z$) are corrupted by white noise ($\sigma_a = 0.05\text{ m/s}^2, \sigma_g = 0.001\text{ rad/s}$) and dynamic bias random walks scaled by $\sqrt{\Delta t}$:
  $$b(k+1) = b(k) + w(k), \quad w(k) \sim \mathcal{N}(0, \sigma_{\text{rw}}^2 \Delta t)$$
* **MCU Wheel Speed Scales:** Wheel RPMs are scaled using static common + per-wheel offsets and a clamped discrete-time Ornstein-Uhlenbeck (AR(1)) dynamic scale factor driven by $|a_x|$ and $|\omega_z|$ (plus additive RPM white noise, $\sigma_{\text{rpm}} = 4.0\text{ RPM}$ in `ekf_publisher.yaml`):
  $$\text{scale}_i(k) = 1 + s_{\text{ws}} + s_{\text{static}_i} + s_{\text{dyn}_i}(k)$$
  $$s_{\text{dyn}_i}(k+1) = \text{clip}\!\left(\alpha\, s_{\text{dyn}_i}(k) + \mathcal{N}\!\left(0,\, \sigma_{\text{dyn}}^2(1 - \alpha^2)\right),\, -s_{\max},\, s_{\max}\right), \quad \alpha = e^{-\Delta t / \tau_s}$$

</details>

---

<details open>
<summary><strong><span id="7-cone-collision--field-of-view-simulation" style="font-size: 1.35em;">🎯 7. Cone Collision & Field-of-View Simulation</span></strong></summary>

<br/>

To allow autonomous planners to run without Gazebo physics buckling under complex cone-collision contact calculations, track cones in Gazebo are configured as **sensor collision geometry ("ghosts")**. Precise collision tracking and frustum perception are offloaded to `visible_cones.py`.

### 1. Oriented Bounding Box (OBB) Collision Mathematics
At 20 Hz, the node tracks if the vehicle hits any track cone using an Oriented Bounding Box (OBB) representation of the chassis.

```
          ▲ Local X (Forward)
          │
      ┌───┴───┐ ▲
      │   o   │ │ L (Length: 3.14m)
      │   ▲   │ │
      │   │   │ │
      ├───┼───┤ ▼
      │   │   │
      │   │   │
      └───┬───┘
          │   ◄───►
          │     W (Width: 1.61m)
          └───────► Local Y (Left)
```

The chassis has length $L$, width $W$, and an offset $x_{\text{offset}}$ from the vehicle origin (`base_link`). For each cone $C$ at global coordinates $(x_c, y_c)$, the relative distance vector is translated and rotated into the vehicle's heading frame ($\theta$):

$$\begin{bmatrix} dx_{\text{local}} \\ dy_{\text{local}} \end{bmatrix} = \begin{bmatrix} \cos\theta & \sin\theta \\ -\sin\theta & \cos\theta \end{bmatrix} \begin{bmatrix} x_c - x_{\text{car}} \\ y_c - y_{\text{car}} \end{bmatrix}$$

A collision is registered if the cone (approximated by radius $r_{\text{cone}}$) intersects the bounding box:

$$\left| dx_{\text{local}} - x_{\text{offset}} \right| \le \frac{L}{2} + r_{\text{cone}} \quad \land \quad \left| dy_{\text{local}} \right| \le \frac{W}{2} + r_{\text{cone}}$$

> [!NOTE]
> **Debounce Filter:** To prevent a single collision from double-counting, hit cones are added to an active overlap set. Re-hitting a cone is blocked until the car physically exits the cone's bounding box boundaries.

### 2. Camera Field-of-View (FOV) Emulation
At 5 Hz, the node simulates visual perception by filtering track cones within a rectangular frustum extending **30m forward** and **$\pm 3\text{m}$ laterally** from the vehicle origin (`base_link`). Cones inside this region are compiled and published on `visible_cones`.

</details>

---

<details open>
<summary><strong><span id="8-integration-testing-suite-test_simulationpy" style="font-size: 1.35em;">🧪 8. Integration Testing Suite (test_simulation.py)</span></strong></summary>

<br/>

The simulator includes a test suite that runs a full headless Gazebo instance and verifies performance across **14 distinct phases**:

| Phase | Test Name | Description | Target Topic |
| :---: | :--- | :--- | :--- |
| **Phase 1** | Lidar Connectivity | Checks density and pointcount | `/lidar/raw` |
| **Phase 2** | IMU Connectivity | Checks gravity vector presence | `/imu` |
| **Phase 3** | Camera Resolution | Verifies image format encodings & buffer dimensions | `/front_cam` |
| **Phase 4** | GPS Sat Fix | Verifies latitude, longitude, and altitude floats | `/gps/fix` |
| **Phase 5** | Ground Truth Odom | Ensures position and orientation floats are valid | `/model/bgr/odometry` |
| **Phase 6** | Full State Publisher | Checks state array formatting | `/robot/full_state` |
| **Phase 7** | Wheel Status | Checks wheel status array dimensions | `/robot/wheels_status` |
| **Phase 8** | Noisy State | Confirms Gaussian noise injection | `/robot/noisy_state` |
| **Phase 9** | Visible Cones | Confirms cone frustum publication | `/visible_cones` |
| **Phase 10** | Simulated Pedal | Verifies ECU/Pedal topic definitions | `vehicle/*` |
| **Phase 11** | EKF Publisher | Verifies `/robot/datalogger_noisy` (10 elements) and `/robot/mcu_noisy` (5 elements) array structure and NaN checks | `/robot/datalogger_noisy`, `/robot/mcu_noisy` |
| **Phase 12** | Stationary Sanity | Confirms vehicle is at rest before any driving commands — checks `vehicle/odom` velocity ≈ 0 and all wheel speeds ≈ 0 | `vehicle/odom`, `vehicle/wheel_speeds` |
| **Phase 13** | Publish Rate Validation | Measures topic publish frequencies over a 3-second window and asserts they fall within expected Hz ranges (50 Hz ± tolerance) | `vehicle/odom`, `/robot/full_state`, `/robot/datalogger_noisy` |
| **Phase 14** | Path & Collisions | Executes steering state machine on Skidpad world, verifies collision callbacks, collision count cap (< 15), `/collision/count` consistency, Ackermann steering angle geometry, and exports `output_result.png`. | Multiple |

### Steering State Machine in Phase 14

The Phase 14 integration test executes an automated vehicle driving sequence to test Ackermann dynamics, collision detection, reverse maneuvering, collision count cap enforcement, and Ackermann steering angle geometry verification:

```
[ START ]
    │
    ▼
┌─────────────────────────────────────────────────────────────────────────┐
│ 1. STATE_FORWARD                                                        │
│    Command: Speed = 8.0 m/s | Steering = 0.0 rad                        │
│    Action:  Drives straight forward until hitting an orange blocker cone.│
└────────────────────────────────────┬────────────────────────────────────┘
                                     │ Trigger: Cone Collision Event
                                     ▼
┌─────────────────────────────────────────────────────────────────────────┐
│ 2. STATE_STOP_1                                                         │
│    Command: Speed = 0.0 m/s | Steering = 0.0 rad                        │
│    Action:  Brakes and holds position for 1.0 second delay.              │
└────────────────────────────────────┬────────────────────────────────────┘
                                     │ Trigger: Timer > 1.0s
                                     ▼
┌─────────────────────────────────────────────────────────────────────────┐
│ 3. STATE_BACKWARD                                                       │
│    Command: Speed = -8.0 m/s | Steering = 0.0 rad                       │
│    Action:  Reverses in a straight line back towards start area.        │
└────────────────────────────────────┬────────────────────────────────────┘
                                     │ Trigger: Vehicle X Position < 1.1m
                                     ▼
┌─────────────────────────────────────────────────────────────────────────┐
│ 4. STATE_STOP_2                                                         │
│    Command: Speed = 0.0 m/s | Steering = 0.0 rad                        │
│    Action:  Brakes and holds position for 1.0 second delay.              │
└────────────────────────────────────┬────────────────────────────────────┘
                                     │ Trigger: Timer > 1.0s
                                     ▼
┌─────────────────────────────────────────────────────────────────────────┐
│ 5. STATE_CIRCLE                                                         │
│    Command: Speed = 8.0 m/s | Steering = -0.28 rad                      │
│    Action:  Enters continuous Skidpad circle for 32.0s without rollover.│
└────────────────────────────────────┬────────────────────────────────────┘
                                     │ Trigger: Timer > 32.0s
                                     ▼
[ TEST PASSED / END ]
```

#### State Transition Summary

| State Name | Speed Command | Steering Command | Transition Trigger | Verification Goal |
| :--- | :---: | :---: | :--- | :--- |
| `STATE_FORWARD` | `8.0 m/s` | `0.0 rad` | Vehicle collides with orange cone | Validates forward acceleration and collision callback |
| `STATE_STOP_1` | `0.0 m/s` | `0.0 rad` | 1.0s dwell timer expires | Validates braking and stationary state detection |
| `STATE_BACKWARD` | `-8.0 m/s` | `0.0 rad` | Vehicle $X < 1.1\text{m}$ | Validates reverse driving and odometry tracking |
| `STATE_STOP_2` | `0.0 m/s` | `0.0 rad` | 1.0s dwell timer expires | Validates post-reverse stabilization |
| `STATE_CIRCLE` | `8.0 m/s` | `-0.28 rad` | 32.0s lap timer expires | Validates cornering dynamics without vehicle rollover |

</details>

---

<details open>
<summary><strong><span id="9-developer-cheat-sheet" style="font-size: 1.35em;">💻 9. Developer Cheat Sheet</span></strong></summary>

<br/>

### Interactive Manager
The primary entrypoint for running the simulator:
```bash
make
```
or run directly: `./scripts/sim.sh`

This script handles cleanup, checks if a build is necessary based on git commit and source file modifications, and starts the simulation in headless or headed mode with either keyboard control or external control.

### Command Reference

| Command | Action Description |
| :--- | :--- |
| `make build` | Builds the workspace using `colcon build`. |
| `make clean` | Removes `build/`, `install/`, and `log/` build directories. |
| `make test` | Executes the full 14-phase integration test suite. |
| `make docker` | Launches the simulator inside Docker (CPU / integrated GPU compatible). |
| `make docker-nvidia` | Launches the simulator inside Docker with NVIDIA GPU passthrough. |
| `make display` | Previews the vehicle URDF links and joints in RViz 2. |
| `make kill` | Forcefully terminates all ROS 2, Gazebo, and RViz background daemons. |
| `./scripts/sim.sh --mode sim --world Map1Opt.world --headless` | Launches Gazebo directly with custom world and GUI flags. |

> [!WARNING]
> **LIFO Shutdown Order:** To prevent ROS daemon locks and shared memory (`/dev/shm`) leaks, always terminate nodes in reverse-launch order: close teleop controllers, then close vehicle controllers, and finally stop the Gazebo simulator process. Running scripts handles this automatically via traps.

</details>
