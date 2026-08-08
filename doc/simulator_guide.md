# 🏎️ BGRacing Simulator Architecture & Developer Guide

This document provides a comprehensive technical overview of the BGRacing Formula Student Driverless Simulator, built on **ROS 2 Jazzy** and **Gazebo Sim Harmonic (GZ)**. It details the system architecture, control interfaces, sensor pipelines, noise simulation models, test infrastructure, and developer workflows.

---

## 1. System Architecture & Data Flow

The BGRacing simulation stack bridges physics and sensor streams from Gazebo Sim into the ROS 2 ecosystem, preparing standardized message types for planning, control, and state estimation nodes.

```mermaid
graph TD
    %% Gazebo Core and Plugins
    subgraph Gazebo_harmonic["Gazebo Sim (Harmonic)"]
        GZ_Phys["Vehicle Physics Engine"]
        GZ_Lidar["LiDAR Sensor Plugin"]
        GZ_IMU["IMU Sensor Plugin"]
        GZ_GPS["GPS Sensor Plugin"]
        GZ_Cam["Camera Sensor Plugin"]
        GZ_Odom["Odometry Publisher Plugin"]
    end

    %% ROS GZ Bridge
    subgraph GZ_Bridge["ros_gz_bridge (Parameter Bridge)"]
        B_Clock["/clock"]
        B_Odom["/model/bgr/odometry (Pose_V)"]
        B_Joint["/joint_states (Model)"]
        B_Lidar["/lidar/raw (PointCloudPacked)"]
        B_IMU["/imu (IMU)"]
        B_GPS["/gps/fix (NavSat)"]
        B_Cam["/front_cam (Image)"]
    end

    %% State and Sensor Processing Nodes
    subgraph BGR_Nodes["BGR Description Nodes"]
        Bridge_Node["sim_pedal_bridge.py<br>(ECU/Pedal Node Mimic)"]
        Noisy_Node["noisy_sensor_publisher.py<br>(GPS and IMU Noise Simulation)"]
        EKF_Node["ekf_publisher.py<br>(Datalogger and MCU Simulation)"]
        Cone_Srv["cone_service.py<br>(SDF World Cone Parser)"]
        Visible_Cones["visible_cones.py<br>(OBB Collision and FOV Frustum Node)"]
    end

    %% Controller Manager and Actuators
    subgraph Control_Stack["ros2_control"]
        Ctrl_Manager["Controller Manager (200Hz)"]
        V_Controller["forward_velocity_controller"]
        P_Controller["forward_position_controller"]
        Broadcaster["joint_state_broadcaster"]
    end

    %% External Interface / Teleop
    subgraph Teleop_Stack["Control Interfaces"]
        Key_Teleop["keyboard_teleop.py"]
        Joy_Teleop["joy_teleop Node (Gamepad)"]
        Joy_Bridge["joy_array_bridge.py"]
    end

    %% Data Connections - Gazebo to Bridge
    GZ_Phys -->|Clock| B_Clock
    GZ_Phys -->|Joints| B_Joint
    GZ_Odom -->|Ground Truth Pose/Twist| B_Odom
    GZ_Lidar -->|Laser Pointcloud| B_Lidar
    GZ_IMU -->|Raw Acceleration/Gyro| B_IMU
    GZ_GPS -->|Raw Sat Fix| B_GPS
    GZ_Cam -->|Image Stream| B_Cam

    %% Data Connections - Bridge to Nodes
    B_Joint -->|JointState| Bridge_Node
    B_GPS -->|NavSatFix| Bridge_Node
    B_Odom -->|Odometry| Bridge_Node
    B_Odom -->|Odometry| Noisy_Node
    B_Odom -->|Odometry| EKF_Node
    B_Joint -->|JointState| EKF_Node

    %% Teleop to Control Flow
    Key_Teleop -->|/wheel_speed and /steering_angle| Joy_Bridge
    Joy_Teleop -->|/wheel_speed and /steering_angle| Joy_Bridge
    Joy_Bridge -->|/forward_velocity_controller/commands| V_Controller
    Joy_Bridge -->|/forward_position_controller/commands| P_Controller

    %% Control Stack to Physics
    V_Controller -->|Wheel Velocity Commands| GZ_Phys
    P_Controller -->|Mimic Ackermann Steering Angle| GZ_Phys
    GZ_Phys -->|Joint Feedback| Broadcaster
    Broadcaster -->|/joint_states| B_Joint

    %% Output Topics - sim_pedal_bridge.py
    Bridge_Node -->|vehicle/status (20Hz)| Out_Status["vehicle/status"]
    Bridge_Node -->|vehicle/odom (50Hz)| Out_Odom["vehicle/odom"]
    Bridge_Node -->|vehicle/wheel_speeds (50Hz)| Out_Wheel["vehicle/wheel_speeds"]
    Bridge_Node -->|vehicle/gps/fix (50Hz)| Out_GPS["vehicle/gps/fix"]
    Bridge_Node -->|vehicle/steering_angle (50Hz)| Out_Steer["vehicle/steering_angle"]
    Bridge_Node -->|/robot/full_state (50Hz)| Out_FS["/robot/full_state"]
    Bridge_Node -->|/robot/wheels_status (50Hz)| Out_WS["/robot/wheels_status"]

    %% Output Topics - noisy_sensor_publisher.py
    Noisy_Node -->|/robot/noisy_state (50Hz)| Out_NoisyState["/robot/noisy_state"]

    %% Output Topics - ekf_publisher.py
    EKF_Node -->|/robot/datalogger_noisy (50Hz)| Out_DL["/robot/datalogger_noisy"]
    EKF_Node -->|/robot/mcu_noisy (50Hz)| Out_MCU["/robot/mcu_noisy"]

    %% Visible Cones and Collisions
    Out_FS -->|Vehicle Coordinate State| Visible_Cones
    Cone_Srv -->|/get_track service| Visible_Cones
    Visible_Cones -->|visible_cones (5Hz)| Out_VisCones["visible_cones"]
    Visible_Cones -->|collided_cones (20Hz)| Out_ColCones["collided_cones"]
    Visible_Cones -->|cone_collision (Event)| Out_Collision["cone_collision"]
    Visible_Cones -->|/collision/count (20Hz)| Out_ColCount["/collision/count"]
    Visible_Cones -->|/collision/markers (20Hz)| Out_ColMarkers["/collision/markers"]
```

---

## 2. Simulator Setup and Dependencies

To set up the simulator from scratch on a native host system, you must meet the system requirements and configure the ROS 2 Jazzy and Gazebo Sim environment.

### System Requirements
*   **Operating System:** Ubuntu 24.04 LTS (Noble Numbat)
*   **ROS 2 Distribution:** ROS 2 Jazzy Jalisco
*   **Gazebo Version:** Gazebo Sim Harmonic

### 1. Install Dependencies
Update your system package index and install the required ROS 2 Jazzy, `ros2_control`, and Gazebo integration dependencies:

```bash
sudo apt update
sudo apt install -y \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-xacro \
    ros-jazzy-ros-gz-* \
    ros-jazzy-*-ros2-control \
    ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-turtlesim \
    ros-jazzy-robot-localization \
    ros-jazzy-joy \
    ros-jazzy-joy-teleop \
    ros-jazzy-tf-transformations \
    ros-jazzy-foxglove-bridge
```

### 2. Clone the Repository
Create a dedicated workspace directory, initialize the source sub-folder, and clone the simulator repository:

```bash
mkdir -p ~/bgr-sim/src
cd ~/bgr-sim/src
git clone https://github.com/BGU-Racing/Simulator.git .
```

### 3. Install Package Dependencies and Build
Use `rosdep` to automatically resolve and install any missing package dependencies, then build the workspace using `colcon`:

```bash
cd ~/bgr-sim
rosdep install --from-paths src --ignore-src -r -y
colcon build
```
Once the build completes successfully, source the workspace to activate the BGRacing packages:
```bash
source install/setup.bash
```

---

## 3. Directory & Major Files Map

This section lists the key source and launch files that comprise the BGRacing simulation workspace, along with their roles.

### 📂 `bgr_description` Package (Robot Model, Sensor Nodes, & Worlds)
*   **`launch/gazebo.launch.py`**: Coordinates the 4-stage event-driven startup sequence, spawning the vehicle and starting processing nodes only when Gazebo is fully ready.
*   **`launch/display.launch.py`**: Runs a standalone `robot_state_publisher` and RViz 2 workspace to preview the vehicle's URDF links and mimic joint behaviors.
*   **`nodes/cone_service.py`**: Exposes the `/get_track` service. It parses the active world's XML elements to cache and serve cone positions and colors.
*   **`nodes/visible_cones.py`**: Runs Oriented Bounding Box (OBB) collision math at 20 Hz to register hit cone penalties, and streams visible cones within a 30m x 6m forward field-of-view (FOV) at 5 Hz.
*   **`nodes/sim_pedal_bridge.py`**: Acts as the simulator equivalent of the physical stm32 ECU node, translating joint/sensor states into standard `vehicle/*` and legacy `/robot/*` telemetry.
*   **`nodes/ekf_publisher.py`**: Publishes MCU and datalogger state arrays at 50 Hz, injecting white noise, random walk IMU biases, and wheel scale errors to emulate sensor realism.
*   **`nodes/noisy_sensor_publisher.py`**: Adds generic Gaussian white noise to ground-truth coordinates and publishes to the `/robot/noisy_state` debugging topic.
*   **`urdf/bgr.urdf.xacro`**: The core robot description defining joint limits, wheel placement, collision coordinates, inertial properties, and sensor mounts.
*   **`urdf/bgr_gazebo.xacro`**: Implements Gazebo Harmonic properties (colors, link friction) and binds sensor plugins (Lidar, IMU, GPS, camera) to the simulation.
*   **`urdf/bgr_ros2_control.xacro`**: Configures the `ros2_control` hardware transmission interface to accept velocity commands for the wheels and position commands for the front axles.
*   **`test/test_simulation.py`**: A comprehensive integration test suite running 11 validation phases using `launch_testing` and a state-machine driven vehicle track run.

### 📂 `bgr_controller` Package (Vehicle Command and Teleop)
*   **`launch/controller.launch.py`**: Spawns the Joint State Broadcaster and position/velocity command controllers sequentially to avoid controller manager race conditions.
*   **`launch/keyboard_teleop.launch.py`**: Starts the `joy_array_bridge` node in keyboard command mode.
*   **`launch/joystick_teleop.launch.py`**: Launches standard `joy` driver, `joy_teleop` axis map config, and the `joy_array_bridge` for gamepad driving.
*   **`bgr_controller/joy_array_bridge.py`**: Bridges scalar `/wheel_speed` and `/steering_angle` commands into Ackermann wheel angles and joint velocity arrays.
*   **`bgr_controller/keyboard_teleop.py`**: Captures terminal keyboard events and publishes raw scalar drive commands to `/wheel_speed` and `/steering_angle`.

### 📂 Root Project Scripts & Workflows
*   **`makefile`**: Declares developer shell shortcuts for build, test, docker, Gazebo loading, RViz model visualization, and resetting the car position.
*   **`main-launch.sh`**: The interactive launch manager that builds the workspace if changes are detected, queries user preferences, and invokes setup/control wrappers.
*   **`scripts/keyboard_launch.sh`**: Helper script that runs cleanup, boots Gazebo in the background, waits for controllers to activate, and runs keyboard teleop in the foreground.
*   **`scripts/sim_launch.sh`**: Helper script that launches Gazebo in the foreground without teleop, keeping ROS 2 topics available for external autonomy nodes.

---

## 4. Staged Event-Driven Startup Pipeline

Spawning a GUI simulator, loading track entities, bringing up multiple `ros2_control` spawn managers, and starting dependent logic nodes in parallel frequently results in startup race conditions (especially on slow systems or VMs). 

To solve this, `gazebo.launch.py` implements a **4-stage event-driven pipeline** based on **Readiness Verification Gates**:

```
[ Stage 1: Infrastructure ]
   - Start Gazebo Sim (server/GUI)
   - Bind ROS clock bridge (/clock)
             │
             ▼
      (Wait for /clock topic to publish > 0.1s) [GATE 1]
             │
             ▼
[ Stage 2: GUI Check ]
   - Poll Gazebo GUI rendering pipeline
   - Verify /gui/camera/pose exists (skipped if headless)
             │
             ▼
      (Wait for GUI initialization complete) [GATE 2]
             │
             ▼
[ Stage 3: Spawn Entity ]
   - Launch ROS 2 vehicle bridge
   - Spawn vehicle URDF model in Gazebo via retry-loop
             │
             ▼
      (Wait for /model/bgr/odometry to publish) [GATE 3]
             │
             ▼
[ Stage 4: Run Tooling & Controllers ]
   - Spawn controllers (spawner_joint_state_broadcaster)
   - Spawn velocity & position controllers sequentially
   - Start: EKF, noisy sensors, pedal bridge, collision & cone tracking
   - Lock Gazebo GUI camera tracking onto the vehicle ("follow")
```

---

## 5. Kinematic Model & Vehicle Control

Vehicle control is handled via `ros2_control`, which runs a high-frequency real-time update loop (200Hz) inside the simulator process.

### Ackermann Steering Geometry
The vehicle wheelbase and track properties configured in URDF/Xacro and used in controllers are:
*   **Wheelbase ($L$):** $1.55\text{ m}$
*   **Track Width ($W$):** $1.3092\text{ m}$
*   **Steering Limit ($\delta_{\text{max}}$):** $\pm 0.6\text{ rad}$ ($\approx 34.37^\circ$)

The steering commands sent to `forward_position_controller` must be mapped to front-left and front-right joints according to Ackermann steering geometry, preventing tire scrub:

$$\delta_{\text{left}} = \arctan\left(\frac{L}{\frac{L}{\tan(\delta_c)} - \frac{W}{2}}\right)$$

$$\delta_{\text{right}} = \arctan\left(\frac{L}{\frac{L}{\tan(\delta_c)} + \frac{W}{2}}\right)$$

Where $\delta_c$ represents the virtual center steering angle. This logic is handled by `joy_array_bridge.py` and the integration tests.

### Controller Configurations (`bgr_controllers.yaml`)
*   **`forward_velocity_controller`:** Exposes a `velocity` command interface writing directly to all four wheel joints (`Wheel_fl_joint`, `Wheel_fr_joint`, `Wheel_rl_joint`, `Wheel_rr_joint`).
*   **`forward_position_controller`:** Exposes a `position` command interface writing to the steering axis joints (`Steering_fl_joint`, `Steering_fr_joint`).
*   **`joint_state_broadcaster`:** Periodically publishes positions and velocities of all simulated links.

---

## 6. Sensor Pipeline & Realism Layer

To simulate realistic autonomous navigation, the simulator includes a physical realism layer that injects noise, bias, and rate limits onto pristine simulator coordinates.

### Sensor Catalog

| Topic | Message Type | Rate | Description |
| :--- | :--- | :--- | :--- |
| `/lidar/raw` | `sensor_msgs/msg/PointCloud2` | 10 Hz | Packed 3D pointcloud from the simulated lidar. |
| `/imu` | `sensor_msgs/msg/Imu` | 100 Hz | Raw IMU data from Gazebo IMU sensor plugin. |
| `/gps/fix` | `sensor_msgs/msg/NavSatFix` | 10 Hz | Pristine GPS satellite fix from Gazebo GPS sensor plugin. |
| `/front_cam` | `sensor_msgs/msg/Image` | 30 Hz | Forward RGB image stream. |

### Simulation Realism and EKF Node (`ekf_publisher.py`)
To feed the EKF (Extended Kalman Filter) autonomy pipeline, the simulator provides custom datalogger and MCU topics.

#### 1. Datalogger Layout (`/robot/datalogger_gt` and `/robot/datalogger_noisy`)
Published at 50 Hz. GPS-like parameters (indices `[0-3]`) are updated at 10 Hz and held constant between ticks, mimicking real GPS latency.
*   `[0]` **Speed Magnitude** (m/s) — Nonnegative scalar.
*   `[1]` **Position X** (m) — Positive forward in spawn direction.
*   `[2]` **Position Y** (m) — Lateral coordinate.
*   `[3]` **Position Z** (m) — Height (stands at $\approx 0.48\text{m}$ relative to ground).
*   `[4-6]` **Acceleration X, Y, Z** (m/s²) — Local body acceleration.
*   `[7-9]` **Roll, Pitch, Yaw Rates** (rad/s).

#### 2. MCU State Layout (`/robot/mcu_gt` and `/robot/mcu_noisy`)
Published at 50 Hz.
*   `[0]` **Steering Angle** (rad) — Positive left, negative right.
*   `[1-4]` **RPMs FL, FR, RL, RR** (RPM) — Wheel speed indicators.

#### 3. Noise and Bias Formulation
*   **GPS Speed/Position:** Injects Gaussian white noise ($\sigma_x, \sigma_y = 2.0\text{m}$, $\sigma_{\text{speed}} = 0.05\text{m/s}$) to model multipath and signal attenuation.
*   **IMU Accel/Gyro Bias:** Accelerations ($a_x, a_y$) and yaw rate ($\omega_z$) are corrupted by a combination of high-frequency white noise ($\sigma_a = 0.05\text{m/s}^2, \sigma_g = 0.001\text{rad/s}$) and dynamic bias random walks:
    $$b(k+1) = b(k) + w(k), \quad w(k) \sim \mathcal{N}(0, \sigma_{\text{rw}}^2)$$
*   **MCU Wheel Speed Scales:** Wheel RPMs are scaled using static offset factors (representing wheel diameter mismatch) and dynamic scale offsets representing weight transfer during acceleration ($a_x$) and cornering ($\omega_z$), passed through a low-pass filter:
    $$\text{scale}_i(k) = (1 + s_{\text{static}_i} + s_{\text{dyn}_i}(t))$$
    $$\dot{s}_{\text{dyn}_i} = -\frac{1}{\tau_s} s_{\text{dyn}_i} + g_{a} |a_x| + g_{\omega} |\omega_z|$$

---

## 7. Cone Collision & Field-of-View Simulation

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
          │     W (Width: 1.43m)
          └───────► Local Y (Left)
```

The chassis has length $L$, width $W$, and an offset $x_{\text{offset}}$ from the rear axle center. For each cone $C$ at global coordinates $(x_c, y_c)$, the relative distance vector is translated and rotated into the vehicle's heading frame ($\theta$):

$$\begin{bmatrix} dx_{\text{local}} \\ dy_{\text{local}} \end{bmatrix} = \begin{bmatrix} \cos\theta & \sin\theta \\ -\sin\theta & \cos\theta \end{bmatrix} \begin{bmatrix} x_c - x_{\text{car}} \\ y_c - y_{\text{car}} \end{bmatrix}$$

A collision is registered if the cone (approximated by radius $r_{\text{cone}}$) intersects the bounding box:

$$\left| dx_{\text{local}} - x_{\text{offset}} \right| \le \frac{L}{2} + r_{\text{cone}} \quad \land \quad \left| dy_{\text{local}} \right| \le \frac{W}{2} + r_{\text{cone}}$$

*   **Debounce Filter:** To prevent a single collision from double-counting, hit cones are added to an active overlap set. Re-hitting a cone is blocked until the car physically exits the cone's bounding box boundaries.

### 2. Camera Field-of-View (FOV) Emulation
At 5 Hz, the node simulates visual perception by filtering track cones within a rectangular frustum extending **30m forward** and **$\pm 3\text{m}$ laterally** from the vehicle front. Cones inside this region are compiled and published on `visible_cones`.

---

## 8. Integration Testing Suite (`test_simulation.py`)

The simulator includes a test suite that runs a full headless Gazebo instance and verifies performance across **11 distinct phases**:

```
├── Phase 1: Lidar Connectivity    --> Checks density & pointcount on /lidar/raw
├── Phase 2: IMU Connectivity      --> Checks gravity vector presence on /imu
├── Phase 3: Camera Resolution     --> Verifies image format encodings & buffer dimensions
├── Phase 4: GPS Sat Fix           --> Verifies latitude, longitude, and altitude floats
├── Phase 5: Ground Truth Odom     --> Ensures pos/orientation floats from Gazebo are valid
├── Phase 6: Full State Publisher  --> Checks legacy /robot/full_state format
├── Phase 7: Wheel Status          --> Checks legacy /robot/wheels_status array dimensions
├── Phase 8: Noisy State           --> Confirms noise injection on /robot/noisy_state
├── Phase 9: Visible Cones         --> Confirms cone frustum publication on /visible_cones
├── Phase 10: Simulated Pedal      --> Verifies ECU/Pedal topic definitions (vehicle/*)
└── Phase 11: Path & Collisions    --> Executes a multi-stage steering state machine on
                                       the Skidpad world, checks collision callbacks, and
                                       saves a trajectory plot named 'output_result.png'.
```

### Steering State Machine in Phase 11
```
[ STATE_FORWARD ]  --> Drives speed = 8.0 m/s, steer = 0.0 rad.
                         Transitions on hitting an orange blocker cone.
        │
        ▼
[ STATE_STOP_1 ]   --> Commands speed = 0.0 m/s. Delays 1.0s.
        │
        ▼
[ STATE_BACKWARD ] --> Reverses speed = -8.0 m/s, steer = 0.0 rad.
                         Transitions once X position < 1.1m.
        │
        ▼
[ STATE_STOP_2 ]   --> Commands speed = 0.0 m/s. Delays 1.0s.
        │
        ▼
[ STATE_CIRCLE ]   --> Enters Skidpad circle: speed = 8.0 m/s, steer = -0.28 rad.
                         Runs for 32.0s, verifying Ackermann cornering without rollover.
```

---

## 9. Developer Cheat Sheet

### Interactive Manager
The primary entrypoint for running the simulator:
```bash
make
# or run directly: ./main-launch.sh
```
This script handles cleanup, checks if a build is necessary based on git commit and source file modifications, and starts the simulation in headed or headless mode with either keyboard control or external control.

### Command Reference

*   **Build the workspace:**
    ```bash
    make build
    ```
*   **Clean build artifacts:**
    ```bash
    make clean
    ```
*   **Run the test suite:**
    ```bash
    make test
    ```
*   **Launch inside Docker:**
    ```bash
    make docker
    ```
*   **Reset vehicle position:**
    If the vehicle flips or exits the track, reset it to the starting gate:
    ```bash
    make reset_position
    ```
*   **Display model in RViz:**
    ```bash
    make display
    ```
*   **Launch Gazebo world directly (manual):**
    ```bash
    make gz WORLD:=Map1Opt.world HEADLESS:=false
    ```

> [!WARNING]
> **LIFO Shutdown Order:** To prevent ROS daemon locks and shared memory (`/dev/shm`) leaks, always terminate nodes in reverse-launch order: close teleop controllers, then close vehicle controllers, and finally stop the Gazebo simulator process. Running scripts handles this automatically via traps.
