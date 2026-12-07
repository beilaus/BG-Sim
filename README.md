# 🏎️ BGRacing Driverless Simulator (ROS 2 Jazzy)

![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-blue?logo=ros&logoColor=white)
![Gazebo Sim](https://img.shields.io/badge/Simulator-Gazebo_Sim-orange?logo=gazebo&logoColor=white)
![License](https://img.shields.io/badge/License-MIT-green)

A high-fidelity simulation environment for the **BGRacing Formula Student Team**.
Built on **ROS 2 Jazzy** and **Gazebo Sim (GZ)**, utilizing `ros2_control` for accurate vehicle dynamics and Ackermann steering.

> [!TIP]
> **Looking for a Deep Dive?**
> For a detailed look at the internal node connections, mathematical formulas (Ackermann steering and OBB collisions), and launch gating loop architecture, see the [Simulator Architecture & Developer Guide](doc/simulator_guide.md).

---

## 📸 Gallery & Demos

### Simulation Environment
![Simulation View](doc/Car1New.png)

### LiDAR Simulation
![LiDAR View](doc/LidarNew.png)

### Foxglove Studio Integration & Driving Demo
![Foxglove Interface](doc/foxglove_img.png)

https://github.com/user-attachments/assets/d303405b-bfd3-4995-a926-88c22546f410

---

## 🚀 Features

* **Custom Ackermann Steering:** Realistic geometry with independent left/right front steering joints.
* **ROS 2 Control Integration:** Velocity and Position controllers for precise wheel command.
* **Interactive Tools:**
    * **Foxglove Studio / RViz:** Native support for real-time visualization of paths, metrics, and sensor data.
* **Sensor Simulation:** Simulated 3D LiDAR, Odometry, IMU, GPS, and RGB Camera (via Gazebo plugins).

---

## 🛠️ Installation & Prerequisites

### 1. System Requirements
* **OS:** Ubuntu 24.04 LTS (Noble Numbat)
* **ROS 2:** [ROS 2 Jazzy Jalisco (`ros-jazzy-desktop`)](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) installed

### 2. Clone the Repository
Clone directly into your workspace root *(the repository already contains `src/`, `makefile`, and `scripts/`)*:

```bash
git clone https://github.com/BGU-Racing/Simulator.git ~/bgr-sim
cd ~/bgr-sim
```

### 3. Install Dependencies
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

### 4. Build the Workspace
```bash
source /opt/ros/jazzy/setup.bash
sudo rosdep init 2>/dev/null || true
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build
```

Once built, run `make` to launch the simulator!

---

## 🏁 How to Run

### The Quick Way (Interactive Manager)
We provide an interactive bash script to launch everything for you (Gazebo, Controllers, and Teleop nodes):
```bash
make
```
or run directly: `./scripts/sim.sh`
This will prompt you for the track, headless mode, and control scheme without needing to open multiple terminals!

### 📊 Visualization & Debugging
**RViz:** To view the robot model visually with joints:
```bash
make display
```
**Foxglove Studio:** To view real-time telemetry, cone detections, and ROS 2 topics:
1. Open Foxglove Studio on your computer.
2. Open a new connection ➔ **Foxglove WebSocket**.
3. Connect to `ws://localhost:8765`.
4. Import your layout file to see the pre-configured dashboards.

*(Foxglove bridge is normally launched from BGROS; to run it standalone, install `ros-jazzy-foxglove-bridge` and run `source install/setup.bash && ros2 run foxglove_bridge foxglove_bridge`.)*

### Make Commands Cheat Sheet
* `make build`  : Builds the colcon workspace.
* `make clean`  : Cleans `build/`, `install/`, and `log/` directories.
* `make test`   : Runs the full integration test suite.
* `make display`: Previews the vehicle URDF links and joints in RViz 2.
* `make kill`   : Forcefully terminates all ROS 2, Gazebo, and RViz background processes.
* `make docker` : Launches the simulation inside Docker (CPU / integrated GPU compatible).
* `make docker-nvidia` : Launches the simulation inside Docker with NVIDIA GPU acceleration.

---

<details>
<summary><b>Advanced: Manual Terminal Launch</b></summary>

If you want to launch components manually (e.g., using **Tmux** or separate terminals), always run `source install/setup.bash` in each new terminal.

**Step 1: Launch Gazebo**
```bash
ros2 launch bgr_description gazebo.launch.py world_name:=Map1Opt.world headless:=False
```
*(Available worlds: AccelerationOpt.world, SkidpadOpt.world, TrainingMapOpt.world, Map1Opt.world, Map2Opt.world, Map3Opt.world, MapTestday1Opt.world, MapTestday2Opt.world, MapTestday3Opt.world)*

You should see output confirming `joint_state_broadcaster`, `forward_velocity_controller`, and `forward_position_controller` are active.

### Step 2: Drive the Car (Keyboard Teleop)
To drive the car using your keyboard, run the teleoperation script in order:
Keyboard setup launcher:
Open a new terminal and enter:
```bash
source install/setup.bash && ros2 launch bgr_controller keyboard_teleop.launch.py
```
Keyboard activation:
Open a new terminal and enter:
```bash
source install/setup.bash && ros2 run bgr_controller keyboard_teleop.py
```

**Controls:**
- Use **w / a / s / d** to control the car
- **q** to reset steering to `0`
- **x** to brake/stop
- **Ctrl+C** to quit the teleop node
- Ensure the terminal running the script has focus for keyboard input to work

</details>

---

## 🔧 Troubleshooting

* **Robot Not Moving?** Ensure the `ros2_control` controllers are active (`joint_state_broadcaster`, `forward_velocity_controller`, `forward_position_controller`). Check status with `ros2 control list_controllers`. Controllers are spawned automatically by `gazebo.launch.py` (Stage 4), `make`, and `./scripts/sim.sh`.
* **Missing Models or Textures?** The launch pipeline automatically sets `GZ_SIM_RESOURCE_PATH`. If running custom scripts outside the workspace, verify package paths: `source install/setup.bash`.
* **Gazebo Performance / VM Latency?** Ensure "Accelerate 3D Graphics" is enabled in your VM settings, or run in headless mode: `./scripts/sim.sh --mode sim --headless` / set `export LIBGL_ALWAYS_SOFTWARE=1`.

> [!TIP]
> **Graceful Shutdown:** Stopping the launcher (`./scripts/sim.sh` or `make`) with `Ctrl+C` automatically terminates all background controllers, ROS 2 bridges, and Gazebo processes in reverse-launch order. If processes hang, run `make kill` (or `./scripts/sim.sh --kill`) to force clean leftover daemons.

---

#  🏎️ Docker Setup

This package contains the Gazebo harmonic simulation environment for the BGRacing car. It includes the URDF/Xacro robot descriptions, Gazebo worlds, custom dashboards, and the ROS 2 bridge configurations necessary to expose simulated hardware to the rest of the autonomy stack.

## Overview

The simulator runs inside its own Docker container and is built on **ROS 2 Jazzy**. It relies on `ros_gz` packages to bridge Gazebo topics into standard ROS 2 messages (e.g., `sensor_msgs/PointCloud2`, `nav_msgs/Odometry`, `sensor_msgs/JointState`).

It exposes all ROS 2 topics over the host network for **RViz** and external stacks (such as **BGROS** with Foxglove Studio).

---

## 🛠️ Prerequisites & Setup

Before running the simulator, you must install Docker and configure your host machine's display server to allow GUI applications to run from the container. 

Follow the complete setup track below for your operating system.

---

### 🐧 Linux Setup

**Part 1 — Install Docker Engine:**

On Linux, you install the Docker Engine directly.

> [!NOTE]
> These instructions are for **Ubuntu/Debian-based** distributions. For other distros, refer to the [official Docker docs](https://docs.docker.com/engine/install/).

1. Remove any old/conflicting Docker packages:
   ```bash
   sudo apt-get remove docker docker-engine docker.io containerd runc
   ```
2. Set up the Docker apt repository and install the Engine:
   ```bash
   sudo apt-get update
   sudo apt-get install -y ca-certificates curl gnupg
   sudo install -m 0755 -d /etc/apt/keyrings
   curl -fsSL https://download.docker.com/linux/ubuntu/gpg | sudo gpg --dearmor -o /etc/apt/keyrings/docker.gpg
   sudo chmod a+r /etc/apt/keyrings/docker.gpg
   
   echo \
     "deb [arch="$(dpkg --print-architecture)" signed-by=/etc/apt/keyrings/docker.gpg] https://download.docker.com/linux/ubuntu \
     "$(. /etc/os-release && echo "$VERSION_CODENAME")" stable" | \
     sudo tee /etc/apt/sources.list.d/docker.list > /dev/null
   
   sudo apt-get update
   sudo apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
   ```
3. Run Docker without `sudo` (Post-install):
   ```bash
   sudo usermod -aG docker $USER
   ```
   **Log out and log back in** for this change to take effect.
4. Enable Docker to start on boot:
   ```bash
   sudo systemctl enable docker
   sudo systemctl start docker
   ```

**Part 2 — Configure the Display (xhost):**

Since the simulator relies heavily on GUI applications, ensure your host machine is configured to render Docker displays. Run the following command in your host terminal:

> [!CAUTION]
> **Security Warning:** Running `xhost +local:root` in Linux weakens the security of your display server. It is recommended to only use these settings on trusted private networks.

```bash
xhost +local:root
```

---

### 🪟 Windows Setup

**Part 1 — Install Docker Desktop:**

Docker Desktop is the easiest way to run Docker on Windows. It bundles the Docker Engine, Docker CLI, and a GUI dashboard.

> [!IMPORTANT]
> Docker Desktop on Windows uses **WSL 2** (Windows Subsystem for Linux 2) as its backend. Make sure WSL 2 is enabled before installing. Open PowerShell as Administrator and run `wsl --install`, then restart your PC.

1. Go to [https://www.docker.com/products/docker-desktop](https://www.docker.com/products/docker-desktop) and download the **Docker Desktop for Windows** installer.
2. Run the installer and ensure **"Use WSL 2 instead of Hyper-V"** is selected.
3. Launch Docker Desktop from the Start Menu. Wait for the engine to initialize.

**Part 2 — Configure the Display (VcXsrv):**

Since the simulator relies heavily on GUI applications, ensure your host machine is configured to render Docker displays:

> [!CAUTION]
> **Security Warning:** Proceeding with "Disable access control" in VcXsrv weakens the security of your display server. It is recommended to only use these settings on trusted private networks.

1. Download and install [VcXsrv](https://sourceforge.net/projects/vcxsrv/).
2. Open **XLaunch** from your Start Menu to configure the server:
   - **Display Settings:** Select **"Multiple windows"** and leave the Display number as `-1` (default). Click Next.
   - **Client Startup:** Select **"Start no client"**. Click Next.
   - **Extra Settings:** Ensure **"Clipboard"** is checked. **CRITICAL:** You must check the **"Disable access control"** box so Docker can communicate with it. Click Next.
   - Click **Finish**. (You should see an 'X' icon appear in your Windows system tray).

> [!NOTE]
> Ensure that both **Docker Desktop** and **VcXsrv** (with access control disabled) are open and running in the background before proceeding to launch the simulator.

---

## 🏎️ Running the Simulator in Docker

You can run the simulator inside Docker using `make docker` or `docker compose`. The container automatically invokes `scripts/sim.sh --docker` to build (if needed) and source the workspace.

### Recommended Shortcut

```bash
make docker
# Or with NVIDIA GPU acceleration (requires NVIDIA Container Toolkit):
make docker-nvidia
```
*(Run `xhost +local:root` on your Linux host first if launching with Gazebo GUI).*

### Direct `docker compose` Configurations

You can customize the container execution using environment variable overrides (`HEADLESS`, `WORLD`, `MODE`):

#### 1. Headed Mode with Gazebo GUI (Default)
```bash
docker compose up --build
```

#### 2. Headless Mode (Resource-Optimized for VMs / CI)
Runs physics and ROS 2 topics headlessly without the Gazebo GUI:
```bash
HEADLESS=True docker compose up --build
```

#### 3. Custom World Selection
Specify any world file from `src/bgr_description/worlds/`:
```bash
WORLD=SkidpadOpt.world docker compose up --build
```
*(Available worlds: `Map1Opt.world`, `Map2Opt.world`, `Map3Opt.world`, `SkidpadOpt.world`, `AccelerationOpt.world`, `TrainingMapOpt.world`, `MapTestday1Opt.world`, `MapTestday2Opt.world`, `MapTestday3Opt.world`)*

#### 4. Keyboard Teleop Mode Inside Docker
Launch interactive keyboard controls directly inside the container:
```bash
MODE=keyboard HEADLESS=False docker compose up --build
```

> [!TIP]
> After the initial build completes, you can omit `--build` from subsequent runs to launch faster.

> [!WARNING]
> **Windows/Git Users (Line Endings Bug):** 
> If you edit Python/Bash files on Windows, your editor might save them with Windows line endings (`CRLF`). When ROS 2 tries to run these scripts inside the Linux container, you will get a fatal crash like `python3\r: No such file or directory`. 
> 
> **Fix**: Ensure your code editor (e.g. VS Code) is set to save files as **`LF`** (Linux format), not `CRLF`.

---

### 🔄 Workspace Rebuilding Inside Docker

If you edit source files while the container is running, rebuild the workspace without restarting Docker:
```bash
docker exec -it bgr_simulator bash -c "cd /ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build"
```

### 🖥️ Interactive Shell Inside Container
To inspect ROS 2 topics (`ros2 topic list`) or call services inside the running container:
```bash
docker exec -it bgr_simulator bash
source /opt/ros/jazzy/setup.bash
source /ros2_ws/install/setup.bash
```

---

## 🎮 Manual Control (Teleop)

You can manually drive the car around the track to test sensors and vehicle dynamics.

### Interactive Launcher (Recommended)
Simply run the interactive launch manager:
```bash
make
```
or run directly: `./scripts/sim.sh`
Follow the on-screen prompts to select your preferred world, GUI settings, and driving controls (Keyboard or External).

### Direct CLI Flags

* **Keyboard Driving Mode:**
  ```bash
  ./scripts/sim.sh --mode keyboard
  ```
  *(Keep your terminal focused to send `w, a, s, d, x, q` driving commands).*

* **External Autonomy Mode (Simulation Only):**
  ```bash
  ./scripts/sim.sh --mode sim
  ```
  *(Launches Gazebo and ROS 2 controllers without teleop, keeping standard topics open for external planners. Pass `--world <file>` and `--headless` to customize, or `--help` for all options).*

---

## 📡 Topics & Services Exposed

### Key Telemetry & Sensor Topics

* **`/lidar/raw`** (`sensor_msgs/PointCloud2`): Pointcloud data from the 3D LiDAR.
  * View metadata without flooding terminal output: `ros2 topic echo /lidar/raw --no-arr`
* **`/imu`** (`sensor_msgs/Imu`): Linear acceleration and angular velocity streams.
* **`/gps/fix`** (`sensor_msgs/NavSatFix`): Satellite geolocation coordinates.
* **`/front_cam`** (`sensor_msgs/Image`): Forward RGB camera image stream.
* **`/visible_cones`** (`bgr_description/ConeArray`): Cones detected within the 30m forward field-of-view frustum.
* **`/collided_cones`** (`bgr_description/ConeArray`): Cumulative hit cones (checked at 20 Hz, published on each new hit).
* **`vehicle/*`** (`vehicle/status`, `vehicle/odom`, `vehicle/wheel_speeds`, `vehicle/gps/fix`, `vehicle/steering_angle`): Standardized Formula Student vehicle telemetry.

### Services Exposed

* **Getting Track / Cone Poses (`/get_track`):**
  Retrieve ground-truth cone coordinates for any track:
  ```bash
  ros2 service call /get_track bgr_description/srv/GetTrack "{track_name: 'SkidpadOpt.world'}"
  ```

---

## 🔧 Troubleshooting & FAQ

* **Robot Not Moving?** Ensure controllers are fully active (`joint_state_broadcaster`, `forward_velocity_controller`, `forward_position_controller`). Check status with: `ros2 control list_controllers`.
* **Gazebo Performance / VM Latency?** Run the simulator in headless mode: `./scripts/sim.sh --mode sim --headless` or export `export LIBGL_ALWAYS_SOFTWARE=1`.
* **Leftover Background Processes?** If a run is interrupted unexpectedly, clean up background daemons with:
  ```bash
  make kill
  # or manually:
  killall -9 gz-sim-server gz-sim-gui ros2 rviz2 parameter_bridge 2>/dev/null || true
  ```
* **Detailed Architecture Manual:** For mathematical models, EKF noise specifications, and test suite details, see [doc/simulator_guide.md](doc/simulator_guide.md).

---

**Maintained by:** BGRacing Simulator Team
