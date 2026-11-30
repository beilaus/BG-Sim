FROM osrf/ros:jazzy-desktop

# Add NVIDIA GPU support for hardware acceleration
ENV NVIDIA_VISIBLE_DEVICES=all
ENV NVIDIA_DRIVER_CAPABILITIES=all
ENV ROS_DOMAIN_ID=0

# Install basic dependencies and tools
RUN apt-get update && apt-get install -y \
    python3-pip \
    python3-colcon-common-extensions \
    python3-matplotlib \
    git \
    dos2unix \
    && rm -rf /var/lib/apt/lists/*

# Install all simulation dependencies listed in the README
RUN apt-get update && apt-get install -y \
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
    ros-jazzy-tf-transformations \
    && rm -rf /var/lib/apt/lists/*

# Set working directory to the ROS workspace
WORKDIR /ros2_ws

# Copy only package manifests first so apt/rosdep stays cached across code changes
COPY src/bgr_description/package.xml /ros2_ws/src/bgr_simulator/src/bgr_description/package.xml
COPY src/bgr_controller/package.xml /ros2_ws/src/bgr_simulator/src/bgr_controller/package.xml
COPY src/fs_msgs/package.xml /ros2_ws/src/bgr_simulator/src/fs_msgs/package.xml

# Install and initialize rosdep (only re-runs when a package.xml changes)
RUN apt-get update \
    && (rosdep init || true) \
    && rosdep update \
    && rosdep install --from-paths src --ignore-src -y --rosdistro jazzy \
    && rm -rf /var/lib/apt/lists/*

# Copy the entire BGR_Simulator repository into the workspace src folder
COPY . /ros2_ws/src/bgr_simulator

# Convert all copied source and configuration files to Unix line endings
RUN find /ros2_ws/src/bgr_simulator -type f \( -name "*.py" -o -name "*.sh" -o -name "*.yaml" -o -name "*.yml" -o -name "*.xacro" -o -name "*.xml" -o -name "*.txt" -o -name "*.msg" -o -name "*.srv" -o -name "makefile" -o -name "Makefile" \) -exec dos2unix {} +

# Build the workspace
RUN /bin/bash -c "source /opt/ros/jazzy/setup.bash && colcon build"

# Set working directory back to the workspace root
WORKDIR /ros2_ws

# Run the unified launch manager in Docker mode
CMD ["bash", "-c", "cd src/bgr_simulator && ./scripts/sim.sh --docker"]
