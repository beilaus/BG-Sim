SHELL := /bin/bash

.PHONY: all clean build gz reset_position docker test display kill

# Run the interactive simulation launch manager
all:
	./scripts/main-launch.sh

# Run the interactive simulation launch manager inside Docker
docker:
	-@docker rm -f bgr_simulator 2>/dev/null || true
	docker compose up --build

clean:
	rm -rf build/ install/ log/

build: 
	colcon build

gz:
	ROS_DOMAIN_ID=0 source install/setup.bash && ros2 launch bgr_description gazebo.launch.py world_name:=${WORLD:-Map1Opt.world} headless:=${HEADLESS:-false}

# Reset car position (!! Requires simulation docker containers to be running !!)
reset_position:
	source install/setup.bash && ros2 service call /reset_car std_srvs/srv/Trigger {}

test:
	rm -rf build/ install/ log/
	colcon build
	source install/setup.bash && \
	export LOW_SENSOR_RATES=true && \
	colcon test --packages-select bgr_description --event-handlers console_direct+ && \
	colcon test-result --all --verbose

# View the robot model/URDF in RViz
display:
	source install/setup.bash && ros2 launch bgr_description display.launch.py

# Force kill all background simulator processes and release GPU/shm resources
kill:
	@echo "Sweeping background ROS 2, Gazebo, and RViz processes..."
	-@killall -9 ros2-daemon gz ruby rviz2 parameter_bridge 2>/dev/null || true
	-@killall -9 gz-sim-server gz-sim-gui ign-gazebo-server ign-gazebo-gui 2>/dev/null || true
	-@killall -9 robot_state_publisher static_transform_publisher ros2_control_node 2>/dev/null || true
	-@pkill -9 -f "bgr_description/launch" 2>/dev/null || true
	-@pkill -9 -f "bgr_controller/launch" 2>/dev/null || true
	-@pkill -9 -f "controller_manager/spawner" 2>/dev/null || true
	-@pkill -9 -f "car_dashboard.py" 2>/dev/null || true
	-@pkill -9 -f "keyboard_teleop" 2>/dev/null || true
	-@rm -rf ~/.ignition/ ~/.gz/ /tmp/ignition_* /tmp/gz_* /tmp/gazebo_* /dev/shm/rtps* /dev/shm/fastdds* 2>/dev/null || true
	@echo "Nuclear sweep complete."



