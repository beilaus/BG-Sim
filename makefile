SHELL := /bin/bash

.PHONY: all clean build gz reset_position docker test display kill

# Run the interactive simulation launch manager
all:
	./scripts/sim.sh --interactive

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
	./scripts/sim.sh --kill



