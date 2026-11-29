#!/bin/bash

# ==============================================================================
# BGR Simulator Unified Launch Manager
# ==============================================================================
# Usage:
#   ./scripts/sim.sh                                    # Interactive menu (on TTY)
#   ./scripts/sim.sh --mode sim --world Map1Opt.world   # Non-interactive simulation
#   ./scripts/sim.sh --mode keyboard --headless         # Keyboard teleop (headless)
#   ./scripts/sim.sh --docker                           # Docker entrypoint (env vars)
#   ./scripts/sim.sh --kill                             # Force-stop leftover processes
#
# Environment Variables (used with --docker or as defaults):
#   MODE      sim | keyboard              (default: sim)
#   WORLD     <filename>.world            (default: Map1Opt.world)
#   HEADLESS  true | false                (default: false, or true with --docker)
# ==============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
WORLDS_DIR="$REPO_ROOT/src/bgr_description/worlds"

# Detect colcon workspace root: inside Docker the repo lives at /ros2_ws/src/bgr_simulator
if [ -f /.dockerenv ] && [ -d /ros2_ws/src ]; then
    WS_ROOT="/ros2_ws"
else
    WS_ROOT="$REPO_ROOT"
fi

# Preserve discovery range if explicitly set (e.g., SUBNET in docker-compose), else default to LOCALHOST
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
export GZ_IP="${GZ_IP:-127.0.0.1}"

usage() {
    cat <<EOF
Usage: $(basename "$0") [OPTIONS]

Options:
  -i, --interactive            Prompt interactively for mode, world, and GUI
  -m, --mode MODE              sim | keyboard (default: \${MODE:-sim})
  -w, --world FILE             World filename in src/bgr_description/worlds (default: \${WORLD:-Map1Opt.world})
      --headless               Run Gazebo server-only without GUI
      --headed                 Run Gazebo with GUI
      --docker                 Non-interactive Docker mode (reads MODE, WORLD, HEADLESS env vars)
      --no-build               Skip colcon build check
      --clean-build            Force a clean colcon rebuild (removes build/ install/ log/)
  -k, --kill                   Sweep leftover ROS 2 / Gazebo processes and exit
  -h, --help                   Show this help message
EOF
}

normalize_bool() {
    case "${1,,}" in
        true|1|yes) echo "true" ;;
        false|0|no|"") echo "false" ;;
        *)
            echo -e "\e[1;31mError: Invalid boolean value '$1' (expected true/false).\e[0m" >&2
            exit 1
            ;;
    esac
}

# Terminate leftover simulator processes and clear Gazebo/FastDDS temp state
nuclear_sweep() {
    if [ ! -f /.dockerenv ] && command -v docker &>/dev/null; then
        docker stop bgr_simulator 2>/dev/null || true
    fi
    ros2 daemon stop 2>/dev/null || true
    killall -9 ros2 ros2-daemon gz ruby rviz2 parameter_bridge 2>/dev/null || true
    killall -9 gz-sim-server gz-sim-gui ign-gazebo-server ign-gazebo-gui 2>/dev/null || true
    killall -9 robot_state_publisher static_transform_publisher ros2_control_node 2>/dev/null || true
    pkill -9 -f "bgr_description" 2>/dev/null || true
    pkill -9 -f "bgr_controller" 2>/dev/null || true
    pkill -9 -f "controller_manager/spawner" 2>/dev/null || true
    pkill -9 -f "keyboard_teleop" 2>/dev/null || true
    rm -rf ~/.ignition/ ~/.gz/ /tmp/ignition_* /tmp/gz_* /tmp/gazebo_* /dev/shm/rtps* /dev/shm/fastdds* 2>/dev/null || true
}

GAZEBO_PID=""
BRIDGE_PID=""

cleanup() {
    echo -e "\n\e[1;31mInitiating Graceful Shutdown...\e[0m"
    if [ -n "$GAZEBO_PID" ] && kill -0 "$GAZEBO_PID" 2>/dev/null; then
        echo "Sending stop signal to Gazebo..."
        kill -INT "$GAZEBO_PID" 2>/dev/null || true
    fi
    if [ -n "$BRIDGE_PID" ] && kill -0 "$BRIDGE_PID" 2>/dev/null; then
        echo "Sending stop signal to Teleop Bridge..."
        kill -INT "$BRIDGE_PID" 2>/dev/null || true
    fi
    echo "Waiting for ROS 2 nodes to finish shutting down..."
    sleep 3
    echo "Running final process sweep..."
    nuclear_sweep
    echo -e "\e[1;36mGraceful shutdown complete.\e[0m"
}

check_and_build_workspace() {
    local force_clean="$1"
    local need_build=false
    local clean_build="$force_clean"

    if [ "$clean_build" = "true" ]; then
        need_build=true
    elif [ ! -f "$WS_ROOT/install/setup.bash" ]; then
        need_build=true
        clean_build=true
    elif [ -d "$REPO_ROOT/.git" ] && command -v git &>/dev/null; then
        local current_commit last_commit
        current_commit=$(git -C "$REPO_ROOT" rev-parse HEAD 2>/dev/null || true)
        if [ -f "$WS_ROOT/install/.last_built_commit" ]; then
            last_commit=$(cat "$WS_ROOT/install/.last_built_commit" 2>/dev/null || true)
            if [ -n "$current_commit" ] && [ "$current_commit" != "$last_commit" ]; then
                echo -e "\e[1;33mGit commit mismatch detected (switched branch/commit). Clean build required.\e[0m"
                need_build=true
                clean_build=true
            fi
        fi
    fi

    if [ "$need_build" = "false" ] && [ -d "$REPO_ROOT/src" ]; then
        if [ -n "$(find "$REPO_ROOT/src" -type f -newer "$WS_ROOT/install/setup.bash" -print -quit 2>/dev/null)" ]; then
            echo -e "\e[1;33mSource code modification detected. Incremental build required.\e[0m"
            need_build=true
        fi
    fi

    if [ "$need_build" = "true" ]; then
        echo -e "\e[1;33mBuilding workspace in $WS_ROOT...\e[0m"
        if [ "$clean_build" = "true" ]; then
            echo "Performing clean build..."
            rm -rf "$WS_ROOT/build" "$WS_ROOT/install" "$WS_ROOT/log"
        else
            echo "Performing incremental build..."
        fi
        unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
        # shellcheck disable=SC1091
        source /opt/ros/jazzy/setup.bash
        (cd "$WS_ROOT" && colcon build) || {
            echo -e "\e[1;31mError: Workspace build failed!\e[0m" >&2
            exit 1
        }
        if [ -d "$REPO_ROOT/.git" ] && command -v git &>/dev/null; then
            git -C "$REPO_ROOT" rev-parse HEAD > "$WS_ROOT/install/.last_built_commit" 2>/dev/null || true
        fi
    else
        echo -e "\e[1;32mWorkspace is up to date. Skipping build.\e[0m"
    fi
}

wait_for_controllers() {
    echo -e "\e[1;32mWaiting for controllers to activate...\e[0m"
    while true; do
        if ! kill -0 "$GAZEBO_PID" 2>/dev/null; then
            echo -e "\e[1;31mError: Gazebo failed to start. Check /tmp/gazebo.log.\e[0m" >&2
            exit 1
        fi
        local controllers
        controllers="$(ros2 control list_controllers 2>/dev/null || true)"
        if grep -q 'forward_velocity_controller.*active' <<< "$controllers" && \
           grep -q 'forward_position_controller.*active' <<< "$controllers"; then
            break
        fi
        sleep 1
    done
    echo -e "\e[1;32mControllers active!\e[0m"
}

interactive_prompt() {
    echo -e "\e[1;36m====================================================\e[0m"
    echo -e "\e[1;36m           BGR Simulation Launch Manager            \e[0m"
    echo -e "\e[1;36m====================================================\e[0m"
    echo -e "\e[1;32mSelect Simulation Mode:\e[0m"
    echo "  1) Keyboard Teleoperation (Manual Control)"
    echo "  2) Simulation Only (External Controller Required)"
    echo

    read -rp "Choose mode (1-2): " mode_choice
    echo
    case "$mode_choice" in
        1) SELECTED_MODE="keyboard" ;;
        2) SELECTED_MODE="sim" ;;
        *)
            echo -e "\e[1;31mInvalid mode selection. Exiting.\e[0m" >&2
            exit 1
            ;;
    esac

    if [ ! -d "$WORLDS_DIR" ]; then
        echo -e "\e[1;31mError: Worlds directory '$WORLDS_DIR' not found!\e[0m" >&2
        exit 1
    fi

    mapfile -t WORLDS < <(find "$WORLDS_DIR" -maxdepth 1 -name "*Opt*.world" -printf "%f\n" | sort)
    if [ ${#WORLDS[@]} -eq 0 ]; then
        echo -e "\e[1;31mError: No optimized (*Opt*.world) files found in '$WORLDS_DIR'!\e[0m" >&2
        exit 1
    fi

    echo -e "\e[1;32mSelect World Map:\e[0m"
    for i in "${!WORLDS[@]}"; do
        printf "  %2d) %s\n" $((i + 1)) "${WORLDS[i]}"
    done
    echo

    read -rp "Enter choice (1-${#WORLDS[@]}): " world_choice
    echo
    if [[ ! "$world_choice" =~ ^[0-9]+$ ]] || [ "$world_choice" -lt 1 ] || [ "$world_choice" -gt "${#WORLDS[@]}" ]; then
        echo -e "\e[1;31mInvalid map selection. Exiting.\e[0m" >&2
        exit 1
    fi
    SELECTED_WORLD="${WORLDS[$((world_choice - 1))]}"

    echo -e "\e[1;32mSelect Gazebo GUI Mode:\e[0m"
    echo "  1) Headed (Show Gazebo GUI)"
    echo "  2) Headless (Run physics only)"
    echo

    read -rp "Choose GUI option (1-2): " gui_choice
    echo
    case "$gui_choice" in
        1) SELECTED_HEADLESS="false" ;;
        2) SELECTED_HEADLESS="true" ;;
        *)
            echo -e "\e[1;31mInvalid selection. Defaulting to Headed.\e[0m"
            SELECTED_HEADLESS="false"
            ;;
    esac
}

# --- Parse arguments ---
INTERACTIVE=false
DOCKER_MODE=false
SKIP_BUILD=false
FORCE_CLEAN_BUILD=false
ARG_COUNT=$#

SELECTED_MODE=""
SELECTED_WORLD=""
SELECTED_HEADLESS=""

while [ $# -gt 0 ]; do
    case "$1" in
        -i|--interactive) INTERACTIVE=true; shift ;;
        --docker) DOCKER_MODE=true; shift ;;
        -m|--mode)
            [ $# -ge 2 ] || { echo -e "\e[1;31mError: Option '$1' requires an argument.\e[0m" >&2; exit 1; }
            SELECTED_MODE="$2"; shift 2
            ;;
        -w|--world)
            [ $# -ge 2 ] || { echo -e "\e[1;31mError: Option '$1' requires an argument.\e[0m" >&2; exit 1; }
            SELECTED_WORLD="$2"; shift 2
            ;;
        --headless) SELECTED_HEADLESS="true"; shift ;;
        --headed) SELECTED_HEADLESS="false"; shift ;;
        --no-build) SKIP_BUILD=true; shift ;;
        --clean-build) FORCE_CLEAN_BUILD=true; shift ;;
        -k|--kill)
            echo "Sweeping background ROS 2, Gazebo, and RViz processes..."
            nuclear_sweep
            echo "Nuclear sweep complete."
            exit 0
            ;;
        -h|--help) usage; exit 0 ;;
        *)
            echo -e "\e[1;31mUnknown option: $1\e[0m" >&2
            usage >&2
            exit 1
            ;;
    esac
done

# Default to interactive menu when run with no flags/env overrides on a TTY
if [ "$INTERACTIVE" = "false" ] && [ "$DOCKER_MODE" = "false" ] && [ "$ARG_COUNT" -eq 0 ] \
   && [ -z "${MODE:-}" ] && [ -z "${WORLD:-}" ] && [ -z "${HEADLESS:-}" ] && [ -t 0 ]; then
    INTERACTIVE=true
fi

if [ "$INTERACTIVE" = "true" ]; then
    interactive_prompt
else
    SELECTED_MODE="${SELECTED_MODE:-${MODE:-sim}}"
    SELECTED_WORLD="${SELECTED_WORLD:-${WORLD:-Map1Opt.world}}"
    if [ -z "$SELECTED_HEADLESS" ]; then
        if [ -n "${HEADLESS:-}" ]; then
            SELECTED_HEADLESS="$(normalize_bool "$HEADLESS")" || exit 1
        elif [ "$DOCKER_MODE" = "true" ]; then
            SELECTED_HEADLESS="true"
        else
            SELECTED_HEADLESS="false"
        fi
    else
        SELECTED_HEADLESS="$(normalize_bool "$SELECTED_HEADLESS")" || exit 1
    fi
fi

# Validate mode
case "$SELECTED_MODE" in
    sim|keyboard) ;;
    *)
        echo -e "\e[1;31mError: Invalid mode '$SELECTED_MODE'. Allowed: sim, keyboard.\e[0m" >&2
        exit 1
        ;;
esac

# Validate world file
if [ ! -f "$WORLDS_DIR/$SELECTED_WORLD" ] && [ ! -f "$SELECTED_WORLD" ]; then
    echo -e "\e[1;31mError: World file '$SELECTED_WORLD' not found in $WORLDS_DIR!\e[0m" >&2
    exit 1
fi

# Build workspace if needed
if [ "$SKIP_BUILD" = "false" ]; then
    check_and_build_workspace "$FORCE_CLEAN_BUILD"
fi

# Verify install/setup.bash exists
if [ ! -f "$WS_ROOT/install/setup.bash" ]; then
    echo -e "\e[1;31mError: $WS_ROOT/install/setup.bash not found! Run colcon build first.\e[0m" >&2
    exit 1
fi

# Bind cleanup trap now that we are about to launch
trap cleanup EXIT

echo -e "\e[1;36m[1/2] Running Nuclear Cleanup...\e[0m"
nuclear_sweep
echo -e "\e[1;36mCleanup complete.\e[0m"
sleep 1

# Source ROS 2 and workspace
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "$WS_ROOT/install/setup.bash"

echo -e "\e[1;32m[2/2] Launching $SELECTED_MODE mode on map '$SELECTED_WORLD' (headless: $SELECTED_HEADLESS)...\e[0m"

case "$SELECTED_MODE" in
    sim)
        echo -e "\e[1;32m[STAGE 1] Launching Gazebo (World: $SELECTED_WORLD) (Press Ctrl+C to close)...\e[0m"
        ros2 launch bgr_description gazebo.launch.py world_name:="$SELECTED_WORLD" headless:="$SELECTED_HEADLESS"
        ;;
    keyboard)
        echo -e "-> Starting Gazebo Sim (World: $SELECTED_WORLD) (Logs redirected to \e[1;36m/tmp/gazebo.log\e[0m)..."
        ros2 launch bgr_description gazebo.launch.py world_name:="$SELECTED_WORLD" headless:="$SELECTED_HEADLESS" > /tmp/gazebo.log 2>&1 &
        GAZEBO_PID=$!

        wait_for_controllers
        sleep 1

        echo -e "-> Starting Keyboard Bridge..."
        ros2 launch bgr_controller keyboard_teleop.launch.py > /dev/null 2>&1 &
        BRIDGE_PID=$!

        echo -e "\e[1;32mWaiting for keyboard bridge node...\e[0m"
        while true; do
            if ! kill -0 "$BRIDGE_PID" 2>/dev/null; then
                echo -e "\e[1;31mError: Keyboard bridge failed to start.\e[0m" >&2
                exit 1
            fi
            nodes="$(ros2 node list 2>/dev/null || true)"
            if grep -q 'joy_array_bridge' <<< "$nodes"; then
                break
            fi
            sleep 1
        done

        clear
        echo -e "\e[1;32m====================================================\e[0m"
        echo -e "\e[1;32m  Simulation has loaded and is ready!              \e[0m"
        echo -e "\e[1;32m  - Gazebo logs are piped to /tmp/gazebo.log       \e[0m"
        echo -e "\e[1;32m  - Run 'tail -f /tmp/gazebo.log' in another tab   \e[0m"
        echo -e "\e[1;32m====================================================\e[0m"

        ros2 run bgr_controller keyboard_teleop.py
        ;;
esac
