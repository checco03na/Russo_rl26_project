#!/usr/bin/env bash
# One-command launcher for the Cooperative 3D Wire-Loop Mobile Manipulator (from HOST)
# Usage:
#   ./run_mission.sh                     # Default world, spawn (-1.5, 0.0), GUI
#   ./run_mission.sh alt                 # Alternative Triple-S world, spawn (-1.5, 0.0), GUI
#   ./run_mission.sh default -1.8 0.4    # Custom spawn pose (auto-synced with AMCL)
#   HEADLESS=true ./run_mission.sh       # Headless mode (0 contacts)
set -e

WORLD_SEL="${1:-default}"
SPAWN_X="${2:--1.5}"
SPAWN_Y="${3:-0.0}"
BASE_SPEED="${BASE_SPEED:-0.08}"
HEADLESS="${HEADLESS:-false}"
USE_RVIZ="${USE_RVIZ:-false}"

THISDIR="$(dirname "$(realpath "$0")")"
CNT_NAME="wire_loop_project_cnt"
IMAGE_NAME="wire_loop_project_image"

cleanup_ros() {
  docker exec "$CNT_NAME" bash -c "
    for p in '[i]gn gazebo' '[p]arameter_bridge' '[i]iwa_wire_effort_node' '[c]omponent_container' '[r]obot_state_publisher' '[w]ire_vision_node' '[v]isual_docking_node' '[b]ase_wire_driver_node' '[m]ission_orchestrator_node' '[o]dom_tf_broadcaster' '[r]viz2'; do
      pkill -9 -f \"\$p\" 2>/dev/null || true
    done
  " >/dev/null 2>&1 || true
}

if [[ "$WORLD_SEL" == "stop" ]]; then
  echo "Stopping Gazebo and all ROS 2 nodes inside $CNT_NAME..."
  cleanup_ros
  echo "Done."
  exit 0
fi

trap 'echo ""; echo "Shutting down Gazebo and ROS 2 nodes..."; cleanup_ros' INT TERM EXIT

if [[ "$WORLD_SEL" == "alt" ]]; then
  WORLD_PATH="/root/ros2_ws/src/wire_loop_bringup/worlds/wire_loop_world_alt.sdf"
else
  WORLD_PATH="/root/ros2_ws/src/wire_loop_bringup/worlds/wire_loop_world.sdf"
fi

echo "=== Cooperative 3D Wire-Loop Mission Launcher ==="
echo "  World   : $WORLD_SEL ($WORLD_PATH)"
echo "  Spawn   : ($SPAWN_X, $SPAWN_Y)"
echo "  Speed   : $BASE_SPEED m/s | Headless: $HEADLESS | RViz: $USE_RVIZ"

xhost +local:root >/dev/null 2>&1 || true
TERM_WIN=""
if command -v xprop >/dev/null 2>&1; then
  TERM_WIN="$(xprop -root _NET_ACTIVE_WINDOW 2>/dev/null | awk '{print $5}')"
fi

# Start container if not already running
if ! docker ps --format '{{.Names}}' | grep -qx "$CNT_NAME"; then
  echo "[1/4] Starting container $CNT_NAME..."
  docker rm -f "$CNT_NAME" >/dev/null 2>&1 || true
  docker run -d --rm --net=host --shm-size=512m --privileged \
    --env="DISPLAY=${DISPLAY:-:0}" \
    --env="QT_X11_NO_MITSHM=1" \
    --volume="/tmp/.X11-unix:/tmp/.X11-unix:rw" \
    --volume="$THISDIR/src:/root/ros2_ws/src:rw" \
    --device=/dev/dri:/dev/dri \
    --name="$CNT_NAME" --workdir /root/ros2_ws \
    "$IMAGE_NAME" sleep infinity >/dev/null
fi

# Build workspace if wire_loop_bringup is not installed yet
docker exec "$CNT_NAME" bash -c "
  if [ ! -d /root/ros2_ws/install/wire_loop_bringup ]; then
    echo '[2/4] Building ROS 2 workspace...'
    source /opt/ros/humble/setup.bash
    colcon build --symlink-install --packages-select wire_loop_interfaces ros2_fra2mo iiwa_description wire_loop_bringup
  fi
"

# Clean any leftover ROS/Gazebo processes inside container
docker exec "$CNT_NAME" bash -c "
  for p in '[i]gn gazebo' '[p]arameter_bridge' '[i]iwa_wire_effort_node' '[c]omponent_container' '[r]obot_state_publisher' '[w]ire_vision_node' '[v]isual_docking_node' '[b]ase_wire_driver_node' '[m]ission_orchestrator_node' '[o]dom_tf_broadcaster' '[r]viz2'; do
    pkill -9 -f \"\$p\" 2>/dev/null || true
  done
" || true
sleep 1

echo "[3/4] Launching simulation + Nav2 + cooperative nodes..."
docker exec "$CNT_NAME" bash -c "
  source /opt/ros/humble/setup.bash
  source /root/ros2_ws/install/setup.bash
  rm -f /tmp/run_mission_launch.log
  ros2 launch wire_loop_bringup wire_loop_project.launch.py \
    world:=$WORLD_PATH spawn_x:=$SPAWN_X spawn_y:=$SPAWN_Y \
    headless:=$HEADLESS use_rviz:=$USE_RVIZ > /tmp/run_mission_launch.log 2>&1 &
  for i in \$(seq 1 50); do
    if grep -q 'lifecycle_manager_navigation.*Managed nodes are active' /tmp/run_mission_launch.log \
       && grep -q 'MissionOrchestratorNode ready' /tmp/run_mission_launch.log; then
      echo \"  System ready after \${i}s!\"
      exit 0
    fi
    sleep 1
  done
  echo '  [ERROR] Timed out waiting for Nav2/Orchestrator. Check /tmp/run_mission_launch.log'
  exit 1
"

echo "[4/4] Sending /execute_wire_mission goal..."
# Optional automatic window tiling on 1920x1080 if wmctrl is installed (sudo apt install -y wmctrl)
if [[ "$HEADLESS" != "true" ]] && command -v wmctrl >/dev/null 2>&1; then
  sleep 2
  wmctrl -r "Gazebo" -b remove,maximized_vert,maximized_horz 2>/dev/null || true
  wmctrl -r "Gazebo" -e 0,70,30,890,1010 2>/dev/null || true
  if [[ "$USE_RVIZ" == "true" ]]; then
    wmctrl -r "RViz" -b remove,maximized_vert,maximized_horz 2>/dev/null || true
    wmctrl -r "RViz" -e 0,960,30,960,680 2>/dev/null || true
    if [[ -n "$TERM_WIN" ]]; then
      wmctrl -i -r "$TERM_WIN" -b remove,maximized_vert,maximized_horz 2>/dev/null || true
      wmctrl -i -r "$TERM_WIN" -e 0,960,715,960,325 2>/dev/null || true
    fi
  else
    if [[ -n "$TERM_WIN" ]]; then
      wmctrl -i -r "$TERM_WIN" -b remove,maximized_vert,maximized_horz 2>/dev/null || true
      wmctrl -i -r "$TERM_WIN" -e 0,960,30,960,1010 2>/dev/null || true
    fi
  fi
fi
docker exec -it "$CNT_NAME" bash -c "
  source /opt/ros/humble/setup.bash
  source /root/ros2_ws/install/setup.bash
  ros2 action send_goal /execute_wire_mission wire_loop_interfaces/action/ExecuteWireMission \
    '{base_speed: $BASE_SPEED, enable_obstacle_avoidance: true}' --feedback
"

if [[ "$HEADLESS" != "true" ]]; then
  read -r -p "Mission finished. Press ENTER (or Ctrl+C) to close Gazebo and all ROS 2 nodes..."
fi
