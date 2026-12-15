#!/usr/bin/env bash
# Install ROS 2 Humble if needed, then open Gazebo with a UR arm, a plug, and a port.
#
#   ./scripts/sim.sh
#   ./scripts/sim.sh --cpu
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WORLD="$ROOT/sim/insertion.sdf"
CPU=false

while [[ $# -gt 0 ]]; do
  case "$1" in
    --cpu)
      CPU=true
      shift
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 1
      ;;
  esac
done

if [[ -f "$ROOT/config/arm.env" ]]; then
  # shellcheck disable=SC1091
  source "$ROOT/config/arm.env"
fi
UR_TYPE="${UR_TYPE:-ur5e}"

codename="$(. /etc/os-release && echo "${UBUNTU_CODENAME:-${VERSION_CODENAME:-}}")"
if [[ "$codename" != "jammy" ]]; then
  echo "This modified script targets ROS 2 Humble (Ubuntu 22.04 jammy)." >&2
  exit 1
fi

install_humble() {
  sudo apt-get update
  sudo apt-get install -y software-properties-common curl ca-certificates
  sudo add-apt-repository -y universe

  curl -fL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg

  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" | \
    sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

  sudo apt-get update
  sudo apt-get install -y \
    ros-humble-desktop \
    ros-humble-ros-gz \
    ros-humble-ur-description \
    ros-humble-xacro \
    ros-humble-robot-state-publisher
}

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "Installing ROS 2 Humble, Gazebo, UR description."
  install_humble
fi

missing=()
for pkg in ros-humble-desktop ros-humble-ros-gz ros-humble-ur-description ros-humble-xacro; do
  if ! dpkg -s "$pkg" >/dev/null 2>&1; then
    missing+=("$pkg")
  fi
done
if ((${#missing[@]})); then
  sudo apt-get update
  sudo apt-get install -y "${missing[@]}"
fi

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
set -u

export GZ_SIM_RESOURCE_PATH="$ROOT/sim/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export DISPLAY="${DISPLAY:-:0}"
if [[ -d /mnt/wslg ]]; then
  export WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-wayland-0}"
  export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/mnt/wslg/runtime-dir}"
  export PULSE_SERVER="${PULSE_SERVER:-unix:/mnt/wslg/PulseServer}"
fi
if [[ "$CPU" == true ]]; then
  export LIBGL_ALWAYS_SOFTWARE=1
fi

desc="$(ros2 pkg prefix ur_description)/share/ur_description/urdf/ur.urdf.xacro"
if [[ ! -f "$desc" ]]; then
  echo "UR description was not installed at $desc" >&2
  exit 1
fi

urdf="$(mktemp --suffix=.urdf)"
launch_pid=""
grip_pid=""
cleanup() {
  if [[ -n "$grip_pid" ]]; then
    kill "$grip_pid" 2>/dev/null || true
  fi
  if [[ -n "$launch_pid" ]]; then
    kill "$launch_pid" 2>/dev/null || true
  fi
  rm -f "$urdf"
}
trap cleanup EXIT

xacro "$desc" "ur_type:=${UR_TYPE}" name:=ur > "$urdf"
python3 "$ROOT/sim/dh_ag95/attach_gripper.py" \
  "$urdf" "$ROOT/sim/dh_ag95/dh_robotics_ag95.urdf" "$ROOT/sim/dh_ag95/meshes"

echo "Opening Gazebo. Arm: ${UR_TYPE} with a DH AG95 gripper. Plug and port use the SC meshes."
echo "The gripper opens and closes on its own. Hold a finger angle (0 to 0.62 rad) with:"
echo "  ros2 topic pub /gripper_cmd std_msgs/msg/Float64 \"{data: 0.3}\" --once"

ros2 launch ros_gz_sim gz_sim.launch.py gz_args:="-r ${WORLD}" &
launch_pid=$!

spawned=0
for _ in $(seq 1 30); do
  if ros2 run ros_gz_sim create -world insertion -name ur -file "$urdf" -x -0.15 -y 0 -z 0.75; then
    spawned=1
    break
  fi
  sleep 2
done

if [[ "$spawned" != 1 ]]; then
  echo "Gazebo is up, but the arm did not spawn." >&2
else
  python3 "$ROOT/sim/dh_ag95/gripper_move.py" &
  grip_pid=$!
fi

wait "$launch_pid"
