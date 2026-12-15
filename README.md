# cable-insertion-sim

A ROS 2 Jazzy and Gazebo Harmonic simulation for robotic SC fiber-optic plug pick-and-insertion using a Universal Robots arm (default: `ur5e`) equipped with a DH Robotics AG95 parallel gripper.

## Overview

The simulation spawns a UR arm with a DH AG95 gripper mounted on `tool0` in a tabletop Gazebo world containing an SC plug and a static SC port. An inverse-kinematics controller (`sc_insertion_urdf_ik.py`) parses the arm's URDF with `PyKDL`, plans a Cartesian-interpolated pick-and-insert trajectory, and drives the arm and gripper via Gazebo Transport and ROS 2 topics.

### Scene Layout (`sim/insertion.sdf`)

| Object | World Pose `(x, y, z)` (m) | Notes |
| --- | --- | --- |
| Table (`table`) | `(0.15, 0.0, 0.73)` | `1.1 × 0.7 × 0.04` m (top surface at `z = 0.75`) |
| Robot Base (`ur`) | `(-0.15, 0.0, 0.75)` | Spawned by `scripts/sim.sh` |
| SC Plug (`plug`) | `(0.22, -0.12, 0.76)` | Dynamic `model://sc_plug` |
| SC Port (`port`) | `(0.50, 0.12, 0.76)` | Static `model://sc_port` |

## Repository Structure

```text
cable-insertion-sim/
├── Dockerfile                   # ROS 2 Jazzy + Gazebo Harmonic container image
├── config/
│   └── arm.env                  # Optional: sets UR_TYPE (defaults to ur5e)
├── scripts/
│   └── sim.sh                   # Installs ROS 2 Jazzy if missing and launches Gazebo
├── sim/
│   ├── insertion.sdf            # Gazebo world with table, SC plug, and SC port
│   ├── models/                  # SC plug and port SDF models/meshes
│   └── dh_ag95/
│       ├── attach_gripper.py    # Mounts DH AG95 onto UR tool0 and adds Gz position controllers
│       ├── dh_robotics_ag95.urdf
│       ├── gripper_move.py      # Bridges /gripper_cmd (Float64) to /gripper/<joint>
│       └── meshes/
└── sc_insertion_urdf_ik.py      # PyKDL URDF IK + linear trajectory pick-and-insert script
```
## Video demo

### a bad try but good start (fine-tune later)


https://github.com/user-attachments/assets/bf838496-0e84-40a7-bfde-c0b17aefe790


## Setup & Quick Start

### Option 1: Docker (Recommended)

The provided `Dockerfile` is based on `osrf/ros:jazzy-desktop` with Gazebo Harmonic (`ros-jazzy-ros-gz`), `ros-jazzy-ur-description`, and `mesa-utils` pre-installed, and copies the project into `/ws/cable-insertion-sim` (`ROS_DOMAIN_ID=0`, `DISPLAY=:0`, `QT_QPA_PLATFORM=xcb`).

#### 1. Build the Image

```bash
docker build -t cable-sim-jazzy .
```

#### 2. Run the Container and Launch Gazebo

Allow local X11 connections and start the `cable-sim` container with your workspace mounted:

```bash
xhost +local:docker
sudo docker run -it --rm \
  --name cable-sim \
  --net host \
  -e DISPLAY="$DISPLAY" \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v "$PWD":/ws/cable-insertion-sim \
  -e LIBGL_ALWAYS_SOFTWARE=1 \
  cable-sim-jazzy \
  bash
```

Inside the container, optionally verify the OpenGL renderer and launch Gazebo:

```bash
glxinfo | grep "OpenGL renderer"

cd /ws/cable-insertion-sim
./scripts/sim.sh
```

`scripts/sim.sh` builds the combined UR + DH AG95 URDF via `xacro` and `attach_gripper.py`, launches Gazebo with `sim/insertion.sdf`, spawns the robot, and starts `gripper_move.py` in the background.

#### 3. Open a Second Terminal and Run the Controller

Attach to the running container and source ROS 2 Jazzy:

```bash
sudo docker exec -it cable-sim bash
echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc
source ~/.bashrc
```

Make sure `ur5e.urdf` is available in `/ws/cable-insertion-sim` (matching `ur_type:=ur5e` and `name:=ur`), then run:

```bash
cd /ws/cable-insertion-sim
python3 sc_insertion_urdf_ik.py
```

---

### Option 2: Native Ubuntu 24.04 (`noble`)

- `scripts/sim.sh` automatically installs ROS 2 Jazzy (`ros-jazzy-desktop`, `ros-jazzy-ros-gz`, `ros-jazzy-ur-description`, `ros-jazzy-xacro`, `ros-jazzy-robot-state-publisher`) if `/opt/ros/jazzy/setup.bash` is not found, and configures WSLg variables when `/mnt/wslg` is present.
- Ensure `PyKDL`, `urdf_parser_py`, `rclpy`, `std_msgs`, `gz-msgs10`, and `gz-transport13` are available for `sc_insertion_urdf_ik.py`.

Launch Gazebo (pass `--cpu` if running without GPU acceleration):

```bash
./scripts/sim.sh
# or: ./scripts/sim.sh --cpu
```

In a second terminal, run:

```bash
python3 sc_insertion_urdf_ik.py
```

## Motion Sequence

`sc_insertion_urdf_ik.py` executes the following sequence:
1. Waits for Gazebo Transport discovery and moves smoothly in joint space from the spawn pose to `home`.
2. Moves linearly above the SC plug (`above_plug`) and descends to the grasp pose (`grasp_down`).
3. Closes the gripper (`grasp_close`), lifts the plug (`lift_up`), and moves above the port (`above_port`).
4. Descends to insert the plug (`insert_down`), opens the gripper (`release`), retreats (`retreat`), and returns to `home`.

## Control Interfaces

- **Arm Joint Commands (Gazebo Transport):**
  `/gz/ur/joint/<joint_name>/cmd_pos` (`gz.msgs.Double`) for `shoulder_pan_joint`, `shoulder_lift_joint`, `elbow_joint`, `wrist_1_joint`, `wrist_2_joint`, and `wrist_3_joint`.
- **Gripper Command (ROS 2):**
  `/gripper_cmd` (`std_msgs/msg/Float64`) — `gripper_move.py` maps incoming commands (clamped to `[0.0, 0.62]` rad) to the 8 actuated DH AG95 joints using the vendor mimic ratios. You can also test the gripper manually:

  ```bash
  ros2 topic pub /gripper_cmd std_msgs/msg/Float64 "{data: 0.3}" --once
  ```

## Configuration & Tuning

Key parameters in `sc_insertion_urdf_ik.py`:
- `TCP_OFFSET`: Offset from `tool0` to the gripper fingertip grasp center (default `0.145` m along `+Z`).
- `GRASP_Z_OFFSET` / `INSERT_Z_OFFSET`: Vertical offsets relative to `PLUG_WORLD` and `PORT_WORLD`.
- `GRASP_RPY`: End-effector orientation in `base_link` (default `(pi, 0.0, pi/2)` so `tool0 +Z` points downward).
- `GRIP_OPEN` / `GRIP_CLOSE`: Finger command values sent to `/gripper_cmd`.
- `CART_STEP_M` / `STEP_DT`: Cartesian interpolation step size (`0.003` m) and control period (`0.02` s).
