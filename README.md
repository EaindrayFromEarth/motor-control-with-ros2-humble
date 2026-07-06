# Motor Control with ROS 2 Humble

### STM32 differential-drive robot — `single_motor_control` package

A ROS 2 Humble stack for a real, indoor **differential-drive robot** built on an
**STM32** microcontroller (motors + wheel encoders + IMU) with a **YDLidar S2**.
The package provides a `ros2_control` hardware interface for the STM32 and a set
of launch files that take the robot from bare teleop all the way to autonomous
frontier exploration.

> The package name is historical ("single motor") — the robot is a two-wheel
> diff-drive base.

> **Companion firmware:** the STM32 side (motor PWM, quadrature encoders, IMU,
> and the serial protocol this package speaks) lives in a separate repo —
> [EaindrayFromEarth/STM32-diffdrive-base](https://github.com/EaindrayFromEarth/STM32-diffdrive-base).

---

## Table of contents

- [Hardware](#hardware)
- [Software architecture](#software-architecture)
- [TF tree & topics](#tf-tree--topics)
- [Repository layout](#repository-layout)
- [Build](#build)
- [Operating modes](#operating-modes)
  - [1. Teleop / bare drive](#1-teleop--bare-drive)
  - [2. SLAM mapping](#2-slam-mapping)
  - [3. Localization + navigation + patrol](#3-localization--navigation--patrol)
  - [4. Autonomous exploration](#4-autonomous-exploration)
- [Helper scripts](#helper-scripts)
- [Configuration reference](#configuration-reference)
- [STM32 serial protocol](#stm32-serial-protocol)
- [Third-party packages & local patches](#third-party-packages--local-patches)
- [Troubleshooting](#troubleshooting)

---

## Hardware

| Component            | Notes                                                          |
| -------------------- | -------------------------------------------------------------- |
| STM32F407G-DISC1     | STM32F407VGTx, Cortex-M4 @ 168 MHz                             |
| 2× 12 V DC gearmotor | ~178 rpm output, **1:56** gearbox, AB quadrature encoder       |
| L298N dual H-bridge  | one channel per motor                                          |
| MPU-6050 (GY-521)    | 6-axis IMU; only gyro-Z (yaw) is used                          |
| YDLidar S2           | 2D laser scanner (`ydlidar_ros2_driver`), 0.14 m above `base_link`; USB power + data from the Linux laptop |
| LiPo battery         | 2200 mAh, 11.1 V (3S), 35C, via Dean→JST — motor supply        |
| USB power bank       | 5 V supply for the STM32 board (logic rail, isolated from the motor LiPo) |
| Inline fuse          | on the battery + line                                          |
| Linux laptop         | ROS 2 Humble host; USB serial to the board (CN5) + USB power/data to the YDLidar S2 |
| Windows laptop       | STM32CubeIDE / CubeMX, flashing & debug (ST-LINK, CN1)         |

The STM32↔host link is USB CDC on **CN5** — a virtual COM port at 115200 baud
(`/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_*`), speaking
the ASCII protocol in [STM32 serial protocol](#stm32-serial-protocol). The
firmware lives in
[EaindrayFromEarth/STM32-diffdrive-base](https://github.com/EaindrayFromEarth/STM32-diffdrive-base).

**Physical constants** (see [`diffbot_controllers.yaml`](src/single_motor_control/bringup/config/diffbot_controllers.yaml)
and [`diffbot.urdf.xacro`](src/single_motor_control/description/urdf/diffbot.urdf.xacro)):

- Wheel separation: **0.425 m**
- Wheel radius: **0.033 m**
- Encoder counts/rev: **left 2478.7 / right 2474.3** (calibrated per wheel)
- Max wheel velocity: **12.3 rad/s**

---

## Software architecture

The stack is layered so each level has one clear responsibility:

Commands flow **down** the stack (`/cmd_vel` → wheels); sensor state and TF flow
**up** (encoders/gyro → odometry → map).

```
  ▼ commands  (/cmd_vel)                  ▲ state & TF  (odom · scan · imu)
  ┌─────────────────────────────────────────────────────────────┐
  │  AUTONOMY                                                   │
  │      explore_lite    ·    Nav2    ·    patrol.py            │
  ├─────────────────────────────────────────────────────────────┤
  │  MAPPING / LOCALIZATION                                     │
  │      slam_toolbox    OR    Cartographer    OR    AMCL       │
  │      └─ owns   map → odom   TF                              │
  ├─────────────────────────────────────────────────────────────┤
  │  SENSOR FUSION                                              │
  │      robot_localization  EKF                                │
  │      ├─ fuses   wheel odom (vx) + IMU (yaw rate)            │
  │      └─ publishes /odom   ·   owns   odom → base_footprint  │
  ├─────────────────────────────────────────────────────────────┤
  │  CONTROL   (50 Hz)                                          │
  │      ros2_control  +  diff_drive_controller                 │
  │      ├─ /cmd_vel   →   wheel velocity commands              │
  │      └─ publishes /wheel/odom   (enable_odom_tf = false)    │
  ├─────────────────────────────────────────────────────────────┤
  │  HARDWARE                                                   │
  │      DiffBotHardware    ·    C++ ros2_control plugin        │
  │      ├─ LibSerial ↔ STM32:   encoders · gyro · motors       │
  │      └─ publishes /imu/data                                 │
  └─────────────────────────────────────────────────────────────┘
```

The key design decision is the **TF contract**: the diff-drive controller does
*not* publish odometry TF (`enable_odom_tf: false`). Instead the EKF owns
`odom → base_footprint`, and whatever localization backend is running owns only
`map → odom`. Every mode (SLAM, AMCL, Cartographer) plugs into this same contract,
so Nav2 and `explore_lite` need no reconfiguration when the backend changes.

### The hardware interface

[`DiffBotHardware`](src/single_motor_control/hardware/src/diffbot_system.cpp) is a
`ros2_control` `SystemInterface` plugin. Every 50 Hz cycle:

- **`read()`** — requests a sample (`e`), parses `ENC <lt> <rt> <gz> <yaw>`,
  converts ticks → wheel radians, differentiates for wheel velocity, and
  publishes a synthetic `sensor_msgs/Imu` on `/imu/data`. It runs a **gyro-Z bias
  estimator**: while both wheels are stopped, the true yaw rate is 0, so the
  reading is averaged as bias and subtracted — this eliminates at-rest heading
  drift.
- **`write()`** — normalizes the controller's wheel-velocity commands by
  `max_wheel_vel`, applies **deadband compensation** (`DB=0.80`) so small
  commands still overcome motor stiction, and sends `m <l> <r>`. (A gyro-based
  straight-line PI correction is scaffolded but currently pass-through.)

Serial I/O lives in [`stm32_comms.hpp`](src/single_motor_control/hardware/include/single_motor_control/stm32_comms.hpp)
(`ArduinoComms`, built on LibSerial).

---

Key topics:

| Topic                              | Type                   | Produced by                     |
| ---------------------------------- | ---------------------- | ------------------------------- |
| `/cmd_vel`                         | `geometry_msgs/Twist`  | teleop / Nav2 (→ controller)    |
| `/wheel/odom`                      | `nav_msgs/Odometry`    | diff_drive_controller           |
| `/imu/data`                        | `sensor_msgs/Imu`      | DiffBotHardware                 |
| `/odom`                            | `nav_msgs/Odometry`    | EKF (fused)                     |
| `/scan`                            | `sensor_msgs/LaserScan`| YDLidar driver                  |
| `/scan_filtered`                   | `sensor_msgs/LaserScan`| `laser_filters` (Nav2 costmaps) |
| `/map`                             | `nav_msgs/OccupancyGrid`| SLAM / map_server              |

> **Note on `/cmd_vel`:** [`diffbot.launch.py`](src/single_motor_control/bringup/launch/diffbot.launch.py)
> remaps the controller's `~/cmd_vel_unstamped` to `/cmd_vel`. Publish velocity
> commands there.

---

## Build

This is a colcon workspace package. Assuming the workspace root is
`~/ros2/test2_ws`:

```bash
cd ~/ros2/test2_ws
colcon build --symlink-install
source install/setup.bash
```
 LibSerial must be installed for
the hardware interface to link (`sudo apt install libserial-dev`).

---

## Operating modes

All multi-node launches share a common base,
[`robot_with_lidar.launch.py`](src/single_motor_control/bringup/launch/robot_with_lidar.launch.py)
(hardware + controllers + EKF + YDLidar + scan filter), and stagger node startup
with `TimerAction` (robot at t=0, SLAM/localization ≈12 s, Nav2 ≈22 s, explore
≈30 s) so the TF tree and serial link are up before consumers start.

> **One bringup at a time.** `robot_with_lidar.launch.py` runs a single-instance
> guard that `pgrep`s for an existing bringup and refuses to start a second one —
> a competing launch corrupts the LiDAR serial stream and fights the controller
> manager.

### 1. Teleop / bare drive

Bring up hardware, controllers, and EKF only:

```bash
ros2 launch single_motor_control diffbot.launch.py \
  device:=/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_3866345A3433-if00 \
  baud_rate:=115200
```

Drive it:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel
```

Inspect odometry / joint states:

```bash
ros2 topic echo /odom
ros2 topic echo /wheel/odom --field pose.pose.position
ros2 topic echo /joint_states --field velocity
```

### 2. SLAM mapping

Bring up the robot with LiDAR, then run SLAM. Two interchangeable backends
satisfy the same `map → odom` TF contract:

**slam_toolbox** (default, proven config):

```bash
ros2 launch single_motor_control robot_with_lidar.launch.py     # terminal 1
ros2 launch single_motor_control slam.launch.py                 # terminal 2
```

**Cartographer** (2D):

```bash
ros2 launch single_motor_control slam_carto.launch.py
```

Drive the robot around (teleop) to build the map, then save it:

```bash
# occupancy grid (both backends)
ros2 run nav2_map_server map_saver_cli -f ~/ros2/test2_ws/maps/my_room

# Cartographer pose graph (for pure-localization mode later)
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
  "{filename: '/home/ros25/ros2/test2_ws/maps/carto_final.pbstream', include_unfinished_submaps: true}"
```

### 3. Localization + navigation + patrol

Localize against a saved map and run the full Nav2 stack.

**AMCL** (map_server + amcl):

```bash
ros2 launch single_motor_control nav_bringup.launch.py \
  map:=/home/ros25/ros2/test2_ws/maps/explored_room.yaml
```

**Cartographer pure localization** (loads a frozen `.pbstream` pose graph; a
static `map_server` provides the visible grid):

```bash
ros2 launch single_motor_control nav_carto_bringup.launch.py \
  map_pbstream:=/home/ros25/ros2/test2_ws/maps/carto_final.pbstream \
  map_yaml:=/home/ros25/ros2/test2_ws/maps/carto_final.yaml
```

> Start the robot at/near the mapping run's start pose — the frozen trajectory
> begins at the map origin. Verify localization in RViz before sending goals.

**Patrol** a set of waypoints with Nav2's simple commander:

```bash
python3 ~/ros2/test2_ws/patrol.py
```

Waypoints live in
[`patrol_waypoints.yaml`](src/single_motor_control/bringup/config/patrol_waypoints.yaml)
(`start`, `waypoints`, `laps` = 0 loops forever, `retries`). Coordinates are in
the **map frame** and are map-specific — pick fresh ones (RViz *Publish Point* /
*Nav2 Goal*) when you change maps.

### 4. Autonomous exploration

Full autonomous mapping: SLAM + Nav2 + `explore_lite` frontier exploration,
with a wall-clock runtime cap (default 720 s):

```bash
# slam_toolbox backend (default)
ros2 launch single_motor_control explore_bringup.launch.py

# Cartographer backend
ros2 launch single_motor_control explore_bringup.launch.py slam:=carto
```

The robot autonomously drives to map frontiers until the room is fully explored,
then returns to its start pose. See
[Third-party packages & local patches](#third-party-packages--local-patches) for
the `explore_lite` tuning that makes this reliable in a small cluttered room.

---

## Helper scripts

Standalone operator tools at the repo root (run with `python3`, ROS 2 sourced):

| Script                        | Purpose                                                                 |
| ----------------------------- | ----------------------------------------------------------------------- |
| [`patrol.py`](patrol.py)      | Nav2 waypoint patrol loop from `patrol_waypoints.yaml`                   |
| [`drive_by_odom.py`](drive_by_odom.py) | Drive a precise distance (P-control on odom distance + yaw-hold to stay straight) |
| [`turn_by_odom.py`](turn_by_odom.py)   | Rotate a precise angle (yaw unwrap + P-control)                 |
| [`stm32_serial_console.py`](stm32_serial_console.py) | Interactive serial console to the STM32 firmware (`m 5 5`, `e`, timed runs) |
| [`scan_dirs.py`](scan_dirs.py)         | Print LiDAR range front/left/right/back + closest return (orientation sanity check) |
| [`odom_tf_fix.py`](odom_tf_fix.py)     | Debug shim: re-broadcast `/odom` as TF stamped "now"           |

Example — drive forward 1.0 m at 0.10 m/s, holding heading:

```bash
python3 ~/ros2/test2_ws/drive_by_odom.py --m 1.0 --v 0.10 --tol 0.002 \
  --kp 0.8 --kyaw 2.0 --wmax 1.0 \
  --cmd /cmd_vel --odom /odom
```

---

## Configuration reference

All configs are in
[`bringup/config/`](src/single_motor_control/bringup/config/):

| File                       | Purpose                                                          |
| -------------------------- | ---------------------------------------------------------------- |
| `diffbot_controllers.yaml` | controller_manager: joint_state_broadcaster + diff_drive_controller (50 Hz, kinematics, velocity limits) |
| `ekf.yaml`                 | robot_localization EKF: fuse wheel `vx` + IMU `yaw rate`, 2D mode, publish `map`/`odom` TF |
| `nav2_params.yaml`         | Nav2: Smac 2D planner, dual-source costmaps, no-spin behavior tree |
| `slam_params.yaml`         | slam_toolbox online-async mapping (resolution 0.05, S2 range limits) |
| `carto.lua` / `carto_localization.lua` | Cartographer 2D mapping / pure-localization      |
| `scan_filter.yaml`         | `/scan` → `/scan_filtered`: range clip + grazing-incidence shadow filter |
| `patrol_waypoints.yaml`    | patrol start pose + waypoint list                                |
| `nav_to_pose_no_spin.xml`  | Nav2 behavior tree without recovery spins                        |

---

## STM32 serial protocol

Implemented by the companion firmware,
[EaindrayFromEarth/STM32-diffdrive-base](https://github.com/EaindrayFromEarth/STM32-diffdrive-base).
ASCII, line-oriented, 115200 baud. Commands sent by the host:

| Command          | Meaning                                             |
| ---------------- | --------------------------------------------------- |
| `m <l> <r>`      | Set left/right motor command (normalized −1…1)      |
| `z`              | Zero the encoders                                   |
| `e`              | Request one state sample                            |
| `u <p>:<d>:<i>:<o>` | Set firmware PID gains                            |

Firmware replies with a state line the host parses:

```
ENC <left_ticks> <right_ticks> <gyro_z_rad_s> <yaw_rad>
```

You can poke the firmware directly with
[`stm32_serial_console.py`](stm32_serial_console.py) or `screen`:

```bash
screen /dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_3866345A3433-if00 115200
```

---

## Third-party packages & local patches

`src/m-explore-ros2/` and `src/ydlidar_ros2_driver/` are **gitignored** — they're
cloned from their own upstream repos. The local modifications that make
autonomous exploration work are tracked here as a patch so they survive a
re-clone: [`patches/m-explore-ros2-local.patch`](src/single_motor_control/patches/m-explore-ros2-local.patch)
(details and re-apply instructions in
[`patches/README.md`](src/single_motor_control/patches/README.md)).

The six `explore_lite` changes tune frontier exploration for a small (~4×6 m)
cluttered room: a wider blacklist radius, a `min_goal_distance` blind-ring skip
with a "done, return home" counter, near-frontier approach overshoot (prevents a
zero-motion instant-success livelock), frontier-centroid jitter tolerance, a
reach-but-never-clears blacklist, and threshold-based frontier traversal
(required for Cartographer's probabilistic occupancy values).

After a fresh clone of `m-explore-ros2`:

```bash
cd ~/ros2/test2_ws/src/m-explore-ros2
git apply ../single_motor_control/patches/m-explore-ros2-local.patch
cd ~/ros2/test2_ws && colcon build --packages-select explore_lite
```

---

## Troubleshooting

- **"Another robot bringup is already running"** — the single-instance guard
  found an existing `ros2_control_node` / `ydlidar_ros2_driver_node` /
  `cartographer_node`. Stop the other launch (Ctrl-C in its terminal) first.
- **LiDAR checksum errors / garbled scans** — usually a second bringup fighting
  for the serial port, or a wrong baudrate. `robot_with_lidar.launch.py` uses a
  dedicated `lidar_params_file` arg (S2.yaml) so it can't be shadowed by Nav2's
  `params_file`.
- **`.pbstream` / map file missing** — `nav_carto_bringup.launch.py` fails fast
  with a readable error instead of letting Cartographer SIGABRT minutes later.
  Pass a real file or omit the arg for the default.
- **Heading drifts at rest** — handled by the gyro-Z bias estimator in
  `read()`; if it persists, keep the robot stationary a second after activation
  so the bias average settles.
- **Robot won't move on small `/cmd_vel`** — expected below the motor deadband;
  `write()` applies deadband compensation, but very small commands still map to
  zero.

> **Paths:** launch files and helper scripts contain absolute paths under
> `~/ros2/test2_ws` (`/home/ros25/...`). Adjust them if your workspace lives
> elsewhere.
