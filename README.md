terminal 2
```bash
cd ~/ros2/test2_ws
source install/setup.bash

export NAV2_PARAMS=/home/ros25/ros2/test2_ws/src/single_motor_control/bringup/config/nav2_params.yaml
export MAP_YAML=/home/ros25/ros2/test2_ws/src/single_motor_control/maps/my_room.yaml

ros2 launch nav2_bringup localization_launch.py \
  map:=$MAP_YAML \
  use_sim_time:=false \
  params_file:=$NAV2_PARAMS
```
terminal 3
```bash
cd ~/ros2/test2_ws
source install/setup.bash
ros2 launch nav2_bringup rviz_launch.py
```

```bash
cd ~/ros2/test2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch single_motor_control robot_with_lidar.launch.py
```

```bash
ros2 launch slam_toolbox online_async_launch.py slam_params_file:=/home/ros25/ros2/test2_ws/src/single_motor_control/bringup/config/slam_params.yaml

```

```bash
source /opt/ros/humble/setup.bash

ros2 run laser_filters scan_to_scan_filter_chain --ros-args \
  --params-file ~/ros2/test2_ws/src/single_motor_control/bringup/config/scan_filter.yaml \
  -r scan:=/scan -r scan_filtered:=/scan_filtered
```

```bash
cd ~/ros2/test2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch single_motor_control diffbot.launch.py
```

```bash
source install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard   --ros-args -r cmd_vel:=/diffbot_base_controller/cmd_vel_unstamped
```

```bash
source install/setup.bash
ros2 topic echo /diffbot_base_controller/odom
```


```bash
source install/setup.bash
ros2 topic echo /joint_states > joint_states_log.txt
```

```bash
chmod +x ~/ros2/test2_ws/drive_by_odom.py

python3 ~/ros2/test2_ws/drive_by_odom.py --m 1.0 --v 0.10 --tol 0.002 \
  --kp 0.8 --vmin 0.003 --settle 20 --kyaw 2.0 --wmax 1.0 \
  --cmd /diffbot_base_controller/cmd_vel_unstamped \
  --odom /diffbot_base_controller/odom
```
```bash
lsof /dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_3866345A3433-if00
```
```bash
screen /dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_3866345A3433-if00 115200
```

```bash
ros2 launch single_motor_control diffbot.launch.py   device:=/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_3866345A3433-if00   baud_rate:=115200
```

```bash
ros2 topic pub /diffbot_base_controller/cmd_vel_unstamped geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.5}}" --rate 20
```

```bash
ros2 topic pu-r 20 /diffbot_base_controller/cmd_vel_unstamped geometry_msgs/msg/Twist "{linear: {x: 0.10, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

```bash
ros2 topic echo /diffbot_base_controller/odom --field pose.pose.position
```

```bash
ros2 topic echo diffbot_base_controller/odom --field pose.pose.orientation
```

```bash
ros2 topic echo /joint_states --
field velocity
```