
```bash
cd ~/ros2/test2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch single_motor_control diffbot.launch.py
```

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard   --ros-args -r cmd_vel:=/diffbot_base_controller/cmd_vel_unstamped
```

```bash
ros2 topic echo /diffbot_base_controller/odom
```