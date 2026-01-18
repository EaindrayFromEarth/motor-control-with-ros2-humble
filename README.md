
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