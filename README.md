# motor-control-with-ros2-humble

```bash
cd ~/ros2/test2_ws
colcon build --packages-select single_motor_control
source install/setup.bash
ros2 launch single_motor_control motor_control.launch.py
```

```bash
ros2 topic pub /motor_velocity_controller/commands std_msgs/msg/Float64MultiArray "{data: [150.0]}"
```
