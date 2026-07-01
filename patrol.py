#!/usr/bin/env python3
import math, yaml
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

WAYPOINTS_FILE = '/home/ros25/ros2/test2_ws/src/single_motor_control/bringup/config/patrol_waypoints.yaml'

def yaw_to_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)

def make_pose(nav, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    qx, qy, qz, qw = yaw_to_quat(float(yaw))
    p.pose.orientation.x, p.pose.orientation.y = qx, qy
    p.pose.orientation.z, p.pose.orientation.w = qz, qw
    return p

def main():
    rclpy.init()
    nav = BasicNavigator()
    with open(WAYPOINTS_FILE) as f:
        cfg = yaml.safe_load(f)
    start, wps = cfg['start'], cfg['waypoints']
    laps, retries_max = cfg.get('laps', 0), cfg.get('retries', 1)

    nav.setInitialPose(make_pose(nav, start['x'], start['y'], start['yaw']))
    nav.waitUntilNav2Active()

    lap = 0
    try:
        while rclpy.ok() and (laps == 0 or lap < laps):
            lap += 1
            nav.get_logger().info(f'=== lap {lap} ===')
            for i, wp in enumerate(wps):
                tries = 0
                while True:
                    nav.goToPose(make_pose(nav, wp['x'], wp['y'], wp['yaw']))
                    k = 0
                    while not nav.isTaskComplete():
                        k += 1
                        fb = nav.getFeedback()
                        if fb and k % 10 == 0:
                            nav.get_logger().info(
                                f'wp{i} dist={fb.distance_remaining:.2f} '
                                f'recoveries={fb.number_of_recoveries}')
                    res = nav.getResult()
                    if res == TaskResult.SUCCEEDED:
                        nav.get_logger().info(f'wp{i} reached'); break
                    if res == TaskResult.CANCELED:
                        nav.get_logger().warn('canceled'); return
                    tries += 1
                    if tries > retries_max:
                        nav.get_logger().error(f'wp{i} unreachable, skipping'); break
                    nav.get_logger().warn(f'wp{i} retry {tries}/{retries_max}')
        nav.get_logger().info('patrol finished')
    except KeyboardInterrupt:
        pass
    finally:
        nav.cancelTask()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
