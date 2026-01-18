#!/usr/bin/env python3
import math
import argparse

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor

def wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def yaw_from_quat(q):
    # robust yaw from full quaternion
    x, y, z, w = q.x, q.y, q.z, q.w
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class TurnByOdom(Node):
    def __init__(self, target_deg, w_max, tol_deg, topic_cmd, topic_odom,
                 kp=1.5, w_min=0.05, hz=30.0, settle_cycles=10):
        super().__init__("turn_by_odom")

        self.target = math.radians(target_deg)
        self.tol = math.radians(tol_deg)

        self.w_max = abs(w_max)
        self.w_min = abs(w_min)
        self.kp = kp

        self.pub = self.create_publisher(Twist, topic_cmd, 10)
        self.sub = self.create_subscription(Odometry, topic_odom, self.cb_odom, 10)

        # yaw unwrap / accumulation
        self.prev_yaw = None
        self.yaw_accum = 0.0

        # stopping logic
        self.prev_err = None
        self.state = "TURNING"
        self.settle_cycles = int(settle_cycles)
        self.settle_count = 0

        self.timer = self.create_timer(1.0 / hz, self.loop)

    def cb_odom(self, msg: Odometry):
        yaw = yaw_from_quat(msg.pose.pose.orientation)

        if self.prev_yaw is None:
            self.prev_yaw = yaw
            self.yaw_accum = 0.0
            return

        dy = wrap_pi(yaw - self.prev_yaw)
        self.yaw_accum += dy
        self.prev_yaw = yaw

    def publish_stop(self):
        self.pub.publish(Twist())

    def loop(self):
        if self.prev_yaw is None:
            return

        if self.state == "STOPPING":
            self.publish_stop()
            self.settle_count += 1
            if self.settle_count >= self.settle_cycles:
                self.get_logger().info(
                    f"Stopped. yaw_accum(rad)={self.yaw_accum:.4f} yaw_accum(deg)={math.degrees(self.yaw_accum):.2f}"
                )
                self.timer.cancel()
                self.finished = True   # <-- THIS is the important part
            return
        
        # TURNING state
        err = self.target - self.yaw_accum

        # stop if inside tolerance
        if abs(err) <= self.tol:
            self.state = "STOPPING"
            self.settle_count = 0
            return

        # stop if we crossed the target (prevents infinite spinning)
        if self.prev_err is not None:
            crossed = (self.prev_err > 0.0 and err < 0.0) or (self.prev_err < 0.0 and err > 0.0)
            if crossed:
                self.state = "STOPPING"
                self.settle_count = 0
                return

        self.prev_err = err

        # proportional speed: slow down near target
        w_cmd = self.kp * err

        # clamp to max
        w_cmd = max(-self.w_max, min(self.w_max, w_cmd))

        # enforce minimum magnitude so it doesn't stall
        if abs(w_cmd) < self.w_min:
            w_cmd = self.w_min if w_cmd >= 0.0 else -self.w_min

        tw = Twist()
        tw.angular.z = w_cmd
        self.pub.publish(tw)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--deg", type=float, default=90.0)
    ap.add_argument("--w", type=float, default=0.15)
    ap.add_argument("--tol", type=float, default=0.3)
    ap.add_argument("--cmd", type=str, default="/diffbot_base_controller/cmd_vel_unstamped")
    ap.add_argument("--odom", type=str, default="/diffbot_base_controller/odom")
    args = ap.parse_args()

    rclpy.init()
    node = TurnByOdom(args.deg, args.w, args.tol, args.cmd, args.odom)

    exec = SingleThreadedExecutor()
    exec.add_node(node)

    try:
        while rclpy.ok() and not getattr(node, "finished", False):
            exec.spin_once(timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
