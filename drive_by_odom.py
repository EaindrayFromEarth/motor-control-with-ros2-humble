#!/usr/bin/env python3
import math
import argparse

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


# ---------- (1) ADD THESE HELPERS: quaternion -> yaw + wrap ----------
def quat_to_yaw(q):
    # q is geometry_msgs.msg.Quaternion
    x = q.x
    y = q.y
    z = q.z
    w = q.w
    # yaw (Z axis rotation)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_to_pi(a):
    # wrap angle to [-pi, pi]
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class DriveByOdom(Node):
    def __init__(
        self, target_m, v_max, tol_m, topic_cmd, topic_odom,
        kp=1.0, v_min=0.01, hz=30.0, settle_cycles=10,
        kyaw=2.0, w_max=1.0
    ):
        super().__init__("drive_by_odom")

        self.target = float(target_m)
        self.tol = float(tol_m)

        self.v_max = abs(v_max)
        self.v_min = abs(v_min)
        self.kp = float(kp)

        # ---------- (2) ADD THESE YAW-HOLD GAINS ----------
        self.kyaw = float(kyaw)       # yaw P gain
        self.w_max = abs(w_max)       # max angular speed (rad/s)

        self.pub = self.create_publisher(Twist, topic_cmd, 10)
        self.sub = self.create_subscription(Odometry, topic_odom, self.cb_odom, 10)

        self.start_xy = None
        self.curr_xy = None
        self.prev_err = None

        # ---------- (3) ADD THESE TO STORE START/CURRENT YAW ----------
        self.start_yaw = None
        self.curr_yaw = None

        self.state = "DRIVING"
        self.settle_cycles = int(settle_cycles)
        self.settle_count = 0
        self.finished = False

        self.timer = self.create_timer(1.0 / hz, self.loop)

    def cb_odom(self, msg: Odometry):
        # position for distance
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        self.curr_xy = (x, y)
        if self.start_xy is None:
            self.start_xy = (x, y)

        # ---------- (4) ADD THIS: extract yaw ----------
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        self.curr_yaw = yaw
        if self.start_yaw is None:
            self.start_yaw = yaw

    def dist_travelled(self):
        sx, sy = self.start_xy
        cx, cy = self.curr_xy
        return math.hypot(cx - sx, cy - sy)

    def publish_stop(self):
        self.pub.publish(Twist())

    def loop(self):
        if self.curr_xy is None or self.start_xy is None:
            return
        if self.curr_yaw is None or self.start_yaw is None:
            return

        # STOPPING state: publish zeros for a few cycles
        if self.state == "STOPPING":
            tw = Twist()
            tw.linear.x = 0.0
            tw.angular.z = 0.0
            self.pub.publish(tw)

            self.settle_count += 1
            if self.settle_count >= self.settle_cycles:
                d = self.dist_travelled()
                self.get_logger().info(f"Stopped. dist(m)={d:.4f}")
                self.timer.cancel()
                self.finished = True
            return

        # DRIVING state
        d = self.dist_travelled()
        err = self.target - d

        # stop if inside tolerance
        if abs(err) <= self.tol:
            self.state = "STOPPING"
            self.settle_count = 0
            return

        # stop if crossed the target (prevents endless driving)
        if self.prev_err is not None:
            crossed = (self.prev_err > 0.0 and err < 0.0) or (self.prev_err < 0.0 and err > 0.0)
            if crossed:
                self.state = "STOPPING"
                self.settle_count = 0
                return

        self.prev_err = err

        # proportional speed: slow down near target
        v_cmd = self.kp * err
        v_cmd = max(-self.v_max, min(self.v_max, v_cmd))

        # enforce minimum magnitude so it doesn't stall
        if abs(v_cmd) < self.v_min:
            v_cmd = self.v_min if v_cmd >= 0.0 else -self.v_min

        # ---------- (5) ADD THIS: yaw hold while driving ----------
        yaw_err = wrap_to_pi(self.start_yaw - self.curr_yaw)
        w_cmd = self.kyaw * yaw_err
        w_cmd = max(-self.w_max, min(self.w_max, w_cmd))

        tw = Twist()
        tw.linear.x = v_cmd
        tw.angular.z = w_cmd
        self.pub.publish(tw)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--m", type=float, default=1.0, help="target distance in meters (+forward, -backward)")
    ap.add_argument("--v", type=float, default=0.12, help="max linear speed m/s")
    ap.add_argument("--tol", type=float, default=0.01, help="tolerance in meters (0.01=1cm)")
    ap.add_argument("--cmd", type=str, default="/diffbot_base_controller/cmd_vel_unstamped")
    ap.add_argument("--odom", type=str, default="/diffbot_base_controller/odom")
    ap.add_argument("--kp", type=float, default=1.0, help="P gain for approach")
    ap.add_argument("--vmin", type=float, default=0.003, help="minimum speed magnitude m/s")
    ap.add_argument("--hz", type=float, default=30.0, help="control loop rate")
    ap.add_argument("--settle", type=int, default=15, help="stop cycles to publish zero cmd")

    # ---------- (6) ADD THESE CLI ARGS FOR YAW HOLD ----------
    ap.add_argument("--kyaw", type=float, default=2.0, help="yaw hold P gain (rad/s per rad)")
    ap.add_argument("--wmax", type=float, default=1.0, help="max angular speed (rad/s)")

    args = ap.parse_args()

    rclpy.init()
    node = DriveByOdom(
        args.m, args.v, args.tol, args.cmd, args.odom,
        kp=args.kp, v_min=args.vmin, hz=args.hz, settle_cycles=args.settle,
        kyaw=args.kyaw, w_max=args.wmax
    )

    exec = SingleThreadedExecutor()
    exec.add_node(node)

    try:
        while rclpy.ok() and not node.finished:
            exec.spin_once(timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
