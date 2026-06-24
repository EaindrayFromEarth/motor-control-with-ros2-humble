import rclpy, math
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan

class ScanDirs(Node):
    def __init__(self):
        super().__init__('scan_dirs')
        qos = QoSProfile(depth=10,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(LaserScan, '/scan', self.cb, qos)
    def cb(self, m):
        n = len(m.ranges)
        idx = lambda a: int(round((a - m.angle_min)/m.angle_increment)) % n
        for name, a in [('front  0', 0.0), ('left +90', math.pi/2),
                        ('right -90', -math.pi/2), ('back 180', math.pi)]:
            print(f'{name}: idx={idx(a):3d}  range={m.ranges[idx(a)]:.3f} m')
        bi, br = min(((i, r) for i, r in enumerate(m.ranges)
                      if m.range_min < r < m.range_max), key=lambda t: t[1])
        print(f'closest: idx={bi}  range={br:.3f} m  '
              f'angle={math.degrees(m.angle_min+bi*m.angle_increment):+.1f} deg')
        rclpy.shutdown()

rclpy.init(); rclpy.spin(ScanDirs())
