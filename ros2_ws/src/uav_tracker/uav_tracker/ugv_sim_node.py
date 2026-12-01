"""Stand-in UGV: drives a waypoint route and publishes a NOISY pose with DROPOUTS (ENU, world frame)."""
import math
import random

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node


class UgvSim(Node):
    def __init__(self):
        super().__init__("ugv_sim")
        P = lambda name, default: self.declare_parameter(name, default).value
        r = P("route_xy", [3.0, 2.0, 3.0, 22.0, 18.0, 22.0, 18.0, 7.0])   # flat x,y list, ENU metres
        self.route = list(zip(r[0::2], r[1::2]))
        self.speed = P("speed", 1.0)
        self.start_delay = P("start_delay", 8.0)
        self.noise = P("noise_sigma", 0.2)
        d = P("dropouts", [20.0, 24.0, 45.0, 47.5])                        # flat start,end list (s)
        self.dropouts = list(zip(d[0::2], d[1::2]))
        self.pub = self.create_publisher(PoseStamped, P("topic", "/ugv/pose"), 10)
        self.t0 = self.get_clock().now().nanoseconds * 1e-9
        self.create_timer(1.0 / P("rate_hz", 10.0), self._tick)

    def _truth(self, t):
        dist = max(0.0, t - self.start_delay) * self.speed
        for (x0, y0), (x1, y1) in zip(self.route, self.route[1:]):
            seg = math.hypot(x1 - x0, y1 - y0)
            if dist <= seg:
                f = dist / seg
                return x0 + f * (x1 - x0), y0 + f * (y1 - y0)
            dist -= seg
        return self.route[-1]

    def _tick(self):
        t = self.get_clock().now().nanoseconds * 1e-9 - self.t0
        if any(a <= t < b for a, b in self.dropouts):
            return                                        # dropout: publish nothing
        x, y = self._truth(t)
        m = PoseStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "map"
        m.pose.position.x = x + random.gauss(0, self.noise)
        m.pose.position.y = y + random.gauss(0, self.noise)
        m.pose.orientation.w = 1.0
        self.pub.publish(m)


def main():
    rclpy.init()
    node = UgvSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
