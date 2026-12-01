import math
import random

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool


class UGVSImulator(Node):
    def __init__(self):
        super().__init__("ugv_simulator")
        self.declare_parameter("speed", 0.5)
        self.declare_parameter("noise_std", 0.10)
        self.declare_parameter("dropout_every", 10)
        self.declare_parameter("frame_id", "map_ned")

        self.speed = float(self.get_parameter("speed").value)
        self.noise_std = float(self.get_parameter("noise_std").value)
        self.dropout_every = int(self.get_parameter("dropout_every").value)
        self.frame_id = str(self.get_parameter("frame_id").value)

        self.pose_pub = self.create_publisher(PoseStamped, "/ugv/pose", 10)
        self.goal_pub = self.create_publisher(Bool, "/ugv/goal_reached", 10)
        self.waypoints = [(0., 0.), (5., 0.), (5., 5.), (0., 5.), (0., 0.)]
        self.x, self.y = self.waypoints[0]
        self.target_index = 1
        self.counter = 0
        self.finished = False
        self.timer = self.create_timer(0.1, self.update)
        self.get_logger().info(
            f"UGV ready: speed={self.speed:.2f} m/s, "
            f"noise={self.noise_std:.2f} m, dropout_every={self.dropout_every}"
        )

    def update(self):
        self.counter += 1
        if not self.finished:
            tx, ty = self.waypoints[self.target_index]
            dx, dy = tx - self.x, ty - self.y
            distance = math.hypot(dx, dy)
            step = self.speed * 0.1
            if distance <= step:
                self.x, self.y = tx, ty
                self.target_index += 1
                if self.target_index >= len(self.waypoints):
                    self.finished = True
                    self.get_logger().info("UGV reached final waypoint.")
            elif distance > 0.0:
                self.x += dx / distance * step
                self.y += dy / distance * step

        goal = Bool()
        goal.data = self.finished
        self.goal_pub.publish(goal)

        if self.dropout_every > 0 and self.counter % self.dropout_every == 0:
            return

        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.pose.position.x = self.x + random.gauss(0.0, self.noise_std)
        msg.pose.position.y = self.y + random.gauss(0.0, self.noise_std)
        msg.pose.position.z = 0.0
        msg.pose.orientation.w = 1.0
        self.pose_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = UGVSImulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
