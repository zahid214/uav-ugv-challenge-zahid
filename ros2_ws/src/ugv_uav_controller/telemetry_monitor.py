import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from px4_msgs.msg import VehicleLocalPosition


class TelemetryMonitor(Node):

    def __init__(self):
        super().__init__('telemetry_monitor')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.subscription = self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position_v1',
            self.position_callback,
            qos
        )

        self.get_logger().info('UAV Telemetry Monitor Started')

    def position_callback(self, msg):

        print('\n========== UAV TELEMETRY ==========')
        print(f'Position X: {msg.x:.3f} m')
        print(f'Position Y: {msg.y:.3f} m')
        print(f'Position Z: {msg.z:.3f} m')

        print(f'Velocity X: {msg.vx:.3f} m/s')
        print(f'Velocity Y: {msg.vy:.3f} m/s')
        print(f'Velocity Z: {msg.vz:.3f} m/s')

        print(f'Horizontal Valid: {msg.xy_valid}')
        print(f'Altitude Valid: {msg.z_valid}')
        print('===================================')


def main(args=None):
    rclpy.init(args=args)

    node = TelemetryMonitor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
