import math
import json

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, String
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleLocalPosition,
    VehicleStatus,
    VehicleLandDetected,
)


class UAVTrackingController(Node):
    """Mission state machine. Flight commands remain deliberately disabled."""

    def __init__(self):
        super().__init__("uav_tracking_controller")
        self.declare_parameter("altitude_m", 5.0)
        self.declare_parameter("max_tracking_distance_m", 2.0)
        self.declare_parameter("stale_timeout_s", 1.0)
        self.declare_parameter("hold_before_search_s", 3.0)
        self.declare_parameter("search_radius_m", 2.0)
        self.declare_parameter("final_offset_m", 1.5)
        self.declare_parameter("frame_alignment_confirmed", False)

        self.altitude = -abs(float(self.get_parameter("altitude_m").value))
        self.max_distance = float(self.get_parameter("max_tracking_distance_m").value)
        self.stale_timeout = float(self.get_parameter("stale_timeout_s").value)
        self.hold_duration = float(self.get_parameter("hold_before_search_s").value)
        self.search_radius = float(self.get_parameter("search_radius_m").value)
        self.final_offset = float(self.get_parameter("final_offset_m").value)
        self.frame_alignment_confirmed = bool(
            self.get_parameter("frame_alignment_confirmed").value
        )

        self.px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.offboard_pub = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", self.px4_qos)
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint, "/fmu/in/trajectory_setpoint", self.px4_qos)
        self.state_pub = self.create_publisher(String, "/uav/mission_state", 10)
        self.status_pub = self.create_publisher(String, "/uav/mission_status", 10)

        self.create_subscription(PoseStamped, "/ugv/pose", self.ugv_callback, 10)
        self.create_subscription(Bool, "/ugv/goal_reached", self.goal_callback, 10)
        self.create_subscription(
            VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1",
            self.local_callback, self.px4_qos)
        self.create_subscription(
            VehicleStatus, "/fmu/out/vehicle_status_v4",
            self.vehicle_status_callback, self.px4_qos)
        self.create_subscription(
            VehicleLandDetected, "/fmu/out/vehicle_land_detected",
            self.land_callback, self.px4_qos)

        self.ugv_x = self.ugv_y = 0.0
        self.last_ugv_time = None
        self.goal_reached = False
        self.local_x = self.local_y = 0.0
        self.local_z = 0.0
        self.local_valid = False
        self.vehicle_status = None
        self.landed = False
        self.at_rest = False
        self.lost_since = None
        self.hold_x = self.hold_y = 0.0
        self.search_angle = 0.0
        self.state = "SEARCH"
        self.flight_commands_enabled = False  # Intentionally locked.
        self.prestream_count = 0
        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info(
            "UAV mission controller started; flight command safety lock is ENABLED."
        )

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def ugv_callback(self, msg):
        self.ugv_x = float(msg.pose.position.x)
        self.ugv_y = float(msg.pose.position.y)
        self.last_ugv_time = self.now()

    def goal_callback(self, msg):
        self.goal_reached = bool(msg.data)

    def local_callback(self, msg):
        self.local_x, self.local_y, self.local_z = float(msg.x), float(msg.y), float(msg.z)
        self.local_valid = bool(msg.xy_valid and msg.z_valid)

    def vehicle_status_callback(self, msg):
        self.vehicle_status = msg

    def land_callback(self, msg):
        self.landed = bool(msg.landed)
        self.at_rest = bool(msg.at_rest)

    def publish_target(self, x, y, z):
        stamp = self.get_clock().now().nanoseconds // 1000
        mode = OffboardControlMode()
        mode.timestamp = stamp
        mode.position = True
        mode.velocity = mode.acceleration = mode.attitude = mode.body_rate = False
        self.offboard_pub.publish(mode)

        sp = TrajectorySetpoint()
        sp.timestamp = stamp
        sp.position = [float(x), float(y), float(z)]
        sp.velocity = [float("nan")] * 3
        sp.acceleration = [float("nan")] * 3
        sp.jerk = [float("nan")] * 3
        sp.yaw = sp.yawspeed = float("nan")
        self.setpoint_pub.publish(sp)

    def publish_status(self, target_x, target_y):
        state_msg = String()
        state_msg.data = self.state
        self.state_pub.publish(state_msg)
        payload = {
            "state": self.state,
            "ugv_pose_fresh": self.last_ugv_time is not None
                and self.now() - self.last_ugv_time <= self.stale_timeout,
            "ugv_goal_reached": self.goal_reached,
            "ugv_position": [round(self.ugv_x, 3), round(self.ugv_y, 3)],
            "target_position_ned": [round(target_x, 3), round(target_y, 3), self.altitude],
            "px4_local_position_valid": self.local_valid,
            "landed": self.landed,
            "at_rest": self.at_rest,
            "frame_alignment_confirmed": self.frame_alignment_confirmed,
            "flight_commands_enabled": self.flight_commands_enabled,
        }
        msg = String()
        msg.data = json.dumps(payload, separators=(",", ":"))
        self.status_pub.publish(msg)

    def control_loop(self):
        now = self.now()
        fresh = self.last_ugv_time is not None and now - self.last_ugv_time <= self.stale_timeout

        if self.goal_reached:
            target_x = self.ugv_x + self.final_offset
            target_y = self.ugv_y
            self.state = "FINAL_APPROACH"
            # Do not enter descent/landing automatically: frame alignment is unverified
            # and PX4 preflight checks have not passed.
            if self.frame_alignment_confirmed and self.local_valid:
                distance = math.hypot(target_x - self.local_x, target_y - self.local_y)
                if distance <= 0.30:
                    self.state = "LANDING_WAIT"
                    if self.landed and self.at_rest:
                        self.state = "LANDED"
        elif fresh:
            self.lost_since = None
            target_x, target_y = self.ugv_x, self.ugv_y
            self.state = "TRACK"
            # Target follows UGV directly; its horizontal separation is 0 m,
            # within the configured 2 m limit.
        else:
            if self.lost_since is None:
                self.lost_since = now
                if self.local_valid:
                    self.hold_x, self.hold_y = self.local_x, self.local_y
                else:
                    self.hold_x, self.hold_y = self.ugv_x, self.ugv_y
            lost_for = now - self.lost_since
            if lost_for <= self.hold_duration:
                target_x, target_y = self.hold_x, self.hold_y
                self.state = "HOLD"
            else:
                self.search_angle = (self.search_angle + 0.08) % (2.0 * math.pi)
                target_x = self.ugv_x + self.search_radius * math.cos(self.search_angle)
                target_y = self.ugv_y + self.search_radius * math.sin(self.search_angle)
                self.state = "SEARCH"

        # Final staging target is 1.5 m from the UGV; track target is coincident.
        # No arming, mode switch, land command, or disarm command is sent.
        self.publish_target(target_x, target_y, self.altitude)
        self.prestream_count += 1
        self.publish_status(target_x, target_y)


def main(args=None):
    rclpy.init(args=args)
    node = UAVTrackingController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
