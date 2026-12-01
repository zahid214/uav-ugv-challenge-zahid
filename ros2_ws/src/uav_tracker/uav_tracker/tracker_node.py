"""ROS 2 node: thin wrapper around TrackerCore. Streams PX4 offboard velocity setpoints at 20 Hz
from a timer (never from inside a subscriber callback) so the offboard heartbeat never stops."""
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLocalPosition, VehicleStatus)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from .csv_logger import CsvLogger
from .state_machine import Params, State
from .tracker_core import Gains, TrackerCore

CMD_NAV_LAND, CMD_DO_SET_MODE, CMD_ARM_DISARM = 21, 176, 400


class TrackerNode(Node):
    def __init__(self):
        super().__init__("uav_tracker")
        P = lambda name, default: self.declare_parameter(name, default).value
        # --- parameters (launch file overrides these) ---
        self.rate_hz = P("control_rate_hz", 20.0)
        params = Params(hover_alt=P("hover_alt", 5.0), tolerance=P("tolerance", 2.0),
                        stale_timeout=P("stale_timeout", 1.0), hold_timeout=P("hold_timeout", 3.0),
                        stop_speed=P("stop_speed", 0.25), stop_time=P("stop_time", 2.0),
                        assist_alt=P("assist_alt", 2.0), land_radius=P("land_radius", 1.0))
        gains = Gains(kp_xy=P("kp_xy", 1.0), v_max_xy=P("v_max_xy", 4.0))
        self.core = TrackerCore(params, gains)
        self.ugv_frame = P("ugv_frame", "enu")           # "enu" (Gazebo/ROS) or "ned"
        self.spawn_x = P("uav_spawn_x", 0.0)             # UAV spawn in world ENU (east)
        self.spawn_y = P("uav_spawn_y", 0.0)             # UAV spawn in world ENU (north)
        csv_path = P("csv_path", "tracking_log.csv")
        self.log = CsvLogger(csv_path)

        # --- QoS: PX4 publishes BEST_EFFORT. A RELIABLE subscriber would receive NOTHING (the classic mismatch).
        px4_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        # BEST_EFFORT subscriber is compatible with both reliable and best-effort UGV publishers.
        ugv_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST, depth=5)

        self.create_subscription(PoseStamped, P("ugv_pose_topic", "/ugv/pose"), self._on_ugv, ugv_qos)
        self.create_subscription(VehicleLocalPosition,
                                 P("local_position_topic", "/fmu/out/vehicle_local_position"),
                                 self._on_local, px4_qos)
        self.create_subscription(VehicleStatus, P("vehicle_status_topic", "/fmu/out/vehicle_status"),
                                 self._on_status, px4_qos)
        self.mode_pub = self.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", 10)
        self.sp_pub = self.create_publisher(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", 10)
        self.cmd_pub = self.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", 10)

        self.uav = (0.0, 0.0, 0.0)           # local NED position
        self.have_pos = False
        self.armed = False
        self.was_armed = False
        self.ticks = 0
        self.last_arm_try = -10.0
        self.land_sent_at = None
        self.t0 = self._now()
        self.create_timer(1.0 / self.rate_hz, self._tick)
        self.get_logger().info("uav_tracker started, logging to %s" % csv_path)

    # ---- helpers ----
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def _command(self, command, p1=0.0, p2=0.0):
        m = VehicleCommand()
        m.command, m.param1, m.param2 = command, float(p1), float(p2)
        m.target_system = m.source_system = 1
        m.target_component = m.source_component = 1
        m.from_external = True
        m.timestamp = self._us()
        self.cmd_pub.publish(m)

    # ---- callbacks: only store data, never block ----
    def _on_ugv(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        x, y = msg.pose.position.x, msg.pose.position.y
        if self.ugv_frame == "enu":                  # x east, y north -> local NED
            n, e = y - self.spawn_y, x - self.spawn_x
        else:                                        # already NED: x north, y east
            n, e = x - self.spawn_y, y - self.spawn_x
        self.core.on_ugv_pose(stamp, n, e)

    def _on_local(self, msg):
        if math.isfinite(msg.x) and math.isfinite(msg.y) and math.isfinite(msg.z):
            self.uav = (msg.x, msg.y, msg.z)          # NED: z is DOWN
            self.have_pos = True

    def _on_status(self, msg):
        self.armed = msg.arming_state == VehicleStatus.ARMING_STATE_ARMED
        self.was_armed = self.was_armed or self.armed

    # ---- 20 Hz control tick = offboard heartbeat ----
    def _tick(self):
        now = self._now()
        self.ticks += 1
        n, e, d = self.uav
        cmd = self.core.step(now, n, e, d, disarmed=self.was_armed and not self.armed)

        mode = OffboardControlMode()
        mode.position = mode.acceleration = mode.attitude = mode.body_rate = False
        mode.velocity = True
        mode.timestamp = self._us()
        self.mode_pub.publish(mode)

        sp = TrajectorySetpoint()
        nan = float("nan")
        sp.position = [nan, nan, nan]
        sp.velocity = [float(cmd.vn), float(cmd.ve), float(cmd.vd)] if self.have_pos else [0.0, 0.0, 0.0]
        sp.yaw = nan
        sp.timestamp = self._us()
        self.sp_pub.publish(sp)

        # Offboard + arm after ~1 s of setpoints, retry every 2 s until armed.
        if (cmd.state is State.TAKEOFF and self.have_pos and self.ticks > self.rate_hz
                and not self.armed and now - self.last_arm_try > 2.0):
            self.last_arm_try = now
            self._command(CMD_DO_SET_MODE, 1, 6)       # custom mode: offboard
            self._command(CMD_ARM_DISARM, 1)

        if cmd.request_land and self.land_sent_at is None:
            self.land_sent_at = now
            self._command(CMD_NAV_LAND)
            self.get_logger().info("landing command sent")
        if self.land_sent_at is not None and self.armed and now - self.land_sent_at > 8.0:
            self._command(CMD_ARM_DISARM, 0)           # make sure we end disarmed

        self.log.log(now - self.t0, cmd.horiz_dist, cmd.state.name, -d, cmd.pose_age)

    def destroy_node(self):
        self.log.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = TrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
