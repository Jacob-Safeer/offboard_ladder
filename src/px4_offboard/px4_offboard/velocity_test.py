#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
import time
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleStatus,
    VehicleAttitude,
    VehicleCommand,
    VehicleLocalPosition
)


class VelocityTest(Node):

    def __init__(self):
        super().__init__('velocity_test')

        # ===== USER PARAMETERS =====
        self.forward_speed = 0.5   # m/s (positive forward)
        self.publish_rate  = 50.0  # Hz
        # ===========================

        self.yaw = 0.0
        self.nav_state = None
        self.arming_state = VehicleStatus.ARMING_STATE_DISARMED
        self.offboard_enabled = False  # True only when armed + in OFFBOARD
        self.setpoint_counter = 0
        self.waiting_logged = False
        self.z_hold = None
        self.have_z = False
        self.prev_offboard = False


        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Publishers
        self.ctrl_mode_pub = self.create_publisher(
            OffboardControlMode,
            "/fmu/in/offboard_control_mode",
            qos_profile
        )
        self.traj_pub = self.create_publisher(
            TrajectorySetpoint,
            "/fmu/in/trajectory_setpoint",
            qos_profile
        )
        self.cmd_pub = self.create_publisher(
            VehicleCommand,
            "/fmu/in/vehicle_command",
            qos_profile
        )

        # Subscribers
        self.create_subscription(
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position",
            self.local_pos_cb,
            qos_profile
        )

        self.create_subscription(
            VehicleStatus,
            "/fmu/out/vehicle_status",
            self.status_cb,
            qos_profile
        )

        self.create_subscription(
            VehicleAttitude,
            "/fmu/out/vehicle_attitude",
            self.attitude_cb,
            qos_profile
        )

        self.timer = self.create_timer(
            1.0 / self.publish_rate,
            self.timer_cb
        )

    # -----------------------------------------------------
    def local_pos_cb(self, msg):
        if msg.z_valid:
            self.have_z = True
            self.z_current = msg.z

    def status_cb(self, msg):
        self.nav_state = msg.nav_state
        self.arming_state = msg.arming_state

        offboard_now = (
            self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD and
            self.arming_state == VehicleStatus.ARMING_STATE_ARMED
        )

        # Rising edge: OFFBOARD just activated
        if offboard_now and not self.prev_offboard and self.have_z:
            self.z_hold = self.z_current
            self.get_logger().info(
                f"OFFBOARD engaged, holding altitude z = {self.z_hold:.2f} m (NED)"
            )

        self.offboard_enabled = offboard_now
        self.prev_offboard = offboard_now

    def attitude_cb(self, msg):
        # Quaternion -> yaw
        q = msg.q
        qw, qx, qy, qz = q[0], q[1], q[2], q[3]
        self.yaw = np.arctan2(
            2.0 * (qw * qz + qx * qy),
            1.0 - 2.0 * (qy * qy + qz * qz)
        )

    # -----------------------------------------------------
    def send_vehicle_command(self, command, param1=0.0):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = param1
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.cmd_pub.publish(msg)

    # -----------------------------------------------------
    def timer_cb(self):

        # -------- Offboard control mode --------
        ctrl = OffboardControlMode()
        ctrl.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        ctrl.velocity = True
        ctrl.position = True
        ctrl.acceleration = False
        ctrl.attitude = False
        ctrl.body_rate = False
        self.ctrl_mode_pub.publish(ctrl)

        # Only publish setpoints when armed and in OFFBOARD (manual flight otherwise)
        if not self.offboard_enabled:
            if not self.waiting_logged:
                self.get_logger().info(
                    "Waiting for OFFBOARD+ARMED (flying manually until then)..."
                )
                self.waiting_logged = True
            return

        self.waiting_logged = False

        # -------- Velocity setpoint --------
        v_n = self.forward_speed * np.cos(self.yaw)
        v_e = self.forward_speed * np.sin(self.yaw)

        traj = TrajectorySetpoint()
        traj.timestamp = ctrl.timestamp

        # Hold altitude, move forward
        traj.position = [float('nan'), float('nan'), self.z_hold]
        traj.velocity = [v_n, v_e, float('nan')]

        traj.acceleration = [float('nan')] * 3
        traj.jerk = [float('nan')] * 3
        traj.yaw = float('nan')
        traj.yawspeed = float('nan')

        if self.z_hold is None:
            self.get_logger().warn("OFFBOARD active but no valid Z hold — not publishing setpoint")
            return

        self.traj_pub.publish(traj)

        # -------- Status logging --------
        if self.offboard_enabled:
            self.get_logger().debug("OFFBOARD active: following velocity setpoints")
        else:
            self.get_logger().debug("OFFBOARD inactive: setpoints ignored")


def main():
    rclpy.init()
    node = VelocityTest()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
