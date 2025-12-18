#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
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
    """
    PX4 Offboard velocity test (robust against "No offboard signal" in QGC)

    Key behavior:
      - Always publish OffboardControlMode + TrajectorySetpoint at fixed rate.
      - Use VELOCITY-only contract (ctrl.velocity=True; ctrl.position=False).
      - Before OFFBOARD: publish neutral (0 velocity) setpoints (ignored by PX4).
      - After OFFBOARD+ARMED: command forward velocity in NED from current yaw.
    """

    def __init__(self):
        super().__init__('vonly_test')

        # ===== USER PARAMETERS =====
        self.forward_speed = 0.5   # m/s (positive forward in body x)
        self.publish_rate  = 50.0  # Hz
        self.prefill_count_required = 20  # number of setpoints to "pre-stream" (~0.4 s at 50 Hz)
        self.system_id = 1
        self.component_id = 1
        # ===========================

        # State
        self.yaw = 0.0
        self.nav_state = None
        self.arming_state = VehicleStatus.ARMING_STATE_DISARMED

        self.prev_offboard = False
        self.offboard_enabled = False

        self.have_att = False
        self.have_local = False
        self.local_valid = False
        self.xy_valid = False
        self.z_valid = False

        self.setpoint_counter = 0
        self.last_info_stamp = 0

        # QoS (PX4 uORB <-> ROS2 bridge typical)
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Publishers
        self.ctrl_mode_pub = self.create_publisher(
            OffboardControlMode,
            "/fmu/in/offboard_control_mode",
            qos
        )
        self.traj_pub = self.create_publisher(
            TrajectorySetpoint,
            "/fmu/in/trajectory_setpoint",
            qos
        )
        self.cmd_pub = self.create_publisher(
            VehicleCommand,
            "/fmu/in/vehicle_command",
            qos
        )

        # Subscribers
        self.create_subscription(
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position",
            self.local_pos_cb,
            qos
        )
        self.create_subscription(
            VehicleStatus,
            "/fmu/out/vehicle_status",
            self.status_cb,
            qos
        )
        self.create_subscription(
            VehicleAttitude,
            "/fmu/out/vehicle_attitude",
            self.attitude_cb,
            qos
        )

        self.timer = self.create_timer(1.0 / self.publish_rate, self.timer_cb)

    # -----------------------------------------------------
    def now_us(self) -> int:
        # microseconds
        return int(self.get_clock().now().nanoseconds / 1000)

    def local_pos_cb(self, msg: VehicleLocalPosition):
        self.have_local = True

        # These validity flags exist in px4_msgs VehicleLocalPosition
        # (names can differ slightly by version; these are common in 1.15+)
        self.local_valid = bool(getattr(msg, "valid", True))
        self.xy_valid = bool(getattr(msg, "xy_valid", False))
        self.z_valid = bool(getattr(msg, "z_valid", False))

    def status_cb(self, msg: VehicleStatus):
        self.nav_state = msg.nav_state
        self.arming_state = msg.arming_state

        offboard_now = (
            self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD and
            self.arming_state == VehicleStatus.ARMING_STATE_ARMED
        )

        # Rising edge log
        if offboard_now and not self.prev_offboard:
            self.get_logger().info("OFFBOARD engaged (ARMED+OFFBOARD). Streaming velocity setpoints.")

        self.offboard_enabled = offboard_now
        self.prev_offboard = offboard_now

    def attitude_cb(self, msg: VehicleAttitude):
        self.have_att = True
        q = msg.q  # [w, x, y, z] in px4_msgs
        qw, qx, qy, qz = float(q[0]), float(q[1]), float(q[2]), float(q[3])

        # yaw from quaternion (ENU vs NED note: PX4 attitude is in NED convention)
        self.yaw = np.arctan2(
            2.0 * (qw * qz + qx * qy),
            1.0 - 2.0 * (qy * qy + qz * qz)
        )

    # -----------------------------------------------------
    def send_vehicle_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.timestamp = self.now_us()
        msg.command = int(command)
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.target_system = int(self.system_id)
        msg.target_component = int(self.component_id)
        msg.source_system = int(self.system_id)
        msg.source_component = int(self.component_id)
        msg.from_external = True
        self.cmd_pub.publish(msg)

    # -----------------------------------------------------
    def timer_cb(self):
        t_us = self.now_us()

        # -------- Offboard control mode (VELOCITY ONLY) --------
        ctrl = OffboardControlMode()
        ctrl.timestamp = t_us

        # IMPORTANT: pick a single contract to avoid setpoint invalidation.
        ctrl.position = False
        ctrl.velocity = True
        ctrl.acceleration = False
        ctrl.attitude = False
        ctrl.body_rate = False
        self.ctrl_mode_pub.publish(ctrl)

        # -------- Trajectory setpoint (always publish) --------
        traj = TrajectorySetpoint()
        traj.timestamp = t_us

        # Default: neutral setpoints (ignored unless in OFFBOARD)
        v_n = 0.0
        v_e = 0.0
        v_d = 0.0  # NED down velocity; 0 holds vertical speed

        # Only command motion when:
        #  - we have pre-streamed enough setpoints (helps OFFBOARD accept)
        #  - vehicle is armed+offboard
        #  - we have attitude (for yaw-based conversion)
        ready_to_move = (
            self.offboard_enabled and
            self.have_att and
            (self.setpoint_counter >= self.prefill_count_required)
        )

        if ready_to_move:
            # Convert body-forward to NED using yaw
            v_n = float(self.forward_speed * np.cos(self.yaw))
            v_e = float(self.forward_speed * np.sin(self.yaw))
            v_d = 0.0

        # VELOCITY-only contract => position must be all NaN
        traj.position = [float('nan'), float('nan'), float('nan')]
        traj.velocity = [v_n, v_e, v_d]

        traj.acceleration = [float('nan'), float('nan'), float('nan')]
        traj.jerk = [float('nan'), float('nan'), float('nan')]
        traj.yaw = float('nan')
        traj.yawspeed = float('nan')

        self.traj_pub.publish(traj)
        self.setpoint_counter += 1

        # -------- Minimal, low-rate status logging (avoid timing hiccups) --------
        # Log at ~1 Hz max
        if (t_us - self.last_info_stamp) > 1_000_000:
            self.last_info_stamp = t_us

            if not self.have_local:
                self.get_logger().info("Waiting for VehicleLocalPosition...")
                return

            if not self.have_att:
                self.get_logger().info("Waiting for VehicleAttitude...")
                return

            # This message helps diagnose why OFFBOARD might be rejected
            self.get_logger().info(
                f"streaming setpoints={self.setpoint_counter} "
                f"prefill_ok={self.setpoint_counter >= self.prefill_count_required} "
                f"armed={self.arming_state == VehicleStatus.ARMING_STATE_ARMED} "
                f"offboard={self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD} "
                f"local_valid={self.local_valid} xy_valid={self.xy_valid} z_valid={self.z_valid}"
            )


def main():
    rclpy.init()
    node = VelocityTest()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
