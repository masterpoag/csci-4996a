#!/usr/bin/env python3
"""
Basic ROS2 node for flying a drone via MAVROS (PX4 or ArduPilot).

What it does:
  1. Waits for a connection to the flight controller.
  2. Streams position setpoints (required before enabling OFFBOARD mode).
  3. Arms the vehicle.
  4. Switches the flight mode to OFFBOARD.
  5. Commands the drone to climb to a fixed altitude and hold.

Requirements:
  - ROS2 (Humble or newer) installed and sourced.
  - MAVROS installed: sudo apt install ros-<distro>-mavros ros-<distro>-mavros-extras
  - A running PX4 SITL simulation (or a real vehicle) with MAVROS connected to it,
    e.g.:  ros2 launch mavros px4.launch fcu_url:="udp://:14540@127.0.0.1:14557"

Run:
  python3 drone_offboard_control.py
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode


class OffboardControlNode(Node):
    def __init__(self):
        super().__init__('offboard_control_node')

        # MAVROS typically requires "best effort" QoS to match its own publishers.
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # --- State tracking ---
        self.current_state = State()
        self.state_sub = self.create_subscription(
            State, '/mavros/state', self.state_callback, qos
        )

        # --- Setpoint publisher (must be sent continuously for OFFBOARD mode) ---
        self.setpoint_pub = self.create_publisher(
            PoseStamped, '/mavros/setpoint_position/local', qos
        )

        # --- Service clients for arming and mode switching ---
        self.arming_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.set_mode_client = self.create_client(SetMode, '/mavros/set_mode')

        # Target position: 0,0 (local origin), 5 meters up
        self.target_pose = PoseStamped()
        self.target_pose.pose.position.x = 0.0
        self.target_pose.pose.position.y = 0.0
        self.target_pose.pose.position.z = 5.0

        self.setpoint_count = 0
        self.armed_requested = False
        self.offboard_requested = False

        # Publish setpoints at 20 Hz -- PX4 requires a steady stream before/during OFFBOARD
        self.timer = self.create_timer(0.05, self.timer_callback)

    def state_callback(self, msg: State):
        self.current_state = msg

    def timer_callback(self):
        # Stamp and publish the setpoint every cycle
        self.target_pose.header.stamp = self.get_clock().now().to_msg()
        self.setpoint_pub.publish(self.target_pose)
        self.setpoint_count += 1

        # PX4 needs a stream of setpoints for ~1 second (about 20-50 messages)
        # before it will accept an OFFBOARD mode change.
        if self.setpoint_count < 50:
            return

        # Request OFFBOARD mode once
        if not self.offboard_requested and self.current_state.mode != 'OFFBOARD':
            self.set_mode('OFFBOARD')
            self.offboard_requested = True

        # Request arming once
        if not self.armed_requested and not self.current_state.armed:
            self.arm(True)
            self.armed_requested = True

    def arm(self, value: bool):
        if not self.arming_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('Arming service not available yet')
            return
        req = CommandBool.Request()
        req.value = value
        future = self.arming_client.call_async(req)
        future.add_done_callback(self.arm_response_callback)

    def arm_response_callback(self, future):
        try:
            result = future.result()
            if result.success:
                self.get_logger().info('Arm command accepted')
            else:
                self.get_logger().warn('Arm command rejected')
                self.armed_requested = False  # allow retry
        except Exception as e:
            self.get_logger().error(f'Arming service call failed: {e}')
            self.armed_requested = False

    def set_mode(self, mode: str):
        if not self.set_mode_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('SetMode service not available yet')
            return
        req = SetMode.Request()
        req.custom_mode = mode
        future = self.set_mode_client.call_async(req)
        future.add_done_callback(self.set_mode_response_callback)

    def set_mode_response_callback(self, future):
        try:
            result = future.result()
            if result.mode_sent:
                self.get_logger().info('OFFBOARD mode request sent')
            else:
                self.get_logger().warn('OFFBOARD mode request failed')
                self.offboard_requested = False  # allow retry
        except Exception as e:
            self.get_logger().error(f'SetMode service call failed: {e}')
            self.offboard_requested = False


def main(args=None):
    rclpy.init(args=args)
    node = OffboardControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
