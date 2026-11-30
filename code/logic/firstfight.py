"""Reusable ArduPilot Copter flight helpers.

Example from the repository root::

    import rclpy
    from UV.logic.firstfight import GUIDED_MODE, create_flight_node

    rclpy.init()
    node = create_flight_node()
    try:
        node.wait_for_pose()
        origin = node.current_pose.position
        node.check_prearm()
        node.switch_mode(GUIDED_MODE)
        node.arm()
        node.takeoff_to_altitude(3.0, origin_z=origin.z)
        node.move_to(origin.x + 2.0, origin.y)
        node.move_to(origin.x, origin.y)
        node.land(origin_z=origin.z)
    finally:
        node.destroy_node()
        rclpy.shutdown()
"""

import sys
from time import monotonic


GUIDED_MODE = 4
LAND_MODE = 9
TAKEOFF_ALTITUDE_M = 3.0
SQUARE_SIDE_M = 3.0
MAX_HORIZONTAL_SPEED_MPS = 0.5
POSITION_TOLERANCE_M = 0.25
POSE_TIMEOUT_SECONDS = 5.0
WAYPOINT_TIMEOUT_SECONDS = 30.0
LAND_TIMEOUT_SECONDS = 90.0


def create_flight_node(node_name: str = "firstfight_square_flight"):
	"""Create the ROS node exposing the reusable flight methods below."""
	try:
		import rclpy
		from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
		from geometry_msgs.msg import PoseStamped, TwistStamped
		from rclpy.node import Node
		from rclpy.qos import QoSProfile, ReliabilityPolicy
		from std_srvs.srv import Trigger
	except ImportError as exc:
		raise RuntimeError(f"A required ROS 2 package is unavailable: {exc}") from exc

	class FlightNode(Node):
		"""Node with telemetry, service, movement, and mission helpers."""

		def __init__(self) -> None:
			super().__init__(node_name)
			self.current_pose = None
			self.pose_received_at = 0.0
			self.armed = False
			sensor_qos = QoSProfile(
				depth=10,
				reliability=ReliabilityPolicy.BEST_EFFORT,
			)
			self.create_subscription(
				PoseStamped, "/ap/pose/filtered", self._pose_callback, sensor_qos
			)
			self.velocity_publisher = self.create_publisher(
				TwistStamped, "/ap/cmd_vel", 10
			)
			self.arm_client = self.create_client(ArmMotors, "/ap/arm_motors")
			self.mode_client = self.create_client(ModeSwitch, "/ap/mode_switch")
			self.prearm_client = self.create_client(Trigger, "/ap/prearm_check")
			self.takeoff_client = self.create_client(
				Takeoff, "/ap/experimental/takeoff"
			)

		def _pose_callback(self, message: PoseStamped) -> None:
			self.current_pose = message.pose
			self.pose_received_at = monotonic()

		def wait_for_pose(self, timeout: float = POSE_TIMEOUT_SECONDS) -> None:
			"""Spin until a local pose arrives, or raise after ``timeout`` seconds."""
			deadline = monotonic() + timeout
			while monotonic() < deadline:
				rclpy.spin_once(self, timeout_sec=0.1)
				if self.current_pose is not None:
					return
			raise RuntimeError("No pose received on /ap/pose/filtered")

		def require_fresh_pose(self) -> None:
			"""Raise if local pose telemetry is absent or older than its timeout."""
			if (
				self.current_pose is None
				or monotonic() - self.pose_received_at > POSE_TIMEOUT_SECONDS
			):
				raise RuntimeError("Pose telemetry is missing or stale")

		def call_service(self, client, request, name: str, timeout: float = 10.0):
			"""Call a ROS service with a bounded wait and return its response."""
			if not client.wait_for_service(timeout_sec=timeout):
				raise RuntimeError(f"Service {name} is unavailable")
			future = client.call_async(request)
			rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
			if not future.done():
				future.cancel()
				raise RuntimeError(f"Service call timed out: {name}")
			result = future.result()
			if result is None:
				raise RuntimeError(f"Service call failed: {name}")
			return result

		def check_prearm(self) -> None:
			"""Run ArduPilot's pre-arm check and raise with its failure message."""
			result = self.call_service(
				self.prearm_client, Trigger.Request(), "/ap/prearm_check"
			)
			if not result.success:
				raise RuntimeError(f"Pre-arm check failed: {result.message}")

		def switch_mode(self, mode: int) -> None:
			"""Request an ArduPilot mode, such as ``GUIDED_MODE`` or ``LAND_MODE``."""
			request = ModeSwitch.Request()
			request.mode = mode
			result = self.call_service(self.mode_client, request, "/ap/mode_switch")
			if not result.status and result.curr_mode != mode:
				raise RuntimeError(f"Autopilot rejected mode change to {mode}")

		def arm(self) -> None:
			"""Arm the vehicle; call ``check_prearm`` and enter GUIDED first."""
			request = ArmMotors.Request()
			request.arm = True
			result = self.call_service(self.arm_client, request, "/ap/arm_motors")
			if not result.result:
				raise RuntimeError("Autopilot rejected the arm request")
			self.armed = True

		def takeoff_to_altitude(
			self,
			altitude_m: float,
			origin_z: float | None = None,
			timeout: float = 45.0,
		) -> float:
			"""Take off to ``altitude_m`` above home and return the starting Z."""
			if altitude_m <= 0:
				raise ValueError("Takeoff altitude must be greater than zero")
			self.wait_for_pose()
			self.require_fresh_pose()
			start_z = (
				self.current_pose.position.z if origin_z is None else origin_z
			)
			request = Takeoff.Request()
			request.alt = float(altitude_m)
			result = self.call_service(
				self.takeoff_client, request, "/ap/experimental/takeoff"
			)
			if not result.status:
				raise RuntimeError("Autopilot rejected the takeoff request")

			deadline = monotonic() + timeout
			while monotonic() < deadline:
				rclpy.spin_once(self, timeout_sec=0.1)
				self.require_fresh_pose()
				if (
					self.current_pose.position.z - start_z
					>= altitude_m - POSITION_TOLERANCE_M
				):
					return start_z
			raise RuntimeError("Timed out waiting to reach takeoff altitude")

		def publish_velocity(self, east: float = 0.0, north: float = 0.0) -> None:
			"""Publish an ENU velocity command in the ``map`` frame."""
			message = TwistStamped()
			message.header.stamp = self.get_clock().now().to_msg()
			message.header.frame_id = "map"
			message.twist.linear.x = east
			message.twist.linear.y = north
			self.velocity_publisher.publish(message)

		def move_to(
			self,
			target_x: float,
			target_y: float,
			timeout: float = WAYPOINT_TIMEOUT_SECONDS,
		) -> None:
			"""Move to local ENU X/Y coordinates while holding current altitude."""
			deadline = monotonic() + timeout
			while monotonic() < deadline:
				rclpy.spin_once(self, timeout_sec=0.1)
				self.require_fresh_pose()
				position = self.current_pose.position
				error_x = target_x - position.x
				error_y = target_y - position.y
				distance = (error_x * error_x + error_y * error_y) ** 0.5
				if distance <= POSITION_TOLERANCE_M:
					self.publish_velocity()
					return

				speed = min(MAX_HORIZONTAL_SPEED_MPS, 0.5 * distance)
				self.publish_velocity(
					east=speed * error_x / distance,
					north=speed * error_y / distance,
				)

			self.publish_velocity()
			raise RuntimeError("Timed out while moving to a waypoint")

		def fly_square(
			self, origin_x: float, origin_y: float, side_m: float = SQUARE_SIDE_M
		) -> None:
			"""Fly a square in local ENU coordinates, ending at its origin."""
			if side_m <= 0:
				raise ValueError("Square side length must be greater than zero")
			waypoints = (
				(origin_x + side_m, origin_y),
				(origin_x + side_m, origin_y + side_m),
				(origin_x, origin_y + side_m),
				(origin_x, origin_y),
			)
			for index, (target_x, target_y) in enumerate(waypoints, start=1):
				self.get_logger().info(f"Flying square leg {index}/4")
				self.move_to(target_x, target_y)

		def land(
			self, origin_z: float, timeout: float = LAND_TIMEOUT_SECONDS
		) -> None:
			"""Switch to LAND and wait until local altitude returns near ``origin_z``."""
			self.publish_velocity()
			self.switch_mode(LAND_MODE)
			self.armed = False
			deadline = monotonic() + timeout
			low_altitude_since = None
			while monotonic() < deadline:
				rclpy.spin_once(self, timeout_sec=0.1)
				self.require_fresh_pose()
				if self.current_pose.position.z - origin_z <= POSITION_TOLERANCE_M:
					low_altitude_since = low_altitude_since or monotonic()
					if monotonic() - low_altitude_since >= 2.0:
						self.get_logger().info("Landing altitude reached")
						return
				else:
					low_altitude_since = None
			raise RuntimeError("Timed out waiting for landing")

		def request_emergency_land(self) -> None:
			"""Best-effort LAND request for interruption or a mission failure."""
			if not self.armed:
				return
			try:
				self.publish_velocity()
				self.switch_mode(LAND_MODE)
				self.armed = False
				self.get_logger().warning("Flight interrupted; LAND mode requested")
			except Exception as exc:
				self.get_logger().error(
					f"Could not request LAND mode; use your RC/GCS failsafe: {exc}"
				)

		def run_square_mission(
			self,
			altitude_m: float = TAKEOFF_ALTITUDE_M,
			side_m: float = SQUARE_SIDE_M,
			confirm: bool = True,
		) -> None:
			"""Check, arm, take off, fly a square, return, and land."""
			self.get_logger().info("Waiting for local pose telemetry")
			self.wait_for_pose()
			self.require_fresh_pose()
			origin = self.current_pose.position
			origin_x, origin_y, origin_z = origin.x, origin.y, origin.z
			self.check_prearm()
			if confirm and input("Type FLY to arm and start: ").strip() != "FLY":
				self.get_logger().info("Flight cancelled")
				return

			self.switch_mode(GUIDED_MODE)
			self.arm()
			self.get_logger().info(f"Taking off to {altitude_m:.1f} m")
			self.takeoff_to_altitude(altitude_m, origin_z=origin_z)
			self.fly_square(origin_x, origin_y, side_m=side_m)
			self.get_logger().info("Back at the starting position; switching to LAND")
			self.land(origin_z=origin_z)

	return FlightNode()


def main() -> int:
	"""Run the default supervised square-flight mission as a script."""
	try:
		import rclpy
	except ImportError as exc:
		print(f"A required ROS 2 package is unavailable: {exc}", file=sys.stderr)
		return 1

	args = sys.argv[1:]
	confirm = "--yes" not in args
	ros_args = [argument for argument in args if argument != "--yes"]
	initialized = False
	node = None
	try:
		rclpy.init(args=ros_args)
		initialized = True
		node = create_flight_node()
		node.run_square_mission(confirm=confirm)
		return 0
	except KeyboardInterrupt:
		if node is not None:
			node.request_emergency_land()
		print("Flight script interrupted", file=sys.stderr)
		return 130
	except Exception as exc:
		if node is not None:
			node.request_emergency_land()
		print(f"Flight failed: {exc}", file=sys.stderr)
		return 1
	finally:
		if node is not None:
			node.destroy_node()
		if initialized and rclpy.ok():
			rclpy.shutdown()


if __name__ == "__main__":
	raise SystemExit(main())
