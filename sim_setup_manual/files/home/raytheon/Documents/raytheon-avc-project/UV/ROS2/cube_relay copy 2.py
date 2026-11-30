#!/usr/bin/env python3
"""Find a cube using a TF-localized copter and relay its GPS target to a rover.
"""

import argparse
import math
import os
import sys
from datetime import datetime
from pathlib import Path
from threading import Event, Thread
from time import monotonic

from pymavlink import mavutil

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "code"))

from MAVlink import ArduPilotController
from logger import error, log, warning
from rover import ArduRoverController, ROVER_MODE_MAPPING

from camera_viewer import image_message_to_bgr, load_camera_tools


DEFAULT_TOPIC = "/camera/image"
TAKEOFF_ALTITUDE_M = 5.0
PUBLISHER_DISCOVERY_TIMEOUT_SECONDS = 20.0
DETECTION_TIMEOUT_SECONDS = 60.0
TARGET_STALE_SECONDS = 1.0
COLOR_CHOICES = ("Red", "Yellow", "Blue", "White", "Black")
SEARCH_MAX_DIMENSION_M = 10.0
SEARCH_STEP_M = 1.0
SEARCH_DWELL_SECONDS = 2.0
AUTO_PROBE_M = 1.0
AUTO_MAX_OFFSET_M = 3.0
AUTO_MAX_STEP_M = 0.75
AUTO_WAYPOINT_TOLERANCE_M = 0.15
AUTO_MIN_STEP_M = 0.05
AUTO_MAX_CORRECTIONS = 6
AUTO_CENTER_TOLERANCE_PX = 35.0
AUTO_BASELINE_DRIFT_PX = 30.0
AUTO_MAX_SAMPLE_SPREAD_PX = 20.0
AUTO_STABILIZATION_TIMEOUT_SECONDS = 12.0
AUTO_STABLE_DURATION_SECONDS = 1.0
AUTO_MAX_TILT_DEGREES = 5.0
AUTO_MAX_HORIZONTAL_SPEED_MPS = 0.25
AUTO_MAX_VERTICAL_SPEED_MPS = 0.2
AUTO_TELEMETRY_STALE_SECONDS = 1.0
AUTO_MIN_ALTITUDE_M = 1.5
AUTO_MAX_ALTITUDE_M = 8.0
MIN_TARGET_AREA_PX = 35
MIN_TARGET_AREA_FRACTION = 0.00025
RECORDING_FPS = 30.0


def multiply_quaternions(
	left: tuple[float, float, float, float],
	right: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
	"""Multiply quaternions in (w, x, y, z) order."""
	lw, lx, ly, lz = left
	rw, rx, ry, rz = right
	return (
		lw * rw - lx * rx - ly * ry - lz * rz,
		lw * rx + lx * rw + ly * rz - lz * ry,
		lw * ry - lx * rz + ly * rw + lz * rx,
		lw * rz + lx * ry - ly * rx + lz * rw,
	)


def ros_enu_flu_to_local_frd_quaternion(
	x: float, y: float, z: float, w: float
) -> tuple[float, float, float, float]:
	"""Convert a ROS map/ENU and base_link/FLU attitude to NED/FRD."""
	norm = math.sqrt(w * w + x * x + y * y + z * z)
	if not math.isfinite(norm) or norm < 1e-9:
		raise ValueError("Drone TF contains an invalid orientation quaternion")
	enu_flu = (w / norm, x / norm, y / norm, z / norm)
	ned_enu = (0.0, math.sqrt(0.5), math.sqrt(0.5), 0.0)
	flu_frd = (0.0, 1.0, 0.0, 0.0)
	local_frd_body_frd = multiply_quaternions(
		multiply_quaternions(ned_enu, enu_flu), flu_frd
	)
	return tuple(value / math.sqrt(sum(v * v for v in local_frd_body_frd))
		for value in local_frd_body_frd)


def rotate_vector(
	quaternion: tuple[float, float, float, float],
	vector: tuple[float, float, float],
) -> tuple[float, float, float]:
	"""Rotate a vector by a (w, x, y, z) quaternion."""
	w, x, y, z = quaternion
	rotated = multiply_quaternions(
		multiply_quaternions(quaternion, (0.0, *vector)),
		(w, -x, -y, -z),
	)
	return rotated[1], rotated[2], rotated[3]


def local_displacement(
	start: tuple[float, float, float], end: tuple[float, float, float]
) -> tuple[float, float]:
	"""Return east/north displacement in metres between local ExternalNav poses."""
	return end[0] - start[0], end[1] - start[1]


def rectangle_search_points(
	width_m: float, height_m: float, spacing_m: float = SEARCH_STEP_M
) -> list[tuple[float, float]]:
	"""Return a centered lawnmower path, excluding the takeoff position."""
	east_intervals = max(1, math.ceil(width_m / spacing_m))
	north_intervals = max(1, math.ceil(height_m / spacing_m))
	east_offsets = [
		-width_m / 2.0 + width_m * index / east_intervals
		for index in range(east_intervals + 1)
	]
	north_offsets = [
		-height_m / 2.0 + height_m * index / north_intervals
		for index in range(north_intervals + 1)
	]
	return [
		(east, north)
		for row, north in enumerate(north_offsets)
		for east in (east_offsets if row % 2 == 0 else reversed(east_offsets))
		if math.hypot(east, north) > 1e-6
	]


def main() -> int:
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument("color", choices=COLOR_CHOICES, help="cube color to find")
	parser.add_argument(
		"--topic",
		default=DEFAULT_TOPIC,
		help=f"ROS 2 sensor_msgs/Image topic (default: {DEFAULT_TOPIC})",
	)
	parser.add_argument(
		"--slam-map-frame",
		default="map",
		help="map frame used by the drone odometry TF (default: map)",
	)
	parser.add_argument(
		"--slam-drone-frame",
		default="base_link",
		help=(
			"drone body frame in TF; this must be the drone, not r1_rover/base_link "
			"(default: base_link)"
		),
	)
	parser.add_argument(
		"--drone-connection",
		default="udpin:0.0.0.0:14550",
		help="pymavlink connection string for the ArduCopter",
	)
	parser.add_argument(
		"--rover-connection",
		default="udpin:0.0.0.0:14560",
		help="pymavlink connection string for the ArduRover",
	)
	parser.add_argument(
		"--rover-system-id",
		type=int,
		default=2,
		help="MAVLink system ID of the rover",
	)
	parser.add_argument(
		"--auto-center",
		action="store_true",
		help=(
			"calibrate with 1 m east/north probes, then center with moves "
			"bounded to 0.75 m each and 3 m total"
		),
	)
	parser.add_argument(
		"--search-x",
		type=float,
		metavar="METERS",
		help=(
			"search rectangle east-west width in meters (requires --search-y; "
			f"maximum {SEARCH_MAX_DIMENSION_M:g} m)"
		),
	)
	parser.add_argument(
		"--search-y",
		type=float,
		metavar="METERS",
		help=(
			"search rectangle north-south height in meters (requires --search-x; "
			f"maximum {SEARCH_MAX_DIMENSION_M:g} m)"
		),
	)
	parser.add_argument(
		"--record",
		nargs="?",
		const="auto",
		metavar="MP4",
		help=(
			"record the annotated camera feed; without a path, save a timestamped "
			"MP4 under UV/ROS2/recordings/"
		),
	)
	args = parser.parse_args()
	if not 1 <= args.rover_system_id <= 255:
		parser.error("--rover-system-id must be between 1 and 255")
	if (args.search_x is None) != (args.search_y is None):
		parser.error("--search-x and --search-y must be provided together")
	if args.search_x is not None and args.search_y is not None:
		if any(
			not math.isfinite(value)
			or not 0.0 < value <= SEARCH_MAX_DIMENSION_M
			for value in (args.search_x, args.search_y)
		):
			parser.error(
				f"search dimensions must be greater than 0 and no more than "
				f"{SEARCH_MAX_DIMENSION_M:g} meters"
			)

	try:
		if not os.environ.get("QT_QPA_FONTDIR"):
			system_font_dir = Path("/usr/share/fonts/truetype/dejavu")
			if system_font_dir.is_dir():
				os.environ["QT_QPA_FONTDIR"] = str(system_font_dir)
		import cv2
		import numpy as np
		import rclpy
		from rclpy.executors import SingleThreadedExecutor
		from rclpy.parameter import Parameter
		from tf2_ros import Buffer, TransformException, TransformListener
		from rclpy.qos import qos_profile_sensor_data
		from sensor_msgs.msg import Image
		camera_tools = load_camera_tools()
	except ImportError as exc:
		error(
			f"A required ROS 2, image, or MAVLink package is unavailable: {exc}",
		)
		return 1

	initialized = False
	node = None
	drone = None
	rover = None
	rover_drive_thread = None
	rover_stop_event = None
	tf_node = None
	tf_executor = None
	tf_thread = None
	video_writer = [None]
	recording_error = [None]
	recording_path = None
	if args.record is not None:
		recording_path = (
			Path(__file__).resolve().parent
			/ "recordings"
			/ f"cube_relay_{datetime.now():%Y%m%d_%H%M%S}.mp4"
			if args.record == "auto"
			else Path(args.record)
		)
	try:
		if recording_path is not None:
			recording_path.parent.mkdir(parents=True, exist_ok=True)
			log(f"Recording annotated camera feed to {recording_path}")
		rclpy.init()
		initialized = True
		node = rclpy.create_node("cube_relay")
		window_name = f"Cube target: {args.color}"
		latest_target = [None]
		last_target_at = [0.0]
		frame_received = [False]
		image_size = [None]
		sample_collector = [None]
		largest_mask_pixels = [0]
		minimum_target_area = [MIN_TARGET_AREA_PX]

		def display_target(message: Image) -> None:
			try:
				frame = image_message_to_bgr(message, np, cv2)
				mask = camera_tools.color_mask(
					frame, camera_tools.COLOR_RANGES[args.color]
				)
				height, width = frame.shape[:2]
				minimum_target_area[0] = max(
					MIN_TARGET_AREA_PX,
					int(width * height * MIN_TARGET_AREA_FRACTION),
				)
				largest_mask_pixels[0] = max(
					largest_mask_pixels[0], int(np.count_nonzero(mask))
				)
				detections = camera_tools.find_blobs(
					mask, args.color, min_area=minimum_target_area[0]
				)
			except (ValueError, BufferError, TypeError) as exc:
				error(f"Could not process camera image: {exc}")
				return

			height, width = frame.shape[:2]
			image_size[0] = (width, height)
			image_center = (width / 2.0, height / 2.0)
			target = min(
				detections,
				key=lambda detection: math.dist(detection["center"], image_center),
				default=None,
			)
			latest_target[0] = target
			last_target_at[0] = monotonic() if target is not None else 0.0
			if sample_collector[0] is not None:
				sample_collector[0].append(
					target["center"] if target is not None else None
				)
			for detection in detections:
				x, y, box_width, box_height = detection["box"]
				is_target = detection is target
				color = (0, 255, 0) if is_target else (0, 190, 255)
				cv2.rectangle(
					frame,
					(x, y),
					(x + box_width, y + box_height),
					color,
					2,
				)
				label = f"{args.color} target" if is_target else args.color
				cv2.putText(
					frame,
					label,
					(x, max(20, y - 8)),
					cv2.FONT_HERSHEY_SIMPLEX,
					0.6,
					color,
					2,
				)
			if recording_path is not None and recording_error[0] is None:
				if video_writer[0] is None:
					writer = cv2.VideoWriter(
						str(recording_path),
						cv2.VideoWriter_fourcc(*"mp4v"),
						RECORDING_FPS,
						(width, height),
					)
					if writer.isOpened():
						video_writer[0] = writer
						log("Camera recording started")
					else:
						writer.release()
						recording_error[0] = (
							f"Could not open MP4 recording file {recording_path}"
						)
						error(recording_error[0])
				if video_writer[0] is not None:
					video_writer[0].write(frame)
			if not frame_received[0]:
				log(f"Receiving images from {args.topic}")
				frame_received[0] = True
			cv2.imshow(window_name, frame)
			cv2.imshow(f"{window_name} color mask", mask)

		def wait_for_target_center() -> tuple[float, float]:
			samples = []
			sample_collector[0] = samples
			sample_started_at = monotonic()
			deadline = monotonic() + 3.0
			try:
				while (
					rclpy.ok()
					and monotonic() < deadline
					and (
						len(samples) < 8
						or monotonic() - sample_started_at < 0.5
					)
				):
					rclpy.spin_once(node, timeout_sec=0.02)
					if cv2.waitKey(1) & 0xFF == ord("q"):
						raise KeyboardInterrupt
			finally:
				sample_collector[0] = None
			valid_samples = [sample for sample in samples if sample is not None]
			if len(valid_samples) < 6:
				raise RuntimeError("Cube target was lost or camera frames became stale")
			points = np.asarray(valid_samples, dtype=float)
			center = np.median(points, axis=0)
			spread = np.linalg.norm(points - center, axis=1)
			stable_points = points[spread <= AUTO_MAX_SAMPLE_SPREAD_PX]
			minimum_stable_samples = math.ceil(len(points) * 0.75)
			if len(stable_points) < minimum_stable_samples:
				raise RuntimeError(
					"Cube image position is unstable; "
					f"only {len(stable_points)} of {len(points)} samples were within "
					f"{AUTO_MAX_SAMPLE_SPREAD_PX:.0f} px of the median"
				)
			center = np.median(stable_points, axis=0)
			return float(center[0]), float(center[1])

		def wait_for_stable_and_level() -> None:
			deadline = monotonic() + AUTO_STABILIZATION_TIMEOUT_SECONDS
			stable_since = None
			attitude = None
			attitude_at = 0.0
			velocity = None
			velocity_at = 0.0
			status = "waiting for fresh attitude and velocity telemetry"
			node.get_logger().info(
				"Waiting for the copter to level and stabilize before sampling"
			)
			while rclpy.ok() and monotonic() < deadline:
				message = drone.connection.recv_match(
					blocking=True,
					timeout=0.1,
				)
				now = monotonic()
				if (
					message is not None
					and message.get_srcSystem() == drone.target_system
				):
					message_type = message.get_type()
					if message_type == "ATTITUDE":
						attitude = (message.roll, message.pitch)
						attitude_at = now
					elif message_type == "LOCAL_POSITION_NED":
						velocity = (message.vx, message.vy, message.vz)
						velocity_at = now
					elif message_type == "HEARTBEAT":
						drone._heartbeat = message
						drone._armed = bool(
							message.base_mode
							& mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
						)
						guided_mode = (
							drone.connection.mode_mapping() or {}
						).get("GUIDED")
						if not drone._armed or message.custom_mode != guided_mode:
							raise RuntimeError(
								"Copter left armed GUIDED mode while stabilizing"
							)

				telemetry_fresh = (
					attitude is not None
					and velocity is not None
					and now - attitude_at <= AUTO_TELEMETRY_STALE_SECONDS
					and now - velocity_at <= AUTO_TELEMETRY_STALE_SECONDS
				)
				if telemetry_fresh:
					tilt_degrees = math.degrees(
						max(abs(attitude[0]), abs(attitude[1]))
					)
					horizontal_speed = math.hypot(velocity[0], velocity[1])
					vertical_speed = abs(velocity[2])
					is_stable_and_level = (
						tilt_degrees <= AUTO_MAX_TILT_DEGREES
						and horizontal_speed <= AUTO_MAX_HORIZONTAL_SPEED_MPS
						and vertical_speed <= AUTO_MAX_VERTICAL_SPEED_MPS
					)
					if is_stable_and_level:
						if stable_since is None:
							stable_since = now
						elif now - stable_since >= AUTO_STABLE_DURATION_SECONDS:
							node.get_logger().info(
								"Copter is level and stable; sampling camera"
							)
							return
						status = "level and within the speed limits"
					else:
						stable_since = None
						status = (
							f"tilt={tilt_degrees:.1f} deg, "
							f"horizontal_speed={horizontal_speed:.2f} m/s, "
							f"vertical_speed={vertical_speed:.2f} m/s"
						)
				else:
					stable_since = None
					status = "waiting for fresh attitude and velocity telemetry"

				rclpy.spin_once(node, timeout_sec=0.0)
				if cv2.waitKey(1) & 0xFF == ord("q"):
					raise KeyboardInterrupt

			raise TimeoutError(
				"Copter did not remain level and stable for "
				f"{AUTO_STABLE_DURATION_SECONDS:.1f} seconds within "
				f"{AUTO_STABILIZATION_TIMEOUT_SECONDS:.0f} seconds; last status: {status}"
			)

		def wait_for_target_at_position(timeout: float) -> bool:
			latest_target[0] = None
			last_target_at[0] = 0.0
			deadline = monotonic() + timeout
			while rclpy.ok() and monotonic() < deadline:
				rclpy.spin_once(node, timeout_sec=0.02)
				if (
					latest_target[0] is not None
					and monotonic() - last_target_at[0] <= TARGET_STALE_SECONDS
				):
					return True
				if cv2.waitKey(1) & 0xFF == ord("q"):
					raise KeyboardInterrupt
			return False

		def search_rectangle() -> bool:
			points = rectangle_search_points(args.search_x, args.search_y)
			log(
				f"Searching a {args.search_x:g} m by {args.search_y:g} m rectangle "
				f"centered on takeoff, with up to {SEARCH_STEP_M:g} m between "
				"waypoints. Keep the area clear."
			)
			for index, (east_m, north_m) in enumerate(points, start=1):
				drone.move_to(east_m, north_m, 0.0)
				drone.hover()
				if wait_for_target_at_position(SEARCH_DWELL_SECONDS):
					log(
						f"Found a {args.color} candidate at search waypoint "
						f"{index}/{len(points)}."
					)
					return True
			drone.move_to(0.0, 0.0, 0.0)
			drone.hover()
			return False

		def move_and_observe(
			east_m: float, north_m: float
		) -> tuple[tuple[float, float], tuple[float, float, float]]:
			if math.hypot(east_m, north_m) > AUTO_MAX_OFFSET_M:
				raise RuntimeError(
					f"Auto-center limit is {AUTO_MAX_OFFSET_M:.1f} m from its start point"
				)
			drone.move_to(
				east_m,
				north_m,
				0.0,
				horizontal_tolerance_m=AUTO_WAYPOINT_TOLERANCE_M,
			)
			drone.hover()
			wait_for_stable_and_level()
			return wait_for_target_center(), drone.current_position()

		def auto_center() -> bool:
			if not drone._armed:
				raise RuntimeError("Copter is no longer armed; auto-centering stopped")
			position = drone.current_position()
			if not AUTO_MIN_ALTITUDE_M <= position[2] <= AUTO_MAX_ALTITUDE_M:
				raise RuntimeError(
					f"Auto-center altitude must be between {AUTO_MIN_ALTITUDE_M:.1f} "
					f"and {AUTO_MAX_ALTITUDE_M:.1f} m; current altitude is {position[2]:.2f} m"
				)
			log(
				f"Auto-center will probe up to {AUTO_PROBE_M:.1f} m in each "
				f"horizontal axis and stay within {AUTO_MAX_OFFSET_M:.1f} m of "
				f"the starting point, with a {AUTO_WAYPOINT_TOLERANCE_M:.2f} m "
				"horizontal waypoint tolerance using local ExternalNav position. "
				"Keep the area clear."
			)

			drone.capture_movement_origin()
			wait_for_stable_and_level()
			baseline = wait_for_target_center()
			width, height = image_size[0]
			image_center = np.asarray((width / 2.0, height / 2.0))
			baseline_point = np.asarray(baseline)

			east_start = drone.current_position()
			east_point, east_position = move_and_observe(AUTO_PROBE_M, 0.0)
			east_baseline, _ = move_and_observe(0.0, 0.0)
			if math.dist(east_baseline, baseline) > AUTO_BASELINE_DRIFT_PX:
				raise RuntimeError("East probe did not return to a stable visual baseline")
			north_start = drone.current_position()
			north_point, north_position = move_and_observe(0.0, AUTO_PROBE_M)
			north_baseline, _ = move_and_observe(0.0, 0.0)
			if math.dist(north_baseline, baseline) > AUTO_BASELINE_DRIFT_PX:
				raise RuntimeError("North probe did not return to a stable visual baseline")

			world_probes = np.column_stack(
				(
					local_displacement(east_start, east_position),
					local_displacement(north_start, north_position),
				)
			)
			world_condition = float(np.linalg.cond(world_probes))
			if (
				world_probes[0, 0] < 0.25
				or world_probes[1, 1] < 0.25
				or not math.isfinite(world_condition)
				or world_condition > 15.0
			):
				raise RuntimeError(
					"ExternalNav did not verify distinct east and north probe movements; "
					"auto-centering stopped"
				)
			pixel_probes = np.column_stack(
				(
					np.asarray(east_point) - baseline_point,
					np.asarray(north_point) - np.asarray(east_baseline),
				)
			)
			jacobian = pixel_probes @ np.linalg.inv(world_probes)
			condition = float(np.linalg.cond(jacobian))
			if not math.isfinite(condition) or condition > 25.0:
				raise RuntimeError(
					"Camera response to east/north probes is ambiguous; "
					"auto-centering stopped"
				)

			current_east = 0.0
			current_north = 0.0
			for _ in range(AUTO_MAX_CORRECTIONS + 1):
				target_point = np.asarray(wait_for_target_center())
				pixel_error = image_center - target_point
				if float(np.linalg.norm(pixel_error)) <= AUTO_CENTER_TOLERANCE_PX:
					drone.hover()
					log("Cube is centered within the configured image tolerance.")
					return True

				movement = np.linalg.solve(jacobian, pixel_error)
				step_length = float(np.linalg.norm(movement))
				if step_length < AUTO_MIN_STEP_M:
					raise RuntimeError(
						"Remaining visual error requires a move smaller than the "
						f"auto-center minimum step of {AUTO_MIN_STEP_M:.2f} m"
					)
				if step_length > AUTO_MAX_STEP_M:
					movement *= AUTO_MAX_STEP_M / step_length
				next_east = current_east + float(movement[0])
				next_north = current_north + float(movement[1])
				if math.hypot(next_east, next_north) > AUTO_MAX_OFFSET_M:
					raise RuntimeError(
					"Cube is outside the auto-center movement limit; stopping"
				)
				move_and_observe(next_east, next_north)
				current_east = next_east
				current_north = next_north

			raise RuntimeError(
				f"Cube was not centered after {AUTO_MAX_CORRECTIONS} corrections"
			)

		node.create_subscription(
			Image, args.topic, display_target, qos_profile_sensor_data
		)
		node.get_logger().info(
			f"Finding a {args.color} cube on {args.topic}; press q to cancel"
		)
		deadline = monotonic() + PUBLISHER_DISCOVERY_TIMEOUT_SECONDS
		while rclpy.ok() and monotonic() < deadline:
			publishers = node.get_publishers_info_by_topic(args.topic)
			if publishers:
				publisher_types = {publisher.topic_type for publisher in publishers}
				if publisher_types != {"sensor_msgs/msg/Image"}:
					raise RuntimeError(
						f"{args.topic} publisher type(s) {', '.join(sorted(publisher_types))}; "
						"expected sensor_msgs/msg/Image"
					)
				break
			rclpy.spin_once(node, timeout_sec=0.1)
		else:
			raise TimeoutError(
				f"No camera publisher discovered on {args.topic} within "
				f"{PUBLISHER_DISCOVERY_TIMEOUT_SECONDS:g} seconds"
			)
		if recording_path is not None:
			recording_deadline = monotonic() + 3.0
			while (
				rclpy.ok()
				and video_writer[0] is None
				and recording_error[0] is None
				and monotonic() < recording_deadline
			):
				rclpy.spin_once(node, timeout_sec=0.02)
				cv2.waitKey(1)
			if recording_error[0] is not None:
				raise RuntimeError(recording_error[0])
			if video_writer[0] is None:
				raise TimeoutError(
					"No camera frame received to start recording; copter was not armed"
				)

		drone = ArduPilotController(args.drone_connection)
		if drone._heartbeat.type != mavutil.mavlink.MAV_TYPE_QUADROTOR:
			vehicle_type = drone._heartbeat.type
			drone.connection.close()
			drone = None
			raise RuntimeError(
				f"Drone connection selected MAV_TYPE {vehicle_type}, "
				"not MAV_TYPE_QUADROTOR"
			)
		rover = ArduRoverController(
			args.rover_connection, system_id=args.rover_system_id
		)
		if drone.target_system == rover.target_system:
			raise RuntimeError("Drone and rover resolved to the same MAVLink system ID")
		tf_node = rclpy.create_node("cube_relay_external_nav")
		tf_node.set_parameters([Parameter("use_sim_time", value=True)])
		tf_buffer = Buffer()
		tf_listener = TransformListener(tf_buffer, tf_node)
		external_nav_ready = Event()
		previous_external_pose = [None]
		last_tf_warning_at = [0.0]

		def publish_external_nav() -> None:
			try:
				transform = tf_buffer.lookup_transform(
					args.slam_map_frame,
					args.slam_drone_frame,
					rclpy.time.Time(),
				)
				transform_stamp = rclpy.time.Time.from_msg(
					transform.header.stamp,
					clock_type=tf_node.get_clock().clock_type,
				)
				transform_age = (
					tf_node.get_clock().now() - transform_stamp
				).nanoseconds
				if transform_age < 0 or transform_age > 500_000_000:
					raise ValueError(
						f"Drone TF is stale by {transform_age / 1e9:.2f} seconds"
					)
				translation = transform.transform.translation
				position = (translation.y, translation.x, -translation.z)
				orientation = transform.transform.rotation
				quaternion = ros_enu_flu_to_local_frd_quaternion(
					orientation.x,
					orientation.y,
					orientation.z,
					orientation.w,
				)

				now = monotonic()
				velocity_body_frd = (0.0, 0.0, 0.0)
				previous = previous_external_pose[0]
				if previous is not None:
					previous_at, previous_position = previous
					elapsed = now - previous_at
					if 0.0 < elapsed <= 0.5:
						velocity_local_frd = tuple(
							(current - earlier) / elapsed
							for current, earlier in zip(position, previous_position)
						)
						w, x, y, z = quaternion
						velocity_body_frd = rotate_vector(
							(w, -x, -y, -z), velocity_local_frd
						)

				drone.send_external_odometry(
					position,
					quaternion,
					velocity_body_frd,
				)
				previous_external_pose[0] = (now, position)
				external_nav_ready.set()
			except (TransformException, ValueError, OSError, RuntimeError) as exc:
				now = monotonic()
				if now - last_tf_warning_at[0] >= 3.0:
					tf_node.get_logger().warning(
						f"ExternalNav waiting for a fresh "
						f"{args.slam_map_frame} -> {args.slam_drone_frame} TF: {exc}"
					)
					last_tf_warning_at[0] = now

		tf_node.create_timer(0.05, publish_external_nav)
		tf_executor = SingleThreadedExecutor()
		tf_executor.add_node(tf_node)
		tf_thread = Thread(
			target=tf_executor.spin,
			name="drone-external-nav-tf",
			daemon=True,
		)
		tf_thread.start()
		tf_deadline = monotonic() + 10.0
		while (
			rclpy.ok()
			and not external_nav_ready.is_set()
			and monotonic() < tf_deadline
		):
			external_nav_ready.wait(0.05)
		if not external_nav_ready.is_set():
			raise TimeoutError(
				f"No fresh drone TF from {args.slam_map_frame} to "
				f"{args.slam_drone_frame}; refusing to arm"
			)

		log(
			f"The copter will arm and take off to {TAKEOFF_ALTITUDE_M:g} m "
			"using local ExternalNav pose before cube detection. "
			"Clear the launch area and keep a pilot ready to take over."
		)
		log(
			"GPS is used only to provide the existing rover destination; "
			"copter movement uses the local ExternalNav pose."
		)
		warning(
			"Warning: the drone's map -> base_link TF is ground-truth odometry, "
			"not SLAM-corrected, so this is GPS-independent simulation navigation "
			"rather than a real-world SLAM solution."
		)
		log(
			"ExternalNav parameters are written to the copter; GPS remains enabled "
			"but is not selected in EKF source set 2. The rover waypoint still uses GPS."
		)
		log(
			"If VISO_TYPE is not already 3, this run will set it and stop; "
			"restart/relaunch the autopilot, then run the relay again."
		)
		if args.search_x is not None and args.search_y is not None:
			log(
				f"If the cube is not initially visible, it will search a "
				f"{args.search_x:g} m by {args.search_y:g} m rectangle."
			)
		log(
			"Press enter to configure ExternalNav (VISO_TYPE=3 and EKF source "
			"set 2) and start; Ctrl-C cancels."
		)
		input()
		drone.configure_external_nav()
		drone.select_navigation_source("vision")
		drone.current_position()
		drone.takeoff(TAKEOFF_ALTITUDE_M)
		takeoff_position = drone.capture_movement_origin()
		log(
			f"Copter reached takeoff altitude: {takeoff_position[2]:.2f} m. "
			f"Searching for a {args.color} cube."
		)
		latest_target[0] = None
		settle_deadline = monotonic() + 0.5
		while rclpy.ok() and monotonic() < settle_deadline:
			rclpy.spin_once(node, timeout_sec=0.02)
			if cv2.waitKey(1) & 0xFF == ord("q"):
				return 0

		search_enabled = args.search_x is not None and args.search_y is not None
		target_found = wait_for_target_at_position(
			SEARCH_DWELL_SECONDS if search_enabled else DETECTION_TIMEOUT_SECONDS
		)
		if not target_found and search_enabled:
			target_found = search_rectangle()
		if not target_found:
			search_scope = (
				"the initial view and configured search"
				if search_enabled
				else f"{DETECTION_TIMEOUT_SECONDS:g} seconds"
			)
			raise TimeoutError(
				f"No {args.color} cube-like target detected within "
				f"{search_scope}. Largest segmented "
				f"{args.color} mask: {largest_mask_pixels[0]} pixels; "
				f"minimum blob area: {minimum_target_area[0]} pixels. "
				"Check the color mask window, lighting, and camera topic."
			)

		log(
			f"Found a {args.color} candidate. The highlighted blob nearest the "
			"image center is only an image-space selection, not a measured range."
		)

		if args.auto_center:
			if not auto_center():
				return 0
		else:
			log(
				"Manually position the already-flying drone directly above the "
				"highlighted cube using your normal flight controls. The view stays "
				"live. Press h only when you have verified alignment; press q to cancel."
			)
			while rclpy.ok():
				rclpy.spin_once(node, timeout_sec=0.02)
				key = cv2.waitKey(1) & 0xFF
				if key == ord("q"):
					return 0
				if key == ord("h"):
					if (
						latest_target[0] is None
						or monotonic() - last_target_at[0] > TARGET_STALE_SECONDS
					):
						warning("No fresh target is visible; hover was not requested.")
						continue
					drone.hover()
					break
			else:
				return 0
		rover.arm()

		latitude, longitude, altitude = drone.current_gps_position()
		log(
			f"GPS rover destination from copter: lat={latitude:.7f}, "
			f"lon={longitude:.7f}, relative_alt={altitude:.2f} m"
		)
		rover_started = Event()
		rover_stopped = Event()
		rover_stop_event = Event()
		rover_drive_errors = []

		def drive_rover_to_cube() -> None:
			try:
				rover.move_to_gps(
					latitude,
					longitude,
					on_started=rover_started.set,
					stop_event=rover_stop_event,
				)
				rover_stopped.set()
			except Exception as exc:
				rover_drive_errors.append(exc)
				try:
					if (
						rover._armed
						and (
							rover._heartbeat is None
							or rover._heartbeat.custom_mode
							!= ROVER_MODE_MAPPING["HOLD"]
						)
					):
						rover.hold()
					rover_stopped.set()
				except Exception as stop_exc:
					rover_drive_errors.append(stop_exc)

		rover_drive_thread = Thread(
			target=drive_rover_to_cube,
			name="rover-waypoint",
		)
		rover_drive_thread.start()
		start_deadline = monotonic() + 5.0
		while not rover_started.wait(0.05):
			if not rover_drive_thread.is_alive():
				if rover_drive_errors:
					raise rover_drive_errors[0]
				raise RuntimeError("Rover movement ended before sending its waypoint")
			if monotonic() >= start_deadline:
				rover_stop_event.set()
				rover_drive_thread.join()
				if rover_drive_errors:
					raise rover_drive_errors[0]
				raise TimeoutError("Rover did not start its waypoint within 5 seconds")

		log("Rover is heading to the cube; holding the copter until the rover stops.")
		while rover_drive_thread.is_alive():
			rover_drive_thread.join(timeout=0.05)
			rclpy.spin_once(node, timeout_sec=0.0)
			if cv2.waitKey(1) & 0xFF == ord("q"):
				rover_stop_event.set()
		if not rover_stopped.is_set():
			raise RuntimeError(
				"Could not confirm the rover stopped; copter will remain over the "
				"cube and request LAND during cleanup"
			)
		if rover_drive_errors:
			error(
				f"Rover stopped before reaching the cube: {rover_drive_errors[0]}",
			)

		log("Rover has stopped; returning the copter to takeoff position.")
		return_origin = drone.capture_movement_origin()
		home_east, home_north = local_displacement(return_origin, takeoff_position)
		home_up = takeoff_position[2] - return_origin[2]
		drone.move_to(home_east, home_north, home_up)
		drone.land()
		log("Copter returned to takeoff position; LAND mode requested.")
		if rover_drive_errors:
			raise rover_drive_errors[0]
		log("Rover reached the drone's GPS-reported destination.")
		return 0
	except (EOFError, KeyboardInterrupt):
		log("Cube relay cancelled by operator.")
		return 0
	except (RuntimeError, TimeoutError, OSError, ValueError) as exc:
		error(f"Cube relay failed: {exc}")
		return 1
	finally:
		if rover_stop_event is not None:
			rover_stop_event.set()
		if rover_drive_thread is not None:
			rover_drive_thread.join()
		if tf_executor is not None:
			tf_executor.shutdown(timeout_sec=2.0)
		if tf_thread is not None:
			tf_thread.join(timeout=2.0)
		if tf_node is not None:
			tf_node.destroy_node()
		if video_writer[0] is not None:
			video_writer[0].release()
			log(f"Camera recording saved to {recording_path}")
		if rover is not None:
			rover.close()
		if drone is not None:
			drone.close()
		if node is not None:
			node.destroy_node()
		if initialized and rclpy.ok():
			rclpy.shutdown()
		if "cv2" in locals():
			cv2.destroyAllWindows()


if __name__ == "__main__":
	raise SystemExit(main())