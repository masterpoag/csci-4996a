#!/usr/bin/env python3
"""Find a cube with a TF-localized copter and guide a rover to it by camera."""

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
DEFAULT_ROVER_CAMERA_TOPIC = "/r1_rover/camera/image"
TAKEOFF_ALTITUDE_M = 5.0
PUBLISHER_DISCOVERY_TIMEOUT_SECONDS = 20.0
DETECTION_TIMEOUT_SECONDS = 15.0
TARGET_STALE_SECONDS = 1.0
ROVER_TARGET_STALE_SECONDS = 1.0
COLOR_CHOICES = ("Red", "Yellow", "Blue", "White", "Black")
SEARCH_MAX_DIMENSION_M = 10.0
SEARCH_STEP_M = 1.0
SEARCH_DWELL_SECONDS = 2.0
ROVER_SEARCH_DIMENSION_M = 2.0
AUTO_PROBE_M = 1.0
AUTO_MIN_CALIBRATION_PROBE_M = 0.25
AUTO_MAX_OFFSET_M = 3.0
AUTO_MAX_STEP_M = 0.75
AUTO_WAYPOINT_TOLERANCE_M = 0.15
AUTO_MIN_STEP_M = 0.05
AUTO_MAX_CORRECTIONS = 6
AUTO_MAX_STALL_CORRECTIONS = 3
AUTO_CENTER_TOLERANCE_PX = 20.0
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
ROVER_VISUAL_STEP_M = 0.35
ROVER_VISUAL_MAX_DISTANCE_M = 3.0
ROVER_POST_TARGET_ADVANCE_M = 0.0
ROVER_STOP_WIDTH_FRACTION = 0.15
ROVER_CENTER_TOLERANCE_FRACTION = 0.05
ROVER_CAMERA_HORIZONTAL_FOV_DEGREES = 70.0
ROVER_TARGET_TRIGGER_WIDTH_FRACTION = 0.12
ROVER_TARGET_SCAN_STEP_DEGREES = 45.0
ROVER_TARGET_SCAN_TOLERANCE_DEGREES = 8.0
ROVER_TARGET_SCAN_TIMEOUT_SECONDS = 10.0
ROVER_OBSTACLE_TRIGGER_WIDTH_FRACTION = 0.15
ROVER_OBSTACLE_GROWTH_DELTA_FRACTION = 0.015
ROVER_OBSTACLE_STOP_WIDTH_FRACTION = 0.20
ROVER_OBSTACLE_PATH_HALF_ANGLE_DEGREES = 30.0
ROVER_OBSTACLE_CLEARANCE_HALF_ANGLE_DEGREES = 20.0
ROVER_OBSTACLE_DETOUR_ANGLE_DEGREES = 35.0
ROVER_OBSTACLE_MAX_RECHECKS = 4
ROVER_BACKUP_DISTANCE_M = 0.35
ROVER_BYPASS_DISTANCE_M = 0.9
EARTH_RADIUS_M = 6_378_137.0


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


def detect_cube_colors(frame, camera_tools, selected_color: str):
	height, width = frame.shape[:2]
	minimum_area = max(
		MIN_TARGET_AREA_PX,
		int(width * height * MIN_TARGET_AREA_FRACTION),
	)
	masks = {}
	detections = []
	for color_name, color_ranges in camera_tools.COLOR_RANGES.items():
		mask = camera_tools.color_mask(frame, color_ranges)
		masks[color_name] = mask
		for detection in camera_tools.find_blobs(
			mask, color_name, min_area=minimum_area
		):
			x, y, box_width, box_height = detection["box"]
			if (
				x <= 1
				and y <= 1
				and x + box_width >= width - 1
				and y + box_height >= height - 1
			):
				continue
			detections.append(detection)
	return detections, masks[selected_color], minimum_area


def obstacle_is_on_rover_bearing(
	obstacle, image_width: int, horizontal_fov: float, bearing_offset: float
) -> bool:
	focal_length_px = image_width / (
		2.0 * math.tan(math.radians(horizontal_fov) / 2.0)
	)
	center_x = image_width / 2.0
	obstacle_bearing = math.degrees(
		math.atan((obstacle["center"][0] - center_x) / focal_length_px)
	)
	width_fraction = obstacle["box"][2] / image_width
	return (
		width_fraction >= ROVER_OBSTACLE_TRIGGER_WIDTH_FRACTION
		and abs(obstacle_bearing - bearing_offset)
		<= ROVER_OBSTACLE_PATH_HALF_ANGLE_DEGREES
	)


def obstacle_is_in_rover_path(obstacle, image_width: int, horizontal_fov: float) -> bool:
	return obstacle_is_on_rover_bearing(obstacle, image_width, horizontal_fov, 0.0)


def gps_position_offset(
	latitude: float,
	longitude: float,
	bearing_degrees: float,
	distance_m: float,
) -> tuple[float, float]:
	latitude_radians = math.radians(latitude)
	if abs(math.cos(latitude_radians)) < 1e-6:
		raise ValueError("GPS waypoint offsets are undefined near the poles")
	bearing_radians = math.radians(bearing_degrees)
	north_m = distance_m * math.cos(bearing_radians)
	east_m = distance_m * math.sin(bearing_radians)
	target_latitude = latitude + math.degrees(north_m / EARTH_RADIUS_M)
	target_longitude = longitude + math.degrees(
		east_m / (EARTH_RADIUS_M * math.cos(latitude_radians))
	)
	if not -90.0 <= target_latitude <= 90.0:
		raise ValueError("GPS waypoint is outside the valid latitude range")
	target_longitude = (target_longitude + 180.0) % 360.0 - 180.0
	return target_latitude, target_longitude


def find_growing_obstacles(
	obstacles, image_width: int, previous_widths: dict[str, float]
):
	current_widths = {}
	growing = []
	for obstacle in obstacles:
		color = obstacle["color"]
		width_fraction = obstacle["box"][2] / image_width
		previous_width = previous_widths.get(color)
		if (
			width_fraction >= ROVER_OBSTACLE_TRIGGER_WIDTH_FRACTION
			and (
				previous_width is None
				or width_fraction - previous_width
				>= ROVER_OBSTACLE_GROWTH_DELTA_FRACTION
				or width_fraction >= ROVER_OBSTACLE_STOP_WIDTH_FRACTION
			)
		):
			growing.append(obstacle)
		current_widths[color] = max(
			width_fraction, current_widths.get(color, 0.0)
		)
	return growing, current_widths


def is_rover_waypoint_stall(exc: Exception) -> bool:
	return str(exc).startswith("Rover stopped making progress before its waypoint")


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
		"--slam-rover-frame",
		default="r1_rover/base_link",
		help="rover body frame in TF (default: r1_rover/base_link)",
	)
	parser.add_argument(
		"--no-gps",
		action="store_true",
		help="use TF/ExternalNav for copter navigation; rover movement remains GPS-based",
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
		"--rover-camera-topic",
		default=DEFAULT_ROVER_CAMERA_TOPIC,
		help=(
			"rover ROS 2 Image topic used for visual approach "
			f"(default: {DEFAULT_ROVER_CAMERA_TOPIC})"
		),
	)
	parser.add_argument(
		"--rover-camera-horizontal-fov",
		type=float,
		default=ROVER_CAMERA_HORIZONTAL_FOV_DEGREES,
		metavar="DEGREES",
		help="rover camera horizontal field of view (default: 70 degrees)",
	)
	parser.add_argument(
		"--rover-stop-width-fraction",
		type=float,
		default=ROVER_STOP_WIDTH_FRACTION,
		metavar="FRACTION",
		help=(
			"stop visual approach when the cube is this fraction of the image width "
			"(default: 0.15)"
		),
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
	if not 20.0 <= args.rover_camera_horizontal_fov <= 150.0:
		parser.error("--rover-camera-horizontal-fov must be between 20 and 150")
	if not 0.0 < args.rover_stop_width_fraction <= 1.0:
		parser.error("--rover-stop-width-fraction must be greater than 0 and at most 1")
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
	target_search_x = args.search_x
	target_search_y = args.search_y
	if args.no_gps and target_search_x is None:
		target_search_x = ROVER_SEARCH_DIMENSION_M
		target_search_y = ROVER_SEARCH_DIMENSION_M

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
	takeoff_position = None
	landing_requested = False

	def log_stage(stage: str, message: str) -> None:
		log(f"[STAGE {stage}] {message}")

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
		latest_aerial_obstacles = [[]]
		latest_white_target = [None]
		last_white_target_at = [0.0]
		last_aerial_frame_at = [0.0]
		last_aerial_obstacle_colors = [()]
		latest_rover_target = [None]
		last_rover_target_at = [0.0]
		latest_rover_obstacles = [[]]
		latest_rover_obstacles_growing = [[]]
		latest_rover_obstacles_ahead = [[]]
		obstacle_for_bypass = [None]
		previous_rover_obstacle_widths = [{}]
		last_rover_frame_at = [0.0]
		rover_image_size = [None]
		frame_received = [False]
		rover_frame_received = [False]
		image_size = [None]
		sample_collector = [None]
		largest_mask_pixels = [0]
		minimum_target_area = [MIN_TARGET_AREA_PX]
		sample_target_color = [args.color]

		def display_target(message: Image) -> None:
			try:
				frame = image_message_to_bgr(message, np, cv2)
				detections, mask, detected_minimum_area = detect_cube_colors(
					frame, camera_tools, args.color
				)
			except (ValueError, BufferError, TypeError) as exc:
				error(f"Could not process camera image: {exc}")
				return

			height, width = frame.shape[:2]
			last_aerial_frame_at[0] = monotonic()
			minimum_target_area[0] = detected_minimum_area
			largest_mask_pixels[0] = max(
				largest_mask_pixels[0], int(np.count_nonzero(mask))
			)
			image_size[0] = (width, height)
			image_center = (width / 2.0, height / 2.0)
			target_detections = [
				detection
				for detection in detections
				if detection["color"] == args.color
			]
			target = min(
				target_detections,
				key=lambda detection: math.dist(detection["center"], image_center),
				default=None,
			)
			latest_aerial_obstacles[0] = [
				detection
				for detection in detections
				if detection is not target
			]
			white_detections = [
				detection
				for detection in detections
				if detection["color"] == "White"
			]
			latest_white_target[0] = min(
				white_detections,
				key=lambda detection: math.dist(detection["center"], image_center),
				default=None,
			)
			last_white_target_at[0] = (
				monotonic() if latest_white_target[0] is not None else 0.0
			)
			aerial_obstacle_colors = tuple(
				sorted({item["color"] for item in latest_aerial_obstacles[0]})
			)
			if aerial_obstacle_colors and aerial_obstacle_colors != last_aerial_obstacle_colors[0]:
				warning(
					"Drone camera sees additional cube(s): "
					f"{', '.join(aerial_obstacle_colors)}. Check the rover camera's "
					"highlighted obstacle detections."
				)
			last_aerial_obstacle_colors[0] = aerial_obstacle_colors
			latest_target[0] = target
			last_target_at[0] = monotonic() if target is not None else 0.0
			if sample_collector[0] is not None:
				selected = (
					latest_white_target[0]
					if sample_target_color[0] == "White"
					else target
				)
				sample_collector[0].append(
					selected["center"] if selected is not None else None
				)
			for detection in detections:
				x, y, box_width, box_height = detection["box"]
				is_target = detection is target
				color = (0, 255, 0) if is_target else (0, 0, 255)
				cv2.rectangle(
					frame,
					(x, y),
					(x + box_width, y + box_height),
					color,
					2,
				)
				label = (
					f"{args.color} target"
					if is_target
					else f"{detection['color']} obstacle"
				)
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

		def display_rover_target(message: Image) -> None:
			try:
				frame = image_message_to_bgr(message, np, cv2)
				detections, mask, _ = detect_cube_colors(
					frame, camera_tools, args.color
				)
				height, width = frame.shape[:2]
			except (ValueError, BufferError, TypeError) as exc:
				error(f"Could not process rover camera image: {exc}")
				return

			image_center = (width / 2.0, height / 2.0)
			target_detections = [
				detection
				for detection in detections
				if detection["color"] == args.color
			]
			target = min(
				target_detections,
				key=lambda detection: math.dist(detection["center"], image_center),
				default=None,
			)
			latest_rover_obstacles[0] = [
				detection
				for detection in detections
				if detection is not target and detection["color"] != "White"
			]
			last_rover_frame_at[0] = monotonic()
			(
				latest_rover_obstacles_growing[0],
				previous_rover_obstacle_widths[0],
			) = find_growing_obstacles(
				latest_rover_obstacles[0],
				width,
				previous_rover_obstacle_widths[0],
			)
			latest_rover_obstacles_ahead[0] = [
				obstacle
				for obstacle in latest_rover_obstacles_growing[0]
				if obstacle_is_in_rover_path(
					obstacle, width, args.rover_camera_horizontal_fov
				)
			]
			rover_image_size[0] = (width, height)
			latest_rover_target[0] = target
			last_rover_target_at[0] = monotonic() if target is not None else 0.0
			for detection in detections:
				if detection is not target and (
					detection["color"] == "White"
					or detection["box"][2] / width
					< ROVER_OBSTACLE_TRIGGER_WIDTH_FRACTION
				):
					continue
				x, y, box_width, box_height = detection["box"]
				is_target = detection is target
				color = (0, 255, 0) if is_target else (0, 0, 255)
				cv2.rectangle(
					frame,
					(x, y),
					(x + box_width, y + box_height),
					color,
					2,
				)
				label = (
					f"{args.color} rover target"
					if is_target
					else f"{detection['color']} obstacle"
				)
				cv2.putText(
					frame,
					label,
					(x, max(20, y - 8)),
					cv2.FONT_HERSHEY_SIMPLEX,
					0.6,
					color,
					2,
				)
			if not rover_frame_received[0]:
				log(f"Receiving rover camera images from {args.rover_camera_topic}")
				rover_frame_received[0] = True
			cv2.imshow("Rover camera target", frame)
			cv2.imshow("Rover camera color mask", mask)

		def wait_for_target_center(selected_color: str = "") -> tuple[float, float]:
			samples = []
			if selected_color:
				sample_target_color[0] = selected_color
			sample_collector[0] = samples
			sample_started_at = monotonic()
			deadline = monotonic() + 5.0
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
			if len(valid_samples) < 5:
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

		def wait_for_white_at_position(timeout: float) -> bool:
			deadline = monotonic() + timeout
			while rclpy.ok() and monotonic() < deadline:
				rclpy.spin_once(node, timeout_sec=0.02)
				if (
					latest_white_target[0] is not None
					and monotonic() - last_white_target_at[0] <= TARGET_STALE_SECONDS
				):
					return True
				if cv2.waitKey(1) & 0xFF == ord("q"):
					raise KeyboardInterrupt
			return False

		def search_for_white_rover() -> bool:
			points = rectangle_search_points(
				ROVER_SEARCH_DIMENSION_M, ROVER_SEARCH_DIMENSION_M
			)
			log(
				f"White rover not visible; searching a "
				f"{ROVER_SEARCH_DIMENSION_M:g} m by "
				f"{ROVER_SEARCH_DIMENSION_M:g} m area centered on takeoff, "
				f"with up to {SEARCH_STEP_M:g} m between waypoints."
			)
			for index, (east_m, north_m) in enumerate(points, start=1):
				drone.move_to(east_m, north_m, 0.0)
				drone.hover()
				if wait_for_white_at_position(SEARCH_DWELL_SECONDS):
					log(
						f"Found the White rover at search waypoint "
						f"{index}/{len(points)}."
					)
					return True
			drone.move_to(0.0, 0.0, 0.0)
			drone.hover()
			return False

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
			points = rectangle_search_points(target_search_x, target_search_y)
			log(
				f"Searching a {target_search_x:g} m by {target_search_y:g} m rectangle "
				f"around the saved movement origin, with up to {SEARCH_STEP_M:g} m between "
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
			east_m: float,
			north_m: float,
			selected_color: str,
			horizontal_tolerance_m: float = AUTO_WAYPOINT_TOLERANCE_M,
		) -> tuple[tuple[float, float], tuple[float, float, float]]:
			if math.hypot(east_m, north_m) > AUTO_MAX_OFFSET_M:
				raise RuntimeError(
					f"Auto-center limit is {AUTO_MAX_OFFSET_M:.1f} m from its start point"
				)
			drone.move_to(
				east_m,
				north_m,
				0.0,
				horizontal_tolerance_m=horizontal_tolerance_m,
			)
			drone.hover()
			wait_for_stable_and_level()
			return wait_for_target_center(selected_color), drone.current_position()

		def probe_axis(
			east_direction: float,
			north_direction: float,
			selected_color: str,
			baseline: tuple[float, float],
		) -> tuple[
			tuple[float, float],
			tuple[float, float, float],
			tuple[float, float],
		]:
			probe_distance = AUTO_PROBE_M
			while probe_distance >= AUTO_MIN_CALIBRATION_PROBE_M:
				try:
					probe_point, probe_position = move_and_observe(
						east_direction * probe_distance,
						north_direction * probe_distance,
						selected_color,
						horizontal_tolerance_m=min(
							AUTO_WAYPOINT_TOLERANCE_M,
							probe_distance * 0.2,
						),
					)
				except RuntimeError as exc:
					if str(exc) != "Cube target was lost or camera frames became stale":
						raise
					warning(
						f"{selected_color} target left the camera view during a "
						f"{probe_distance:.2f} m calibration probe; returning to baseline "
						"and retrying with a shorter probe."
					)
					drone.move_to(
						0.0,
						0.0,
						0.0,
						horizontal_tolerance_m=AUTO_WAYPOINT_TOLERANCE_M,
					)
					drone.hover()
					wait_for_stable_and_level()
					baseline_after_recovery = wait_for_target_center(selected_color)
					if math.dist(baseline_after_recovery, baseline) > AUTO_BASELINE_DRIFT_PX:
						raise RuntimeError(
							"Target did not return to a stable baseline after a lost probe"
						) from exc
					probe_distance *= 0.5
					continue

				baseline_point, _ = move_and_observe(0.0, 0.0, selected_color)
				if math.dist(baseline_point, baseline) > AUTO_BASELINE_DRIFT_PX:
					raise RuntimeError("Probe did not return to a stable visual baseline")
				return probe_point, probe_position, baseline_point

			raise RuntimeError(
				f"{selected_color} target remained outside the camera view at the "
				f"minimum {AUTO_MIN_CALIBRATION_PROBE_M:.2f} m calibration probe"
			)

		def auto_center(selected_color: str) -> bool:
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
			baseline = wait_for_target_center(selected_color)
			width, height = image_size[0]
			image_center = np.asarray((width / 2.0, height / 2.0))
			baseline_point = np.asarray(baseline)

			east_start = drone.current_position()
			east_point, east_position, _ = probe_axis(
				1.0, 0.0, selected_color, baseline
			)
			north_start = drone.current_position()
			north_point, north_position, north_baseline = probe_axis(
				0.0, 1.0, selected_color, baseline
			)

			world_probes = np.column_stack(
				(
					local_displacement(east_start, east_position),
					local_displacement(north_start, north_position),
				)
			)
			world_condition = float(np.linalg.cond(world_probes))
			if (
				world_probes[0, 0] < 0.10
				or world_probes[1, 1] < 0.10
				or not math.isfinite(world_condition)
				or world_condition > 15.0
			):
				raise RuntimeError(
					"ExternalNav did not verify distinct east and north probe movements "
					f"(east={world_probes[:, 0]}, north={world_probes[:, 1]}, "
					f"condition={world_condition:.2f}); auto-centering stopped"
				)
			pixel_probes = np.column_stack(
				(
					np.asarray(east_point) - baseline_point,
					np.asarray(north_point) - np.asarray(north_baseline),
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
			previous_pixel_error = None
			stall_corrections = 0
			for _ in range(AUTO_MAX_CORRECTIONS + 1):
				target_point = np.asarray(wait_for_target_center(selected_color))
				pixel_error = image_center - target_point
				pixel_error_norm = float(np.linalg.norm(pixel_error))
				if previous_pixel_error is not None:
					if pixel_error_norm >= previous_pixel_error - 5.0:
						stall_corrections += 1
					else:
						stall_corrections = 0
					if stall_corrections >= AUTO_MAX_STALL_CORRECTIONS:
						raise RuntimeError(
							"Cube auto-centering stalled: visual error did not improve by "
							f"at least 5 px across {AUTO_MAX_STALL_CORRECTIONS} corrections"
						)
				previous_pixel_error = pixel_error_norm
				if pixel_error_norm <= AUTO_CENTER_TOLERANCE_PX:
					drone.hover()
					log_stage("07-COPTER-CENTER", "Drone centered above the target")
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
				try:
					move_and_observe(next_east, next_north, selected_color)
				except RuntimeError as exc:
					if str(exc) != "Cube target was lost or camera frames became stale":
						raise
					warning(
						"Target left the camera view during a correction; "
						"returning to the calibration baseline and retrying"
					)
					drone.move_to(
						0.0,
						0.0,
						0.0,
						horizontal_tolerance_m=AUTO_WAYPOINT_TOLERANCE_M,
					)
					drone.hover()
					wait_for_stable_and_level()
					wait_for_target_center(selected_color)
					current_east = 0.0
					current_north = 0.0
					previous_pixel_error = None
					stall_corrections = 0
					continue
				current_east = next_east
				current_north = next_north

		node.create_subscription(
			Image, args.topic, display_target, qos_profile_sensor_data
		)
		node.create_subscription(
			Image,
			args.rover_camera_topic,
			display_rover_target,
			qos_profile_sensor_data,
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
		rover_camera_deadline = monotonic() + PUBLISHER_DISCOVERY_TIMEOUT_SECONDS
		while rclpy.ok() and monotonic() < rover_camera_deadline:
			publishers = node.get_publishers_info_by_topic(args.rover_camera_topic)
			if publishers:
				publisher_types = {publisher.topic_type for publisher in publishers}
				if publisher_types != {"sensor_msgs/msg/Image"}:
					raise RuntimeError(
						f"{args.rover_camera_topic} publisher type(s) "
						f"{', '.join(sorted(publisher_types))}; expected sensor_msgs/msg/Image"
					)
				break
			rclpy.spin_once(node, timeout_sec=0.1)
		else:
			raise TimeoutError(
				f"No rover camera publisher discovered on {args.rover_camera_topic} "
				f"within {PUBLISHER_DISCOVERY_TIMEOUT_SECONDS:g} seconds"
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
		log_stage("01-CONNECT", "Copter connection established")
		rover = ArduRoverController(
			args.rover_connection, system_id=args.rover_system_id
		)
		log_stage("01-CONNECT", "Rover connection established")
		if drone.target_system == rover.target_system:
			raise RuntimeError("Drone and rover resolved to the same MAVLink system ID")
		tf_node = rclpy.create_node("cube_relay_external_nav")
		tf_node.set_parameters([Parameter("use_sim_time", value=True)])
		tf_buffer = Buffer()
		tf_listener = TransformListener(tf_buffer, tf_node)
		external_nav_ready = Event()
		previous_external_pose = [None]
		previous_rover_external_pose = [None]
		latest_rover_tf_position = [None]
		latest_rover_tf_heading = [None]
		latest_drone_tf_position = [None]
		latest_drone_tf_heading = [None]
		shared_external_origin = [None]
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
				if transform_age < -250_000_000 or transform_age > 500_000_000:
					raise ValueError(
						f"Drone TF is stale by {transform_age / 1e9:.2f} seconds"
					)
				translation = transform.transform.translation
				drone_tf_position = (translation.y, translation.x, -translation.z)
				orientation = transform.transform.rotation
				quaternion = ros_enu_flu_to_local_frd_quaternion(
					orientation.x,
					orientation.y,
					orientation.z,
					orientation.w,
				)

				now = monotonic()

				try:
					rover_transform = tf_buffer.lookup_transform(
						args.slam_map_frame,
						args.slam_rover_frame,
						rclpy.time.Time(),
					)
					rover_translation = rover_transform.transform.translation
					rover_tf_position = (
						rover_translation.y,
						rover_translation.x,
						-rover_translation.z,
					)
					if shared_external_origin[0] is None:
						shared_external_origin[0] = rover_tf_position
						log_stage(
							"02-LOCAL-FRAME",
							f"Shared local origin set to rover TF position "
							f"east={rover_tf_position[0]:.2f} m, "
							f"north={rover_tf_position[1]:.2f} m",
						)
				except (TransformException, ValueError, OSError, RuntimeError):
					rover_transform = None
					rover_tf_position = None

				if shared_external_origin[0] is None:
					raise ValueError(
						f"No fresh {args.slam_map_frame} -> {args.slam_rover_frame} TF"
					)
				origin = shared_external_origin[0]
				position = tuple(
					value - earlier
					for value, earlier in zip(drone_tf_position, origin)
				)

				if rover_tf_position is not None:
					latest_rover_tf_position[0] = tuple(
						value - earlier
						for value, earlier in zip(rover_tf_position, origin)
					)
					rover_q = rover_transform.transform.rotation
					rover_yaw = math.atan2(
						2.0 * (rover_q.w * rover_q.z + rover_q.x * rover_q.y),
						1.0 - 2.0 * (rover_q.y * rover_q.y + rover_q.z * rover_q.z),
					)
					latest_rover_tf_heading[0] = (90.0 - math.degrees(rover_yaw)) % 360.0

				origin = shared_external_origin[0]
				latest_drone_tf_position[0] = tuple(
					value - earlier
					for value, earlier in zip(drone_tf_position, origin)
				)
				drone_q = orientation
				drone_yaw = math.atan2(
					2.0 * (drone_q.w * drone_q.z + drone_q.x * drone_q.y),
					1.0 - 2.0 * (drone_q.y * drone_q.y + drone_q.z * drone_q.z),
				)
				latest_drone_tf_heading[0] = (90.0 - math.degrees(drone_yaw)) % 360.0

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

				try:
					if rover_tf_position is None:
						raise TransformException()
					relative_rover_position = latest_rover_tf_position[0]
					rover_orientation = rover_transform.transform.rotation
					rover_quaternion = ros_enu_flu_to_local_frd_quaternion(
						rover_orientation.x,
						rover_orientation.y,
						rover_orientation.z,
						rover_orientation.w,
					)
					rover_velocity_body_frd = (0.0, 0.0, 0.0)
					previous_rover = previous_rover_external_pose[0]
					if previous_rover is not None:
						previous_at, previous_position = previous_rover
						elapsed = now - previous_at
						if 0.0 < elapsed <= 0.5:
							rover_velocity_local_frd = tuple(
								(current - earlier) / elapsed
								for current, earlier in zip(
									relative_rover_position, previous_position
								)
							)
							w, x, y, z = rover_quaternion
							rover_velocity_body_frd = rotate_vector(
								(w, -x, -y, -z), rover_velocity_local_frd
							)
					rover.send_external_odometry(
						relative_rover_position,
						rover_quaternion,
						rover_velocity_body_frd,
					)
					previous_rover_external_pose[0] = (
						now,
						relative_rover_position,
					)
				except (TransformException, ValueError, OSError, RuntimeError):
					pass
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
		tf_deadline = monotonic() + 60.0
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
		if args.no_gps:
			log(
				"No-GPS mode applies to the copter: it uses the shared TF map; "
				"the rover uses GPS target waypoints."
			)
		else:
			log(
				"GPS is used only to provide the existing rover destination; "
				"copter movement uses the local ExternalNav pose."
			)
		warning(
			"Warning: the drone's map -> base_link TF is ground-truth odometry, "
			"not SLAM-corrected, so this is GPS-independent simulation navigation "
			"rather than a real-world SLAM solution."
		)
		if args.no_gps:
			log(
				"ExternalNav is configured on the copter; rover navigation uses GPS."
			)
		else:
			log(
				"ExternalNav parameters are written to the copter; GPS remains enabled "
				"but is not selected in EKF source set 2. The rover waypoint still uses GPS."
			)
		log(
			"If VISO_TYPE is not already 3, this run will set it and stop; "
			"restart/relaunch the autopilot, then run the relay again."
		)
		if target_search_x is not None and target_search_y is not None:
			log(
				f"If the cube is not initially visible, it will search a "
				f"{target_search_x:g} m by {target_search_y:g} m rectangle."
			)
		log(
			"Press enter to configure ExternalNav (VISO_TYPE=3 and EKF source "
			"set 2) and start; Ctrl-C cancels."
		)
		log_stage("02-LOCAL-FRAME", "Shared TF and camera streams are ready")
		input()
		log_stage("03-COPTER-EXTERNALNAV", "Configuring copter ExternalNav")
		drone.configure_external_nav()
		drone.select_navigation_source("vision")
		drone.current_position()
		log_stage("04-Takeoff", f"Arming and taking off to {TAKEOFF_ALTITUDE_M:g} m")
		drone.takeoff(TAKEOFF_ALTITUDE_M)
		takeoff_position = drone.capture_movement_origin()
		log_stage("04-Takeoff", f"Takeoff complete at up={takeoff_position[2]:.2f} m")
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

		if args.no_gps:
			log_stage("07-COPTER-CENTER", "Centering drone above the White rover")
			if not wait_for_white_at_position(DETECTION_TIMEOUT_SECONDS):
				if not search_for_white_rover():
					raise TimeoutError(
						"No fresh White rover detected from the drone camera after "
						f"a {ROVER_SEARCH_DIMENSION_M:g} m by "
						f"{ROVER_SEARCH_DIMENSION_M:g} m search"
					)
			if not auto_center("White"):
				return 0
			log_stage("07-COPTER-CENTER", "Drone centered above the White rover")

		log_stage("05-TARGET-SEARCH", f"Searching camera for {args.color} target")
		search_enabled = target_search_x is not None and target_search_y is not None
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

		log_stage("06-TARGET-FOUND", f"Target acquired; beginning drone centering")
		log(
			f"Found a {args.color} candidate. The highlighted blob nearest the "
			"image center is only an image-space selection, not a measured range."
		)

		if args.auto_center:
			log_stage("07-COPTER-CENTER", "Running automatic camera centering")
			if not auto_center(args.color):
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
		log_stage("08-ROVER-GROUND", "Arming rover for GPS target ping")
		rover.arm()
		latitude, longitude, altitude = drone.current_gps_position()
		log(
			f"GPS rover destination from copter: lat={latitude:.7f}, "
			f"lon={longitude:.7f}, relative_alt={altitude:.2f} m"
		)
		def run_rover_gps_leg(
			target_latitude: float,
			target_longitude: float,
			*,
			watch_obstacles: bool = True,
			watch_target: bool = True,
			bearing_offset: float = 0.0,
		) -> str:
			nonlocal rover_drive_thread, rover_stop_event
			started = Event()
			stop_event = Event()
			rover_stop_event = stop_event
			stop_reason = [None]
			leg_errors = []

			def drive_leg() -> None:
				try:
					rover._set_mode("GUIDED")
					rover.move_to_gps(
						target_latitude,
						target_longitude,
						on_started=started.set,
						stop_event=stop_event,
					)
				except Exception as exc:
					if watch_obstacles and is_rover_waypoint_stall(exc):
						stop_reason[0] = "stalled"
						if obstacle_for_bypass[0] is None:
							if latest_rover_obstacles[0] and rover_image_size[0] is not None:
								image_center_x = rover_image_size[0][0] / 2.0
								obstacle_for_bypass[0] = min(
									latest_rover_obstacles[0],
									key=lambda item: abs(
										item["center"][0] - image_center_x
									),
								)
							else:
								image_center_x = (
									rover_image_size[0][0] / 2.0
									if rover_image_size[0] is not None
									else 0.0
								)
								obstacle_for_bypass[0] = {
									"color": "unknown",
									"center": (image_center_x, 0),
								}
						log(
							"Rover waypoint stalled; entering the bounded backup-and-bypass "
							"recovery"
						)
						return
					if not (
						stop_event.is_set()
						and stop_reason[0] is not None
						and isinstance(exc, RuntimeError)
						and str(exc)
						== "Rover movement cancelled; HOLD mode requested"
					):
						leg_errors.append(exc)

			rover_drive_thread = Thread(target=drive_leg, name="rover-gps-leg")
			rover_drive_thread.start()
			start_deadline = monotonic() + 5.0
			while rover_drive_thread.is_alive():
				rover_drive_thread.join(timeout=0.05)
				rclpy.spin_once(node, timeout_sec=0.0)
				if not started.is_set() and monotonic() >= start_deadline:
					stop_reason[0] = "start-timeout"
					stop_event.set()
					continue
				key = cv2.waitKey(1) & 0xFF
				if key == ord("q"):
					stop_reason[0] = "cancelled"
					stop_event.set()
					continue
				obstacles_on_bearing = (
					fresh_rover_obstacles_on_bearing(bearing_offset)
					if watch_obstacles
					else []
				)
				if obstacles_on_bearing:
					obstacle = obstacles_on_bearing[0]
					obstacle_for_bypass[0] = obstacle
					log(
						f"{obstacle['color']} obstacle is growing in the rover camera; "
						"stopping the GPS leg to back up and bypass it"
					)
					stop_reason[0] = "obstacle"
					stop_event.set()
					continue
				if watch_target and (
					latest_rover_target[0] is not None
					and rover_image_size[0] is not None
					and monotonic() - last_rover_target_at[0]
					<= ROVER_TARGET_STALE_SECONDS
					and latest_rover_target[0]["box"][2]
					/ rover_image_size[0][0]
					>= ROVER_TARGET_TRIGGER_WIDTH_FRACTION
				):
					log("Yellow target is close enough for camera-centering corrections")
					stop_reason[0] = "target"
					stop_event.set()

			rover_drive_thread.join()
			if leg_errors:
				raise RuntimeError(f"Rover GPS leg failed: {leg_errors[0]}")
			if stop_reason[0] == "cancelled":
				raise KeyboardInterrupt
			if stop_reason[0] == "start-timeout":
				raise TimeoutError("Rover did not start its GPS waypoint within 5 seconds")
			return stop_reason[0] or "arrived"

		def fresh_rover_target():
			if (
				latest_rover_target[0] is None
				or rover_image_size[0] is None
				or monotonic() - last_rover_target_at[0]
				> ROVER_TARGET_STALE_SECONDS
			):
				return None
			width_fraction = (
				latest_rover_target[0]["box"][2]
				/ rover_image_size[0][0]
			)
			if width_fraction < ROVER_TARGET_TRIGGER_WIDTH_FRACTION:
				return None
			return latest_rover_target[0]

		def fresh_rover_visual_target():
			"""Return any fresh detected target for the no-GPS camera approach."""
			if (
				latest_rover_target[0] is None
				or rover_image_size[0] is None
				or monotonic() - last_rover_target_at[0]
				> ROVER_TARGET_STALE_SECONDS
			):
				return None
			return latest_rover_target[0]

		def scan_for_rover_target():
			"""Rotate in place through one revolution while looking for the cube."""
			rover.hold()
			scan_steps = math.ceil(360.0 / ROVER_TARGET_SCAN_STEP_DEGREES)
			log(
				f"Rover target lost; scanning in place in "
				f"{ROVER_TARGET_SCAN_STEP_DEGREES:.0f} degree steps."
			)
			for _ in range(scan_steps):
				current_heading = rover.current_heading_degrees()
				target_heading = (
					current_heading + ROVER_TARGET_SCAN_STEP_DEGREES
				) % 360.0
				rover._set_mode("GUIDED")
				deadline = monotonic() + ROVER_TARGET_SCAN_TIMEOUT_SECONDS
				while rclpy.ok() and monotonic() < deadline:
					rover.turn_to_heading(target_heading)
					rclpy.spin_once(node, timeout_sec=0.05)
					if cv2.waitKey(1) & 0xFF == ord("q"):
						rover.hold()
						raise KeyboardInterrupt
					target = (
						fresh_rover_visual_target()
						if args.no_gps
						else fresh_rover_target()
					)
					if target is not None:
						rover.hold()
						log("Rover reacquired the cube during its in-place scan")
						return target
					heading_error = (
						target_heading - rover.current_heading_degrees() + 180.0
					) % 360.0 - 180.0
					if abs(heading_error) <= ROVER_TARGET_SCAN_TOLERANCE_DEGREES:
						rover.hold()
						break
				else:
					rover.hold()
					warning("Rover did not complete its in-place scan step; stopping scan")
					return None
			return None

		def fresh_rover_obstacles_on_bearing(bearing_offset: float):
			if (
				monotonic() - last_rover_frame_at[0]
				> ROVER_TARGET_STALE_SECONDS
				or rover_image_size[0] is None
			):
				return []
			return [
				obstacle
				for obstacle in latest_rover_obstacles_growing[0]
				if obstacle_is_on_rover_bearing(
					obstacle,
					rover_image_size[0][0],
					args.rover_camera_horizontal_fov,
					bearing_offset,
				)
			]

		def bypass_growing_obstacle() -> str:
			obstacle = obstacle_for_bypass[0]
			if obstacle is None:
				image_center_x = (
					rover_image_size[0][0] / 2.0
					if rover_image_size[0] is not None
					else 0.0
				)
				obstacle = {
					"color": "unknown",
					"center": (image_center_x, 0),
				}
				obstacle_for_bypass[0] = obstacle
			obstacle_x = obstacle["center"][0]
			image_center_x = (
				rover_image_size[0][0] / 2.0
				if rover_image_size[0] is not None
				else obstacle_x
			)
			side = -1.0 if obstacle_x >= image_center_x else 1.0
			log(
				f"Stopping and reversing {ROVER_BACKUP_DISTANCE_M:.2f} m from the growing "
				f"{obstacle['color']} obstacle"
			)
			try:
				rover.back_up(ROVER_BACKUP_DISTANCE_M)
			except TimeoutError:
				try:
					rover.hold()
				except Exception:
					pass
				return "stalled"
			except RuntimeError as exc:
				if is_rover_waypoint_stall(exc):
					return "stalled"
				raise

			position = rover.current_position()
			heading = rover.current_heading_degrees()
			bypass_bearing_offset = side * ROVER_OBSTACLE_DETOUR_ANGLE_DEGREES
			bypass_latitude, bypass_longitude = gps_position_offset(
				position[0],
				position[1],
				heading + bypass_bearing_offset,
				ROVER_BYPASS_DISTANCE_M,
			)
			log(
				f"Turning {abs(bypass_bearing_offset):.0f} degrees away from "
				f"{obstacle['color']} and moving {ROVER_BYPASS_DISTANCE_M:.2f} m to pass it"
			)
			return run_rover_gps_leg(
				bypass_latitude,
				bypass_longitude,
				watch_obstacles=True,
				watch_target=False,
				bearing_offset=bypass_bearing_offset,
			)

		def wait_for_rover_target(timeout: float):
			deadline = monotonic() + timeout
			while rclpy.ok() and monotonic() < deadline:
				rclpy.spin_once(node, timeout_sec=0.02)
				target = (
					fresh_rover_visual_target()
					if args.no_gps
					else fresh_rover_target()
				)
				if target is not None:
					return target
				if cv2.waitKey(1) & 0xFF == ord("q"):
					raise KeyboardInterrupt
			return None

		def move_rover_visual_step(
			latitude: float,
			longitude: float,
			bearing_offset: float,
		) -> bool:
			step_stop_event = Event()
			step_obstacle_stop = Event()
			step_errors = []

			def drive_step() -> None:
				try:
					rover._set_mode("GUIDED")
					rover.move_to_gps(
						latitude,
						longitude,
						stop_event=step_stop_event,
					)
				except Exception as exc:
					if not (
						step_obstacle_stop.is_set()
						and isinstance(exc, RuntimeError)
						and str(exc)
						== "Rover movement cancelled; HOLD mode requested"
					):
						step_errors.append(exc)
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
					except Exception as stop_exc:
						step_errors.append(stop_exc)

			step_thread = Thread(target=drive_step, name="rover-visual-step")
			step_thread.start()
			while step_thread.is_alive():
				step_thread.join(timeout=0.05)
				rclpy.spin_once(node, timeout_sec=0.0)
				if fresh_rover_obstacles_on_bearing(bearing_offset):
					step_obstacle_stop.set()
					step_stop_event.set()
				if cv2.waitKey(1) & 0xFF == ord("q"):
					step_stop_event.set()
					step_thread.join()
					raise KeyboardInterrupt
			if step_errors:
				raise RuntimeError(
					f"Rover visual waypoint failed: {step_errors[0]}"
				)
			return not step_obstacle_stop.is_set()

		def advance_past_target(bearing_offset: float) -> None:
			if ROVER_POST_TARGET_ADVANCE_M <= 0.0:
				rover.hold()
				log_stage("09-ROVER-CAMERA", "Target reached; rover holding at the cube")
				return
			position = rover.current_position()
			heading = rover.current_heading_degrees()
			target_latitude, target_longitude = gps_position_offset(
				position[0],
				position[1],
				heading + bearing_offset,
				ROVER_POST_TARGET_ADVANCE_M,
			)
			log_stage(
				"09-ROVER-CAMERA",
				f"Target threshold reached; advancing another "
				f"{ROVER_POST_TARGET_ADVANCE_M:.1f} m",
			)
			result = run_rover_gps_leg(
				target_latitude,
				target_longitude,
				watch_target=False,
				bearing_offset=bearing_offset,
			)
			rover.hold()
			if result != "arrived":
				warning(
					f"Post-target advance stopped early ({result}); rover held "
				"before reaching the full distance."
				)

		def approach_with_rover_camera() -> bool:
			log_stage("09-ROVER-CAMERA", "Waiting for the first fresh rover target")
			target = wait_for_rover_target(15.0)
			if target is None:
				target = scan_for_rover_target()
			if target is None or rover_image_size[0] is None:
				rover.hold()
				raise TimeoutError(
					f"No fresh {args.color} target on {args.rover_camera_topic} "
					"after waiting and a stationary 360-degree scan; rover held"
				)
			visual_distance_m = 0.0
			obstacle_rechecks = 0
			close_target_seen = False
			focal_length_px = (
				rover_image_size[0][0]
				/ (2.0 * math.tan(math.radians(args.rover_camera_horizontal_fov) / 2.0))
			)
			while True:
				if cv2.waitKey(1) & 0xFF == ord("q"):
					rover.hold()
					raise KeyboardInterrupt
				target = (
					fresh_rover_visual_target()
					if args.no_gps
					else fresh_rover_target()
				)
				if target is None or rover_image_size[0] is None:
					target = wait_for_rover_target(5.0)
				if target is None:
					target = scan_for_rover_target()
				if target is None or rover_image_size[0] is None:
					rover.hold()
					if close_target_seen:
						log_stage("09-ROVER-CAMERA", f"Target reached; {args.color} target lost after close approach")
						log(
							f"Rover reached the {args.color} target; it was lost as the camera "
							"approached closely. HOLD requested."
						)
						return True
					if visual_distance_m > 0.0:
						log_stage(
							"09-ROVER-CAMERA",
							f"Target lost after {visual_distance_m:.2f} m of visual approach",
						)
						warning(
							f"Lost the {args.color} target after camera-guided movement; "
							"rover held. The stop threshold was not reached, so the 3 m "
							"post-target advance was skipped."
						)
						return False
					raise TimeoutError(
						f"Lost the {args.color} target on {args.rover_camera_topic}; "
						"rover held"
					)

				frame_width = rover_image_size[0][0]
				box_width = target["box"][2]
				width_fraction = box_width / frame_width
				target_x = target["center"][0]
				image_center_x = frame_width / 2.0
				center_error_px = abs(target_x - image_center_x)
				if (
					width_fraction >= args.rover_stop_width_fraction
					and center_error_px
					<= frame_width * ROVER_CENTER_TOLERANCE_FRACTION
				):
					close_target_seen = True
					rover.hold()
					log_stage("09-ROVER-CAMERA", f"Target reached at {width_fraction:.1%} apparent width")
					log(
						f"Rover reached the {args.color} target at "
						f"{width_fraction:.1%} apparent width."
					)
					target_bearing_offset = math.degrees(
						math.atan((target_x - image_center_x) / focal_length_px)
					)
					advance_past_target(target_bearing_offset)
					return True

				position = rover.current_position()
				heading = rover.current_heading_degrees()
				target = (
					fresh_rover_visual_target()
					if args.no_gps
					else fresh_rover_target()
				)
				if target is None or rover_image_size[0] is None:
					continue
				frame_width = rover_image_size[0][0]
				box_width = target["box"][2]
				width_fraction = box_width / frame_width
				target_x = target["center"][0]
				image_center_x = frame_width / 2.0
				center_error_px = abs(target_x - image_center_x)
				if (
					width_fraction >= args.rover_stop_width_fraction
					and center_error_px
					<= frame_width * ROVER_CENTER_TOLERANCE_FRACTION
				):
					close_target_seen = True
					rover.hold()
					log_stage("09-ROVER-CAMERA", f"Target reached at {width_fraction:.1%} apparent width")
					log(
						f"Rover reached the {args.color} target at "
						f"{width_fraction:.1%} apparent width."
					)
					target_bearing_offset = math.degrees(
						math.atan((target_x - image_center_x) / focal_length_px)
					)
					advance_past_target(target_bearing_offset)
					return True
				target_bearing_offset = math.degrees(
					math.atan((target_x - image_center_x) / focal_length_px)
				)
				step_distance_m = ROVER_VISUAL_STEP_M
				if width_fraction >= args.rover_stop_width_fraction:
					step_distance_m = min(step_distance_m, 0.2)
				if (
					latest_aerial_obstacles[0]
					and monotonic() - last_aerial_frame_at[0]
					<= ROVER_TARGET_STALE_SECONDS
				):
					step_distance_m *= 0.5
				if visual_distance_m + step_distance_m > ROVER_VISUAL_MAX_DISTANCE_M:
					rover.hold()
					raise RuntimeError(
						"Rover did not center the target within "
						f"{ROVER_VISUAL_MAX_DISTANCE_M:.1f} m of camera-guided movement; HOLD requested"
					)
				obstacle_bearings = []
				visible_obstacle_bearings = []
				for obstacle in latest_rover_obstacles[0]:
					obstacle_x = obstacle["center"][0]
					obstacle_bearing = math.degrees(
						math.atan((obstacle_x - image_center_x) / focal_length_px)
					)
					obstacle_width_fraction = obstacle["box"][2] / frame_width
					if obstacle_width_fraction >= ROVER_OBSTACLE_TRIGGER_WIDTH_FRACTION:
						visible_obstacle_bearings.append(obstacle_bearing)
					if (
						abs(obstacle_bearing - target_bearing_offset)
						<= ROVER_OBSTACLE_PATH_HALF_ANGLE_DEGREES
						and obstacle_width_fraction
						>= ROVER_OBSTACLE_TRIGGER_WIDTH_FRACTION
				):
						if obstacle_width_fraction >= ROVER_OBSTACLE_STOP_WIDTH_FRACTION:
							rover.hold()
							raise RuntimeError(
								f"{obstacle['color']} obstacle is too close for a "
								"camera-only detour; rover held"
							)
						obstacle_bearings.append(obstacle_bearing)

				bearing_offset = target_bearing_offset
				if obstacle_bearings:
					candidate_offsets = {
						side: target_bearing_offset
						+ side * ROVER_OBSTACLE_DETOUR_ANGLE_DEGREES
						for side in (-1, 1)
					}
					blocked_sides = {
						side: any(
							abs(obstacle_bearing - candidate_offset)
							<= ROVER_OBSTACLE_CLEARANCE_HALF_ANGLE_DEGREES
							for obstacle_bearing in visible_obstacle_bearings
						)
						for side, candidate_offset in candidate_offsets.items()
					}
					clear_sides = [
						side for side, blocked in blocked_sides.items() if not blocked
					]
					if not clear_sides:
						rover.hold()
						raise RuntimeError(
							"No clear camera-visible side for an obstacle detour; rover held"
						)
					nearest_obstacle = min(
						obstacle_bearings,
						key=lambda angle: abs(angle - target_bearing_offset),
					)
					preferred_side = -1 if nearest_obstacle > target_bearing_offset else 1
					side = (
						preferred_side
						if preferred_side in clear_sides
						else clear_sides[0]
					)
					bearing_offset = candidate_offsets[side]
					log(
						f"Rover avoiding {len(obstacle_bearings)} camera-detected "
						f"obstacle(s) with a {ROVER_OBSTACLE_DETOUR_ANGLE_DEGREES:.0f} "
						"degree lateral waypoint"
					)

				bearing = math.radians(heading + bearing_offset)
				latitude_radians = math.radians(position[0])
				if abs(math.cos(latitude_radians)) < 1e-6:
					rover.hold()
					raise ValueError("Visual rover navigation is undefined near the poles")
				step_latitude = position[0] + math.degrees(
					step_distance_m * math.cos(bearing) / EARTH_RADIUS_M
				)
				step_longitude = position[1] + math.degrees(
					step_distance_m
					* math.sin(bearing)
					/ (EARTH_RADIUS_M * math.cos(latitude_radians))
				)
				step_longitude = (step_longitude + 180.0) % 360.0 - 180.0
				log_stage(
					"09-ROVER-CAMERA",
					f"GPS visual correction {visual_distance_m + step_distance_m:.2f} m, "
					f"bearing={heading + bearing_offset:.1f} deg",
				)
				log(
					f"Rover GPS visual correction {visual_distance_m + step_distance_m:.2f} m: "
					f"bearing={heading + bearing_offset:.1f} deg, "
					f"cube width={width_fraction:.1%} of frame"
				)
				step_completed = move_rover_visual_step(
					step_latitude,
					step_longitude,
					bearing_offset,
				)
				if not step_completed:
					obstacle_rechecks += 1
					if obstacle_rechecks >= ROVER_OBSTACLE_MAX_RECHECKS:
						rover.hold()
						raise RuntimeError(
							"Rover repeatedly stopped for the same obstacle; HOLD requested"
						)
					continue
				obstacle_rechecks = 0
				visual_distance_m += step_distance_m

		obstacle_bypasses = 0
		route_result = run_rover_gps_leg(latitude, longitude)
		while route_result in ("obstacle", "stalled"):
			if obstacle_bypasses >= ROVER_OBSTACLE_MAX_RECHECKS:
				rover.hold()
				raise RuntimeError(
					"Rover could not clear the obstacle after "
					f"{ROVER_OBSTACLE_MAX_RECHECKS} GPS bypass attempts; HOLD requested"
				)
			obstacle_bypasses += 1
			bypass_result = bypass_growing_obstacle()
			if bypass_result in ("obstacle", "stalled"):
				route_result = bypass_result
				continue
			log("Rover bypass waypoint complete; resuming the original GPS destination")
			route_result = run_rover_gps_leg(latitude, longitude)

		rover_approach_complete = False
		if args.no_gps:
			log_stage("09-ROVER-CAMERA", "Starting GPS rover visual approach")
			log(
				"Copter navigation used TF/ExternalNav; rover target ping and "
				"camera-guided corrections use GPS waypoints."
			)
			rover_approach_complete = approach_with_rover_camera()
		elif route_result == "target" or fresh_rover_target() is not None:
			rover_approach_complete = approach_with_rover_camera()
		else:
			rover.hold()
			warning(
				"Rover reached the GPS destination without a fresh yellow camera "
				"target; leaving it safely in HOLD"
			)

		log_stage("10-RETURN", "Approach complete; returning drone to takeoff position")
		log("Rover has stopped; returning the copter to takeoff position.")
		return_origin = drone.capture_movement_origin()
		home_east, home_north = local_displacement(return_origin, takeoff_position)
		home_up = takeoff_position[2] - return_origin[2]
		drone.move_to(home_east, home_north, home_up)
		drone.land()
		landing_requested = True
		log_stage("11-LAND", "Drone landing complete at takeoff position")
		log("Copter returned to takeoff position; LAND mode requested.")
		if rover_approach_complete:
			log("Rover completed its camera-guided approach to the cube.")
		elif args.no_gps:
			log("Rover held after target loss; post-target advance was skipped.")
		else:
			log("Rover completed the GPS leg and is holding position.")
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
		if drone is not None and not landing_requested and (
			takeoff_position is not None or drone._armed
		):
			if takeoff_position is not None:
				try:
					return_origin = drone.capture_movement_origin()
					home_east, home_north = local_displacement(
						return_origin, takeoff_position
					)
					home_up = takeoff_position[2] - return_origin[2]
					drone.move_to(home_east, home_north, home_up)
					log("Copter returned to its takeoff position after mission interruption")
				except Exception as exc:
					warning(f"Could not return copter to takeoff position: {exc}")
			try:
				drone.land()
				landing_requested = True
			except Exception as exc:
				error(f"Could not request copter LAND after mission interruption: {exc}")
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