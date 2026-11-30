#!/usr/bin/env python3
"""Display a ROS 2 Image topic with OpenCV.

Run after sourcing the ROS 2 environment, and set ROS_DOMAIN_ID to match the
camera publisher when it runs in a different ROS 2 domain.
"""

import argparse
import importlib
import os
from pathlib import Path
import sys
from time import monotonic


DEFAULT_TOPIC = "/camera/image"
PUBLISHER_DISCOVERY_TIMEOUT_SECONDS = 20.0


def load_camera_tools():
	camera_directory = Path(__file__).resolve().parents[2] / "code" / "camera"
	sys.path.insert(0, str(camera_directory))
	try:
		return importlib.import_module("basic")
	finally:
		sys.path.remove(str(camera_directory))


def image_message_to_bgr(message, np, cv2):
	"""Convert common raw ROS image encodings to an OpenCV BGR frame."""
	encodings = {
		"bgr8": (np.uint8, 3, None),
		"rgb8": (np.uint8, 3, cv2.COLOR_RGB2BGR),
		"bgra8": (np.uint8, 4, cv2.COLOR_BGRA2BGR),
		"rgba8": (np.uint8, 4, cv2.COLOR_RGBA2BGR),
		"mono8": (np.uint8, 1, cv2.COLOR_GRAY2BGR),
		"16UC1": (
			np.dtype(">u2" if message.is_bigendian else "<u2"),
			1,
			cv2.COLOR_GRAY2BGR,
		),
		"mono16": (
			np.dtype(">u2" if message.is_bigendian else "<u2"),
			1,
			cv2.COLOR_GRAY2BGR,
		),
	}
	try:
		dtype, channels, color_conversion = encodings[message.encoding]
	except KeyError as exc:
		raise ValueError(
			f"Unsupported image encoding {message.encoding!r}; supported encodings: "
			+ ", ".join(sorted(encodings))
		) from exc

	if message.height <= 0 or message.width <= 0:
		raise ValueError(
			f"Invalid image dimensions {message.width}x{message.height}"
		)
	row_bytes = message.width * channels * np.dtype(dtype).itemsize
	if message.step < row_bytes:
		raise ValueError(
			f"Image row stride {message.step} is smaller than {row_bytes} bytes"
		)
	if len(message.data) < message.step * message.height:
		raise ValueError(
			f"Image data has {len(message.data)} bytes; "
			f"{message.step * message.height} required by its dimensions and stride"
		)
	if message.step % np.dtype(dtype).itemsize:
		raise ValueError(
			f"Image row stride {message.step} is not aligned to its pixel type"
		)

	row_items = message.step // np.dtype(dtype).itemsize
	image = np.frombuffer(
		message.data,
		dtype=dtype,
		count=message.height * row_items,
	).reshape(message.height, row_items)
	image = image[:, : message.width * channels]
	if channels > 1:
		image = image.reshape(message.height, message.width, channels)

	if np.dtype(dtype).itemsize > 1:
		image = image.astype(np.uint16, copy=False)
		image = cv2.convertScaleAbs(image, alpha=255.0 / 65535.0)
	if color_conversion is not None:
		image = cv2.cvtColor(image, color_conversion)
	return image


def main() -> int:
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument(
		"--topic",
		default=DEFAULT_TOPIC,
		help=f"ROS 2 sensor_msgs/Image topic (default: {DEFAULT_TOPIC})",
	)
	parser.add_argument(
		"--mode",
		choices=("menu", "view", "yolo", "mask", "edges", "all", "dice"),
		default="menu",
		help="processing mode; use menu to select and change modes interactively",
	)
	args = parser.parse_args()

	try:
		import cv2
		import numpy as np
		import rclpy
		from rclpy.qos import qos_profile_sensor_data
		from sensor_msgs.msg import Image
		camera_tools = load_camera_tools()
	except ImportError as exc:
		print(
			f"A required ROS 2 or image package is unavailable: {exc}",
			file=sys.stderr,
		)
		return 1

	initialized = False
	node = None
	try:
		rclpy.init()
		initialized = True
		node = rclpy.create_node("camera_viewer")
		window_name = f"ROS 2 Camera: {args.topic}"
		frame_received = False
		selected_mode = [args.mode]
		selected_color = [camera_tools.COLOR_RANGES["Red"]]

		def display_image(message: Image) -> None:
			nonlocal frame_received
			try:
				frame = image_message_to_bgr(message, np, cv2)
			except (ValueError, BufferError, TypeError) as exc:
				node.get_logger().error(
					f"Could not convert {message.encoding} camera image: {exc}"
				)
				return

			cv2.imshow(window_name, frame)
			mode = selected_mode[0]
			if mode in ("yolo", "all"):
				camera_tools.visualizeYOLO(frame)
			if mode in ("mask", "all"):
				mask = camera_tools.color_mask(frame, selected_color[0])
				cv2.imshow("mask", mask)
			if mode in ("edges", "all"):
				camera_tools.edgeDetection(frame)
			if not frame_received:
				node.get_logger().info(f"Receiving images from {args.topic}")
			frame_received = True

		node.create_subscription(
			Image,
			args.topic,
			display_image,
			qos_profile_sensor_data,
		)
		domain_id = os.environ.get("ROS_DOMAIN_ID", "0 (default)")
		node.get_logger().info(
			f"Waiting for ROS 2 Image publisher on {args.topic} "
			f"(ROS_DOMAIN_ID={domain_id})"
		)

		deadline = monotonic() + PUBLISHER_DISCOVERY_TIMEOUT_SECONDS
		while rclpy.ok() and monotonic() < deadline:
			publishers = node.get_publishers_info_by_topic(args.topic)
			if publishers:
				publisher_types = {publisher.topic_type for publisher in publishers}
				if publisher_types != {"sensor_msgs/msg/Image"}:
					raise RuntimeError(
						f"{args.topic} has publisher type(s) "
						f"{', '.join(sorted(publisher_types))}; expected "
						"sensor_msgs/msg/Image"
					)
				node.get_logger().info(
					f"Found {len(publishers)} image publisher(s); "
					"press q in the image window to quit"
				)
				break
			rclpy.spin_once(node, timeout_sec=0.1)
		else:
			available_image_topics = [
				name
				for name, types in node.get_topic_names_and_types()
				if "sensor_msgs/msg/Image" in types
			]
			available = ", ".join(available_image_topics) or "none found"
			raise TimeoutError(
				f"No sensor_msgs/msg/Image publisher discovered on {args.topic} "
				f"after {PUBLISHER_DISCOVERY_TIMEOUT_SECONDS:g} seconds. "
				f"Image topics visible in this ROS 2 domain: {available}. "
				"Check that the camera publisher is running and that both "
				"machines use the same ROS_DOMAIN_ID and can discover each "
				"other over DDS."
			)

		fixed_mode = args.mode != "menu"
		while rclpy.ok():
			if args.mode != "menu":
				selected_mode[0] = args.mode
				node.get_logger().info(
					f"Running {args.mode} mode; press q to exit"
				)
			while rclpy.ok() and selected_mode[0] != "menu":
				rclpy.spin_once(node, timeout_sec=0.01)
				if cv2.waitKey(1) & 0xFF == ord("q"):
					selected_mode[0] = "menu"
					cv2.destroyAllWindows()
					break
			if fixed_mode or not rclpy.ok():
				break

			print(
				"\nChoose a ROS camera mode:\n"
				"1. YOLO predictions\n"
				"2. Color mask\n"
				"3. Edge detection\n"
				"4. Run all processing modes\n"
				"5. Display camera only\n"
				"7. Detect die colors\n"
				"0. Exit"
			)
			choice = input("Choice: ").strip()
			modes = {
				"1": "yolo",
				"2": "mask",
				"3": "edges",
				"4": "all",
				"5": "view",
				"7": "dice",
			}
			if choice == "0":
				break
			if choice not in modes:
				print("Invalid choice.")
				continue

			if choice in ("2", "4"):
				print("\nChoose a color:")
				for index, color_name in enumerate(
					camera_tools.COLOR_MENU, start=1
				):
					print(f"{index}. {color_name}")
				print("0. Back")
				color_choice = input("Color: ").strip()
				if color_choice == "0":
					continue
				if (
					not color_choice.isdigit()
					or not 1 <= int(color_choice) <= len(camera_tools.COLOR_MENU)
				):
					print("Invalid color choice.")
					continue
				color_name = camera_tools.COLOR_MENU[int(color_choice) - 1]
				selected_color[0] = camera_tools.COLOR_RANGES[color_name]

			selected_mode[0] = modes[choice]
			node.get_logger().info(
				f"Selected {selected_mode[0]} mode; press q in the image window "
				"to choose another mode"
			)
	except KeyboardInterrupt:
		pass
	except Exception as exc:
		print(f"Camera viewer failed: {exc}", file=sys.stderr)
		return 1
	finally:
		if node is not None:
			node.destroy_node()
		if initialized and rclpy.ok():
			rclpy.shutdown()
		if "cv2" in locals():
			cv2.destroyAllWindows()

	return 0


if __name__ == "__main__":
	raise SystemExit(main())
