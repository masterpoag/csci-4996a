#!/usr/bin/env python3
"""Interactive ArduCopter control using local ExternalNav positioning.

The companion computer feeds its pose to ArduPilot as MAVLink ODOMETRY, with
EKF source set 2 configured for ExternalNav. Movement consumes the resulting
LOCAL_POSITION_NED estimate.
"""

import argparse
import math
import sys
from pathlib import Path
from threading import Lock
from time import monotonic

from pymavlink import mavutil
from pymavlink.dialects.v20 import common as mavlink_common

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "code"))
from logger import error, log, warning


DEFAULT_CONNECTION = "udpin:0.0.0.0:14550"
HEARTBEAT_TIMEOUT_SECONDS = 30.0
POSITION_TIMEOUT_SECONDS = 5.0
EXTERNAL_NAV_TIMEOUT_SECONDS = 0.5
WAYPOINT_TIMEOUT_SECONDS = 45.0
POSITION_TOLERANCE_M = 0.5
POSITION_TARGET_TYPEMASK = 0b110111111000


class ArduPilotController:
	"""High-level commands for a MAVLink-connected ArduCopter vehicle."""

	def __init__(
		self,
		connection: str = DEFAULT_CONNECTION,
		timeout: float = HEARTBEAT_TIMEOUT_SECONDS,
	):
		self.connection = mavutil.mavlink_connection(
			connection, autoreconnect=True
		)
		self.target_system = 0
		self.target_component = 0
		self._heartbeat = None
		self._position = None
		self._position_received_at = 0.0
		self._external_nav_received_at = 0.0
		self._gps_position = None
		self._gps_position_received_at = 0.0
		self._armed = False
		self._vision_source_selected = False
		self._mav_send_lock = Lock()
		self._started_at = monotonic()
		self._origin_east_m = None
		self._origin_north_m = None
		self._origin_up_m = None
		self._target_altitude_m = 0.0
		log(f"Opening MAVLink connection: {connection}")
		try:
			self.connect(timeout)
		except Exception as exc:
			error(f"MAVLink connection setup failed: {exc}")
			self.connection.close()
			raise

	def connect(self, timeout: float = HEARTBEAT_TIMEOUT_SECONDS) -> None:
		"""Select the first autopilot heartbeat as the command target."""
		deadline = monotonic() + timeout
		while monotonic() < deadline:
			message = self.connection.recv_match(
				type="HEARTBEAT",
				blocking=True,
				timeout=min(1.0, max(0.0, deadline - monotonic())),
			)
			if (
				message is None
				or message.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID
			):
				continue
			self._heartbeat = message
			self.target_system = message.get_srcSystem()
			self.target_component = message.get_srcComponent()
			self._armed = bool(
				message.base_mode
				& mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
			)
			log(
				f"Connected to autopilot system {self.target_system}, "
				f"component {self.target_component}; armed={self._armed}"
			)
			return
		error(f"No autopilot heartbeat received within {timeout:.1f} seconds")
		raise TimeoutError("No autopilot heartbeat received")

	def _require_connected(self) -> None:
		if not self.target_system:
			raise RuntimeError("No autopilot connection is available")

	def _read_position(self, timeout: float = 0.5):
		"""Receive LOCAL_POSITION_NED and cache position as local east/north/up."""
		self._require_connected()
		message = self.connection.recv_match(
			type="LOCAL_POSITION_NED", blocking=True, timeout=timeout
		)
		if message is not None and message.get_srcSystem() == self.target_system:
			self._position = (
				message.y,
				message.x,
				-message.z,
			)
			self._position_received_at = monotonic()
		return self._position

	def _read_gps_position(self, timeout: float = 0.5):
		"""Read GPS coordinates for the rover destination only."""
		self._require_connected()
		message = self.connection.recv_match(
			type="GLOBAL_POSITION_INT", blocking=True, timeout=timeout
		)
		if message is not None and message.get_srcSystem() == self.target_system:
			self._gps_position = (
				message.lat / 1e7,
				message.lon / 1e7,
				message.relative_alt / 1000.0,
			)
			self._gps_position_received_at = monotonic()
		return self._gps_position

	def _require_fresh_position(self) -> None:
		if (
			self._position is None
			or monotonic() - self._position_received_at > POSITION_TIMEOUT_SECONDS
		):
			raise RuntimeError("MAVLink position telemetry is missing or stale")

	def _require_fresh_external_nav(self) -> None:
		if (
			not self._external_nav_received_at
			or monotonic() - self._external_nav_received_at
			> EXTERNAL_NAV_TIMEOUT_SECONDS
		):
			raise RuntimeError(
				"ExternalNav pose feed is missing or stale; refusing GPS-free "
				"copter movement"
			)

	def send_external_odometry(
		self,
		position_local_frd: tuple[float, float, float],
		attitude_local_frd_body_frd: tuple[float, float, float, float],
		velocity_body_frd: tuple[float, float, float],
	) -> None:
		"""Forward a local-FRD/body-FRD pose to ArduPilot as MAVLink ODOMETRY."""
		values = (*position_local_frd, *attitude_local_frd_body_frd, *velocity_body_frd)
		if not all(math.isfinite(value) for value in values):
			raise ValueError("ExternalNav pose and velocity values must be finite")
		message = mavlink_common.MAVLink_odometry_message(
			int(monotonic() * 1_000_000),
			mavlink_common.MAV_FRAME_LOCAL_FRD,
			mavlink_common.MAV_FRAME_BODY_FRD,
			*position_local_frd,
			list(attitude_local_frd_body_frd),
			*velocity_body_frd,
			0.0,
			0.0,
			0.0,
			[float("nan")] * 21,
			[float("nan")] * 21,
			0,
			mavlink_common.MAV_ESTIMATOR_TYPE_VISION,
			100,
		)
		with self._mav_send_lock:
			self.connection.mav.send(message)
		self._external_nav_received_at = monotonic()

	def configure_external_nav(self) -> None:
		"""Configure EKF source set 2 and MAVLink ODOMETRY input while disarmed."""
		if self._armed:
			raise RuntimeError("Configure ExternalNav while the copter is disarmed")
		viso_type = self._read_parameter("VISO_TYPE")
		if not math.isclose(viso_type, 3.0, abs_tol=0.01):
			self._set_parameter("VISO_TYPE", 3.0)
			raise RuntimeError(
				"Set VISO_TYPE=3 for MAVLink ODOMETRY. ArduPilot initializes "
				"the visual-odometry backend at boot, so restart/relaunch the "
				"autopilot and run the relay again; the copter was not armed."
			)
		parameters = {
			"EK3_SRC2_POSXY": 6.0,
			"EK3_SRC2_VELXY": 6.0,
			"EK3_SRC2_POSZ": 6.0,
			"EK3_SRC2_VELZ": 6.0,
			"EK3_SRC2_YAW": 6.0,
		}
		for name, value in parameters.items():
			self._set_parameter(name, value)
		log("Configured EKF source set 2 for ExternalNav")

	def _read_parameter(self, name: str, timeout: float = 5.0) -> float:
		deadline = monotonic() + timeout
		while monotonic() < deadline:
			with self._mav_send_lock:
				self.connection.mav.param_request_read_send(
					self.target_system,
					self.target_component,
					name.encode("ascii"),
					-1,
				)
			value = self._receive_parameter_value(name, deadline)
			if value is not None:
				return value
		raise TimeoutError(f"Autopilot did not report parameter {name}")

	def _set_parameter(
		self, name: str, value: float, timeout: float = 5.0
	) -> None:
		deadline = monotonic() + timeout
		while monotonic() < deadline:
			with self._mav_send_lock:
				self.connection.mav.param_set_send(
					self.target_system,
					self.target_component,
					name.encode("ascii"),
					value,
					mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
				)
			response_value = self._receive_parameter_value(name, deadline)
			if response_value is not None:
				if not math.isclose(response_value, value, abs_tol=0.01):
					raise RuntimeError(
						f"Autopilot set {name} to {response_value:g}, "
						f"expected {value:g}"
					)
				return
		raise TimeoutError(f"Autopilot did not confirm parameter {name}")

	def _receive_parameter_value(
		self, name: str, deadline: float
	) -> float | None:
		while monotonic() < deadline:
			response = self.connection.recv_match(
				type="PARAM_VALUE",
				blocking=True,
				timeout=min(0.5, max(0.0, deadline - monotonic())),
			)
			if response is None or response.get_srcSystem() != self.target_system:
				continue
			param_id = response.param_id
			if isinstance(param_id, bytes):
				param_id = param_id.decode("ascii", errors="replace")
			if param_id.rstrip("\x00") == name:
				return float(response.param_value)
		return None

	def _wait_for_position(self, timeout: float = POSITION_TIMEOUT_SECONDS):
		self._require_connected()
		deadline = monotonic() + timeout
		while monotonic() < deadline:
			position = self._read_position(
				timeout=min(0.5, max(0.0, deadline - monotonic()))
			)
			if (
				position is not None
				and monotonic() - self._position_received_at
				<= POSITION_TIMEOUT_SECONDS
			):
				self._require_fresh_external_nav()
				return position
		raise TimeoutError(
			"No fresh LOCAL_POSITION_NED message received; check the ExternalNav "
			"feed and EKF source configuration"
		)

	def current_position(self):
		"""Return fresh local (east, north, up) ExternalNav coordinates in metres."""
		position = self._wait_for_position()
		self._require_fresh_position()
		return position

	def current_gps_position(self):
		"""Return GPS coordinates reserved for the rover destination."""
		self._require_connected()
		deadline = monotonic() + POSITION_TIMEOUT_SECONDS
		while monotonic() < deadline:
			position = self._read_gps_position(
				timeout=min(0.5, max(0.0, deadline - monotonic()))
			)
			if position is not None:
				if (
					monotonic() - self._gps_position_received_at
					<= POSITION_TIMEOUT_SECONDS
				):
					return position
		raise TimeoutError(
			"No fresh GLOBAL_POSITION_INT message received for rover target"
		)

	def capture_movement_origin(self):
		"""Capture the current position as the movement origin without arming."""
		heartbeat = self._read_heartbeat(timeout=3.0)
		if heartbeat is None:
			raise TimeoutError(
				f"No heartbeat received from copter system {self.target_system} "
				"within 3 seconds"
			)
		self._require_flying_in_guided()
		position = self.current_position()
		self._origin_east_m, self._origin_north_m, self._origin_up_m = position
		log(
			"Captured local ExternalNav movement origin: "
			f"east={self._origin_east_m:.2f} m, "
			f"north={self._origin_north_m:.2f} m, "
			f"up={self._origin_up_m:.2f} m"
		)
		return position

	def _read_heartbeat(self, timeout: float = 0.5):
		deadline = monotonic() + timeout
		while monotonic() < deadline:
			message = self.connection.recv_match(
				type="HEARTBEAT",
				blocking=True,
				timeout=min(0.25, max(0.0, deadline - monotonic())),
			)
			if message is None or message.get_srcSystem() != self.target_system:
				continue
			self._heartbeat = message
			self._armed = bool(
				message.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
			)
			return message
		return None

	def _set_mode(self, mode: str, timeout: float = 10.0) -> None:
		self._require_connected()
		mapping = self.connection.mode_mapping()
		if not mapping or mode not in mapping:
			available = ", ".join(sorted(mapping or {}))
			raise ValueError(f"Mode {mode!r} is not available; modes: {available}")
		custom_mode = mapping[mode]
		log(f"Requesting flight mode {mode}")
		with self._mav_send_lock:
			self.connection.mav.set_mode_send(
				self.target_system,
				mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
				custom_mode,
			)
		deadline = monotonic() + timeout
		while monotonic() < deadline:
			heartbeat = self._read_heartbeat(
				timeout=min(0.5, max(0.0, deadline - monotonic()))
			)
			if heartbeat is not None and heartbeat.custom_mode == custom_mode:
				log(f"Autopilot entered {mode} mode")
				return
		error(f"Timed out waiting for {mode} mode")
		raise TimeoutError(f"Autopilot did not enter {mode} mode")

	def _send_command(self, command: int, *parameters: float, timeout: float = 10.0):
		"""Send COMMAND_LONG and wait for the matching acknowledgement."""
		self._require_connected()
		padded_parameters = list(parameters[:7])
		padded_parameters.extend([0.0] * (7 - len(padded_parameters)))
		log(f"Sending MAVLink command {command} with parameters {padded_parameters}")
		with self._mav_send_lock:
			self.connection.mav.command_long_send(
				self.target_system,
				self.target_component,
				command,
				0,
				*padded_parameters,
			)
		deadline = monotonic() + timeout
		while monotonic() < deadline:
			ack = self.connection.recv_match(
				type="COMMAND_ACK",
				blocking=True,
				timeout=min(0.5, max(0.0, deadline - monotonic())),
			)
			if (
				ack is None
				or ack.get_srcSystem() != self.target_system
				or ack.command != command
				or ack.result == mavutil.mavlink.MAV_RESULT_IN_PROGRESS
			):
				continue
			if ack.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
				error(f"MAVLink command {command} rejected with result {ack.result}")
				raise RuntimeError(
					f"Command {command} rejected with result {ack.result}"
				)
			log(f"MAVLink command {command} accepted")
			return
		error(f"No acknowledgement for MAVLink command {command}")
		raise TimeoutError(f"No acknowledgement for MAVLink command {command}")

	def _ensure_guided_and_armed(self) -> None:
		if not self._vision_source_selected:
			self.select_navigation_source("vision")
		if self._origin_east_m is None:
			position = self._wait_for_position()
			self._origin_east_m, self._origin_north_m, self._origin_up_m = position
			log(
				"Captured local ExternalNav movement origin: "
				f"east={self._origin_east_m:.2f} m, "
				f"north={self._origin_north_m:.2f} m, "
				f"up={self._origin_up_m:.2f} m"
			)
		self._set_mode("GUIDED")
		self._require_fresh_external_nav()
		if self._armed:
			log("Vehicle is already armed in GUIDED mode")
			return
		self._send_command(
			mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1.0
		)
		deadline = monotonic() + 15.0
		while monotonic() < deadline:
			self._read_heartbeat(
				timeout=min(0.5, max(0.0, deadline - monotonic()))
			)
			if self._armed:
				log("Vehicle armed in GUIDED mode")
				return
		error("Arm command was accepted but vehicle did not arm")
		raise TimeoutError("Arm command was accepted but vehicle did not arm")

	def _require_flying_in_guided(self) -> None:
		mapping = self.connection.mode_mapping() or {}
		if (
			not self._armed
			or self._heartbeat is None
			or self._heartbeat.custom_mode != mapping.get("GUIDED")
		):
			raise RuntimeError("Vehicle must be armed in GUIDED mode first")

	def arm(self) -> None:
		"""Select GUIDED mode and arm the vehicle."""
		self._ensure_guided_and_armed()

	def disarm(self) -> None:
		"""Request disarming; the autopilot may reject this while airborne."""
		log("Requesting vehicle disarm")
		self._send_command(
			mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0.0
		)

	def select_navigation_source(self, source: str) -> None:
		"""Select the ExternalNav EKF source set."""
		if source != "vision":
			raise ValueError("Only the 'vision' navigation source is supported")
		if self._armed:
			raise RuntimeError("Select the navigation source while disarmed")
		self._send_command(
			mavutil.mavlink.MAV_CMD_SET_EKF_SOURCE_SET,
			2.0,
		)
		self._vision_source_selected = True
		log("ExternalNav EKF source set 2 requested")

	def takeoff(self, altitude_m: float) -> None:
		"""Arm in GUIDED mode and take off using local ExternalNav altitude."""
		if not math.isfinite(altitude_m) or altitude_m <= 0:
			raise ValueError("altitude_m must be a finite positive number")
		log(f"Starting takeoff to {altitude_m:.2f} m")
		self._ensure_guided_and_armed()
		if self._origin_up_m is None:
			raise RuntimeError("Local ExternalNav movement origin is unavailable")
		self._target_altitude_m = self._origin_up_m + float(altitude_m)
		self._send_command(
			mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
			0.0,
			0.0,
			0.0,
			0.0,
			0.0,
			0.0,
			float(altitude_m),
		)
		deadline = monotonic() + WAYPOINT_TIMEOUT_SECONDS
		while monotonic() < deadline:
			self._require_fresh_external_nav()
			position = self._read_position(timeout=0.5)
			self._require_fresh_position()
			if (
				position is not None
				and position[2] >= self._target_altitude_m - POSITION_TOLERANCE_M
			):
				log(
					f"Takeoff altitude reached: "
					f"{position[2] - self._origin_up_m:.2f} m above origin"
				)
				return
		error(
			f"Timed out waiting to reach takeoff altitude "
			f"{altitude_m:.2f} m above the local origin"
		)
		raise TimeoutError("Timed out waiting to reach takeoff altitude")

	def _send_position_target(
		self, east_m: float, north_m: float, up_m: float
	) -> None:
		"""Send an absolute local-NED setpoint from local east/north/up values."""
		with self._mav_send_lock:
			self.connection.mav.set_position_target_local_ned_send(
				int((monotonic() - self._started_at) * 1000) & 0xFFFFFFFF,
				self.target_system,
				self.target_component,
				mavutil.mavlink.MAV_FRAME_LOCAL_NED,
				POSITION_TARGET_TYPEMASK,
				north_m,
				east_m,
				-up_m,
				0.0,
				0.0,
				0.0,
				0.0,
				0.0,
				0.0,
				0.0,
				0.0,
			)

	def move_to(
		self,
		east_m: float,
		north_m: float,
		up_m: float,
		*,
		horizontal_tolerance_m: float = POSITION_TOLERANCE_M,
	) -> None:
		"""Move to fixed east/north/up coordinates relative to the arming point."""
		target_coordinates = (east_m, north_m, up_m)
		if not all(math.isfinite(value) for value in target_coordinates):
			raise ValueError("movement coordinates must be finite")
		if (
			not math.isfinite(horizontal_tolerance_m)
			or not 0.0 < horizontal_tolerance_m <= POSITION_TOLERANCE_M
		):
			raise ValueError(
				"horizontal_tolerance_m must be positive and no greater than "
				f"{POSITION_TOLERANCE_M:.1f} m"
			)
		self._require_flying_in_guided()
		if self._origin_east_m is None:
			raise RuntimeError(
				"Arm first to capture the local ExternalNav movement origin"
			)
		target_east = self._origin_east_m + east_m
		target_north = self._origin_north_m + north_m
		self._target_altitude_m = self._origin_up_m + up_m
		log(
			f"Moving to ENU offset east={east_m:.2f} m, north={north_m:.2f} m, "
			f"up={up_m:.2f} m using local ExternalNav; "
			f"target up={self._target_altitude_m:.2f} m; "
			f"horizontal tolerance={horizontal_tolerance_m:.2f} m"
		)
		deadline = monotonic() + WAYPOINT_TIMEOUT_SECONDS
		next_send = 0.0
		while monotonic() < deadline:
			self._require_fresh_external_nav()
			now = monotonic()
			if now >= next_send:
				self._send_position_target(
					target_east, target_north, self._target_altitude_m
				)
				next_send = now + 0.2
			position = self._read_position(timeout=0.2)
			self._require_fresh_position()
			if position is None:
				continue
			east_error = target_east - position[0]
			north_error = target_north - position[1]
			altitude_error = self._target_altitude_m - position[2]
			if (
				math.hypot(east_error, north_error) <= horizontal_tolerance_m
				and abs(altitude_error) <= POSITION_TOLERANCE_M
			):
				self._send_position_target(
					target_east, target_north, self._target_altitude_m
				)
				log("Movement target reached")
				return
		error("Timed out while moving to the requested position")
		raise TimeoutError("Timed out while moving to the requested position")

	def turn(self, degrees: float) -> None:
		"""Turn relative to the current heading; positive degrees are clockwise."""
		if not math.isfinite(degrees):
			raise ValueError("degrees must be finite")
		self._require_flying_in_guided()
		log(f"Turning {degrees:.2f} degrees relative to current heading")
		self._send_command(
			mavutil.mavlink.MAV_CMD_CONDITION_YAW,
			abs(degrees) % 360.0,
			0.0,
			1.0 if degrees >= 0 else -1.0,
			1.0,
		)

	def hover(self) -> None:
		"""Hold the current local ExternalNav position and altitude in GUIDED mode."""
		self._require_flying_in_guided()
		position = self._wait_for_position()
		self._target_altitude_m = position[2]
		log(
			f"Holding local ExternalNav position east={position[0]:.2f} m, "
			f"north={position[1]:.2f} m, up={position[2]:.2f} m"
		)
		self._send_position_target(position[0], position[1], position[2])

	def land(self) -> None:
		"""Switch to ArduCopter LAND mode."""
		log("Requesting LAND mode")
		self._set_mode("LAND")

	def close(self) -> None:
		"""Request LAND before closing if still armed in GUIDED mode."""
		try:
			mapping = self.connection.mode_mapping() or {}
			if (
				self._armed
				and self._heartbeat is not None
				and self._heartbeat.custom_mode == mapping.get("GUIDED")
			):
				warning("Controller closing while armed in GUIDED; requesting LAND")
				self.land()
		except (RuntimeError, TimeoutError, ValueError) as exc:
			warning(f"Could not switch to LAND before disconnecting: {exc}")
		self.connection.close()
		log("MAVLink connection closed")


def _run_command(controller: ArduPilotController, parts: list[str]) -> None:
	if not parts:
		return

	command = parts[0].lower()
	log(f"Received operator command: {' '.join(parts)}")
	if command in ("help", "?"):
		log(
			"Commands: source vision | arm | takeoff METERS | land | "
			"turn DEGREES | moveto EAST NORTH UP (meters from arming point) | "
			"move EAST NORTH UP | fly EAST NORTH UP | hover | disarm | quit"
		)
	elif command == "source" and len(parts) == 2:
		controller.select_navigation_source(parts[1].lower())
	elif command == "arm" and len(parts) == 1:
		controller.arm()
	elif command == "disarm" and len(parts) == 1:
		controller.disarm()
	elif command == "takeoff" and len(parts) == 2:
		controller.takeoff(float(parts[1]))
	elif command == "land" and len(parts) == 1:
		controller.land()
	elif command == "turn" and len(parts) == 2:
		controller.turn(float(parts[1]))
	elif command in ("moveto", "move", "fly") and len(parts) == 4:
		controller.move_to(float(parts[1]), float(parts[2]), float(parts[3]))
	elif command == "hover" and len(parts) == 1:
		controller.hover()
	elif command in ("quit", "exit") and len(parts) == 1:
		raise EOFError
	else:
		warning(
			f"Invalid command or arguments: {' '.join(parts)}. "
			'Enter "help" for commands.'
		)


def main() -> int:
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument(
		"--connection",
		default=DEFAULT_CONNECTION,
		help="pymavlink connection string (default: listen on UDP port 14550)",
	)
	args = parser.parse_args()

	controller = None
	try:
		controller = ArduPilotController(args.connection)
		log(
			f"Connected to system {controller.target_system}. "
			'Enter "help" for commands.'
		)
		while True:
			try:
				log("Operator prompt: drone>")
				_run_command(controller, input().strip().split())
			except (RuntimeError, TimeoutError, ValueError) as exc:
				error(f"Operator command failed: {exc}")
	except (EOFError, KeyboardInterrupt):
		log("MAVLink controller stopped by operator")
	except (RuntimeError, TimeoutError, OSError) as exc:
		error(f"Could not connect to ArduPilot: {exc}")
		return 1
	finally:
		if controller is not None:
			controller.close()
	return 0


if __name__ == "__main__":
	raise SystemExit(main())
