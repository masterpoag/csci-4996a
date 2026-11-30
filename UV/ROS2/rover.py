#!/usr/bin/env python3
"""Interactive ArduRover control using the project's MAVLink setup.

Start in SITL first. The ``move`` command drives to an east/north GPS offset,
in metres from the position captured when the rover is armed. When several
vehicles share a MAVLink connection, use ``--system-id`` to select the rover.
"""

import argparse
import math
import shlex
import sys
from collections.abc import Callable
from pathlib import Path
from threading import Event, Lock
from time import monotonic

from pymavlink import mavutil
from pymavlink.dialects.v20 import common as mavlink_common

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "code"))
from logger import error, log, warning


DEFAULT_CONNECTION = "udpin:0.0.0.0:14550"
HEARTBEAT_TIMEOUT_SECONDS = 30.0
POSITION_TIMEOUT_SECONDS = 5.0
WAYPOINT_TIMEOUT_SECONDS = 120.0
POSITION_TOLERANCE_M = 0.5
LOCAL_POSITION_TOLERANCE_M = 0.35
ARRIVAL_MAX_SPEED_MPS = 0.15
ARRIVAL_STABLE_SECONDS = 1.0
STALL_MIN_PROGRESS_M = 0.15
STALL_TIMEOUT_SECONDS = 10.0
MAX_WAYPOINT_OFFSET_M = 25.0
EARTH_RADIUS_M = 6_378_137.0
POSITION_TARGET_TYPEMASK = 0b110111111000
# Use ArduRover modes directly; a shared MAVLink connection may see a copter first.
ROVER_MODE_MAPPING = {
	"MANUAL": 0,
	"ACRO": 1,
	"LEARNING": 2,
	"STEERING": 3,
	"HOLD": 4,
	"LOITER": 5,
	"FOLLOW": 6,
	"SIMPLE": 7,
	"AUTO": 10,
	"RTL": 11,
	"SMART_RTL": 12,
	"GUIDED": 15,
	"INITIALISING": 16,
}


class ArduRoverController:
	"""High-level Guided-mode commands for a MAVLink-connected ArduRover."""

	def __init__(
		self,
		connection: str = DEFAULT_CONNECTION,
		timeout: float = HEARTBEAT_TIMEOUT_SECONDS,
		system_id: int | None = None,
	):
		self.connection = mavutil.mavlink_connection(
			connection, autoreconnect=True
		)
		self.requested_system_id = system_id
		self.target_system = 0
		self.target_component = 0
		self._heartbeat = None
		self._position = None
		self._position_received_at = 0.0
		self._horizontal_speed_mps = None
		self._heading_degrees = None
		self._armed = False
		self._started_at = monotonic()
		self._origin_lat = None
		self._origin_lon = None
		self._origin_altitude_m = None
		self._origin_east_m = None
		self._origin_north_m = None
		self._origin_down_m = None
		self._external_nav_received_at = 0.0
		self._local_position = None
		self._local_position_received_at = 0.0
		self._mav_send_lock = Lock()
		log(f"Opening MAVLink connection: {connection}")
		try:
			self.connect(timeout)
		except Exception as exc:
			error(f"MAVLink connection setup failed: {exc}")
			self.connection.close()
			raise

	def connect(self, timeout: float = HEARTBEAT_TIMEOUT_SECONDS) -> None:
		"""Select a ground-rover heartbeat, never another vehicle type."""
		deadline = monotonic() + timeout
		other_vehicles = {}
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
			system_id = message.get_srcSystem()
			if (
				self.requested_system_id is not None
				and system_id != self.requested_system_id
			):
				continue
			if message.type != mavutil.mavlink.MAV_TYPE_GROUND_ROVER:
				if system_id not in other_vehicles:
					log(
						f"Ignoring non-rover system {system_id} "
						f"(MAV_TYPE {message.type})"
					)
					other_vehicles[system_id] = message.type
				continue
			self._heartbeat = message
			self.target_system = system_id
			self.target_component = message.get_srcComponent()
			self._armed = bool(
				message.base_mode
				& mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
			)
			log(
				f"Connected to ArduRover system {self.target_system}, "
				f"component {self.target_component}; armed={self._armed}"
			)
			return
		if self.requested_system_id in other_vehicles:
			detail = (
				f"system {self.requested_system_id} reported MAV_TYPE "
				f"{other_vehicles[self.requested_system_id]}"
			)
		elif self.requested_system_id is not None:
			detail = f"no autopilot heartbeat received from system {self.requested_system_id}"
		elif other_vehicles:
			seen = ", ".join(
				f"system {system_id} (MAV_TYPE {vehicle_type})"
				for system_id, vehicle_type in sorted(other_vehicles.items())
			)
			detail = f"received non-rover autopilot heartbeat(s): {seen}"
		else:
			detail = "no autopilot heartbeat received"
		error(f"No ArduRover heartbeat within {timeout:.1f} seconds: {detail}")
		raise TimeoutError(f"No ArduRover heartbeat: {detail}")

	def _require_connected(self) -> None:
		if not self.target_system:
			raise RuntimeError("No autopilot connection is available")

	def _read_position(self, timeout: float = 0.5):
		"""Receive and cache latitude, longitude, and relative altitude."""
		self._require_connected()
		message = self.connection.recv_match(
			type="GLOBAL_POSITION_INT", blocking=True, timeout=timeout
		)
		if message is not None and message.get_srcSystem() == self.target_system:
			self._position = (
				message.lat / 1e7,
				message.lon / 1e7,
				message.relative_alt / 1000.0,
			)
			self._horizontal_speed_mps = math.hypot(message.vx, message.vy) / 100.0
			self._heading_degrees = (
				message.hdg / 100.0 if message.hdg != 65535 else None
			)
			self._position_received_at = monotonic()
		return self._position

	def _require_fresh_position(self) -> None:
		if (
			self._position is None
			or monotonic() - self._position_received_at > POSITION_TIMEOUT_SECONDS
		):
			raise RuntimeError("MAVLink position telemetry is missing or stale")

	def _read_local_position(self, timeout: float = 0.5):
		"""Receive and cache the rover's local north/east/down position."""
		self._require_connected()
		message = self.connection.recv_match(
			type="LOCAL_POSITION_NED", blocking=True, timeout=timeout
		)
		if message is not None and message.get_srcSystem() == self.target_system:
			self._local_position = (message.y, message.x, message.z)
			self._local_position_received_at = monotonic()
			return self._local_position
		return None

	def current_local_position(self):
		"""Return fresh local (east, north, down) ExternalNav coordinates."""
		deadline = monotonic() + POSITION_TIMEOUT_SECONDS
		while monotonic() < deadline:
			position = self._read_local_position(timeout=min(0.5, deadline - monotonic()))
			if position is not None:
				if monotonic() - self._local_position_received_at <= POSITION_TIMEOUT_SECONDS:
					return position
		raise TimeoutError("No fresh LOCAL_POSITION_NED message received for the rover")

	def _wait_for_position(self, timeout: float = POSITION_TIMEOUT_SECONDS):
		self._require_connected()
		deadline = monotonic() + timeout
		while monotonic() < deadline:
			position = self._read_position(
				timeout=min(0.5, max(0.0, deadline - monotonic()))
			)
			if position is not None:
				self._require_fresh_position()
				return position
		raise TimeoutError("No GLOBAL_POSITION_INT message received")

	def current_position(self):
		"""Return a fresh (latitude, longitude, relative-altitude) GPS fix."""
		position = self._wait_for_position()
		self._require_fresh_position()
		return position

	def current_heading_degrees(self) -> float:
		"""Return the fresh compass heading from GLOBAL_POSITION_INT."""
		self._wait_for_position()
		self._require_fresh_position()
		if self._heading_degrees is None:
			raise RuntimeError("Rover heading telemetry is unavailable")
		return self._heading_degrees

	def _read_heartbeat(self, timeout: float = 0.5):
		message = self.connection.recv_match(
			type="HEARTBEAT", blocking=True, timeout=timeout
		)
		if message is None or message.get_srcSystem() != self.target_system:
			return None
		self._heartbeat = message
		self._armed = bool(
			message.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
		)
		return message

	def _set_mode(self, mode: str, timeout: float = 10.0) -> None:
		self._require_connected()
		mode = mode.upper()
		if mode not in ROVER_MODE_MAPPING:
			available = ", ".join(sorted(ROVER_MODE_MAPPING))
			raise ValueError(f"Mode {mode!r} is not available; modes: {available}")
		custom_mode = ROVER_MODE_MAPPING[mode]
		log(f"Requesting flight mode {mode}")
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

	def _require_guided_and_armed(self) -> None:
		if (
			not self._armed
			or self._heartbeat is None
			or self._heartbeat.custom_mode != ROVER_MODE_MAPPING["GUIDED"]
		):
			raise RuntimeError("Arm the rover in GUIDED mode before moving")

	def arm(self) -> None:
		"""Capture a GPS origin, enter GUIDED mode, and arm the rover."""
		position = self._wait_for_position()
		self._origin_lat, self._origin_lon, self._origin_altitude_m = position
		log(
			f"Captured rover origin: lat={self._origin_lat:.7f}, "
			f"lon={self._origin_lon:.7f}, "
			f"relative_alt={self._origin_altitude_m:.2f} m"
		)
		self._set_mode("GUIDED")
		if self._armed:
			log("Rover is already armed in GUIDED mode")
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
				log("Rover armed in GUIDED mode")
				return
		error("Arm command was accepted but rover did not arm")
		raise TimeoutError("Arm command was accepted but rover did not arm")

	def configure_external_nav(self) -> None:
		"""Configure the rover for MAVLink ODOMETRY at EKF source set 2."""
		if self._armed:
			log("Rover is already armed; holding and disarming before ExternalNav setup")
			self.hold()
			self._send_command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0.0)
			deadline = monotonic() + 15.0
			while monotonic() < deadline:
				self._read_heartbeat(timeout=min(0.5, max(0.0, deadline - monotonic())))
				if not self._armed:
					break
			if self._armed:
				raise TimeoutError("Rover did not disarm before ExternalNav setup")
		viso_type = self._read_parameter("VISO_TYPE")
		if not math.isclose(viso_type, 3.0, abs_tol=0.01):
			self._set_parameter("VISO_TYPE", 3.0)
			raise RuntimeError(
				"Set VISO_TYPE=3 for MAVLink ODOMETRY. Restart/relaunch the rover "
				"and run the relay again; the rover was not armed."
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
		self._send_command(mavutil.mavlink.MAV_CMD_SET_EKF_SOURCE_SET, 2.0)
		log("Configured rover EKF source set 2 for ExternalNav")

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
		raise TimeoutError(f"Rover did not report parameter {name}")

	def _set_parameter(self, name: str, value: float, timeout: float = 5.0) -> None:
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
			response = self._receive_parameter_value(name, deadline)
			if response is not None:
				if not math.isclose(response, value, abs_tol=0.01):
					raise RuntimeError(
						f"Rover set {name} to {response:g}, expected {value:g}"
					)
				return
		raise TimeoutError(f"Rover did not confirm parameter {name}")

	def _receive_parameter_value(self, name: str, deadline: float):
		while monotonic() < deadline:
			message = self.connection.recv_match(
				type="PARAM_VALUE",
				blocking=True,
				timeout=min(0.5, max(0.0, deadline - monotonic())),
			)
			if message is None or message.get_srcSystem() != self.target_system:
				continue
			param_id = message.param_id
			if isinstance(param_id, bytes):
				param_id = param_id.decode("ascii", errors="replace")
			if param_id.rstrip("\x00") == name:
				return float(message.param_value)
		return None

	def send_external_odometry(
		self,
		position_local_frd: tuple[float, float, float],
		attitude_local_frd_body_frd: tuple[float, float, float, float],
		velocity_body_frd: tuple[float, float, float],
	) -> None:
		"""Forward local-FRD/body-FRD rover pose to ArduPilot as ODOMETRY."""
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
			0.0, 0.0, 0.0,
			[float("nan")] * 21,
			[float("nan")] * 21,
			0,
			mavlink_common.MAV_ESTIMATOR_TYPE_VISION,
			100,
		)
		with self._mav_send_lock:
			self.connection.mav.send(message)
		self._external_nav_received_at = monotonic()

	def arm_local(self) -> None:
		"""Capture the current local ExternalNav origin and arm in GUIDED mode."""
		position = self.current_local_position()
		self._origin_east_m, self._origin_north_m, self._origin_down_m = position
		log(
			f"Captured rover local movement origin: east={self._origin_east_m:.2f} m, "
			f"north={self._origin_north_m:.2f} m, down={self._origin_down_m:.2f} m"
		)
		self._set_mode("GUIDED")
		if self._armed:
			log("Rover is already armed in GUIDED mode")
			return
		self._send_command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1.0)
		deadline = monotonic() + 15.0
		while monotonic() < deadline:
			self._read_heartbeat(timeout=min(0.5, max(0.0, deadline - monotonic())))
			if self._armed:
				log("Rover armed in GUIDED mode")
				return
		raise TimeoutError("Arm command was accepted but rover did not arm")

	def disarm(self) -> None:
		"""Request disarming; the autopilot may reject it while moving."""
		log("Requesting rover disarm")
		self._send_command(
			mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0.0
		)
		self._armed = False

	def _offset_position(self, east_m: float, north_m: float):
		if self._origin_lat is None or self._origin_lon is None:
			raise RuntimeError("Arm first to capture the rover's movement origin")
		latitude_radians = math.radians(self._origin_lat)
		if abs(math.cos(latitude_radians)) < 1e-6:
			raise ValueError("GPS waypoint offsets are undefined near the poles")
		latitude = self._origin_lat + math.degrees(
			north_m / EARTH_RADIUS_M
		)
		longitude = self._origin_lon + math.degrees(
			east_m / (EARTH_RADIUS_M * math.cos(latitude_radians))
		)
		if not -90.0 <= latitude <= 90.0:
			raise ValueError("GPS waypoint is outside the valid latitude range")
		longitude = (longitude + 180.0) % 360.0 - 180.0
		return latitude, longitude

	def _send_position_target(
		self,
		latitude: float,
		longitude: float,
		*,
		yaw_degrees: float | None = None,
	) -> None:
		type_mask = POSITION_TARGET_TYPEMASK
		yaw_radians = 0.0
		if yaw_degrees is not None:
			type_mask |= 0b111
			type_mask &= ~(1 << 10)
			yaw_radians = math.radians(yaw_degrees) % (2.0 * math.pi)
		self.connection.mav.set_position_target_global_int_send(
			int((monotonic() - self._started_at) * 1000) & 0xFFFFFFFF,
			self.target_system,
			self.target_component,
			mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
			type_mask,
			int(round(latitude * 1e7)),
			int(round(longitude * 1e7)),
			self._origin_altitude_m,
			0.0,
			0.0,
			0.0,
			0.0,
			0.0,
			0.0,
			yaw_radians,
			0.0,
		)

	def turn_to_heading(self, heading_degrees: float) -> None:
		"""Turn in place toward an absolute heading while holding GPS position."""
		if not math.isfinite(heading_degrees):
			raise ValueError("Heading must be finite")
		self._require_guided_and_armed()
		latitude, longitude, _ = self.current_position()
		self._send_position_target(
			latitude, longitude, yaw_degrees=heading_degrees % 360.0
		)

	def move_to(
		self,
		east_m: float,
		north_m: float,
		*,
		on_started: Callable[[], None] | None = None,
		stop_event: Event | None = None,
	) -> None:
		"""Drive to an east/north offset in metres from the arming position."""
		if not all(math.isfinite(value) for value in (east_m, north_m)):
			raise ValueError("Movement offsets must be finite")
		if math.hypot(east_m, north_m) > MAX_WAYPOINT_OFFSET_M:
			raise ValueError(
				f"Waypoint offset must be within {MAX_WAYPOINT_OFFSET_M:.0f} m "
				"of the arming position"
			)
		self._require_guided_and_armed()
		target_lat, target_lon = self._offset_position(east_m, north_m)
		log(
			f"Driving to ENU offset east={east_m:.2f} m, "
			f"north={north_m:.2f} m from the arming position"
		)
		deadline = monotonic() + WAYPOINT_TIMEOUT_SECONDS
		next_send = 0.0
		start_notified = False
		last_position_received_at = 0.0
		arrival_started_at = None
		last_distance_m = None
		last_speed_mps = None
		best_distance_m = None
		last_progress_at = None
		has_moved = False
		while monotonic() < deadline:
			if stop_event is not None and stop_event.is_set():
				self.hold()
				raise RuntimeError("Rover movement cancelled; HOLD mode requested")
			now = monotonic()
			if now >= next_send:
				self._send_position_target(target_lat, target_lon)
				next_send = now + 0.2
				if not start_notified:
					start_notified = True
					if on_started is not None:
						on_started()
			position = self._read_position(timeout=0.2)
			self._require_fresh_position()
			if (
				position is None
				or self._position_received_at <= last_position_received_at
			):
				continue
			last_position_received_at = self._position_received_at
			north_error = math.radians(target_lat - position[0]) * EARTH_RADIUS_M
			east_error = (
				math.radians(target_lon - position[1])
				* EARTH_RADIUS_M
				* math.cos(math.radians(target_lat))
			)
			last_distance_m = math.hypot(east_error, north_error)
			last_speed_mps = self._horizontal_speed_mps
			now = monotonic()
			if best_distance_m is None:
				best_distance_m = last_distance_m
				last_progress_at = now
			elif best_distance_m - last_distance_m >= STALL_MIN_PROGRESS_M:
				best_distance_m = last_distance_m
				last_progress_at = now
				has_moved = True
			if last_speed_mps is not None and last_speed_mps > ARRIVAL_MAX_SPEED_MPS:
				has_moved = True
			if (
				last_distance_m <= POSITION_TOLERANCE_M
				and last_speed_mps is not None
				and last_speed_mps <= ARRIVAL_MAX_SPEED_MPS
			):
				if arrival_started_at is None:
					arrival_started_at = monotonic()
				elif monotonic() - arrival_started_at >= ARRIVAL_STABLE_SECONDS:
					self._send_position_target(target_lat, target_lon)
					log(
						f"Rover waypoint reached: error={last_distance_m:.2f} m, "
						f"speed={last_speed_mps:.2f} m/s"
					)
					return
			else:
				arrival_started_at = None
			if (
				has_moved
				and last_distance_m > POSITION_TOLERANCE_M
				and last_speed_mps is not None
				and last_speed_mps <= ARRIVAL_MAX_SPEED_MPS
				and last_progress_at is not None
				and now - last_progress_at >= STALL_TIMEOUT_SECONDS
			):
				self.hold()
				raise RuntimeError(
					"Rover stopped making progress before its waypoint; "
					f"entered HOLD at {last_distance_m:.2f} m from target "
					f"with speed={last_speed_mps:.2f} m/s"
				)
		error("Timed out while moving to the requested rover waypoint")
		details = ""
		if last_distance_m is not None and last_speed_mps is not None:
			details = (
				f"; last error={last_distance_m:.2f} m, "
				f"speed={last_speed_mps:.2f} m/s"
			)
		raise TimeoutError(
			"Timed out while moving to the requested rover waypoint" + details
		)

	def _send_local_position_target(self, east_m: float, north_m: float) -> None:
		with self._mav_send_lock:
			self.connection.mav.set_position_target_local_ned_send(
				int((monotonic() - self._started_at) * 1000) & 0xFFFFFFFF,
				self.target_system,
				self.target_component,
				mavutil.mavlink.MAV_FRAME_LOCAL_NED,
				POSITION_TARGET_TYPEMASK,
				north_m,
				east_m,
				0.0,
				0.0, 0.0, 0.0,
				0.0, 0.0, 0.0,
				0.0, 0.0,
			)

	def move_local(
		self,
		east_m: float,
		north_m: float,
		*,
		stop_event: Event | None = None,
	) -> None:
		"""Drive to an east/north offset in the rover's local ExternalNav frame."""
		if not all(math.isfinite(value) for value in (east_m, north_m)):
			raise ValueError("Local movement offsets must be finite")
		if math.hypot(east_m, north_m) > MAX_WAYPOINT_OFFSET_M:
			raise ValueError("Local waypoint exceeds the movement limit")
		self._require_guided_and_armed()
		deadline_for_position = monotonic() + 5.0
		current_position = None
		while monotonic() < deadline_for_position:
			current_position = self._read_local_position(timeout=0.5)
			if current_position is not None:
				break
		if current_position is None:
			raise TimeoutError("No fresh local position received for the rover visual step")
		target_east = current_position[0] + east_m
		target_north = current_position[1] + north_m
		deadline = monotonic() + WAYPOINT_TIMEOUT_SECONDS
		next_send = 0.0
		arrival_started_at = None
		last_distance = None
		while monotonic() < deadline:
			if stop_event is not None and stop_event.is_set():
				self.hold()
				raise RuntimeError("Rover movement cancelled; HOLD mode requested")
			now = monotonic()
			if now >= next_send:
				self._send_local_position_target(target_east, target_north)
				next_send = now + 0.2
			position = self._read_local_position(timeout=0.2)
			if position is None:
				continue
			distance = math.hypot(target_east - position[0], target_north - position[1])
			last_distance = distance
			if distance <= LOCAL_POSITION_TOLERANCE_M:
				if arrival_started_at is None:
					arrival_started_at = now
				elif now - arrival_started_at >= ARRIVAL_STABLE_SECONDS:
					log(f"Rover local waypoint reached: error={distance:.2f} m")
					return
			else:
				arrival_started_at = None
		details = (
			f"; last error={last_distance:.2f} m"
			if last_distance is not None
			else ""
		)
		raise TimeoutError(
			"Timed out while moving to the requested local rover waypoint" + details
		)

	def move_to_gps(
		self,
		latitude: float,
		longitude: float,
		*,
		on_started: Callable[[], None] | None = None,
		stop_event: Event | None = None,
	) -> None:
		"""Drive to a GPS coordinate, limited by the arming-origin distance cap."""
		if not math.isfinite(latitude) or not math.isfinite(longitude):
			raise ValueError("GPS coordinates must be finite")
		if not -90.0 <= latitude <= 90.0 or not -180.0 <= longitude <= 180.0:
			raise ValueError("GPS coordinates are outside valid latitude/longitude ranges")
		if self._origin_lat is None or self._origin_lon is None:
			raise RuntimeError("Arm the rover first to capture its movement origin")

		north_m = math.radians(latitude - self._origin_lat) * EARTH_RADIUS_M
		longitude_delta = (longitude - self._origin_lon + 180.0) % 360.0 - 180.0
		east_m = (
			math.radians(longitude_delta)
			* EARTH_RADIUS_M
			* math.cos(math.radians(self._origin_lat))
		)
		self.move_to(
			east_m,
			north_m,
			on_started=on_started,
			stop_event=stop_event,
		)

	def hold(self) -> None:
		"""Switch to HOLD mode to stop and hold the rover's current position."""
		log("Requesting HOLD mode")
		self._set_mode("HOLD")

	def _wait_until_stopped(self, timeout: float = 5.0) -> None:
		"""Wait until the rover reports a stable low speed in HOLD."""
		deadline = monotonic() + timeout
		stable_since = None
		while monotonic() < deadline:
			position = self._read_position(timeout=min(0.5, max(0.0, deadline - monotonic())))
			if position is not None:
				self._require_fresh_position()
				if (
					self._horizontal_speed_mps is not None
					and self._horizontal_speed_mps <= ARRIVAL_MAX_SPEED_MPS
				):
					if stable_since is None:
						stable_since = monotonic()
					elif monotonic() - stable_since >= ARRIVAL_STABLE_SECONDS:
						return
					continue
			stable_since = None
		raise TimeoutError("Rover did not stop before a reverse movement")

	def set_reverse(self, reverse: bool) -> None:
		"""Enable or disable ArduRover reverse driving."""
		log(f"Setting rover reverse={'enabled' if reverse else 'disabled'}")
		self._send_command(
			mavutil.mavlink.MAV_CMD_DO_SET_REVERSE,
			1.0 if reverse else 0.0,
		)

	def back_up(self, distance_m: float) -> None:
		"""Stop, enable reverse, and move backward along the current heading."""
		if not math.isfinite(distance_m) or distance_m <= 0.0:
			raise ValueError("Reverse backup distance must be greater than zero")
		if distance_m > MAX_WAYPOINT_OFFSET_M:
			raise ValueError("Reverse backup distance exceeds the waypoint limit")

		self.hold()
		self._wait_until_stopped()
		position = self.current_position()
		heading = self.current_heading_degrees()
		self._set_mode("GUIDED")
		self.set_reverse(True)
		try:
			latitude_radians = math.radians(position[0])
			current_north_m = (
				math.radians(position[0] - self._origin_lat)
				* EARTH_RADIUS_M
			)
			longitude_delta = (
				(position[1] - self._origin_lon + 180.0) % 360.0 - 180.0
			)
			current_east_m = (
				math.radians(longitude_delta)
				* EARTH_RADIUS_M
				* math.cos(latitude_radians)
			)
			reverse_bearing = math.radians(heading + 180.0)
			target_east_m = current_east_m + distance_m * math.sin(reverse_bearing)
			target_north_m = current_north_m + distance_m * math.cos(reverse_bearing)
			self.move_to(target_east_m, target_north_m)
		finally:
			try:
				self.set_reverse(False)
			except Exception:
				pass
			try:
				self.hold()
			except Exception:
				pass

	def close(self) -> None:
		"""Request HOLD before closing if still armed in GUIDED mode."""
		try:
			if (
				self._armed
				and self._heartbeat is not None
				and self._heartbeat.custom_mode == ROVER_MODE_MAPPING["GUIDED"]
			):
				warning("Controller closing while armed in GUIDED; requesting HOLD")
				self.hold()
		except (RuntimeError, TimeoutError, ValueError) as exc:
			warning(f"Could not switch to HOLD before disconnecting: {exc}")
		self.connection.close()
		log("MAVLink connection closed")


def _run_command(controller: ArduRoverController, parts: list[str]) -> bool:
	"""Run one parsed operator command; return false when quitting."""
	if not parts:
		return True

	command = parts[0].lower()
	log(f"Received operator command: {' '.join(parts)}")
	if command in ("help", "?"):
		log(
			"Commands: arm | disarm | mode MODE | move|moveto EAST NORTH "
			"(metres from arming point) | hold | quit"
		)
	elif command == "arm" and len(parts) == 1:
		controller.arm()
	elif command == "disarm" and len(parts) == 1:
		controller.disarm()
	elif command == "mode" and len(parts) == 2:
		controller._set_mode(parts[1].upper())
	elif command in ("move", "moveto") and len(parts) == 3:
		controller.move_to(float(parts[1]), float(parts[2]))
	elif command == "hold" and len(parts) == 1:
		controller.hold()
	elif command in ("quit", "exit") and len(parts) == 1:
		return False
	else:
		warning(
			f"Invalid command or arguments: {' '.join(parts)}. "
			'Enter "help" for commands.'
		)
	return True


def main() -> int:
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument(
		"--connection",
		default=DEFAULT_CONNECTION,
		help="pymavlink connection string (default: listen on UDP port 14550)",
	)
	parser.add_argument(
		"--system-id",
		type=int,
		help="MAVLink system ID of the rover (auto-detects a ground rover if omitted)",
	)
	args = parser.parse_args()

	if args.system_id is not None and not 1 <= args.system_id <= 255:
		parser.error("--system-id must be between 1 and 255")

	controller = None
	try:
		controller = ArduRoverController(
			args.connection, system_id=args.system_id
		)
		log(
			f"Connected to rover system {controller.target_system}. "
			'Enter "help" for commands. Only this MAVLink system ID will receive '
			"control commands."
		)
		while True:
			try:
				log("Operator prompt: rover>")
				command_line = input()
				if not _run_command(controller, shlex.split(command_line)):
					break
			except (RuntimeError, TimeoutError, ValueError) as exc:
				error(f"Operator command failed: {exc}")
	except (EOFError, KeyboardInterrupt):
		log("MAVLink rover controller stopped by operator")
	except (RuntimeError, TimeoutError, OSError) as exc:
		error(f"Could not connect to ArduPilot: {exc}")
		return 1
	finally:
		if controller is not None:
			controller.close()
	return 0


if __name__ == "__main__":
	raise SystemExit(main())
