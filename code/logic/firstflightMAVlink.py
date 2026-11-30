"""Reusable ArduCopter square-flight helpers using direct MAVLink.

Example from the repository root::

    from UV.logic.firstflightMAVlink import create_flight_controller

    vehicle = create_flight_controller("udpin:0.0.0.0:14550")
    try:
        vehicle.check_prearm()
        vehicle.set_mode("GUIDED")
        vehicle.arm()
        origin_lat, origin_lon = vehicle.takeoff_to_altitude(3.0)
        vehicle.fly_square(side_m=3.0)
        vehicle.land()
    finally:
        vehicle.close()

The flight methods send real vehicle commands. Start in SITL and retain a
working RC/GCS failsafe when operating a real vehicle.
"""

import argparse
import math
import sys
from time import monotonic


DEFAULT_CONNECTION = "udpin:0.0.0.0:14550"
GUIDED_MODE = "GUIDED"
LAND_MODE = "LAND"
TAKEOFF_ALTITUDE_M = 3.0
SQUARE_SIDE_M = 3.0
POSITION_TOLERANCE_M = 0.5
HEARTBEAT_TIMEOUT_SECONDS = 30.0
POSITION_TIMEOUT_SECONDS = 5.0
WAYPOINT_TIMEOUT_SECONDS = 45.0
LAND_TIMEOUT_SECONDS = 90.0
POSITION_TARGET_TYPEMASK = 0b110111111000
EARTH_RADIUS_M = 6_378_137.0


class MavlinkFlightController:
	"""High-level helpers for a MAVLink-connected ArduCopter vehicle."""

	def __init__(self, connection_string: str = DEFAULT_CONNECTION) -> None:
		try:
			from pymavlink import mavutil
		except ImportError as exc:
			raise RuntimeError(f"pymavlink is unavailable: {exc}") from exc

		self.mavutil = mavutil
		self.master = mavutil.mavlink_connection(
			connection_string, autoreconnect=True
		)
		self.target_system = 0
		self.target_component = 0
		self.heartbeat = None
		self.position = None
		self.position_received_at = 0.0
		self.armed = False
		self._started_at = monotonic()
		self.origin_lat = None
		self.origin_lon = None
		self.target_altitude_m = TAKEOFF_ALTITUDE_M

	def connect(self, timeout: float = HEARTBEAT_TIMEOUT_SECONDS) -> None:
		"""Wait for an autopilot heartbeat and select it as the command target."""
		deadline = monotonic() + timeout
		while monotonic() < deadline:
			message = self.master.recv_match(
				type="HEARTBEAT",
				blocking=True,
				timeout=min(1.0, max(0.0, deadline - monotonic())),
			)
			if message is None:
				continue
			if message.autopilot == self.mavutil.mavlink.MAV_AUTOPILOT_INVALID:
				continue
			self.heartbeat = message
			self.target_system = message.get_srcSystem()
			self.target_component = message.get_srcComponent()
			self.armed = bool(
				message.base_mode
				& self.mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
			)
			return
		raise TimeoutError("No autopilot heartbeat received")

	def close(self) -> None:
		"""Close the MAVLink connection without issuing a vehicle command."""
		self.master.close()

	def _require_connected(self) -> None:
		if not self.target_system:
			raise RuntimeError("Call connect() before sending vehicle commands")

	def _read_position(self, timeout: float = 0.5):
		"""Receive the next global position and cache lat/lon and home-relative altitude."""
		message = self.master.recv_match(
			type="GLOBAL_POSITION_INT", blocking=True, timeout=timeout
		)
		if message is not None:
			if message.get_srcSystem() != self.target_system:
				return self.position
			self.position = (
				message.lat / 1e7,
				message.lon / 1e7,
				message.relative_alt / 1000.0,
			)
			self.position_received_at = monotonic()
		return self.position

	def _require_fresh_position(self) -> None:
		if (
			self.position is None
			or monotonic() - self.position_received_at > POSITION_TIMEOUT_SECONDS
		):
			raise RuntimeError("MAVLink position telemetry is missing or stale")

	def wait_for_position(self, timeout: float = POSITION_TIMEOUT_SECONDS):
		"""Wait for GLOBAL_POSITION_INT and return (latitude, longitude, altitude)."""
		self._require_connected()
		deadline = monotonic() + timeout
		while monotonic() < deadline:
			position = self._read_position(timeout=min(0.5, deadline - monotonic()))
			if position is not None:
				return position
		raise TimeoutError("No GLOBAL_POSITION_INT message received")

	def check_prearm(self, timeout: float = 30.0) -> None:
		"""Check for fresh global position; ArduPilot checks arming prerequisites."""
		self._require_connected()
		self.wait_for_position(timeout=timeout)
		self._require_fresh_position()

	def set_mode(self, mode: str, timeout: float = 10.0) -> None:
		"""Set an ArduCopter mode by name and wait until its heartbeat confirms it."""
		self._require_connected()
		mapping = self.master.mode_mapping()
		if not mapping or mode not in mapping:
			raise ValueError(f"Mode {mode!r} is not available on this vehicle")
		custom_mode = mapping[mode]
		self.master.mav.set_mode_send(
			self.target_system,
			self.mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
			custom_mode,
		)
		deadline = monotonic() + timeout
		while monotonic() < deadline:
			heartbeat = self.master.recv_match(
				type="HEARTBEAT",
				blocking=True,
				timeout=min(0.5, max(0.0, deadline - monotonic())),
			)
			if heartbeat is None or heartbeat.get_srcSystem() != self.target_system:
				continue
			self.heartbeat = heartbeat
			self.armed = bool(
				heartbeat.base_mode
				& self.mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
			)
			if heartbeat.custom_mode == custom_mode:
				return
		raise TimeoutError(f"Autopilot did not enter {mode} mode")

	def _send_command(self, command: int, *parameters: float, timeout: float = 10.0):
		"""Send COMMAND_LONG and wait for its matching acknowledgement."""
		self._require_connected()
		padded_parameters = list(parameters[:7])
		padded_parameters.extend([0.0] * (7 - len(padded_parameters)))
		self.master.mav.command_long_send(
			self.target_system,
			self.target_component,
			command,
			0,
			*padded_parameters,
		)
		deadline = monotonic() + timeout
		while monotonic() < deadline:
			ack = self.master.recv_match(
				type="COMMAND_ACK",
				blocking=True,
				timeout=min(0.5, max(0.0, deadline - monotonic())),
			)
			if ack is None or ack.get_srcSystem() != self.target_system:
				continue
			if ack.command != command:
				continue
			if ack.result == self.mavutil.mavlink.MAV_RESULT_IN_PROGRESS:
				continue
			if ack.result != self.mavutil.mavlink.MAV_RESULT_ACCEPTED:
				raise RuntimeError(
					f"Command {command} rejected with result {ack.result}"
				)
			return ack
		raise TimeoutError(f"No acknowledgement for MAVLink command {command}")

	def arm(self, timeout: float = 15.0) -> None:
		"""Arm via MAV_CMD_COMPONENT_ARM_DISARM and wait for armed heartbeat state."""
		self._send_command(
			self.mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1.0
		)
		deadline = monotonic() + timeout
		while monotonic() < deadline:
			heartbeat = self.master.recv_match(
				type="HEARTBEAT",
				blocking=True,
				timeout=min(0.5, max(0.0, deadline - monotonic())),
			)
			if heartbeat is None or heartbeat.get_srcSystem() != self.target_system:
				continue
			self.heartbeat = heartbeat
			self.armed = bool(
				heartbeat.base_mode
				& self.mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
			)
			if self.armed:
				return
		raise TimeoutError("Arm command was accepted but vehicle did not arm")

	def takeoff_to_altitude(
		self, altitude_m: float, timeout: float = 45.0
	) -> tuple[float, float]:
		"""Take off to a home-relative altitude and return origin latitude/longitude."""
		if altitude_m <= 0:
			raise ValueError("Takeoff altitude must be greater than zero")
		self._require_connected()
		self.origin_lat, self.origin_lon, start_altitude = self.wait_for_position()
		self.target_altitude_m = float(altitude_m)
		self._send_command(
			self.mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
			0.0,
			0.0,
			0.0,
			0.0,
			0.0,
			0.0,
			self.target_altitude_m,
		)
		deadline = monotonic() + timeout
		while monotonic() < deadline:
			position = self._read_position(timeout=0.5)
			if position is None:
				continue
			if position[2] - start_altitude >= altitude_m - POSITION_TOLERANCE_M:
				return self.origin_lat, self.origin_lon
		raise TimeoutError("Timed out waiting to reach takeoff altitude")

	def _send_position_target(self, latitude: float, longitude: float) -> None:
		"""Send a home-relative global position target for Guided mode."""
		self._require_connected()
		self.master.mav.set_position_target_global_int_send(
			int((monotonic() - self._started_at) * 1000) & 0xFFFFFFFF,
			self.target_system,
			self.target_component,
			self.mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
			POSITION_TARGET_TYPEMASK,
			int(round(latitude * 1e7)),
			int(round(longitude * 1e7)),
			self.target_altitude_m,
			0.0,
			0.0,
			0.0,
			0.0,
			0.0,
			0.0,
			0.0,
			0.0,
		)

	def _offset_position(self, east_m: float, north_m: float) -> tuple[float, float]:
		if self.origin_lat is None or self.origin_lon is None:
			raise RuntimeError("Take off first to capture a GPS origin")
		latitude_radians = math.radians(self.origin_lat)
		latitude = self.origin_lat + math.degrees(north_m / EARTH_RADIUS_M)
		longitude = self.origin_lon + math.degrees(
			east_m / (EARTH_RADIUS_M * math.cos(latitude_radians))
		)
		return latitude, longitude

	def move_to(
		self,
		east_m: float,
		north_m: float,
		timeout: float = WAYPOINT_TIMEOUT_SECONDS,
	) -> None:
		"""Move to east/north offsets in metres from the captured takeoff location."""
		target_lat, target_lon = self._offset_position(east_m, north_m)
		deadline = monotonic() + timeout
		next_send = 0.0
		while monotonic() < deadline:
			now = monotonic()
			if now >= next_send:
				self._send_position_target(target_lat, target_lon)
				next_send = now + 0.2
			position = self._read_position(timeout=0.2)
			self._require_fresh_position()
			if position is None:
				continue
			north_error = math.radians(target_lat - position[0]) * EARTH_RADIUS_M
			east_error = (
				math.radians(target_lon - position[1])
				* EARTH_RADIUS_M
				* math.cos(math.radians(target_lat))
			)
			if math.hypot(east_error, north_error) <= POSITION_TOLERANCE_M:
				self._send_position_target(target_lat, target_lon)
				return
		self._send_position_target(*self._offset_position(0.0, 0.0))
		raise TimeoutError("Timed out while moving to a waypoint")

	def fly_square(self, side_m: float = SQUARE_SIDE_M) -> None:
		"""Fly a closed square using offsets from the captured takeoff location."""
		if side_m <= 0:
			raise ValueError("Square side length must be greater than zero")
		for index, (east_m, north_m) in enumerate(
			(
				(side_m, 0.0),
				(side_m, side_m),
				(0.0, side_m),
				(0.0, 0.0),
			),
			start=1,
		):
			print(f"Flying square leg {index}/4")
			self.move_to(east_m, north_m)

	def land(self, timeout: float = LAND_TIMEOUT_SECONDS) -> None:
		"""Select LAND mode and wait for touchdown and disarming."""
		self.set_mode(LAND_MODE)
		deadline = monotonic() + timeout
		landed_since = None
		while monotonic() < deadline:
			position = self._read_position(timeout=0.25)
			heartbeat = self.master.recv_match(
				type="HEARTBEAT", blocking=False
			)
			if heartbeat is not None and heartbeat.get_srcSystem() == self.target_system:
				self.heartbeat = heartbeat
				self.armed = bool(
					heartbeat.base_mode
					& self.mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
				)
			if (
				position is not None
				and position[2] <= POSITION_TOLERANCE_M
				and not self.armed
			):
				landed_since = landed_since or monotonic()
				if monotonic() - landed_since >= 2.0:
					return
			else:
				landed_since = None
		raise TimeoutError("Timed out waiting for touchdown and disarming")

	def request_emergency_land(self) -> None:
		"""Best-effort LAND mode request if this controller believes it is armed."""
		if not self.armed or not self.target_system:
			return
		try:
			self.set_mode(LAND_MODE)
		except Exception as exc:
			print(
				f"Could not request LAND mode; use RC/GCS failsafe: {exc}",
				file=sys.stderr,
			)

	def run_square_mission(
		self,
		altitude_m: float = TAKEOFF_ALTITUDE_M,
		side_m: float = SQUARE_SIDE_M,
		confirm: bool = True,
	) -> None:
		"""Check GPS, confirm, arm, take off, fly a square, return, and land."""
		self.check_prearm()
		if confirm and input("Type FLY to arm and start: ").strip() != "FLY":
			print("Flight cancelled")
			return
		self.set_mode(GUIDED_MODE)
		self.arm()
		self.takeoff_to_altitude(altitude_m)
		self.fly_square(side_m)
		self.land()


def create_flight_controller(
	connection_string: str = DEFAULT_CONNECTION,
	timeout: float = HEARTBEAT_TIMEOUT_SECONDS,
) -> MavlinkFlightController:
	"""Create a controller and wait for its autopilot heartbeat."""
	controller = MavlinkFlightController(connection_string)
	try:
		controller.connect(timeout=timeout)
	except Exception:
		controller.close()
		raise
	return controller


def main() -> int:
	"""Run the supervised square-flight mission from the command line."""
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument(
		"--connect", default=DEFAULT_CONNECTION, help="pymavlink connection string"
	)
	parser.add_argument("--altitude", type=float, default=TAKEOFF_ALTITUDE_M)
	parser.add_argument("--side", type=float, default=SQUARE_SIDE_M)
	parser.add_argument("--yes", action="store_true", help="skip the FLY confirmation")
	args = parser.parse_args()

	controller = None
	try:
		controller = create_flight_controller(args.connect)
		print(
			f"Connected to system {controller.target_system}; "
			f"waiting for GPS and position"
		)
		controller.run_square_mission(
			altitude_m=args.altitude,
			side_m=args.side,
			confirm=not args.yes,
		)
		return 0
	except KeyboardInterrupt:
		if controller is not None:
			controller.request_emergency_land()
		print("Flight script interrupted", file=sys.stderr)
		return 130
	except Exception as exc:
		if controller is not None:
			controller.request_emergency_land()
		print(f"Flight failed: {exc}", file=sys.stderr)
		return 1
	finally:
		if controller is not None:
			controller.close()


if __name__ == "__main__":
	raise SystemExit(main())
