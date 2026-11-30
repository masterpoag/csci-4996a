#!/usr/bin/env python3
"""Supervised console for moving an ArduCopter and positioning an ArduRover.

The default SITL setup listens to the copter on UDP 14550 and the rover on
UDP 14560 (system ID 2). ``ping-rover`` is a one-shot command: it reads the
drone's current GPS position, shows the rover target, and asks for confirmation
before sending the rover to that coordinate.
"""

import argparse
import shlex
import sys
from pathlib import Path

from pymavlink import mavutil

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "code"))

from MAVlink import ArduPilotController
from rover import ArduRoverController

from logger import error, log, warning


DEFAULT_DRONE_CONNECTION = "udpin:0.0.0.0:14550"
DEFAULT_ROVER_CONNECTION = "udpin:0.0.0.0:14560"
DEFAULT_ROVER_SYSTEM_ID = 2


def _run_command(
	drone: ArduPilotController,
	rover: ArduRoverController,
	parts: list[str],
) -> bool:
	"""Run one operator command; return false when quitting."""
	if not parts:
		return True

	command = parts[0].lower()
	log(f"Received combined-vehicle command: {' '.join(parts)}")
	if command in ("help", "?"):
		print(
			"Commands: drone arm | drone takeoff METERS | "
			"drone move EAST NORTH UP | drone turn DEGREES | drone hover | "
			"drone land | rover arm | rover move EAST NORTH | rover hold | "
			"ping-rover | quit"
		)
	elif command == "drone" and len(parts) == 2 and parts[1].lower() == "arm":
		drone.arm()
	elif command == "drone" and len(parts) == 3 and parts[1].lower() == "takeoff":
		drone.takeoff(float(parts[2]))
	elif command == "drone" and len(parts) == 5 and parts[1].lower() == "move":
		drone.move_to(float(parts[2]), float(parts[3]), float(parts[4]))
	elif command == "drone" and len(parts) == 3 and parts[1].lower() == "turn":
		drone.turn(float(parts[2]))
	elif command == "drone" and len(parts) == 2 and parts[1].lower() == "hover":
		drone.hover()
	elif command == "drone" and len(parts) == 2 and parts[1].lower() == "land":
		drone.land()
	elif command == "rover" and len(parts) == 2 and parts[1].lower() == "arm":
		rover.arm()
	elif command == "rover" and len(parts) == 4 and parts[1].lower() == "move":
		rover.move_to(float(parts[2]), float(parts[3]))
	elif command == "rover" and len(parts) == 2 and parts[1].lower() == "hold":
		rover.hold()
	elif command in ("ping-rover", "ping") and len(parts) == 1:
		latitude, longitude, altitude = drone.current_position()
		print(
			f"Drone position: lat={latitude:.7f}, lon={longitude:.7f}, "
			f"relative_alt={altitude:.2f} m"
		)
		confirmation = input(
			"Move rover to the drone's current ground position? "
			"Type MOVE ROVER to continue: "
		).strip()
		if confirmation != "MOVE ROVER":
			print("Rover movement cancelled")
			return True
		rover.move_to_gps(latitude, longitude)
	elif command in ("quit", "exit") and len(parts) == 1:
		return False
	else:
		warning(f"Invalid operator command: {' '.join(parts)}")
		print('Invalid command or arguments. Enter "help" for commands.')
	return True


def main() -> int:
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument(
		"--drone-connection",
		default=DEFAULT_DRONE_CONNECTION,
		help="pymavlink connection string for the ArduCopter",
	)
	parser.add_argument(
		"--rover-connection",
		default=DEFAULT_ROVER_CONNECTION,
		help="pymavlink connection string for the ArduRover",
	)
	parser.add_argument(
		"--rover-system-id",
		type=int,
		default=DEFAULT_ROVER_SYSTEM_ID,
		help="MAVLink system ID of the rover",
	)
	args = parser.parse_args()
	if not 1 <= args.rover_system_id <= 255:
		parser.error("--rover-system-id must be between 1 and 255")

	drone = None
	rover = None
	try:
		drone = ArduPilotController(args.drone_connection)
		if drone._heartbeat.type != mavutil.mavlink.MAV_TYPE_QUADROTOR:
			vehicle_type = drone._heartbeat.type
			drone.connection.close()
			drone = None
			raise RuntimeError(
				f"Drone connection selected MAV_TYPE {vehicle_type}, "
				"not MAV_TYPE_QUADROTOR; check --drone-connection"
			)
		rover = ArduRoverController(
			args.rover_connection, system_id=args.rover_system_id
		)
		if drone.target_system == rover.target_system:
			raise RuntimeError(
				"Drone and rover resolved to the same MAVLink system ID; "
				"check the connection settings"
			)

		print(
			f"Connected to drone system {drone.target_system} and rover system "
			f"{rover.target_system}. Enter \"help\" for commands."
		)
		while True:
			try:
				if not _run_command(
					drone, rover, shlex.split(input("vehicles> "))
				):
					break
			except (RuntimeError, TimeoutError, ValueError) as exc:
				error(f"Operator command failed: {exc}")
				print(f"Command failed: {exc}", file=sys.stderr)
	except (EOFError, KeyboardInterrupt):
		log("Combined vehicle controller stopped by operator")
	except (RuntimeError, TimeoutError, OSError) as exc:
		error(f"Could not connect to both vehicles: {exc}")
		print(f"Could not connect to both vehicles: {exc}", file=sys.stderr)
		return 1
	finally:
		if rover is not None:
			rover.close()
		if drone is not None:
			drone.close()
	return 0


if __name__ == "__main__":
	raise SystemExit(main())
