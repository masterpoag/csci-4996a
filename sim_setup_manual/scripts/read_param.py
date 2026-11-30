#!/usr/bin/env python3
"""Read a MAVLink parameter from a SITL TCP port."""

import argparse
import time

from pymavlink import mavutil


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", type=int)
    ap.add_argument("name")
    args = ap.parse_args()

    conn = mavutil.mavlink_connection(
        f"tcp:127.0.0.1:{args.port}", autoreconnect=False
    )
    for _ in range(2):
        conn.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_GCS,
            mavutil.mavlink.MAV_AUTOPILOT_INVALID,
            0, 0, 0,
        )
    sysid = 1
    while True:
        hb = conn.recv_match(type="HEARTBEAT", blocking=True, timeout=3)
        if hb is not None:
            sysid = hb.get_srcSystem()
            break
    conn.mav.param_request_list_send(sysid, 1)
    deadline = time.monotonic() + 12
    while time.monotonic() < deadline:
        msg = conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
        if msg is not None and msg.param_id == args.name:
            print(f"{args.name}={msg.param_value}")
            conn.close()
            return
    print(f"{args.name}=NOT_FOUND")
    conn.close()


if __name__ == "__main__":
    main()
