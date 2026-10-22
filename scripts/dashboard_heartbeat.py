#!/usr/bin/env python3
"""Local SITL ground-station presence, without QGC or control messages.

Read incoming MAVLink to learn the two loopback peers. Send HEARTBEAT only.
No parameter changes, arming commands, mode commands or trajectory commands.
"""
import signal
import time
from pymavlink import mavutil


def main():
    running=True
    def stop(*_):
        nonlocal running
        running=False
    signal.signal(signal.SIGTERM,stop)
    signal.signal(signal.SIGINT,stop)
    connection=mavutil.mavlink_connection('udpin:127.0.0.1:14550',
                                         source_system=255,source_component=190)
    next_heartbeat=0.
    try:
        while running:
            # Drain a bounded number so image/simulator load cannot starve heartbeats.
            for _ in range(200):
                if connection.recv_match(blocking=False) is None:break
            now=time.monotonic()
            if now>=next_heartbeat:
                connection.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID,0,0,mavutil.mavlink.MAV_STATE_ACTIVE)
                next_heartbeat=now+1.
            time.sleep(.02)
    finally:
        connection.close()


if __name__=='__main__':main()
