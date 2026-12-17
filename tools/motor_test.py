#!/usr/bin/env python3
"""Spin ONE thruster, same as QGC's motor test. Never arms the vehicle.

Use it with the vehicle in water to check that the right thruster spins the
right way, or to feel a single thruster's push. Runs disarmed; ArduSub stops
the motor after the timeout by itself, and we also send neutral thrust after.

    python3 tools/motor_test.py 1                  # motor 1, 15 % for 3 s, dry run, spins nothing
    python3 tools/motor_test.py 1 --confirm        # actually spin it
    python3 tools/motor_test.py 4 --pct 25 --seconds 5 --confirm
"""
import argparse
import time

from pymavlink import mavutil


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("motor", type=int, help="motor number 1-8 (ArduSub frame numbering, not the output pin)")
    ap.add_argument("--pct", type=float, default=15.0, help="throttle percent 1-100 (default 15)")
    ap.add_argument("--seconds", type=float, default=3.0, help="how long to spin (default 3 s)")
    ap.add_argument("--url", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--confirm", action="store_true", help="actually spin the motor")
    a = ap.parse_args()

    if not 1 <= a.motor <= 8:
        raise SystemExit("motor must be 1-8 (ArduSub frame numbering)")
    if not 1 <= a.pct <= 100:
        raise SystemExit("--pct must be 1-100")
    if not 0.5 <= a.seconds <= 10.0:
        raise SystemExit("--seconds must be 0.5-10")

    m = mavutil.mavlink_connection(a.url, baud=a.baud, source_system=255, source_component=191)
    hb = m.wait_heartbeat(timeout=15)
    if hb is None:
        raise SystemExit("No heartbeat. Check the cable, the URL and that nothing else holds the port.")
    if hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
        raise SystemExit("Vehicle is ARMED. Motor test only runs disarmed.")

    if not a.confirm:
        print(f"dry run: would spin motor {a.motor} at {a.pct:g} % for {a.seconds:g} s. Add --confirm to spin it.")
        return

    mu = mavutil.mavlink
    print(f"spinning motor {a.motor} at {a.pct:g} % for {a.seconds:g} s ...")
    m.mav.command_long_send(m.target_system, m.target_component, mu.MAV_CMD_DO_MOTOR_TEST, 0,
                            a.motor, mu.MOTOR_TEST_THROTTLE_PERCENT, a.pct, a.seconds + 1, 0, 0, 0)
    time.sleep(a.seconds)
    # stop: neutral manual control + the test timeout on the autopilot side
    m.mav.manual_control_send(m.target_system, 0, 0, 500, 0, 0)
    print("done. motor stopped (neutral sent, autopilot timeout as backup).")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
