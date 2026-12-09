"""Inspect and jog an SO-101 follower."""
import argparse
import math
import sys
import time

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

from probe import connected


def jog(arm, joint, degrees, preview):
    bus = arm.bus
    if not arm.is_calibrated:
        raise ValueError("Servo calibration differs from the selected follower profile.")
    if bus.read("Operating_Mode", joint) != 0:
        raise ValueError(f"{joint} is not in position mode.")

    def position():
        return bus.read("Present_Position", joint, normalize=False, num_retry=2)

    start = position()
    resolution = bus.resolution(bus.motors[joint].model)
    target = start + round(degrees / 360 * resolution)
    cal = arm.calibration[joint]
    if not (cal.range_min <= start <= cal.range_max and cal.range_min <= target <= cal.range_max):
        raise ValueError(f"{joint}: {start} to {target} exceeds [{cal.range_min}, {cal.range_max}].")
    print(f"{joint}: {start} -> {target} ticks", flush=True)
    if preview or target == start:
        return

    # Seed the goal at the measured position before enabling torque. The previous
    # goal register can still contain the target from a different session.
    def set_goal(value):
        bus.write("Goal_Position", joint, value, normalize=False, num_retry=1)

    load_limit = bus.read("Torque_Limit", joint) * 0.84
    try:
        set_goal(start)
        if bus.read("Goal_Position", joint, normalize=False) != start:
            raise RuntimeError("The servo did not acknowledge the starting goal.")
        bus.write("Torque_Enable", joint, 1)
        step_count = math.ceil(abs(target - start) / 4)
        for step in range(1, step_count + 1):
            goal = start + round((target - start) * step / step_count)
            set_goal(goal)
            time.sleep(0.06)
            actual = position()
            if abs(actual - goal) > 28 or abs(bus.read("Present_Load", joint)) > load_limit:
                raise RuntimeError(f"Tracking or load limit reached at {actual} ticks.")
        time.sleep(0.25)
        actual = position()
        if abs(actual - target) > 12:
            raise RuntimeError(f"Requested {target} ticks; encoder settled at {actual}.")
        print(f"Encoder: {actual} ticks. {joint} is holding.")
    except BaseException:
        # Freeze at the measured angle rather than releasing a load-bearing joint.
        set_goal(position())
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--id", required=True, help="LeRobot follower calibration ID")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("status", help="read encoder positions, stored limits and torque states")
    move = commands.add_parser("jog", help="move one joint relative to its current angle and hold")
    move.add_argument("joint")
    move.add_argument("degrees", type=float, help="signed displacement in servo degrees")
    move.add_argument("--dry-run", action="store_true", help="check the target without writing")
    release = commands.add_parser("release", help="release torque after physically supporting the arm")
    release.add_argument("joint", help="joint name or all")
    args = parser.parse_args()
    if args.command == "jog" and not math.isfinite(args.degrees):
        parser.error("degrees must be finite")

    arm = SO101Follower(SO101FollowerConfig(port=args.port, id=args.id))
    if args.command in ("jog", "release") and args.joint not in arm.bus.motors:
        if (args.command, args.joint) != ("release", "all"):
            parser.error(f"Unknown joint. Choose from {', '.join(arm.bus.motors)}.")
    with connected(arm.bus) as bus:
        if args.command == "status":
            calibration = bus.read_calibration()
            positions = bus.sync_read("Present_Position", normalize=False)
            torque = bus.sync_read("Torque_Enable", normalize=False)
            print("joint           position    min    max   torque")
            for joint, cal in calibration.items():
                print(f"{joint:15} {positions[joint]:8} {cal.range_min:6} {cal.range_max:6} {torque[joint]:8}")
        elif args.command == "jog":
            jog(arm, args.joint, args.degrees, args.dry_run)
        else:
            joints = list(bus.motors) if args.joint == "all" else [args.joint]
            bus.disable_torque(joints, num_retry=2)
            if any(bus.sync_read("Torque_Enable", joints, normalize=False).values()):
                raise RuntimeError("Torque release could not be verified.")
            print("Torque off:", ", ".join(joints))


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, OSError, ValueError) as error:
        sys.exit(str(error))
