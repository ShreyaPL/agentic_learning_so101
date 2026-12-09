"""Read SO-101 servo IDs and positions, including partially connected arms."""
import argparse
from contextlib import contextmanager
import fcntl
import os
from pathlib import Path

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig


@contextmanager
def connected(bus, *, handshake=True):
    # Keep commands from this checkout from interleaving packets on the bus.
    lock = os.open(Path(__file__).resolve().parent, os.O_RDONLY)
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        bus.connect(handshake=handshake)
        try:
            yield bus
        finally:
            bus.disconnect(disable_torque=False)
    finally:
        os.close(lock)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    args = parser.parse_args()
    arm = SO101Follower(SO101FollowerConfig(port=args.port, id="probe"))
    complete = True
    with connected(arm.bus, handshake=False) as bus:
        for name, motor in bus.motors.items():
            model = bus.ping(name, num_retry=2)
            if model is None:
                print(f"{motor.id} {name}: no reply")
                complete = False
                continue
            pos = bus.read("Present_Position", name, normalize=False)
            print(f"{motor.id} {name}: model={model}, position={pos} ticks")
    return 0 if complete else 1


if __name__ == "__main__":
    raise SystemExit(main())
