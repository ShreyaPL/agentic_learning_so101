# SO-101 follower hardware

Read and control a physical SO-101 follower from Linux. Setup was tested on a DGX Spark with Python 3.12.

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
ls -l /dev/serial/by-id/
```

Set `PORT` to the arm's serial device and `ARM_ID` to its existing LeRobot follower calibration ID. The Spark uses `spark_follower`. The adapter needs serial read/write access and the servos need external power. The probe works before calibration. For a new arm, follow the [Seeed calibration guide](https://wiki.seeedstudio.com/lerobot_so100m_new/#calibrate-the-robotic-arm).

```bash
PORT=/dev/ttyACM0
ARM_ID=spark_follower
python hardware/probe.py --port "$PORT"
python hardware/control_arm.py --port "$PORT" --id "$ARM_ID" status
python hardware/control_arm.py --port "$PORT" --id "$ARM_ID" jog wrist_roll 3 --dry-run
```

`status` lists joint names, encoder positions, calibrated limits (ticks), and torque state. A jog moves one joint by signed degrees relative to its current position and leaves it holding. Clear its path first. Support the arm before releasing a load-bearing joint.

```bash
python hardware/control_arm.py --port "$PORT" --id "$ARM_ID" jog wrist_roll 3
python hardware/control_arm.py --port "$PORT" --id "$ARM_ID" release wrist_roll
```
