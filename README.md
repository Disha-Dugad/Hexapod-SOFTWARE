# Hexapod Robot Software

Python software components and regression tests for a six-legged (hexapod) robot.

## Repository contents

- `hexapod/kinematics.py` — six-leg configuration validation, inverse/forward kinematics, body-frame transforms, and servo pulse conversion with strict joint and pulse limits.
- `scripts/calibrate_servos.py` — converts measured joint-angle/servo-pulse CSV data into a new calibration JSON file. It deliberately leaves the calibration flag disabled pending physical review.
- `tests/test_hotfix.py` — regression tests for controller, gait, camera, runtime, and motion-profile behavior.
- `tests/test_imu_bno055.py` — regression tests for BNO055 IMU behavior and runtime integration.

## Current source status

This repository contains the source files supplied so far. The regression tests refer to additional project modules and configuration files that have not been included in this upload (including controller, gait, sensors, server, tuning, IMU, gripper, and robot/runtime configuration files). Consequently, the full test suite is not yet runnable from this repository alone. No missing hardware-control modules or calibration values have been fabricated.

## Setup

Use Python 3.10 or later and install the declared dependency:

```bash
python -m venv .venv
# Windows:
.venv\Scripts\activate
# macOS/Linux:
source .venv/bin/activate
python -m pip install -r requirements.txt
```

## Safety

- Do not connect or energize actuators until the robot configuration, wiring, servo directions, joint limits, and calibration have been physically checked.
- The calibration utility does not enable motors and leaves `calibrated` set to `false`.
- Keep credentials, tokens, Wi-Fi passwords, and private keys out of this repository.
- Hardware-dependent behavior must be validated on the actual robot with appropriate safeguards before operation.

## Tests

The included tests document expected behavior, but require the additional modules/configuration files listed in **Current source status**. Run them after those project files have been added:

```bash
python -m unittest discover -s tests -v
```
