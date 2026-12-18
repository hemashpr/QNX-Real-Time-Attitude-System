# QNX Real-Time Attitude System

A compact embedded attitude-estimation system built around QNX Neutrino 8, an MPU6500 inertial sensor, a BMP280 barometer, and a Python/Pygame display.

## System components

- **QNX target:** C application for Raspberry Pi 5. Periodic sensor acquisition and attitude estimation run separately from TCP telemetry.
- **Sensors:** MPU6500 (3-axis accelerometer and gyroscope) and BMP280 (pressure and temperature), connected over I²C.
- **Windows host:** Python dashboard using Pygame. Receives and validates newline-delimited telemetry over TCP and renders attitude, angular-rate and system-status information.

## Repository

```
qnx/
  EADI_qnx.c          QNX Neutrino application
windows/
  eadi_dashboard.py   Python/Pygame display with keyboard test mode
docs/
  architecture.md
  validation.md
requirements.txt
.gitignore
```

## Build and run

### Windows dashboard

Use Python 3.12 or 3.13 (64-bit). Install the dependency and launch:

```powershell
py -m pip install -r requirements.txt
py windows/eadi_dashboard.py
```

The dashboard can be exercised in keyboard test mode without the Pi. F1 switches between keyboard input and TCP telemetry. The keyboard test mode checks display and input logic; it is not physical sensor validation.

### QNX target

Open `qnx/EADI_qnx.c` in QNX Momentics with the QNX SDP 8.0 AArch64 toolchain. Build for the Raspberry Pi 5 target. Confirm that the I²C resource manager and `/dev/i2c1` are available and that the process has the required privileges.

Configure the dashboard host address and TCP port in the C source to match the actual network. The Windows dashboard listens on TCP port 8080.

## Engineering scope

The embedded application is intended to demonstrate periodic execution, priority-aware POSIX threads, sensor acquisition, attitude estimation, bounded shared-state access, network telemetry and runtime diagnostics in QNX. The dashboard is a separate host-side visualization and test interface.

The MPU6500 supports pitch and roll estimation from accelerometer/gyroscope fusion. A yaw-rate value is not an absolute heading measurement. The BMP280 provides pressure and temperature; any pressure-derived altitude depends on the pressure reference and calibration assumptions.

## Verification status and limitations

This repository contains the final source baseline and validation procedure. It does not claim that target-side build, sensor calibration, timing performance or fault tests have been completed. Record actual results from the hardware before making performance claims.

This is an experimental engineering system, not certified avionics or a flight instrument. See [the validation procedure](docs/validation.md).


## Relationship to the lab mini-project

This repository is a separate, smaller reference implementation. It is not the source folder used by the lab index repository's Experiment-501 entry. The two repositories currently use different source files and telemetry packet schemas; do not mix the C target from one with the Python receiver from the other. For the submitted lab mini-project, use the canonical [Experiment-501 folder](https://github.com/hemashpr/RTOS-Using-QNX/tree/main/Experiment-501).
