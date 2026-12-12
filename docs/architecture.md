# Architecture

## Embedded target

`qnx/EADI_qnx.c` is the QNX Neutrino application for the Raspberry Pi 5.

- The acquisition task reads the MPU6500 over I²C and estimates pitch and roll.
- The BMP280 provides barometric pressure and temperature data.
- A separate telemetry task sends the latest sample to the Windows host over TCP.
- Shared sample data and diagnostics are synchronized between tasks.

The application is intended to exercise QNX/POSIX real-time mechanisms, including fixed-priority scheduling, periodic timing, synchronization and network isolation from sensor acquisition. Verify the actual source and runtime behaviour on the target before describing any mechanism as measured or guaranteed.

## Host display

`windows/eadi_dashboard.py` is a Python/Pygame dashboard.

- Keyboard test mode exercises the display without physical sensor input.
- F1 switches between keyboard test and TCP telemetry.
- The TCP receiver parses newline-delimited CSV records.
- The display presents the artificial horizon, attitude values, angular-rate information and communication state.
- CSV recording is available from the dashboard.

Keyboard simulation validates the user interface and software response only. It does not establish MPU6500 accuracy, QNX scheduling performance or end-to-end hardware operation.

## Data flow

```
MPU6500 ─┐
         ├─ I²C ─ QNX acquisition/attitude estimation ─ shared sample
BMP280 ──┘                                              │
                                                       ▼
                                               QNX TCP telemetry
                                                       │
                                                   Ethernet
                                                       │
                                                       ▼
                                           Python receiver / parser
                                                       │
                                                       ▼
                                                Pygame display
```

## Interface

The QNX target sends telemetry as newline-terminated CSV over TCP. The dashboard accepts the packet formats implemented in its parser. Keep field ordering and units consistent between the sender and receiver when changing the protocol.

## Timing targets

The project design targets a faster inertial acquisition loop than the telemetry/display path. Target rates in source comments are design settings, not proof of achieved periodicity. Record actual period, execution time, jitter and deadline misses on the QNX target.
