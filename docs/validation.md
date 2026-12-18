# Validation Procedure

This checklist defines evidence to collect on the actual target. It is not a report of tests already completed.

## 1. Build and deployment

1. Select the QNX SDP 8.0 AArch64 toolchain in Momentics.
2. Build `qnx/EADI_qnx.c` for the Raspberry Pi 5.
3. Record compiler, linker and build configuration details.
4. Confirm the target's I²C driver and `/dev/i2c1` are available.
5. Confirm the MPU6500 (0x68) and BMP280 (0x76) respond on the configured bus.
6. Configure the target's TCP destination to match the Windows host.

## 2. Attitude accuracy and stability

- Verify the physical sensor axis orientation and sign convention.
- Record stationary pitch and roll for at least 60 seconds.
- Calculate mean, standard deviation, minimum, maximum and drift.
- Test known static orientations such as 0°, ±15°, ±30° and ±45°.
- Compare against a suitable reference and calculate mean absolute error.
- Repeat tests after any mounting or calibration change.

## 3. BMP280 checks

- Record temperature and pressure readings.
- Compare pressure with a trusted reference.
- Document the QNH or pressure reference used for any altitude calculation.
- Do not report pressure-derived altitude as surveyed altitude without an appropriate reference and calibration.

## 4. Real-time performance

Run at least 1,000 acquisition cycles. Record:

- Configured period and observed mean/minimum/maximum period.
- Mean and maximum execution time.
- Wake-up latency and jitter.
- Deadline misses.
- Sensor I²C errors.
- Effective sampling frequency.

Repeat under controlled CPU load. State the test conditions and measured results. A configured real-time scheduling policy alone is not evidence of deadline compliance.

## 5. Network behaviour

- Measure received telemetry rate and packet intervals.
- Disconnect the network and verify sensor acquisition continues.
- Reconnect and record recovery time.
- Send malformed or out-of-range packets to the dashboard and confirm rejection.
- Confirm stale data is indicated when fresh telemetry stops.

## 6. Keyboard test mode

Use keyboard test mode to check pitch/roll response, display rendering, reset behaviour and CSV logging. These checks validate the dashboard path only, not physical sensor measurements or QNX timing.

## 7. Evidence

Keep raw logs and publish a dated summary containing test setup, software/toolchain versions, measured results, failures and corrective actions. Do not substitute expected values or design targets for measured data.


## Evidence boundary

Keyboard test mode validates dashboard interaction and rendering only. It does not establish physical sensor accuracy, QNX scheduler behaviour, I2C reliability or end-to-end hardware timing. Keep test-mode evidence separate from target-run evidence. A completed validation report should identify the exact source revision and packet protocol used.
