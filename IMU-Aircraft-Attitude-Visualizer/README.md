# IMU Aircraft Attitude Visualizer

A real-time, IMU-driven 3D aircraft attitude visualization prototype for the Waveshare ESP32-S3-Touch-LCD-1.28.

The firmware reads acceleration and angular-rate measurements from the onboard QMI8658 six-axis IMU, estimates device attitude, and renders a custom low-poly aircraft on the round 240 × 240 GC9A01A display. A CST816S capacitive touch controller switches between the aircraft view and a numerical telemetry view.

> **Project status:** Prototype reported working on the target board by the project author. This is an attitude-visualization demonstrator, not a certified flight instrument or flight-dynamics simulator.

## Features
- ESP32-S3 embedded application using Arduino C++.
- QMI8658 accelerometer and gyroscope acquisition.
- Startup gyroscope-bias calibration using stationary samples.
- Accelerometer-derived tilt reference and complementary Roll/Pitch filter.
- Gyroscope-integrated relative yaw estimate (subject to drift).
- Custom low-poly aircraft mesh, software 3D rotations and 3D-to-2D projection.
- Triangle rasterization into an RGB565 framebuffer.
- CST816S touch navigation between aircraft and numerical telemetry screens.

## Hardware
| Part | Role | Interface |
|---|---|---|
| Waveshare ESP32-S3-Touch-LCD-1.28 | Controller | — |
| GC9A01A 240 × 240 round LCD | Graphics output | SPI |
| QMI8658 | 3-axis accelerometer + 3-axis gyroscope | I²C |
| CST816S | Capacitive touch controller | I²C |

The QMI8658 provides six inertial axes, not a magnetometer. The yaw estimate is therefore relative and drifts over time.

## Repository structure
- `firmware/arduino/Doctor_Interface/`: Arduino application and bundled driver/graphics sources.
- `docs/`: architecture, mathematical foundations, sensor fusion, rendering and troubleshooting.
- `hardware/`: board pinout notes.
- `assets/`: reserved for genuine device photographs and screenshots.

## Build and upload
1. Install Arduino IDE 2.x and an ESP32 Arduino board package with ESP32-S3 support.
2. Open `firmware/arduino/Doctor_Interface/Doctor_Interface.ino`.
3. Keep `IMU_Graphics_Types.h` and the complete adjacent `src/` directory in place.
4. Select the ESP32-S3 board/port. Typical settings: USB CDC On Boot enabled, Serial Monitor 115200 baud; select flash and PSRAM options supported by your board/core.
5. Upload, open Serial Monitor at 115200 baud, and keep the device stationary during startup gyro calibration.
6. After the ready message, tilt the board and tap the display to switch screens.

The firmware targets an IMU interval of 10 ms (nominal 100 Hz) and display refresh interval of 100 ms (nominal 10 Hz); actual rates depend on sensor and display transfer time.

## Mathematical model

The driver is configured for acceleration in milligravity (mg) and angular rate in degrees per second (dps).

```text
a [m/s²] = a [mg] × 0.00980665
```

Under quasi-static conditions and the assumed sensor-axis alignment:

```text
Roll_acc  = atan2(ay, az)
Pitch_acc = atan2(-ax, sqrt(ay² + az²))
```

Gyroscope integration predicts angle using `angle += rate × dt`. Startup calibration averages 400 stationary samples and subtracts the estimated bias. Roll/Pitch are corrected with a complementary filter using `alpha = 0.985`:

```text
angle = alpha × gyro_prediction + (1 - alpha) × accel_angle
```

The coefficient is a filter weighting, not an accuracy percentage. Yaw is integrated from the Z-axis gyro and will drift without a heading reference.

The aircraft mesh uses ordered Euler rotations, approximately `Rz(yaw) × Ry(pitch) × Rx(roll)`, followed by projection and triangle rasterization. See the detailed documents in `docs/`.

## Limitations
- Not a certified aviation instrument or safety-critical system.
- Accelerometer tilt is affected by translational acceleration.
- The simplified axis-aligned gyro integration is not a general Euler-rate solution at arbitrary attitudes.
- Yaw drifts because there is no magnetometer heading correction.
- No GPS, barometer, airspeed sensor or flight-dynamics model is used.
- Not independently validated for medical or safety-critical use.

## Documentation
- [Architecture](docs/architecture.md)
- [Mathematical foundations](docs/mathematical-foundations.md)
- [Sensor fusion](docs/sensor-fusion.md)
- [3D rendering](docs/3d-rendering.md)
- [Firmware tour](docs/firmware-tour.md)
- [Troubleshooting](docs/troubleshooting.md)
- [Hardware pinout](hardware/pinout.md)
- [Third-party notices](THIRD_PARTY_NOTICES.md)

## References
- [Waveshare ESP32-S3-Touch-LCD-1.28 repository](https://github.com/waveshareteam/ESP32-S3-Touch-LCD-1.28)
- [Waveshare product page](https://www.waveshare.com/esp32-s3-touch-lcd-1.28.htm)

See `THIRD_PARTY_NOTICES.md` before redistributing vendor files. The original application/documentation license does not override third-party licenses.
