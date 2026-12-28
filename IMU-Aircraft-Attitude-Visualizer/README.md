# IMU Aircraft Attitude Visualizer

**A real-time, IMU-driven 3D aircraft attitude visualization prototype for the Waveshare ESP32-S3-Touch-LCD-1.28.**

The firmware reads acceleration and angular-rate measurements from the onboard QMI8658 six-axis IMU, estimates device attitude, and renders a custom low-poly aircraft on the round 240 × 240 GC9A01A display. A CST816S capacitive touch controller switches between the aircraft view and a numerical telemetry view.

> **Project status:** Working prototype reported on the target board by the project author. The source in this repository is organized from the supplied working sketch and driver files. This is an attitude-visualization demonstrator, not a certified flight instrument or a flight-dynamics simulator.

## Highlights

- ESP32-S3 embedded application using Arduino C++.
- QMI8658 accelerometer and gyroscope acquisition.
- Startup gyroscope-bias calibration using stationary samples.
- Accelerometer-derived tilt reference and a complementary Roll/Pitch filter.
- Gyroscope-integrated relative yaw estimate (subject to drift).
- Custom low-poly aircraft mesh made from 3D vertices and triangular faces.
- Software 3D rotation, 3D-to-2D projection, face-depth sorting and triangle rasterization.
- RGB565 framebuffer rendered through Waveshare's LCD driver.
- Touch navigation between two screens: aircraft visualization and numerical IMU telemetry.

## Screens

1. **Aircraft attitude screen** — coloured aircraft model, circular attitude markings, body-axis indicator and live R/P/Y values.
2. **IMU telemetry screen** — Roll, Pitch, Yaw, accelerometer X/Y/Z in m/s² and gyroscope X/Y/Z in degrees/s.

Add real photographs or screenshots to `assets/` and link them here when available. Do not use illustrative stock images as proof of the actual device output.

## Hardware

| Part | Role | Interface |
|---|---|---|
| Waveshare ESP32-S3-Touch-LCD-1.28 | Main controller and development board | — |
| GC9A01A, 240 × 240 round LCD | Graphics output | SPI |
| QMI8658 | 3-axis accelerometer + 3-axis gyroscope | I²C |
| CST816S | Capacitive touch controller | I²C |

The board's QMI8658 provides six inertial axes, not a magnetometer. Therefore the current yaw estimate is relative and will drift over time. See [hardware/pinout.md](hardware/pinout.md) and [docs/sensor-fusion.md](docs/sensor-fusion.md).

## Repository layout

```text
IMU-Aircraft-Attitude-Visualizer/
├── README.md
├── LICENSE
├── THIRD_PARTY_NOTICES.md
├── .gitignore
├── assets/                         # Add real device photos/screenshots here
├── docs/
│   ├── architecture.md
│   ├── mathematical-foundations.md
│   ├── sensor-fusion.md
│   ├── 3d-rendering.md
│   ├── firmware-tour.md
│   └── troubleshooting.md
├── hardware/
│   └── pinout.md
└── firmware/arduino/Doctor_Interface/
    ├── Doctor_Interface.ino        # Application entry point
    ├── IMU_Graphics_Types.h        # Vec3, Point2, AircraftFace types
    └── src/
        ├── drivers/                # Waveshare board / sensor drivers
        ├── graphics/               # GUI_Paint drawing library
        └── fonts/                  # Font declarations and bitmap data
```

The nested `src/` directory is intentional: Arduino's sketch build system compiles source files placed under the sketch's `src` directory. Driver and graphics headers use relative includes to preserve the grouped layout.

## Build and upload

### 1. Install the toolchain

- Arduino IDE 2.x.
- Espressif ESP32 Arduino board package compatible with ESP32-S3.
- USB data cable.

The driver files needed by this sketch are included under `firmware/arduino/Doctor_Interface/src/`; do not separately install a second copy of the same Waveshare drivers unless you know which copy the build is using.

### 2. Open the sketch

Open:

```text
firmware/arduino/Doctor_Interface/Doctor_Interface.ino
```

Keep the adjacent `IMU_Graphics_Types.h` and the complete `src/` directory in place.

### 3. Select board settings

Typical settings for this board are:

| Arduino setting | Suggested value |
|---|---|
| Board | ESP32S3 Dev Module |
| USB CDC On Boot | Enabled |
| Flash Size | 16 MB, if exposed by the installed core |
| PSRAM | OPI PSRAM, if exposed and supported by the board package |
| Serial Monitor | 115200 baud |

Menu labels vary between ESP32 Arduino core versions. Select the options matching the board and installed core; do not force an option that is not offered.

### 4. Upload and calibrate

1. Connect the board using a USB data cable.
2. Select its serial port.
3. Compile and upload the sketch.
4. Open Serial Monitor at **115200 baud**.
5. Keep the device completely stationary during startup calibration.
6. After `AIRCRAFT WATCH READY`, tilt and rotate the board to observe the aircraft.
7. Tap the screen to switch between aircraft and telemetry screens.

The firmware currently targets an IMU update interval of 10 ms (nominal 100 Hz) and a display refresh interval of 100 ms (nominal 10 Hz). Actual rates depend on sensor and display transfer time.

## Mathematical overview

The QMI8658 does not directly output Roll, Pitch and Yaw. It provides acceleration and angular velocity. The firmware estimates tilt from gravity, integrates angular rates, and combines accelerometer and gyroscope estimates for Roll and Pitch using a complementary filter.

### Accelerometer conversion

The supplied QMI8658 driver is compiled with `QMI8658_UINT_MG_DPS`, so its `QMI8658_read_xyz()` output is in milligravity (mg) for acceleration and degrees per second (dps) for angular rate. Acceleration is converted by:

\[
a_{m/s^2}=a_{mg}\times 0.00980665
\]

### Accelerometer tilt estimate

Under quasi-static conditions and the firmware's assumed sensor-axis alignment:

\[
\phi_{acc}=\operatorname{atan2}(a_y,a_z)
\]

\[
\theta_{acc}=\operatorname{atan2}\left(-a_x,\sqrt{a_y^2+a_z^2}\right)
\]

where \(\phi\) is Roll and \(\theta\) is Pitch. Dynamic linear acceleration can corrupt this gravity-based estimate.

### Gyroscope integration

For a sufficiently small sample interval \(\Delta t\), the current implementation predicts angle by:

\[
\theta_{gyro,k}=\theta_{k-1}+\omega_k\Delta t
\]

Gyroscope bias is estimated at startup by averaging 400 stationary samples and subtracting that mean from subsequent readings. Residual bias and noise still accumulate during integration.

### Complementary filter

The current implementation uses \(\alpha=0.985\):

\[
\theta_k=\alpha\theta_{gyro,k}+(1-\alpha)\theta_{acc,k}
\]

Thus 98.5% is the weight assigned to the gyroscope prediction and 1.5% is the weight assigned to the accelerometer angle. These are filter weights, **not sensor accuracy percentages**. The chosen coefficient is a prototype tuning value and should be validated for the actual sample rate, mounting and motion profile.

### Yaw limitation

Yaw is currently integrated from the Z-axis gyroscope rate:

\[
\psi_k=\operatorname{wrap}_{[-180,180)}(\psi_{k-1}+\omega_z\Delta t)
\]

Gravity does not provide an absolute heading reference. Since this six-axis configuration has no magnetometer input in the application, yaw is a relative estimate and drifts. A calibrated magnetometer or another heading reference is required for long-term heading correction.

### 3D aircraft rendering

The aircraft is a custom mesh described by vertices \(P_i=[x_i,y_i,z_i]^T\) and triangular faces. Each vertex is transformed using the code's ordered Euler rotations:

\[
P'=R_z(\psi)R_y(\theta)R_x(\phi)P
\]

The transformed point is mapped to the LCD plane using a lightweight isometric-style projection, then triangles are filled into a 16-bit RGB565 framebuffer. Faces are approximately depth-sorted using a painter's algorithm before drawing.

Full derivations, assumptions and limitations are documented in:

- [Mathematical foundations](docs/mathematical-foundations.md)
- [Sensor fusion](docs/sensor-fusion.md)
- [3D rendering pipeline](docs/3d-rendering.md)

## Important limitations

- This is a visualization prototype, not a certified aviation instrument.
- Roll/Pitch equations assume a defined sensor mounting orientation and are affected by translational acceleration.
- Current gyro-to-Roll/Pitch integration is a simplified axis-aligned approximation; body rates and Euler-angle rates are not generally identical at arbitrary attitudes.
- Yaw is gyro-integrated and drifts without an external heading reference.
- No magnetometer, GPS, barometer, airspeed sensor or flight-dynamics model is used by the current application.
- The renderer is a lightweight software renderer, not a general-purpose 3D engine. It does not implement a full z-buffer or physically based lighting.
- The code has not been independently validated for safety-critical or medical use.

## Troubleshooting

See [docs/troubleshooting.md](docs/troubleshooting.md) for compile and hardware notes. Common points:

- If the display is blank, check board selection, power, the Waveshare display driver and framebuffer setup.
- If the serial output is garbled, verify 115200 baud and the selected port.
- Keep the board stationary during gyro calibration.
- If a rotation appears reversed, review `ROLL_SIGN`, `PITCH_SIGN` and `YAW_SIGN` and confirm the physical sensor axes before changing signs.
- If yaw changes while the board is still, check gyro bias, vibration, temperature and calibration conditions.

## Acknowledgements and references

- [Waveshare ESP32-S3-Touch-LCD-1.28 repository](https://github.com/waveshareteam/ESP32-S3-Touch-LCD-1.28)
- [Waveshare product page](https://www.waveshare.com/esp32-s3-touch-lcd-1.28.htm)
- [LVGL](https://lvgl.io/) is not used by the current firmware; the application uses Waveshare's `GUI_Paint` drawing layer.

See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) before redistributing vendor files.

## Contributing

Issues and pull requests are welcome. Please include board revision, ESP32 Arduino core version, wiring changes, serial logs and reproducible steps when reporting a problem.

## License

The original application and documentation are offered under the MIT License in `LICENSE`. Third-party driver and font files retain their respective upstream terms; see `THIRD_PARTY_NOTICES.md`. Do not assume the MIT license overrides third-party licenses.
