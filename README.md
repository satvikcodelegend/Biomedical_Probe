# Biomedical_Probe

Repository for biomedical probe development and related embedded-sensing prototypes.

## IMU Aircraft Attitude Visualizer

The complete ESP32-S3 aircraft-attitude visualization project is maintained as a self-contained subproject:

**[Open IMU-Aircraft-Attitude-Visualizer](IMU-Aircraft-Attitude-Visualizer/)**

It includes:
- Arduino firmware for the Waveshare ESP32-S3-Touch-LCD-1.28.
- QMI8658 IMU acquisition, gyro-bias calibration and Roll/Pitch complementary filtering.
- 3D aircraft mesh rendering and CST816S touch navigation.
- Bundled board drivers, graphics code and font sources.
- Mathematical, architecture, sensor-fusion, rendering and troubleshooting documentation.

Start with the [project README](IMU-Aircraft-Attitude-Visualizer/README.md). Hardware assumptions are listed in [pinout notes](IMU-Aircraft-Attitude-Visualizer/hardware/pinout.md).

> The attitude visualizer is an experimental embedded prototype, not a certified aircraft instrument or a safety-critical system. Yaw is gyro-integrated and will drift without an absolute heading reference.

Third-party source notices are retained in the subproject. Review them before redistribution.
