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

## Force Sensor + IMU Interface

A separate force-sensor diagnostic and integrated three-screen version are available here:

**[Open Force Sensor + IMU Integration](IMU-Aircraft-Attitude-Visualizer/firmware/arduino/Force_Sensor_IMU_Integration/)**

Run the diagnostic sketch first to check whether the analog signal on GPIO15 responds to pressing/releasing the sensor. The integrated sketch preserves the aircraft and IMU pages and adds a calibrated force gauge. It assumes an analog output in the 0–3.3 V range; bare load cells/HX711 modules need a different acquisition path. Read the integration README before wiring or calibration.

