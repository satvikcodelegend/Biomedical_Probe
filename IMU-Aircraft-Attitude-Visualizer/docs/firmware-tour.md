# Firmware Tour

## Main sketch
`firmware/arduino/Doctor_Interface/Doctor_Interface.ino` contains the application.

### Initialization
`setup()` initializes serial, Waveshare board hardware, framebuffer, LCD, GUI paint layer, touch and QMI8658. If the IMU initializes successfully, startup calibration runs before the first screen render.

### Calibration
`calibrateIMU()` collects 400 readings, averages gyro X/Y/Z as bias estimates, and computes circular means for the accelerometer-derived Roll and Pitch reference angles. Keep the device stationary during this stage.

### Runtime sensor update
`updateIMU(dt)` reads the IMU, converts acceleration to m/s², subtracts gyro bias, applies a small deadband, calculates accelerometer tilt, integrates gyro rates and applies the complementary filter. Yaw is gyro-integrated.

### Screen navigation
The CST816S touch controller switches between the aircraft view and numerical telemetry view. A 350 ms interval is used to limit repeated touch transitions.

### Rendering
The aircraft view transforms and draws the low-poly mesh with attitude markings and R/P/Y values. The telemetry view displays attitude, acceleration and gyro readings.

### Main loop
The loop schedules IMU updates at a nominal 100 Hz, display redraw at a nominal 10 Hz, touch handling and one-second serial diagnostics.

## Types and drivers
`IMU_Graphics_Types.h` defines shared geometry types. The `src/drivers`, `src/graphics` and `src/fonts` directories contain the bundled board support, paint functions and font data. Preserve their relative layout when opening the sketch.
