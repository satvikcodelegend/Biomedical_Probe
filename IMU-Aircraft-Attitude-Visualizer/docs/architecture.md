# System Architecture

## Hardware layers
- **ESP32-S3:** executes sensor acquisition, attitude estimation, touch handling and rendering.
- **QMI8658:** supplies three-axis acceleration and angular velocity over I²C.
- **CST816S:** capacitive touch input used to switch display pages.
- **GC9A01A:** 240 × 240 round LCD driven over SPI.

## Firmware pipeline
1. Initialize board peripherals, framebuffer, LCD, touch controller and IMU.
2. Collect stationary gyro samples and estimate per-axis bias.
3. Read acceleration and angular velocity periodically.
4. Convert acceleration from mg to m/s² and compensate gyro bias.
5. Estimate Roll/Pitch using accelerometer tilt and gyro integration with a complementary filter.
6. Integrate Z gyro rate for relative yaw.
7. Rotate the aircraft mesh, project vertices to screen coordinates and rasterize triangles.
8. Refresh either the aircraft visualization or numerical telemetry screen.

## Timing
The sketch schedules IMU updates every 10 ms (nominal 100 Hz), display redraws every 100 ms (nominal 10 Hz), and touch debounce at 350 ms. These are scheduling targets; actual rates depend on bus and rendering execution time.

## Data and memory
The 240 × 240 RGB565 framebuffer uses 115,200 bytes (112.5 KiB), excluding other heap and stack allocations. The mesh is represented as a static vertex array and a static triangle-face array.

## Design boundaries
This implementation is a visualization prototype. It does not model aircraft dynamics, estimate geographic heading, or provide a certified attitude reference. The simple axis-aligned gyro-to-angle mapping is an approximation and should not be treated as a general 3D inertial navigation solution.
