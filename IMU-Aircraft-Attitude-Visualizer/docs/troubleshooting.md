# Troubleshooting

## Display remains blank
- Check USB/power and board selection.
- Verify the correct ESP32-S3 port and Waveshare driver files.
- Confirm framebuffer allocation succeeds.
- Check that the sketch's adjacent `src/` folder remains intact.

## Serial output is unreadable
Set Serial Monitor to 115200 baud and verify the selected serial port.

## IMU initialization fails
- Check the board revision and onboard sensor configuration.
- Ensure the bundled QMI8658 driver is used.
- Inspect I²C initialization and sensor identity output if available.

## Values fluctuate while stationary
- Place the board on a stable surface during startup calibration.
- Keep hands away and avoid cable movement/vibration.
- Allow the sensor to settle and repeat calibration after changing mounting or temperature.
- A deadband can suppress very small gyro values but cannot eliminate all drift.

## Roll or Pitch direction is reversed
Verify the physical sensor axis orientation before changing `ROLL_SIGN`, `PITCH_SIGN` or the rotation convention. Change one sign at a time and test each axis independently.

## Yaw drifts
This is expected with gyro-only yaw integration. The current application has no magnetometer heading reference. Recalibration can reduce initial bias but cannot provide long-term absolute heading.

## Arduino compile issues
Open the sketch from its own folder and preserve the `IMU_Graphics_Types.h` and nested `src/` layout. Check the ESP32 Arduino core version and the exact signatures in the bundled Waveshare headers. Do not mix incompatible duplicate driver versions.
