# Troubleshooting

## Compile errors

- **`Vec3` or `Point2` does not name a type:** confirm `IMU_Graphics_Types.h` is beside the `.ino` and included before code that uses these types.
- **`Paint_NewImage` pointer type mismatch:** this API expects `UBYTE*`, while `LCD_1IN28_Display()` expects `UWORD*`. The supplied sketch allocates a `UWORD*` framebuffer and passes `(UBYTE *)BlackImage` to `Paint_NewImage()`.
- **Undefined colour constant:** use a defined RGB565 constant from the palette in the sketch. Avoid introducing a new colour name without defining it.
- **Multiple definition of `setup()` / `loop()`:** remove extra test `.ino` tabs that contain their own Arduino entry points.
- **Missing driver header:** preserve the complete repository folder structure and open the supplied `.ino` in its original folder.

## Display blank or backlight only

- Confirm board and port selection.
- Confirm the board is powered and the USB cable supports data.
- Use the supplied Waveshare LCD driver rather than mixing it with an unrelated display driver.
- Check serial output for initialization messages.

## Garbled serial output

- Set Serial Monitor to 115200 baud.
- Confirm the correct serial port and USB CDC setting.

## Calibration and sensor behaviour

- Keep the board still during startup calibration.
- If residual gyro output is high, repeat calibration on a stable surface and allow the board to settle.
- If axes move in the opposite direction, verify physical axis mapping before changing sign constants.
- Yaw drift is expected in the current six-axis implementation; it is not fixed by the Roll/Pitch complementary filter.
- Large dynamic acceleration can temporarily disturb accelerometer-derived tilt.

## Performance

The display refresh is configured at a nominal 10 Hz. If rendering appears slow, profile time spent in triangle rasterization and LCD transfer before increasing update frequency.
