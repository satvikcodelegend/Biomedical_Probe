# Hardware and pin configuration

Target board: Waveshare ESP32-S3-Touch-LCD-1.28.

| Function | Signal | ESP32-S3 GPIO |
|---|---|---:|
| I²C | SDA | 6 |
| I²C | SCL | 7 |
| Touch | IRQ | 5 |
| Touch | Reset | 13 |
| LCD | Backlight | 2 |
| LCD | DC | 8 |
| LCD | CS | 9 |
| LCD | SCK | 10 |
| LCD | MOSI | 11 |
| LCD | Reset | 14 |

The QMI8658 and CST816S share the I²C bus. The LCD uses SPI. Pin assignments should be checked against the exact board revision and the vendor documentation before connecting any external hardware.

## Current scope

The current application uses the onboard IMU, LCD and touch controller only. The previously discussed external force sensor is intentionally not included in this firmware.

## Notes

- Do not connect an external sensor output directly to an ESP32 ADC pin unless its voltage range is known to be safe (ESP32 GPIO is not a 5 V tolerant input).
- Confirm common ground and supply requirements for any future external sensor.
- This pinout describes the current firmware configuration, not every pin exposed by the board.
