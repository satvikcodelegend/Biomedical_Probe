# Hardware and Pinout Notes

Target board: Waveshare ESP32-S3-Touch-LCD-1.28.

## Known board connections
| Signal | ESP32-S3 GPIO | Function |
|---|---:|---|
| I²C SDA | 6 | QMI8658 / CST816S data |
| I²C SCL | 7 | QMI8658 / CST816S clock |
| Touch IRQ | 5 | CST816S interrupt |
| Touch reset | 13 | CST816S reset |
| LCD backlight | 2 | LCD backlight |
| LCD DC | 8 | SPI data/command |
| LCD CS | 9 | SPI chip select |
| LCD SCK | 10 | SPI clock |
| LCD MOSI | 11 | SPI data |
| LCD reset | 14 | LCD reset |

The board integrates the QMI8658 IMU and CST816S touch controller. Do not connect external devices to these pins without checking the board schematic and electrical constraints.

## Notes
- Confirm the exact board revision and pin mapping against the official Waveshare documentation before hardware modifications.
- The external SH1.0 connector has been noted as exposing GPIO15, GPIO16, GPIO17, GPIO18, GPIO21 and GPIO33; verify pin order and voltage levels from the board documentation before wiring.
- This file records the project's current pin assumptions, not a substitute for the official schematic.
