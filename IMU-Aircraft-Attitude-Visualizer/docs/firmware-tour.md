# Firmware code tour

The main application is `firmware/arduino/Doctor_Interface/Doctor_Interface.ino`.

## Application sections

| Function / section | Responsibility |
|---|---|
| Display and colour definitions | 240 × 240 display constants and RGB565 palette |
| Touch configuration | Creates the CST816S driver instance |
| IMU state | Stores acceleration, angular rates, bias and attitude estimates |
| Timing constants | Sets target sensor, display and touch intervals |
| `aircraftVertices[]` | Defines the aircraft's 3D mesh points |
| `aircraftFaces[]` | Defines triangular surfaces and colours |
| `rotate3D()` | Applies ordered Euler rotation matrices |
| `project3D()` | Converts 3D coordinates to 2D screen coordinates |
| `fillTriangle()` | Scanline triangle rasterization |
| `drawAircraft()` | Transforms, sorts and draws the aircraft faces |
| `drawOuterRing()` / `drawAngleArc()` | Draws attitude scale and angle arcs |
| `drawAxisIndicator()` | Draws the coloured body-axis triad |
| `renderAircraftScreen()` | Composes the aircraft page |
| `renderValuesScreen()` | Composes the numerical telemetry page |
| `initializeIMU()` | Initializes the QMI8658 |
| `calibrateIMU()` | Estimates gyro bias and startup tilt reference |
| `updateIMU()` | Acquires sensor data and updates attitude estimates |
| `handleTouch()` | Switches between the two pages |
| `setup()` | Performs one-time initialization and calibration |
| `loop()` | Repeated sensor acquisition, touch handling and rendering |

## Shared type definitions

`IMU_Graphics_Types.h` defines:

- `Vec3`: floating-point 3D coordinate.
- `Point2`: integer display coordinate.
- `AircraftFace`: three vertex indices plus fill and edge colours.

The types are kept in a separate header so the Arduino sketch preprocessor can see them before generating function prototypes.

## Driver and graphics folders

- `src/drivers/`: board configuration, LCD, QMI8658 and CST816S drivers.
- `src/graphics/`: Waveshare GUI_Paint primitives used for lines and text.
- `src/fonts/`: font declarations and bitmap tables.

The current firmware uses `GUI_Paint`; it does not currently use LVGL.
