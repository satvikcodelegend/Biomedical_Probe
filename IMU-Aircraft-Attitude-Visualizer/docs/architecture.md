# System architecture

## Purpose

The system is an embedded orientation-visualization prototype. Its purpose is to convert inertial measurements into a graphical representation of device attitude, not to model real aircraft aerodynamics or provide certified flight information.

## Hardware and communication

```mermaid
flowchart TB
    ESP[ESP32-S3 controller]
    LCD[GC9A01A 240x240 LCD]
    IMU[QMI8658 six-axis IMU]
    TOUCH[CST816S touch controller]
    ESP -- SPI --> LCD
    ESP -- I2C / SDA GPIO6, SCL GPIO7 --> IMU
    ESP -- I2C / SDA GPIO6, SCL GPIO7 --> TOUCH
```

The display is driven over SPI. The IMU and touch controller share the I²C bus and are distinguished by their device addresses. The exact address is detected by the QMI8658 driver during initialization; the previously observed IMU address was 0x6B.

## Software layers

```mermaid
flowchart TB
    APP[Application: Doctor_Interface.ino]
    TYPES[IMU_Graphics_Types.h]
    FUSION[IMU acquisition, calibration and attitude estimate]
    MODEL[Aircraft mesh and 3D transformations]
    UI[Two-screen UI and touch navigation]
    PAINT[GUI_Paint drawing primitives]
    LCDDRV[LCD_1in28 display driver]
    IMUDRV[QMI8658 driver]
    TOUCHDRV[CST816S driver]
    HW[ESP32-S3 board hardware]
    APP --> TYPES
    APP --> FUSION
    APP --> MODEL
    APP --> UI
    MODEL --> PAINT
    UI --> PAINT
    PAINT --> LCDDRV
    FUSION --> IMUDRV
    UI --> TOUCHDRV
    LCDDRV --> HW
    IMUDRV --> HW
    TOUCHDRV --> HW
```

## Runtime sequence

1. Initialize serial, board I/O and display.
2. Allocate the 240 × 240 RGB565 framebuffer.
3. Initialize touch and QMI8658.
4. Average 400 stationary gyro samples and estimate the level reference.
5. At the nominal 100 Hz interval, acquire acceleration and angular velocity.
6. Convert acceleration units, subtract gyro bias, estimate Roll/Pitch and integrate relative Yaw.
7. At the nominal 10 Hz display interval, render the active page into the framebuffer and transfer it to the LCD.
8. A touch event switches between the aircraft and numerical telemetry pages.

## Timing

The configured intervals are 10 ms for IMU processing and 100 ms for screen drawing. These are scheduling targets; measured throughput should be profiled on the final board and firmware build.
