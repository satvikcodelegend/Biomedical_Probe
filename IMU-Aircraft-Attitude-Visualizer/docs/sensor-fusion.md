# Sensor fusion and attitude estimation

## What the IMU measures

The QMI8658 is a six-axis inertial sensor: a 3-axis accelerometer plus a 3-axis gyroscope. It does not directly output Roll, Pitch or Yaw.

- Accelerometer: specific force along X, Y and Z. In quasi-static conditions, its direction provides a gravity reference.
- Gyroscope: angular velocity around X, Y and Z, in degrees per second in the supplied driver configuration.

## Why combine them?

| Sensor | Strength | Limitation |
|---|---|---|
| Accelerometer | Long-term gravity reference for tilt | Linear acceleration and vibration disturb tilt estimate |
| Gyroscope | Responsive short-term angular motion | Bias and noise accumulate when integrated |

The complementary filter combines the gyro prediction with the accelerometer tilt reference. In this firmware, `COMP_ALPHA = 0.985`, so the blend is 98.5% gyro prediction and 1.5% accelerometer angle. These are weights, not accuracy figures.

## Startup calibration

The application collects 400 gyro samples while the device is expected to be stationary. It averages each axis and subtracts that average from subsequent gyro readings. It also estimates a startup Roll/Pitch reference from accelerometer samples. Keep the board still during this step.

## Current estimator scope

The present implementation is a simple axis-aligned complementary filter. It is appropriate as a first prototype but should not be described as a fully general 3D AHRS. In general, body angular rates are coupled to Euler-angle rates. For large multi-axis rotations, consider quaternion integration and a Mahony or Madgwick filter, plus verified sensor-to-body alignment.

## Yaw limitation

Yaw is integrated from gyro Z. The accelerometer cannot correct yaw because gravity does not provide a horizontal heading reference. Residual gyro bias therefore accumulates as yaw drift. A calibrated magnetometer or external heading reference is needed for stable absolute heading.

## Validation procedure

1. Place the board still on a level surface and record stationary gyro residuals.
2. Rotate only one physical axis at a time and confirm which reported axis changes.
3. Perform known-angle tests (for example, approximately 90° using a mechanical reference).
4. Repeat after changing mounting orientation; document the sensor-to-aircraft axis mapping.
5. Test slow tilt and dynamic movement separately to observe accelerometer disturbance.
6. Record yaw drift over a fixed stationary interval.
7. Do not claim accuracy until repeatable measurements and an independent reference are available.
