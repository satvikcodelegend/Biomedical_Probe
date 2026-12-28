# Sensor Fusion and Attitude Estimation

## Sensor inputs
The QMI8658 supplies acceleration in milligravity (mg) and angular velocity in degrees per second (dps) in the configured driver mode. Acceleration is converted using:

`a_{m/s^2}=a_{mg}\times0.00980665`

## Startup gyro calibration
The firmware collects 400 samples while the board is stationary. For each gyro axis, the arithmetic mean is stored as the bias:

`b_i=\frac{1}{N}\sum_{k=1}^{N}\omega_{i,k}`

The corrected rate is `ω_corrected = ω_measured − b`. Calibration quality depends on the device remaining still and on sensor temperature and noise.

## Accelerometer tilt
Under quasi-static conditions and the assumed axis alignment:

`roll_acc = atan2(a_y,a_z)`

`pitch_acc = atan2(-a_x,sqrt(a_y²+a_z²))`

Linear acceleration and vibration can make the accelerometer's gravity estimate unreliable during motion.

## Complementary filter
The sketch predicts Roll and Pitch by integrating gyro rates, then blends each prediction with the accelerometer angle:

`θ_k = α(θ_{k−1}+ω_kΔt)+(1−α)θ_acc,k`

The implementation uses α = 0.985. This is a filter coefficient, not an accuracy figure. Its suitability depends on sample rate, noise, mounting orientation and motion profile.

## Yaw
Yaw is integrated from the Z-axis gyro rate. There is no magnetometer in the current application, so no absolute heading correction is available. Bias and noise accumulate into yaw drift.

## Limitations and future work
- Verify sensor-to-body axis alignment and signs experimentally.
- Consider quaternion-based orientation estimation for large 3D rotations.
- Consider a validated AHRS algorithm and magnetometer calibration if absolute heading is needed.
- Characterize bias, noise and filter response across temperature and motion.
- Do not use this prototype as a flight-safety instrument.
