# Mathematical foundations

This document explains the equations implemented by the current prototype and the assumptions behind them.

## 1. Sensor measurements

The QMI8658 supplies a three-axis accelerometer vector and a three-axis gyroscope vector:

\[
\mathbf a_m=[a_x,a_y,a_z]^T,\qquad
\boldsymbol\omega_m=[\omega_x,\omega_y,\omega_z]^T
\]

The driver source defines `QMI8658_UINT_MG_DPS`, so acceleration is returned in mg and angular velocity in degrees per second (dps). The application converts acceleration using:

\[
1\;mg=0.00980665\;m/s^2
\]

The acceleration magnitude is:

\[
\|\mathbf a\|=\sqrt{a_x^2+a_y^2+a_z^2}
\]

When stationary, its magnitude should be near standard gravity, approximately 9.80665 m/s², subject to sensor error and orientation.

## 2. Accelerometer-based tilt

In quasi-static conditions, the accelerometer's measured specific-force vector provides a direction related to gravity. Under the axis convention assumed by the firmware:

\[
\phi_a=\operatorname{atan2}(a_y,a_z)
\]

\[
\theta_a=\operatorname{atan2}\left(-a_x,\sqrt{a_y^2+a_z^2}\right)
\]

where \(\phi_a\) is the accelerometer Roll estimate and \(\theta_a\) is the accelerometer Pitch estimate. `atan2` preserves quadrant information better than a simple one-argument arctangent.

These equations are not universally correct for every sensor mounting. The board-to-body axis mapping and signs must be measured and documented. Translational acceleration and vibration also contaminate the gravity estimate.

## 3. Gyroscope bias calibration

A simplified measurement model is:

\[
\omega_m=\omega_{true}+b+n
\]

where \(b\) is bias and \(n\) is noise. During startup, the device is assumed stationary, so the true angular rate is approximately zero. For N samples:

\[
\hat b=\frac{1}{N}\sum_{i=1}^{N}\omega_{m,i}
\]

The application uses N = 400 and subtracts the estimated bias:

\[
\omega_c=\omega_m-\hat b
\]

Calibration must be performed with the board motionless. The estimate can be affected by temperature, vibration and sensor warm-up; a single startup estimate does not eliminate all later drift.

## 4. Gyroscope integration

For a small interval \(\Delta t\), a simple angle prediction is:

\[
\theta_{g,k}=\theta_{k-1}+\omega_{c,k}\Delta t
\]

The firmware's nominal IMU interval is 10 ms, so the target sample rate is 100 Hz. The actual elapsed interval is calculated from `millis()` and used as \(\Delta t\).

This direct mapping between gyro X/Y/Z and Roll/Pitch/Yaw rates is a simplified, axis-aligned approximation. In general, body angular rates \((p,q,r)\) are not identical to Euler-angle derivatives \((\dot\phi,\dot\theta,\dot\psi)\). At substantial attitudes, proper body-rate-to-Euler-rate kinematics or quaternion integration should be used.

## 5. Complementary filter

The current code fuses the gyro prediction and accelerometer tilt estimate:

\[
\theta_k=\alpha\theta_{g,k}+(1-\alpha)\theta_{a,k}
\]

with \(\alpha=0.985\). Thus the gyro prediction has 98.5% of the numerical blend weight and the accelerometer estimate has 1.5%. These percentages describe filter weighting, not sensor accuracy.

The gyro responds well to short-term motion but drifts after integration. The accelerometer provides a long-term gravity reference but is disturbed by linear acceleration. The complementary filter combines these characteristics. The coefficient must be tuned for sample rate, noise, dynamics and mounting; it is not a universal optimum.

For angles near the -180°/+180° wrap boundary, direct weighted averaging can be discontinuous. The present prototype uses a simple wrap helper, not a fully circular-angle fusion implementation. A production implementation should use wrap-aware angle differences or quaternion fusion.

## 6. Yaw and heading observability

The current yaw estimate is:

\[
\psi_k=\operatorname{wrap}_{[-180^\circ,180^\circ)}(\psi_{k-1}+\omega_{z,c}\Delta t)
\]

Gravity does not change direction when the device rotates about the vertical axis. Therefore the accelerometer cannot independently observe absolute yaw. Gyroscope integration gives relative yaw, but any residual bias accumulates:

\[
\epsilon(t)\approx b_{residual}t
\]

A magnetometer can provide a magnetic-field direction for heading correction after hard-iron/soft-iron calibration and tilt compensation. Other external references may also be used. A six-axis IMU alone cannot provide indefinitely stable absolute yaw.

## 7. 3D rotation

A mesh vertex is represented by:

\[
P=[x,y,z]^T
\]

The code applies X, then Y, then Z rotations, represented in matrix form as:

\[
P'=R_z(\psi)R_y(\theta)R_x(\phi)P
\]

where:

\[
R_x(\phi)=\begin{bmatrix}1&0&0\\0&\cos\phi&-\sin\phi\\0&\sin\phi&\cos\phi\end{bmatrix}
\]

\[
R_y(\theta)=\begin{bmatrix}\cos\theta&0&\sin\theta\\0&1&0\\-\sin\theta&0&\cos\theta\end{bmatrix}
\]

\[
R_z(\psi)=\begin{bmatrix}\cos\psi&-\sin\psi&0\\\sin\psi&\cos\psi&0\\0&0&1\end{bmatrix}
\]

Rotation order matters because 3D rotations are not commutative.

## 8. Projection and pixels

The current renderer uses a lightweight isometric-style projection rather than a perspective camera. For transformed point \(P'=(x',y',z')\), the sketch maps it approximately as:

\[
u=120+34(x'-y')
\]

\[
v=121+16(x'+y')-38z'
\]

The resulting 2D points define triangles. The rasterizer fills scanlines between triangle edge intersections. Faces are approximately sorted by a scalar depth estimate (painter's algorithm) before drawing. The output is written into a 240 × 240 RGB565 framebuffer.

## 9. Framebuffer memory

RGB565 uses 16 bits (2 bytes) per pixel. A 240 × 240 full-screen buffer therefore requires:

\[
240\times240\times2=115,200\;bytes
\]

The display driver transfers this buffer to the GC9A01A panel.

## 10. Recommended next technical improvements

- Confirm the board-to-aircraft axis mapping with controlled single-axis rotations.
- Use actual elapsed sample time and sensor data-ready status where available.
- Add temperature-aware bias handling or stationary bias re-estimation.
- Evaluate a quaternion-based Mahony or Madgwick filter.
- Add a calibrated magnetometer or external heading reference if stable yaw is required.
- Use wrap-aware angle blending and proper body-rate/Euler-rate conversion.
- Profile rendering time and use clipping/depth buffering if mesh complexity grows.
