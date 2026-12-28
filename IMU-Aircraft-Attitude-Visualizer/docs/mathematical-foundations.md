# Mathematical Foundations

## Coordinate convention
The aircraft mesh uses X as forward/nose, Y as lateral/wing span and Z as vertical. Roll, Pitch and Yaw are represented as Euler angles in degrees in the application.

## Unit conversion
The QMI8658 driver is configured to return acceleration in mg and angular rate in dps:

`a_{m/s^2}=a_{mg}\times 0.00980665`

Angular rate is converted to radians per second only when used in trigonometric or rotation calculations.

## Accelerometer tilt
Assuming gravity dominates the measured acceleration and the sensor axes match the firmware convention:

`φ_acc = atan2(a_y,a_z)`

`θ_acc = atan2(-a_x,√(a_y²+a_z²))`

These equations provide a tilt reference, not a complete attitude solution. They are corrupted by translational acceleration.

## Gyroscope integration
For sample interval Δt:

`θ_gyro,k = θ_(k−1) + ω_k Δt`

The firmware estimates a constant startup bias by averaging stationary samples. Residual bias, noise and timing error cause integration drift.

## Complementary filter
`θ_k = α θ_gyro,k + (1−α) θ_acc,k`

The sketch uses α = 0.985 for both Roll and Pitch. The gyro contributes short-term responsiveness; the accelerometer provides a long-term gravity reference. The value is a tuning parameter, not a claim of 98.5% accuracy.

## Rotation matrices
The mesh rotation is applied in the order:

`P' = Rz(ψ) Ry(θ) Rx(φ) P`

where:

`Rx(φ) = [[1,0,0],[0,cosφ,−sinφ],[0,sinφ,cosφ]]`

`Ry(θ) = [[cosθ,0,sinθ],[0,1,0],[−sinθ,0,cosθ]]`

`Rz(ψ) = [[cosψ,−sinψ,0],[sinψ,cosψ,0],[0,0,1]]`

The actual code performs these three rotations sequentially. Euler-angle conventions and axis mapping must be checked against the physical board mounting.

## Projection and rasterization
After rotation, 3D vertices are projected onto 2D screen coordinates. Triangular faces are then filled using scanline intersections. The framebuffer uses RGB565, requiring 16 bits per pixel:

`240 × 240 × 2 = 115,200 bytes`

## Important caveats
The implementation's direct mapping of gyro X/Y rates to Euler Roll/Pitch rates is a small-angle/axis-aligned approximation. At arbitrary attitudes, body angular velocity and Euler-angle rates are related by a configuration-dependent transformation. The current yaw integration has no absolute heading reference.
