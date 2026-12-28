# 3D Aircraft Rendering

## Mesh representation
The aircraft is a low-poly static mesh. Each vertex is a 3D point `(x,y,z)`; each face stores three vertex indices and color information. The nose points along +X, wing span is along Y and vertical height is along Z.

## Transform pipeline
1. Read current Roll, Pitch and Yaw estimates.
2. Convert degrees to radians.
3. Rotate every model vertex about X (Roll), then Y (Pitch), then Z (Yaw).
4. Project transformed coordinates to the 240 × 240 display plane.
5. Rasterize triangle faces into the RGB565 framebuffer.
6. Transfer the framebuffer to the LCD.

The rotation order corresponds to `Rz(yaw) × Ry(pitch) × Rx(roll)` for column-vector notation.

## Triangle filling
The rasterizer sorts triangle vertices by Y, scans horizontal rows, finds edge intersections and draws a horizontal span between the intersections. Screen coordinates are clamped to the display bounds.

## Display memory
A 240 × 240 RGB565 image requires 115,200 bytes (112.5 KiB). Allocation failure is handled by stopping in setup and printing an error to Serial.

## Rendering limitations
This is a lightweight software renderer. It is not a general 3D engine and does not provide a full depth buffer, perspective camera model, physically based shading or robust hidden-surface elimination. Face ordering and projection are intended for a compact instrument-style visualization.
