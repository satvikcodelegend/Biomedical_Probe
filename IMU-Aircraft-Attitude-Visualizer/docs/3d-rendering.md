# 3D aircraft rendering pipeline

The aircraft is a small custom low-poly mesh rendered in software. It is not a prebuilt 3D asset or a hardware-accelerated 3D scene.

## Mesh representation

`aircraftVertices[]` stores 3D points as `Vec3 {x, y, z}`. `aircraftFaces[]` stores triangle indices and two RGB565 colours: fill and edge. The vertex index groups are documented beside the mesh in the sketch.

## Rendering stages

1. **Transform:** `rotate3D()` applies Roll, Pitch and Yaw rotations to each mesh vertex.
2. **Project:** `project3D()` maps each transformed 3D point to a 2D screen coordinate using an isometric-style projection.
3. **Depth ordering:** `faceDepth()` estimates face depth; `drawAircraft()` sorts faces far-to-near using a painter's algorithm.
4. **Rasterize:** `fillTriangle()` finds scanline intersections and fills the triangle; `drawLine()` draws triangle outlines.
5. **Compose UI:** `renderAircraftScreen()` adds rings, tick marks, axis triad and numerical labels.
6. **Transfer:** `LCD_1IN28_Display()` sends the RGB565 framebuffer to the LCD.

## Why triangles?

Triangles are always planar and are simple to rasterize. A set of triangles can approximate a more complex surface. The current model prioritizes low computational cost and visual clarity on a small microcontroller display.

## Current renderer limitations

- Isometric-style projection, not a physically calibrated perspective camera.
- Approximate scalar face-depth sorting, not a per-pixel z-buffer.
- No back-face culling or physically based lighting.
- No texture mapping or anti-aliasing.
- Rendering rate is limited by CPU rasterization and LCD transfer.

These are reasonable simplifications for a small demonstrator. A more advanced renderer could add a depth buffer, lighting, clipping, smoother geometry and performance profiling.
