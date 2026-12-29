
/*
  ==========================================================
  PROFESSIONAL IMU AIRCRAFT ATTITUDE WATCH
  ==========================================================

  Board:
  Waveshare ESP32-S3-Touch-LCD-1.28

  Display:
  GC9A01A - 240 x 240

  IMU:
  QMI8658 - Accelerometer + Gyroscope

  Touch:
  CST816S

  SCREEN 1:
  Shaded low-poly 3D aircraft
  Live Roll / Pitch / Yaw rotation
  Coloured axis indicators
  Circular attitude scale

  SCREEN 2:
  Roll / Pitch / Yaw
  Accelerometer X/Y/Z
  Gyroscope X/Y/Z

  SCREEN 3:
  Analog force gauge (-50 to +50 N after calibration)
  Raw ADC / voltage shown before Newton calibration.

  The existing aircraft and IMU pages are preserved.
  Uses the existing Waveshare libraries.
*/

#include "src/drivers/DEV_Config.h"
#include "src/drivers/LCD_1in28.h"
#include "src/graphics/GUI_Paint.h"
#include "src/drivers/QMI8658.h"
#include "src/drivers/CST816S.h"
#include "src/fonts/fonts.h"

#include "IMU_Graphics_Types.h"

#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>

// ==========================================================
// DISPLAY CONFIGURATION
// ==========================================================

#define SW 240
#define SH 240

#define BLACK      0x0000
#define WHITE      0xFFFF
#define CYAN       0x07FF
#define GREEN      0x07E0
#define RED        0xF800
#define DARK_RED   0x9000
#define YELLOW     0xFFE0
#define ORANGE     0xFD20
#define BLUE       0x001F
#define LIGHT_BLUE 0x5DFF
#define NAVY       0x0210
#define GREY       0x7BEF
#define DARK_GREY  0x4208
#define BACKGROUND 0x0000

UWORD *BlackImage = nullptr;

// ==========================================================
// TOUCH CONFIGURATION
// ==========================================================

#define TOUCH_SDA 6
#define TOUCH_SCL 7
#define TOUCH_RST 13
#define TOUCH_IRQ 5

CST816S touch(
  TOUCH_SDA,
  TOUCH_SCL,
  TOUCH_RST,
  TOUCH_IRQ
);

// ==========================================================
// SCREEN MANAGEMENT
// ==========================================================

enum ScreenPage {
  AIRCRAFT_SCREEN = 0,
  DATA_SCREEN = 1,
  FORCE_SCREEN = 2
};

ScreenPage currentScreen = AIRCRAFT_SCREEN;

// ==========================================================
// IMU VARIABLES
// ==========================================================

bool imuReady = false;

float accX = 0.0f;
float accY = 0.0f;
float accZ = 0.0f;

float gyroX = 0.0f;
float gyroY = 0.0f;
float gyroZ = 0.0f;

float gyroBiasX = 0.0f;
float gyroBiasY = 0.0f;
float gyroBiasZ = 0.0f;

float rollDeg = 0.0f;
float pitchDeg = 0.0f;
float yawDeg = 0.0f;

float rollZero = 0.0f;
float pitchZero = 0.0f;

float accMagnitude = 0.0f;
float gyroMagnitude = 0.0f;

// QMI8658 driver outputs mg and degrees/sec.
const float MG_TO_MPS2 = 0.00980665f;

// ==========================================================
// ANALOG FORCE SENSOR INPUT
// ==========================================================
// GPIO15 is taken from the earlier force-sensor prototype.
// Analog-voltage output only (0..3.3 V). HX711 is not supported by this path.
const int FORCE_ADC_PIN = 15;
const int FORCE_ADC_MAX = 4095;
const uint8_t FORCE_AVERAGE_SAMPLES = 12;
const int FORCE_CAL_MIN_DELTA_COUNTS = 20;
const float FORCE_DISPLAY_LIMIT_N = 50.0f;
const uint32_t FORCE_INTERVAL_MS = 25;

bool forceZeroSet = false;
bool forceCalibrated = false;
uint16_t forceRaw = 0;
uint16_t forceMilliVolts = 0;
float forceVolts = 0.0f;
float forceZeroRaw = 0.0f;
float forceNewtonsPerCount = 0.0f;
float forceNewtons = 0.0f;
uint32_t lastForce = 0;
char serialCommandBuffer[40];
uint8_t serialCommandLength = 0;

// ==========================================================
// FILTER SETTINGS
// ==========================================================

const float COMP_ALPHA = 0.985f;
const float GYRO_DEADBAND = 0.12f;

// Change these signs if the aircraft moves opposite
// to the physical device rotation.

const float ROLL_SIGN = 1.0f;
const float PITCH_SIGN = 1.0f;
const float YAW_SIGN = 1.0f;

// ==========================================================
// TIMING
// ==========================================================

const uint32_t IMU_INTERVAL_MS = 10;
const uint32_t DRAW_INTERVAL_MS = 100;
const uint32_t TOUCH_INTERVAL_MS = 350;

uint32_t lastIMU = 0;
uint32_t lastDraw = 0;
uint32_t lastTouch = 0;
uint32_t lastSerial = 0;

// ==========================================================
// AIRCRAFT MODEL
// ==========================================================

// Coordinate system:
// X = forward / nose
// Y = lateral / wings
// Z = vertical

// 0-12: Fuselage
// 13-18: Main wings
// 19-24: Tailplane
// 25-27: Vertical fin
// 28-31: Cockpit

const Vec3 aircraftVertices[] = {

  // Nose
  { 1.48f,  0.00f,  0.00f}, // 0

  // Front fuselage
  { 0.80f,  0.00f,  0.15f}, // 1
  { 0.80f, -0.12f, -0.02f}, // 2
  { 0.80f,  0.12f, -0.02f}, // 3
  { 0.80f,  0.00f, -0.12f}, // 4

  // Middle fuselage
  { 0.18f,  0.00f,  0.17f}, // 5
  { 0.18f, -0.15f, -0.02f}, // 6
  { 0.18f,  0.15f, -0.02f}, // 7
  { 0.18f,  0.00f, -0.12f}, // 8

  // Rear fuselage
  {-1.12f,  0.00f,  0.08f}, // 9
  {-1.12f, -0.07f, -0.01f}, // 10
  {-1.12f,  0.07f, -0.01f}, // 11
  {-1.12f,  0.00f, -0.07f}, // 12

  // Main wing roots
  { 0.35f,  0.00f,  0.01f}, // 13
  {-0.55f,  0.00f,  0.01f}, // 14

  // Right wing
  {-0.03f,  1.56f,  0.02f}, // 15
  {-0.73f,  1.56f,  0.02f}, // 16

  // Left wing
  {-0.03f, -1.56f,  0.02f}, // 17
  {-0.73f, -1.56f,  0.02f}, // 18

  // Tailplane roots
  {-0.80f,  0.00f,  0.00f}, // 19
  {-1.16f,  0.00f,  0.00f}, // 20

  // Right tailplane
  {-1.05f,  0.55f,  0.00f}, // 21
  {-1.30f,  0.55f,  0.00f}, // 22

  // Left tailplane
  {-1.05f, -0.55f,  0.00f}, // 23
  {-1.30f, -0.55f,  0.00f}, // 24

  // Vertical fin
  {-0.72f,  0.00f,  0.06f}, // 25
  {-0.95f,  0.00f,  0.62f}, // 26
  {-1.26f,  0.00f,  0.45f}, // 27

  // Cockpit
  { 0.78f,  0.00f,  0.20f}, // 28
  { 0.35f,  0.00f,  0.20f}, // 29
  { 0.35f, -0.07f,  0.16f}, // 30
  { 0.35f,  0.07f,  0.16f}  // 31
};

const size_t VERTEX_COUNT =
  sizeof(aircraftVertices) / sizeof(aircraftVertices[0]);

// ==========================================================
// AIRCRAFT TRIANGLES
// ==========================================================

const AircraftFace aircraftFaces[] = {

  // Fuselage - blue surfaces
  {0, 1, 5, BLUE, LIGHT_BLUE},
  {0, 5, 9, NAVY, LIGHT_BLUE},

  {0, 2, 6, NAVY, BLUE},
  {0, 6, 10, BLUE, LIGHT_BLUE},
  {0, 10, 9, NAVY, BLUE},

  {0, 3, 7, LIGHT_BLUE, WHITE},
  {0, 7, 11, BLUE, LIGHT_BLUE},
  {0, 11, 9, NAVY, LIGHT_BLUE},

  // Lower fuselage
  {1, 2, 4, NAVY, BLUE},
  {1, 4, 3, NAVY, BLUE},
  {5, 6, 8, NAVY, BLUE},
  {5, 8, 7, NAVY, BLUE},

  // Right wing - red
  {13, 15, 16, RED, WHITE},
  {13, 16, 14, DARK_RED, RED},

  // Left wing - red/orange highlights
  {13, 17, 18, ORANGE, YELLOW},
  {13, 18, 14, DARK_RED, RED},

  // Tailplane
  {19, 21, 22, RED, YELLOW},
  {19, 22, 20, DARK_RED, RED},

  {19, 23, 24, ORANGE, YELLOW},
  {19, 24, 20, DARK_RED, RED},

  // Vertical fin
  {25, 26, 27, YELLOW, WHITE},
  {25, 27, 20, ORANGE, YELLOW},

  // Cockpit canopy
  {1, 28, 29, CYAN, WHITE},
  {1, 29, 5, BLUE, CYAN},
  {28, 30, 29, LIGHT_BLUE, CYAN},
  {28, 29, 31, CYAN, WHITE}
};

const size_t FACE_COUNT =
  sizeof(aircraftFaces) / sizeof(aircraftFaces[0]);

// ==========================================================
// MATH
// ==========================================================

float degToRad(float a) {
  return a * PI / 180.0f;
}

float radToDeg(float a) {
  return a * 180.0f / PI;
}

float wrap180(float a) {

  while (a > 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;

  return a;
}

int clampInt(int v, int low, int high) {

  if (v < low) return low;
  if (v > high) return high;

  return v;
}

// ==========================================================
// BASIC DRAWING
// ==========================================================

void clearCanvas() {
  Paint_Clear(BACKGROUND);
}

void drawText(
  int x,
  int y,
  const char *str,
  sFONT *font,
  UWORD color
) {

  Paint_DrawString_EN(
    (UWORD)x,
    (UWORD)y,
    (char *)str,
    font,
    BACKGROUND,
    color
  );
}

void drawLine(
  int x1,
  int y1,
  int x2,
  int y2,
  UWORD color
) {

  x1 = clampInt(x1, 0, SW - 1);
  y1 = clampInt(y1, 0, SH - 1);

  x2 = clampInt(x2, 0, SW - 1);
  y2 = clampInt(y2, 0, SH - 1);

  Paint_DrawLine(
    (UWORD)x1,
    (UWORD)y1,
    (UWORD)x2,
    (UWORD)y2,
    color,
    DOT_PIXEL_1X1,
    LINE_STYLE_SOLID
  );
}

// ==========================================================
// FILLED TRIANGLE RASTERIZER
// ==========================================================

void fillTriangle(
  Point2 p0,
  Point2 p1,
  Point2 p2,
  UWORD color
) {

  // Sort vertices by Y.
  if (p0.y > p1.y) {
    Point2 t = p0; p0 = p1; p1 = t;
  }

  if (p1.y > p2.y) {
    Point2 t = p1; p1 = p2; p2 = t;
  }

  if (p0.y > p1.y) {
    Point2 t = p0; p0 = p1; p1 = t;
  }

  int minY = clampInt(p0.y, 0, SH - 1);
  int maxY = clampInt(p2.y, 0, SH - 1);

  if (p0.y == p2.y) return;

  for (int y = minY; y <= maxY; y++) {

    float intersections[3];
    int count = 0;

    Point2 points[3] = {p0, p1, p2};

    for (int e = 0; e < 3; e++) {

      Point2 a = points[e];
      Point2 b = points[(e + 1) % 3];

      if (a.y == b.y) continue;

      int lowY = (a.y < b.y) ? a.y : b.y;
      int highY = (a.y > b.y) ? a.y : b.y;

      if (y >= lowY && y < highY) {

        float t =
          (float)(y - a.y) / (float)(b.y - a.y);

        float x =
          a.x + t * (float)(b.x - a.x);

        if (count < 3) {
          intersections[count++] = x;
        }
      }
    }

    if (count < 2) continue;

    if (intersections[0] > intersections[1]) {
      float t = intersections[0];
      intersections[0] = intersections[1];
      intersections[1] = t;
    }

    int x1 = (int)ceilf(intersections[0]);
    int x2 = (int)floorf(intersections[1]);

    x1 = clampInt(x1, 0, SW - 1);
    x2 = clampInt(x2, 0, SW - 1);

    if (x2 >= x1) {
      drawLine(x1, y, x2, y, color);
    }
  }
}

// ==========================================================
// 3D AIRCRAFT ROTATION
// Rz(Yaw) * Ry(Pitch) * Rx(Roll)
// ==========================================================

Vec3 rotate3D(const Vec3 &p) {

  float r = degToRad(rollDeg);
  float q = degToRad(pitchDeg);
  float h = degToRad(yawDeg);

  float cr = cosf(r);
  float sr = sinf(r);

  float cp = cosf(q);
  float sp = sinf(q);

  float ch = cosf(h);
  float sh = sinf(h);

  // Roll: X axis.
  float x1 = p.x;
  float y1 = p.y * cr - p.z * sr;
  float z1 = p.y * sr + p.z * cr;

  // Pitch: Y axis.
  float x2 = x1 * cp + z1 * sp;
  float y2 = y1;
  float z2 = -x1 * sp + z1 * cp;

  // Yaw: Z axis.
  Vec3 out;

  out.x = x2 * ch - y2 * sh;
  out.y = x2 * sh + y2 * ch;
  out.z = z2;

  return out;
}

// ==========================================================
// 3D PROJECTION
// ==========================================================

Point2 project3D(const Vec3 &p) {

  Point2 out;

  // Isometric projection.
  out.x = (int)roundf(
    120.0f + (p.x - p.y) * 34.0f
  );

  out.y = (int)roundf(
    121.0f + (p.x + p.y) * 16.0f
    - p.z * 38.0f
  );

  return out;
}

// ==========================================================
// FACE DEPTH
// ==========================================================

float faceDepth(
  const Vec3 &a,
  const Vec3 &b,
  const Vec3 &c
) {

  Vec3 center;

  center.x = (a.x + b.x + c.x) / 3.0f;
  center.y = (a.y + b.y + c.y) / 3.0f;
  center.z = (a.z + b.z + c.z) / 3.0f;

  // Approximate camera depth for painter sorting.
  return
    0.60f * center.x
    - 0.62f * center.y
    + 0.50f * center.z;
}

// ==========================================================
// DRAW AIRCRAFT
// ==========================================================

void drawAircraft() {

  Vec3 transformed[VERTEX_COUNT];
  Point2 projected[VERTEX_COUNT];

  // Transform every vertex.
  for (size_t i = 0; i < VERTEX_COUNT; i++) {

    transformed[i] = rotate3D(aircraftVertices[i]);

    projected[i] = project3D(transformed[i]);
  }

  // Face depth sorting.
  struct FaceOrder {
    uint8_t index;
    float depth;
  };

  FaceOrder order[FACE_COUNT];

  for (size_t i = 0; i < FACE_COUNT; i++) {

    const AircraftFace &f = aircraftFaces[i];

    order[i].index = i;

    order[i].depth = faceDepth(
      transformed[f.a],
      transformed[f.b],
      transformed[f.c]
    );
  }

  // Painter's algorithm: far to near.
  for (size_t i = 0; i < FACE_COUNT; i++) {

    for (size_t j = i + 1; j < FACE_COUNT; j++) {

      if (order[i].depth > order[j].depth) {

        FaceOrder t = order[i];
        order[i] = order[j];
        order[j] = t;
      }
    }
  }

  // Render filled surfaces and their outlines.
  for (size_t i = 0; i < FACE_COUNT; i++) {

    const AircraftFace &f =
      aircraftFaces[order[i].index];

    Point2 a = projected[f.a];
    Point2 b = projected[f.b];
    Point2 c = projected[f.c];

    fillTriangle(
      a,
      b,
      c,
      f.fillColor
    );

    drawLine(a.x, a.y, b.x, b.y, f.edgeColor);
    drawLine(b.x, b.y, c.x, c.y, f.edgeColor);
    drawLine(c.x, c.y, a.x, a.y, f.edgeColor);
  }
}

// ==========================================================
// CIRCULAR ATTITUDE SCALE
// ==========================================================

void drawOuterRing() {

  const int cx = 120;
  const int cy = 124;
  const int segments = 90;

  for (int ring = 0; ring < 2; ring++) {

    int radius = (ring == 0) ? 103 : 94;

    int px = cx + radius;
    int py = cy;

    for (int i = 1; i <= segments; i++) {

      float angle =
        2.0f * PI * i / segments;

      int x = cx + (int)roundf(radius * cosf(angle));
      int y = cy + (int)roundf(radius * sinf(angle));

      drawLine(
        px, py,
        x, y,
        (ring == 0) ? DARK_GREY : GREY
      );

      px = x;
      py = y;
    }
  }

  // Thirty-six degree markings.
  for (int i = 0; i < 36; i++) {

    float angle =
      degToRad(i * 10.0f - 90.0f);

    int outer = 101;
    int inner = (i % 3 == 0) ? 92 : 96;

    drawLine(
      cx + (int)(inner * cosf(angle)),
      cy + (int)(inner * sinf(angle)),
      cx + (int)(outer * cosf(angle)),
      cy + (int)(outer * sinf(angle)),
      (i % 3 == 0) ? CYAN : GREY
    );
  }

  // Fixed top reference.
  drawLine(120, 18, 120, 29, YELLOW);
}

// ==========================================================
// ROTATION ARC
// ==========================================================

void drawAngleArc(
  int cx,
  int cy,
  int radius,
  float angle,
  UWORD color,
  int startAngle
) {

  float sweep = angle;

  if (sweep > 90.0f) sweep = 90.0f;
  if (sweep < -90.0f) sweep = -90.0f;

  if (fabsf(sweep) < 1.0f) return;

  int steps = (int)fabsf(sweep);

  if (steps < 2) steps = 2;

  float previousAngle =
    degToRad((float)startAngle);

  int px =
    cx + (int)(radius * cosf(previousAngle));

  int py =
    cy + (int)(radius * sinf(previousAngle));

  for (int i = 1; i <= steps; i++) {

    float current =
      (float)startAngle + sweep * ((float)i / steps);

    float a = degToRad(current);

    int x =
      cx + (int)(radius * cosf(a));

    int y =
      cy + (int)(radius * sinf(a));

    drawLine(px, py, x, y, color);

    px = x;
    py = y;
  }
}

// ==========================================================
// 3D AXIS INDICATOR
// ==========================================================

void drawArrowHead(
  int x,
  int y,
  float dx,
  float dy,
  UWORD color
) {

  float length = sqrtf(dx * dx + dy * dy);

  if (length < 1.0f) return;

  dx /= length;
  dy /= length;

  float backX = x - dx * 7.0f;
  float backY = y - dy * 7.0f;

  float px = -dy * 3.0f;
  float py = dx * 3.0f;

  drawLine(
    x, y,
    (int)(backX + px),
    (int)(backY + py),
    color
  );

  drawLine(
    x, y,
    (int)(backX - px),
    (int)(backY - py),
    color
  );
}

void drawAxisIndicator() {

  // Small dynamic body coordinate triad.
  const int cx = 188;
  const int cy = 58;
  const float length = 18.0f;

  Vec3 axes[3] = {
    {1, 0, 0},
    {0, 1, 0},
    {0, 0, 1}
  };

  UWORD colors[3] = {
    CYAN,
    RED,
    GREEN
  };

  const char *labels[3] = {
    "X", "Y", "Z"
  };

  for (int i = 0; i < 3; i++) {

    Vec3 a = rotate3D(axes[i]);

    float dx =
      (a.x - a.y) * length * 0.65f;

    float dy =
      (a.x + a.y) * length * 0.30f
      - a.z * length;

    int ex = cx + (int)dx;
    int ey = cy + (int)dy;

    drawLine(
      cx, cy,
      ex, ey,
      colors[i]
    );

    drawArrowHead(
      ex, ey,
      dx, dy,
      colors[i]
    );

    drawText(
      ex - 3,
      ey - 10,
      labels[i],
      &Font12,
      colors[i]
    );
  }
}

// ==========================================================
// SCREEN 1 - PROFESSIONAL AIRCRAFT DISPLAY
// ==========================================================

void renderAircraftScreen() {

  clearCanvas();

  // Instrument frame.
  drawOuterRing();

  // Dynamic Roll / Pitch / Yaw arcs.
  drawAngleArc(
    120, 124,
    99,
    rollDeg,
    CYAN,
    -135
  );

  drawAngleArc(
    120, 124,
    88,
    pitchDeg,
    YELLOW,
    -45
  );

  drawAngleArc(
    120, 124,
    78,
    yawDeg,
    GREEN,
    45
  );

  // Top information.
  drawText(
    13, 7,
    "AIRCRAFT ATTITUDE",
    &Font12,
    CYAN
  );

  // Dynamic axis triad.
  drawAxisIndicator();

  // Main 3D aircraft.
  drawAircraft();

  // Bottom values.
  char value[32];

  snprintf(
    value,
    sizeof(value),
    "R:%+.0f",
    rollDeg
  );

  drawText(
    18, 218,
    value,
    &Font12,
    CYAN
  );

  snprintf(
    value,
    sizeof(value),
    "P:%+.0f",
    pitchDeg
  );

  drawText(
    91, 218,
    value,
    &Font12,
    YELLOW
  );

  snprintf(
    value,
    sizeof(value),
    "Y:%+.0f",
    yawDeg
  );

  drawText(
    165, 218,
    value,
    &Font12,
    GREEN
  );
}

// ==========================================================
// SCREEN 2 - IMU VALUES
// ==========================================================

void renderValuesScreen() {

  clearCanvas();

  drawText(
    16, 10,
    "IMU TELEMETRY",
    &Font12,
    CYAN
  );

  drawLine(12, 30, 228, 30, DARK_GREY);

  char value[24];

  // ROLL / PITCH / YAW
  drawText(12, 42, "ROLL", &Font12, CYAN);
  drawText(88, 42, "PITCH", &Font12, YELLOW);
  drawText(168, 42, "YAW", &Font12, GREEN);

  snprintf(value, sizeof(value), "%+.1f", rollDeg);
  drawText(8, 62, value, &Font16, WHITE);

  snprintf(value, sizeof(value), "%+.1f", pitchDeg);
  drawText(84, 62, value, &Font16, WHITE);

  snprintf(value, sizeof(value), "%+.1f", yawDeg);
  drawText(164, 62, value, &Font16, WHITE);

  drawLine(12, 95, 228, 95, DARK_GREY);

  // Accelerometer.
  drawText(
    14, 106,
    "ACCELERATION m/s2",
    &Font12,
    CYAN
  );

  snprintf(value, sizeof(value), "X %.2f", accX);
  drawText(12, 128, value, &Font12, WHITE);

  snprintf(value, sizeof(value), "Y %.2f", accY);
  drawText(89, 128, value, &Font12, WHITE);

  snprintf(value, sizeof(value), "Z %.2f", accZ);
  drawText(166, 128, value, &Font12, WHITE);

  drawLine(12, 155, 228, 155, DARK_GREY);

  // Gyroscope.
  drawText(
    14, 166,
    "GYROSCOPE dps",
    &Font12,
    GREEN
  );

  snprintf(value, sizeof(value), "X %.2f", gyroX);
  drawText(12, 188, value, &Font12, WHITE);

  snprintf(value, sizeof(value), "Y %.2f", gyroY);
  drawText(89, 188, value, &Font12, WHITE);

  snprintf(value, sizeof(value), "Z %.2f", gyroZ);
  drawText(166, 188, value, &Font12, WHITE);

  drawLine(12, 215, 228, 215, DARK_GREY);

  drawText(
    66, 221,
    "LIVE DATA",
    &Font12,
    GREY
  );
}

// ==========================================================
// SCREEN 3 - FORCE GAUGE
// ==========================================================

void drawGaugeArc(float startN, float endN, UWORD color, int radius, int thickness) {
  const int steps = 80;
  int previousX = -1, previousY = -1;
  for (int i = 0; i <= steps; ++i) {
    const float value = startN + (endN - startN) * ((float)i / (float)steps);
    const float angleDeg = 180.0f - ((value + FORCE_DISPLAY_LIMIT_N) / (2.0f * FORCE_DISPLAY_LIMIT_N)) * 180.0f;
    const float angle = degToRad(angleDeg);
    const int x = 120 + (int)roundf(radius * cosf(angle));
    const int y = 160 - (int)roundf(radius * sinf(angle));
    if (previousX >= 0) {
      for (int t = 0; t < thickness; ++t) {
        drawLine(previousX, previousY + t, x, y + t, color);
      }
    }
    previousX = x;
    previousY = y;
  }
}

void drawForceScreen() {
  clearCanvas();
  drawText(71, 7, "FORCE GAUGE", &Font12, WHITE);
  drawText(88, 24, "FORCE (N)", &Font12, CYAN);

  char mainValue[24];
  if (forceCalibrated) {
    snprintf(mainValue, sizeof(mainValue), "%+.1f", forceNewtons);
    drawText(89, 40, mainValue, &Font16, WHITE);
  } else {
    drawText(93, 40, "--.-", &Font16, GREY);
  }

  drawGaugeArc(-50.0f, 50.0f, DARK_GREY, 78, 3);
  drawGaugeArc(-50.0f, -35.0f, RED, 78, 5);
  drawGaugeArc(35.0f, 50.0f, RED, 78, 5);

  for (int n = -50; n <= 50; n += 5) {
    const float angleDeg = 180.0f - ((float)(n + 50) / 100.0f) * 180.0f;
    const float angle = degToRad(angleDeg);
    const int rOuter = 77;
    const int rInner = (n % 25 == 0) ? 62 : 69;
    const int x1 = 120 + (int)roundf(rOuter * cosf(angle));
    const int y1 = 160 - (int)roundf(rOuter * sinf(angle));
    const int x2 = 120 + (int)roundf(rInner * cosf(angle));
    const int y2 = 160 - (int)roundf(rInner * sinf(angle));
    const UWORD tickColor = (abs(n) >= 35) ? RED : (n == 0 ? YELLOW : GREY);
    drawLine(x1, y1, x2, y2, tickColor);
  }

  const int labels[5] = {-50, -25, 0, 25, 50};
  for (int i = 0; i < 5; ++i) {
    const int n = labels[i];
    const float angle = degToRad(180.0f - ((float)(n + 50) / 100.0f) * 180.0f);
    const int r = (n == 0) ? 84 : 94;
    const int x = 120 + (int)roundf(r * cosf(angle));
    const int y = 160 - (int)roundf(r * sinf(angle));
    char label[8];
    snprintf(label, sizeof(label), "%d", n);
    drawText(x - (n == 0 ? 3 : 9), y - 4, label, &Font12, (abs(n) >= 35) ? RED : WHITE);
  }

  float shownN = forceCalibrated ? forceNewtons : 0.0f;
  if (shownN > FORCE_DISPLAY_LIMIT_N) shownN = FORCE_DISPLAY_LIMIT_N;
  if (shownN < -FORCE_DISPLAY_LIMIT_N) shownN = -FORCE_DISPLAY_LIMIT_N;
  const float needleAngle = degToRad(180.0f - ((shownN + 50.0f) / 100.0f) * 180.0f);
  const int needleX = 120 + (int)roundf(55.0f * cosf(needleAngle));
  const int needleY = 160 - (int)roundf(55.0f * sinf(needleAngle));
  drawLine(120, 160, needleX, needleY, forceCalibrated ? RED : GREY);
  Paint_DrawCircle(120, 160, 5, YELLOW, DOT_PIXEL_3X3, DRAW_FILL_FULL);

  drawText(70, 177, forceCalibrated ? "CALIBRATED" : "RAW / NOT CAL", &Font12,
           forceCalibrated ? GREEN : YELLOW);

  char rawLine[32];
  snprintf(rawLine, sizeof(rawLine), "ADC %u  %u mV", forceRaw, forceMilliVolts);
  drawText(62, 195, rawLine, &Font12, WHITE);
  drawText(22, 218, "Tap: AIRCRAFT > IMU > FORCE", &Font12, CYAN);
}

// ==========================================================
// SCREEN RENDERER
// ==========================================================

void renderCurrentScreen() {

  if (currentScreen == AIRCRAFT_SCREEN) {
    renderAircraftScreen();
  } else if (currentScreen == DATA_SCREEN) {
    renderValuesScreen();
  } else {
    drawForceScreen();
  }

  LCD_1IN28_Display(BlackImage);
}

// ==========================================================
// QMI8658 INITIALIZATION
// ==========================================================

void initializeIMU() {

  Serial.println("Initializing QMI8658...");

  imuReady = (QMI8658_init() != 0);

  if (imuReady) {
    Serial.println("QMI8658 READY");
  } else {
    Serial.println("QMI8658 ERROR");
  }
}

// ==========================================================
// GYROSCOPE CALIBRATION
// ==========================================================

void calibrateIMU() {

  if (!imuReady) return;

  Serial.println("Keep device stationary for calibration.");

  clearCanvas();

  drawText(
    26, 80,
    "IMU CALIBRATION",
    &Font16,
    CYAN
  );

  drawText(
    28, 112,
    "KEEP WATCH STILL",
    &Font12,
    YELLOW
  );

  drawText(
    28, 138,
    "Sampling sensors...",
    &Font12,
    WHITE
  );

  LCD_1IN28_Display(BlackImage);

  const int samples = 400;

  float sumGX = 0;
  float sumGY = 0;
  float sumGZ = 0;

  float sumSinRoll = 0;
  float sumCosRoll = 0;

  float sumSinPitch = 0;
  float sumCosPitch = 0;

  for (int i = 0; i < samples; i++) {

    float a[3] = {0, 0, 0};
    float g[3] = {0, 0, 0};

    unsigned int timestamp = 0;

    QMI8658_read_xyz(
      a,
      g,
      &timestamp
    );

    float ax = a[0] * MG_TO_MPS2;
    float ay = a[1] * MG_TO_MPS2;
    float az = a[2] * MG_TO_MPS2;

    sumGX += g[0];
    sumGY += g[1];
    sumGZ += g[2];

    float r = radToDeg(atan2f(ay, az));

    float p = radToDeg(
      atan2f(
        -ax,
        sqrtf(ay * ay + az * az)
      )
    );

    sumSinRoll += sinf(degToRad(r));
    sumCosRoll += cosf(degToRad(r));

    sumSinPitch += sinf(degToRad(p));
    sumCosPitch += cosf(degToRad(p));

    delay(5);
  }

  gyroBiasX = sumGX / samples;
  gyroBiasY = sumGY / samples;
  gyroBiasZ = sumGZ / samples;

  rollZero = radToDeg(
    atan2f(sumSinRoll, sumCosRoll)
  );

  pitchZero = radToDeg(
    atan2f(sumSinPitch, sumCosPitch)
  );

  rollDeg = 0;
  pitchDeg = 0;
  yawDeg = 0;

  Serial.println("CALIBRATION COMPLETE");

  Serial.printf(
    "Gyro bias: %.3f, %.3f, %.3f\n",
    gyroBiasX,
    gyroBiasY,
    gyroBiasZ
  );

  Serial.printf(
    "Reference: %.2f, %.2f\n",
    rollZero,
    pitchZero
  );
}

// ==========================================================
// IMU PROCESSING
// ==========================================================

void updateIMU(float dt) {

  float a[3] = {0, 0, 0};
  float g[3] = {0, 0, 0};

  unsigned int timestamp = 0;

  QMI8658_read_xyz(
    a,
    g,
    &timestamp
  );

  // Acceleration conversion: mg -> m/s2.
  accX = a[0] * MG_TO_MPS2;
  accY = a[1] * MG_TO_MPS2;
  accZ = a[2] * MG_TO_MPS2;

  // Gyroscope bias compensation.
  gyroX = (g[0] - gyroBiasX) * ROLL_SIGN;
  gyroY = (g[1] - gyroBiasY) * PITCH_SIGN;
  gyroZ = (g[2] - gyroBiasZ) * YAW_SIGN;

  // Small stationary-noise deadband.
  if (fabsf(gyroX) < GYRO_DEADBAND) gyroX = 0;
  if (fabsf(gyroY) < GYRO_DEADBAND) gyroY = 0;
  if (fabsf(gyroZ) < GYRO_DEADBAND) gyroZ = 0;

  // Accelerometer Roll / Pitch.
  float accRoll = wrap180(
    radToDeg(atan2f(accY, accZ)) - rollZero
  );

  float accPitch = wrap180(
    radToDeg(
      atan2f(
        -accX,
        sqrtf(accY * accY + accZ * accZ)
      )
    ) - pitchZero
  );

  // Gyroscope prediction.
  float predictedRoll =
    wrap180(rollDeg + gyroX * dt);

  float predictedPitch =
    wrap180(pitchDeg + gyroY * dt);

  // Complementary filter.
  rollDeg = wrap180(
    COMP_ALPHA * predictedRoll
    + (1.0f - COMP_ALPHA) * accRoll
  );

  pitchDeg = wrap180(
    COMP_ALPHA * predictedPitch
    + (1.0f - COMP_ALPHA) * accPitch
  );

  // Gyroscope-based yaw integration.
  // No magnetometer reference: long-term drift is expected.
  yawDeg = wrap180(
    yawDeg + gyroZ * dt
  );

  // Magnitudes for diagnostics.
  accMagnitude = sqrtf(
    accX * accX +
    accY * accY +
    accZ * accZ
  );

  gyroMagnitude = sqrtf(
    gyroX * gyroX +
    gyroY * gyroY +
    gyroZ * gyroZ
  );
}

// ==========================================================
// FORCE SENSOR ACQUISITION + SERIAL CALIBRATION
// ==========================================================

void updateForceSensor() {
  uint32_t rawSum = 0;
  uint32_t mvSum = 0;
  for (uint8_t i = 0; i < FORCE_AVERAGE_SAMPLES; ++i) {
    rawSum += analogRead(FORCE_ADC_PIN);
    mvSum += analogReadMilliVolts(FORCE_ADC_PIN);
  }
  forceRaw = (uint16_t)(rawSum / FORCE_AVERAGE_SAMPLES);
  forceMilliVolts = (uint16_t)(mvSum / FORCE_AVERAGE_SAMPLES);
  forceVolts = forceMilliVolts / 1000.0f;
  if (forceCalibrated) {
    forceNewtons = ((float)forceRaw - forceZeroRaw) * forceNewtonsPerCount;
  }
}

void printForceCalibrationHelp() {
  Serial.println(F("Force calibration commands (Serial Monitor 115200, newline):"));
  Serial.println(F("  Z       : set zero with no load on sensor"));
  Serial.println(F("  C 10    : calibrate while a known +10.0 N load is applied"));
  Serial.println(F("  C -10   : calibrate a known -10.0 N load / opposite direction"));
  Serial.println(F("  U       : clear calibration and show raw ADC/mV"));
  Serial.println(F("Calibration is volatile and must be repeated after reboot."));
}

void processForceSerialCommand(char *line) {
  while (*line == ' ' || *line == '\t') ++line;
  if (*line == '\0') return;

  if (line[0] == 'Z' || line[0] == 'z') {
    forceZeroRaw = forceRaw;
    forceZeroSet = true;
    forceCalibrated = false;
    forceNewtons = 0.0f;
    Serial.printf("FORCE ZERO SET: raw=%u, %.3f V\n", forceRaw, forceVolts);
    Serial.println(F("Now apply a known reference force, then send: C <newtons>"));
    return;
  }

  if (line[0] == 'C' || line[0] == 'c') {
    if (!forceZeroSet) {
      Serial.println(F("ERROR: send Z first with no load applied."));
      return;
    }
    char *endPtr = nullptr;
    const float knownForceN = strtof(line + 1, &endPtr);
    if (endPtr == line + 1 || !isfinite(knownForceN) || fabsf(knownForceN) < 0.1f) {
      Serial.println(F("Usage: C 10.0   (replace 10.0 with a known force in N)"));
      return;
    }
    const float deltaCounts = (float)forceRaw - forceZeroRaw;
    if (fabsf(deltaCounts) < FORCE_CAL_MIN_DELTA_COUNTS) {
      Serial.printf("ERROR: only %.1f ADC counts from zero; apply a known load and retry.\n", deltaCounts);
      return;
    }
    forceNewtonsPerCount = knownForceN / deltaCounts;
    forceCalibrated = true;
    forceNewtons = deltaCounts * forceNewtonsPerCount;
    Serial.printf("FORCE CALIBRATED: zero=%.1f raw, cal raw=%u, known=%.3f N\n",
                  forceZeroRaw, forceRaw, knownForceN);
    Serial.printf("Scale=%.6f N/count. Current force=%.2f N\n",
                  forceNewtonsPerCount, forceNewtons);
    Serial.println(F("Check with a second known load; this linear model is only an approximation."));
    return;
  }

  if (line[0] == 'U' || line[0] == 'u') {
    forceCalibrated = false;
    forceZeroSet = false;
    forceNewtonsPerCount = 0.0f;
    forceNewtons = 0.0f;
    Serial.println(F("Force calibration cleared. Showing raw ADC/mV only."));
    return;
  }

  printForceCalibrationHelp();
}

void pollForceSerialCommands() {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      serialCommandBuffer[serialCommandLength] = '\0';
      processForceSerialCommand(serialCommandBuffer);
      serialCommandLength = 0;
    } else if (serialCommandLength < sizeof(serialCommandBuffer) - 1) {
      serialCommandBuffer[serialCommandLength++] = c;
    }
  }
}

// ==========================================================
// TOUCH NAVIGATION
// ==========================================================

void handleTouch() {

  if (!touch.available()) return;

  uint32_t now = millis();

  if (now - lastTouch < TOUCH_INTERVAL_MS) return;

  lastTouch = now;

  if (currentScreen == AIRCRAFT_SCREEN) {
    currentScreen = DATA_SCREEN;
  } else if (currentScreen == DATA_SCREEN) {
    currentScreen = FORCE_SCREEN;
  } else {
    currentScreen = AIRCRAFT_SCREEN;
  }

  renderCurrentScreen();
}

// ==========================================================
// SERIAL DEBUG
// ==========================================================

void printIMUData() {

  Serial.printf(
    "RPY: %+.1f %+.1f %+.1f | "
    "ACC: %+.2f %+.2f %+.2f | "
    "GYRO: %+.2f %+.2f %+.2f | FORCE: raw=%u %umV %s %+.2fN\n",

    rollDeg,
    pitchDeg,
    yawDeg,

    accX,
    accY,
    accZ,

    gyroX,
    gyroY,
    gyroZ,
    forceRaw,
    forceMilliVolts,
    forceCalibrated ? "CAL" : "RAW",
    forceCalibrated ? forceNewtons : 0.0f
  );
}

// ==========================================================
// SETUP
// ==========================================================

void setup() {

  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("================================");
  Serial.println("IMU AIRCRAFT + FORCE SENSOR INTERFACE");
  Serial.println("======================================");

  // Configure analog force input. Output must stay within 0..3.3 V.
  analogReadResolution(12);
  analogSetPinAttenuation(FORCE_ADC_PIN, ADC_11db);
  pinMode(FORCE_ADC_PIN, INPUT);
  Serial.println("Force ADC configured on GPIO15 (analog signal only).");
  Serial.println("Force remains RAW until Z tare + C <known_N> calibration.");

  // Initialize Waveshare hardware.
  DEV_Module_Init();

  // Allocate framebuffer.
  BlackImage = (UWORD *)malloc(
    SW * SH * sizeof(UWORD)
  );

  if (BlackImage == nullptr) {

    Serial.println("ERROR: Framebuffer allocation failed.");

    while (true) {
      delay(1000);
    }
  }

  // Initialize LCD.
  LCD_1IN28_Init(VERTICAL);

  // GUI_Paint expects UBYTE*.
  // LCD display function expects UWORD*.
  Paint_NewImage(
    (UBYTE *)BlackImage,
    SW,
    SH,
    0,
    BLACK
  );

  Paint_SetScale(65);
  Paint_Clear(BLACK);

  LCD_1IN28_Display(BlackImage);

  Serial.println("LCD READY");

  // Initialize touch.
  touch.begin();

  Serial.println("TOUCH READY");

  // Initialize IMU.
  initializeIMU();

  // Calibrate with the watch stationary.
  if (imuReady) {
    calibrateIMU();
  }

  updateForceSensor();
  printForceCalibrationHelp();

  // Initialize timers.
  lastIMU = millis();
  lastDraw = millis();
  lastSerial = millis();

  currentScreen = AIRCRAFT_SCREEN;

  renderCurrentScreen();

  Serial.println("AIRCRAFT WATCH READY");
}

// ==========================================================
// MAIN LOOP
// ==========================================================

void loop() {

  uint32_t now = millis();

  // 100 Hz IMU update.
  if (
    imuReady &&
    now - lastIMU >= IMU_INTERVAL_MS
  ) {

    float dt =
      (now - lastIMU) / 1000.0f;

    lastIMU = now;

    if (dt > 0.0f && dt <= 0.05f) {
      updateIMU(dt);
    }
  }

  // Force sensor sampling (40 Hz) and serial calibration command parser.
  if (now - lastForce >= FORCE_INTERVAL_MS) {
    lastForce = now;
    updateForceSensor();
  }
  pollForceSerialCommands();

  // Touch screen handling.
  handleTouch();

  // Screen refresh.
  if (now - lastDraw >= DRAW_INTERVAL_MS) {

    lastDraw = now;

    renderCurrentScreen();
  }

  // Serial debug once per second.
  if (now - lastSerial >= 1000) {

    lastSerial = now;

    if (imuReady) {
      printIMUData();
    }
  }
}
