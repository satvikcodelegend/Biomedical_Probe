#ifndef IMU_GRAPHICS_TYPES_H
#define IMU_GRAPHICS_TYPES_H

#include <stdint.h>

struct Vec3 {
  float x;
  float y;
  float z;
};

struct Point2 {
  int x;
  int y;
};

struct AircraftFace {
  uint8_t a;
  uint8_t b;
  uint8_t c;
  uint16_t fillColor;
  uint16_t edgeColor;
};

#endif