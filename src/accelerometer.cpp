#include "accelerometer.h"

int8_t getAxis(int axisPin, int offset) {
  int axis_raw = analogRead(axisPin);
  // Serial.print("Read X: "); Serial.println(axis_raw);
  int val = axis_raw - offset;
  return val;
}