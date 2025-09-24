#include "voltageSensor.h"

float voltageRead(int sensorGpio) {
  float R1 = 30000.0; // 30kΩ
  float R2 = 7500.0;  // 7.5kΩ

  int value = analogRead(sensorGpio);

  // Convert ADC reading (0–1023) to voltage at sensor output (0–5V)
  float vOut = (value * 5.0) / 1023.0;

  // Reverse the voltage divider
  float vIn = vOut / (R2 / (R1 + R2));

  return vIn;
}