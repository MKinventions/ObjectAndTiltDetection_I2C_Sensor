#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include <Arduino.h>

class UltraSensor {
public:
    UltraSensor(uint8_t trigPin, uint8_t echoPin);

    void begin();
    
    // Set configuration
    void setSamples(uint8_t samples);      // 5, 10, 20
    void setFilter(uint8_t filterMode);    // 0=off, 1=average, 2=median

    uint8_t readDistance();                // returns filtered distance in cm

private:
    uint8_t _trig, _echo;
    uint8_t _samples;
    uint8_t _filter;

    long readRaw();
    uint8_t averageFilter();
    uint8_t medianFilter();
};

#endif
