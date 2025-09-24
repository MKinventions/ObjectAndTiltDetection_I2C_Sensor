#include "ultrasonic.h"

UltraSensor::UltraSensor(uint8_t trigPin, uint8_t echoPin) {
    _trig = trigPin;
    _echo = echoPin;
    _samples = 5;
    _filter = 0;
}

void UltraSensor::begin() {
    pinMode(_trig, OUTPUT);
    pinMode(_echo, INPUT);
}

void UltraSensor::setSamples(uint8_t samples) {
    _samples = samples;
}

void UltraSensor::setFilter(uint8_t filterMode) {
    _filter = filterMode;
}

long UltraSensor::readRaw() {
    digitalWrite(_trig, LOW);
    delayMicroseconds(2);
    digitalWrite(_trig, HIGH);
    delayMicroseconds(10);
    digitalWrite(_trig, LOW);

    long duration = pulseIn(_echo, HIGH, 20000); // 20ms timeout
    if (duration == 0) return 0;

    long distance = duration / 58; // cm
    if (distance > 100) distance = 100; // clamp for 8-bit storage
    return distance;
}

uint8_t UltraSensor::averageFilter() {
    long sum = 0;
    int valid = 0;
    for (int i = 0; i < _samples; i++) {
        long d = readRaw();
        if (d > 0) { sum += d; valid++; }
    }
    return valid == 0 ? 0 : (uint8_t)(sum / valid);
}

uint8_t UltraSensor::medianFilter() {
    int values[20];
    int valid = 0;
    for (int i = 0; i < _samples && valid < 20; i++) {
        int d = readRaw();
        if (d > 0) values[valid++] = d;
    }
    if (valid == 0) return 0;

    // Sort
    for (int i = 0; i < valid - 1; i++)
        for (int j = i + 1; j < valid; j++)
            if (values[j] < values[i]) { int t=values[i]; values[i]=values[j]; values[j]=t; }

    return (uint8_t)values[valid/2];
}

uint8_t UltraSensor::readDistance() {
    if (_filter == 1) return averageFilter();
    else if (_filter == 2) return medianFilter();
    else return (uint8_t)readRaw();
}
