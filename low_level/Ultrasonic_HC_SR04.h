#ifndef Ultrasonic_HC_SR04_H
#define Ultrasonic_HC_SR04_H

#include <Arduino.h>

class HC_SR04
{
private:
    uint8_t _trig_pin;
    uint8_t _echo_pin;
    unsigned long _timeout_in_MicroSec;

public:
    HC_SR04(uint8_t trig_pin, uint8_t echo_pin, unsigned long timeout_in_MicroSec = 30000);

    void begin();
    float readDistanceCm();
};

#endif