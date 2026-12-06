#include "Ultrasonic_HC_SR04.h"

HC_SR04::HC_SR04(uint8_t trig_pin, uint8_t echo_pin, unsigned long timeout_in_MicroSec) : _trig_pin(trig_pin), _echo_pin(echo_pin), _timeout_in_MicroSec(timeout_in_MicroSec) {}

void HC_SR04::begin()
{
    pinMode(_trig_pin, OUTPUT);
    pinMode(_echo_pin, INPUT);
    digitalWrite(_trig_pin, LOW);
}

float HC_SR04::readDistanceCm()
{
    digitalWrite(_trig_pin, LOW);
    delayMicroseconds(2);

    digitalWrite(_trig_pin, HIGH);
    delayMicroseconds(10);
    digitalWrite(_trig_pin, LOW);

    unsigned long duration = pulseIn(_echo_pin, HIGH, _timeout_in_MicroSec);

    if (duration == 0)
    {
        return -1.0f;
    }

    return (duration * 0.0343f) / 2.0f;
}