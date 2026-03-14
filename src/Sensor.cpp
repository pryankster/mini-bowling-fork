#include <Arduino.h>
#include "Sensor.h"

void Sensor::loop()
{ 
    if (!enabled) return;
    int state = digitalRead(pin);
    if (state != previousState) {
        previousState = state;
        if (changeCallback) changeCallback(*this, state);
    }   
}

void 
DebounceSensor::begin(int _pin, unsigned long _debounceTime, int mode)
{
    Sensor::begin(_pin, mode);
    stableState = lastRawState = previousState;
    debounceTime = _debounceTime;
}

void DebounceSensor::loop() 
{
    if (!enabled) return;
    int raw = digitalRead(pin);
    unsigned long now = millis();
    if (raw != lastRawState) {
        lastChange = now;
        lastRawState = raw;
    }
    if (raw != stableState && now - lastChange >= debounceTime) {
        stableState = raw;
        if (stableState != previousState) {
            previousState = stableState;
            if (changeCallback) changeCallback(*this, stableState);
        }
        lastChange = now;
    }
}

void 
DebounceSensor::setEnabled(bool _enabled) 
{ 
    // if we are enabling, reset the stable/raw state to the current pin state so we don't get a spurious change event until the state actually changes.
    if (!enabled && _enabled) { 
        stableState = lastRawState = previousState = digitalRead(pin); 
    } 
    Sensor::setEnabled(_enabled); 
}

void 
FlapDetectSensor::begin(int _pin, unsigned long _flapWindow, int mode)
{
    DebounceSensor::begin(_pin, _flapWindow, mode);
    resetFlapping();
}

void 
FlapDetectSensor::resetFlapping() 
{
    flapCount = 0;
    lastChange = millis();
}   

// TODO: This could be likely re-written in terms of just using the DebounceSensor and tracking flapCount there, instead of a separate subclass. But this is good enough for now and keeps the "flap detection" logic separate from the basic debounce logic.
void FlapDetectSensor::loop() 
{
    if (!enabled) return;
    int raw = digitalRead(pin) ? true : false;
    unsigned long now = millis();
    if (raw != lastRawState) {
        lastChange = now;
        lastRawState = raw;
    }
    if (raw != stableState && now - lastChange >= debounceTime) {
        stableState = raw;
        if (stableState != previousState) {
            previousState = stableState;
            if (changeCallback) changeCallback(*this, stableState);
        }
        if (now - lastChange >= debounceTime) {
            flapCount = 0;
        } else {
            flapCount++;
        }
        lastChange = now;
    }
}

void 
FlapDetectSensor::setEnabled(bool _enabled) 
{ 
    DebounceSensor::setEnabled(_enabled); 
    resetFlapping();
}