#ifndef _H_Sensor_
#define _H_Sensor_  

#include <Arduino.h>

#include "Loopable.h"

// fwd decl
class Sensor;

typedef void (*SensorChangeCallback)(Sensor& , int);

class Sensor : public Loopable {
protected:
    int pin;
    bool enabled;    
    int previousState;
    SensorChangeCallback changeCallback;

public:
    Sensor(const char *_name, int _priority = 0) : Loopable(_name, _priority), pin(-1), enabled(false), previousState(0), changeCallback(nullptr) {}

    virtual void begin(int _pin, int mode = INPUT_PULLUP) {
        pin = _pin;
        enabled = true;
        pinMode(_pin, mode);
        previousState = digitalRead(pin) ? true : false;
    }
    virtual void loop();

    virtual void setEnabled(bool _enabled) { enabled = _enabled; }
    virtual bool isEnabled() const { return enabled; }  

    virtual int read() const {
        return previousState;
    }

    void onChange(SensorChangeCallback callback) { changeCallback = callback; }
};

class DebounceSensor : public Sensor {
protected:
    int stableState;
    int lastRawState;
    unsigned long debounceTime; // ms
    unsigned long lastChange;   // ms.
public:
    DebounceSensor(const char *_name, int _priority = 0) : Sensor(_name, _priority), stableState(0), lastRawState(0), debounceTime(0), lastChange(0) {}

    void begin(int _pin, unsigned long _debounceTime,int mode = INPUT_PULLUP);
    void loop() override;
    int read() const override { return stableState; }
    void setEnabled(bool _enabled) override;

    int readRaw() const { return lastRawState; }

    static const unsigned long DEBOUNCE_MS = 50;
};

class FlapDetectSensor : public DebounceSensor {
    int flapCount;
public:
    FlapDetectSensor(const char *_name, int _priority = 0) : DebounceSensor(_name, _priority), flapCount(0) {}

    void begin(int _pin, unsigned long _flapWindow,int mode = INPUT_PULLUP);
    void loop() override;
    bool flapping() const { return flapCount > 0; } 
    void resetFlapping();
    void setEnabled(bool _enabled) override; 

    int getFlapCount() const { return flapCount; }

    static const unsigned long IR_FLAP_WINDOW_MS = 200;   // Window in ms
};


#endif // _H_Sensor_  