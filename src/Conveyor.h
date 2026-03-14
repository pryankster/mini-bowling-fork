#ifndef _H_Conveyor_
#define _H_Conveyor_

#include <Arduino.h>

// Additional tracking for status
bool conveyorIsOn = false;

class Conveyor {
    int relayPin;
    bool activeHigh;
public:
    Conveyor(int _relayPin, bool _activeHigh = true) : relayPin(_relayPin), activeHigh(_activeHigh) {}      

    void begin() {
        pinMode(relayPin, OUTPUT);
        off();
    }

    void loop() {
        // nothing to do - just on/off control
    }

    void on() {
        digitalWrite(relayPin, activeHigh ? HIGH : LOW);
        conveyorIsOn = true;
    }

    void off() {
        digitalWrite(relayPin, activeHigh ? LOW : HIGH);
        conveyorIsOn = false;
    }

    bool isOn() const {
        return conveyorIsOn;
    }   
};

#endif // _H_Conveyor_
