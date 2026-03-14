#ifndef _H_LoopTimer_
#define _H_LoopTimer_   
#include <Arduino.h>
#include <Loopable.h>

class LoopTimer : public Loopable {
    bool enabled;
    unsigned long lastTime;
    unsigned long intervalMs;
public:
    LoopTimer(const char *_name, unsigned long _priority, unsigned long _intervalMs) : Loopable(_name, _priority ), enabled(false), lastTime(0), intervalMs(_intervalMs) {}

    unsigned long getInterval() const { return intervalMs; }
    void setInterval(unsigned long _intervalMs) { intervalMs = _intervalMs; }

    void loop() override {
        if (!enabled) return;

        unsigned long now = millis();
        if (enabled && now - lastTime >= intervalMs) {
            lastTime = now;
            if (!onTimer()) {
                enabled = false;
            }
        }
    }       

    bool isEnabled() const { return enabled; }  

    virtual void enable() 
    {
        enabled = true;
        lastTime = millis();
    }

    virtual void disable() 
    {
        enabled = false;
    }

    virtual bool onTimer() = 0; // return true to keep timer running, false to disable
};

#endif // _H_LoopTimer_