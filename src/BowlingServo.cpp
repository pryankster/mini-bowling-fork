#include <Arduino.h>
#include "BowlingServo.h"

void 
BowlingServo::loop()
{
    if (animating()) {
        unsigned long now = millis();
        auto angle = animator->update(now);
        _write(angle);
    }
}

void 
BowlingServo::write(int angle, unsigned long durationMs)
{
    if (durationMs > 0 && animator) {
        // map value, and start animation.
        animator->startAnimation(curPulseWidth, mapAngle(angle), durationMs);
        return;
    }
    // write mapped value to hardware
    _write(mapAngle(angle));
}

int 
BowlingServo::getTarget() const { 
    return map(animator ? animator->getTarget() : curPulseWidth, config.minPulse, config.maxPulse, config.minAngle, config.maxAngle);
}

bool 
BowlingServo::animating() 
{
    // TODO: may want to do something like compute max degrees/second 
    // and return true if we're in the middle of a motion, even if the animator 
    // isn't technically "animating" (e.g. if we just started a motion and are waiting for the next loop to update the angle)
    // but that requires us to know how fast the servos can really move, and that's tricky because if varies by voltage and load.  
    // For now we'll just return the animator's animating state.
    return animator && animator->animating;
}