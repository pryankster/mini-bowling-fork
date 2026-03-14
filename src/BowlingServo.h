#ifndef _h_BowlingServo_   
#define _h_BowlingServo_

#include "Loopable.h"

class ServoAnimator;

// hardware mapping from angles (usually 0..180) to pulse widths (e.g. 150..600) for a specific servo.  
// these values can be calibrated for each servo and stored in EEPROM/flash.
typedef struct {
    int minAngle;
    int maxAngle;
    int minPulse;
    int maxPulse;
} ServoConfig;

// abstract class for servos
class BowlingServo : public Loopable {
protected:
    int curPulseWidth; // current pulse width being output to the servo, updated by _write() and used for animation calculations
    ServoAnimator *animator;
public:
    ServoConfig config;

    BowlingServo(const char *_name, ServoConfig _config, ServoAnimator *_animator = nullptr) : Loopable(_name, _animator ? 10 : -1),
        config(_config), animator(_animator), curPulseWidth(0) {}

    virtual void begin() = 0;
    virtual void attach() = 0;
    virtual bool attached() = 0;
    virtual void detach() = 0;
    // write() handles both immediate angle changes (durationMs = 0) and animated changes (durationMs > 0).  If animating, the animator will handle updating the angle over time in the loop() method, and getAngle() will return the current tweened angle.  If not animating, write() will just set the angle immediately and getAngle() will return that angle.
    virtual void write(int angle, unsigned long durationMs = 0);

    // _write() is the low-level method that actually writes to the hardware.  It's called by write() after handling animation logic, and it's called by loop() to update the angle during animation.  Subclasses should implement _write() to write the given angle to the hardware, but they shouldn't worry about animation logic or updating lastAngle; that's handled by the base class.
    virtual void _write(int pulseWidth) = 0;
    virtual void loop();
    virtual bool animating();
    virtual int getAngle() const { return constrain(map(curPulseWidth, config.minPulse, config.maxPulse, config.minAngle, config.maxAngle), config.minAngle, config.maxAngle); }
    virtual int getTarget() const;

    virtual int mapAngle(int angle) const {
        return constrain(map(angle, config.minAngle, config.maxAngle, config.minPulse, config.maxPulse), config.minPulse, config.maxPulse); 
    }
};

// static class that holds the actual servo instances used by the rest of the code.  This indirection allows us to refer to the servos as BowlingServo references, even if they're actually implemented as I2CServo or PWMServo instances depending on the configuration.h
class RawServos {
public: 
    // these are the actual servo instances that can be used by the rest of the code.
    static BowlingServo& scissor; 
    static BowlingServo& slider;
    static BowlingServo& leftRaise;
    static BowlingServo& rightRaise;
    static BowlingServo& leftSweep;
    static BowlingServo& rightSweep;
    static BowlingServo& ballReturn;   

    static void begin();
};

// TODO: speed should be in 'degress/second' instead of duration
class ServoAnimator {
    friend class BowlingServo;
protected:
    int startPulseWidth;
    int targetPulseWidth;
    int currentPulseWidth;   
    unsigned long tweenStartMs;
    unsigned long durationMs;
    bool animating;

public:
    ServoAnimator() : 
        startPulseWidth(0), 
        targetPulseWidth(0), 
        currentPulseWidth(0),
        tweenStartMs(0), 
        durationMs(0), 
        animating(false) {}

    int startAnimation(int _currentPulseWidth, int _targetPulseWidth, unsigned long durMs) {
        currentPulseWidth = startPulseWidth = _currentPulseWidth;
        targetPulseWidth = _targetPulseWidth;
        tweenStartMs = millis();
        durationMs = (durMs == 0) ? 1UL : durMs;
        animating = (startPulseWidth != targetPulseWidth);
        // Serial.printf("ServoAnimator: startAnimation from %d to %d over %d ms\n", startPulseWidth, targetPulseWidth, durationMs);
        return startPulseWidth;
    }

    int update(unsigned long now)
    {
        if (!animating) return currentPulseWidth;
        unsigned long elapsed = now - tweenStartMs;
        if (elapsed >= durationMs) {
            animating = false;
            currentPulseWidth = targetPulseWidth;
            return currentPulseWidth;
        }
        float t = (float)elapsed / (float)durationMs;
        // TODO: maybe add easing here instead of linear tweening?  would need to experiment to see if it looks better.  For now we'll just do linear.
        currentPulseWidth = startPulseWidth + (int)((targetPulseWidth - startPulseWidth) * t + 0.5f);
        // Serial.printf("ServoAnimator: elapsed=%lu, t=%.2f, currentPulseWidth=%d\n", elapsed, t, currentPulseWidth);
        return currentPulseWidth;
    }

    int getTarget() const { return targetPulseWidth; }
};

class ServoPair : public BowlingServo {
protected:
    BowlingServo &master;
    BowlingServo &slave;
    bool invertSlave;
public:
    ServoPair(const char *_name, BowlingServo &_master, BowlingServo &_slave, bool _invertSlave, ServoAnimator *_animator = nullptr) :
        BowlingServo(_name, _master.config, _animator),  master(_master), slave(_slave), invertSlave(_invertSlave) { }            

    void begin() override { ; } // call begin on the individual servos instead of the pair, since the pair itself doesn't manage any hardware directly.
    void attach() override { master.attach(); slave.attach(); }
    bool attached() override { return master.attached(); }
    void detach() override { master.detach(); slave.detach(); }

    // given a pulse width for the master servo, calculate the corresponding pulse width for the slave servo (inverted if needed) and write to both servos.  This ensures that the two servos in the pair always move together in sync, even if one of them is inverted.
    int invertPulseWidth(int pulseWidth) const { 
        return map( pulseWidth, master.config.minPulse, master.config.maxPulse, slave.config.maxPulse, slave.config.minPulse); 
    }

    void _write(int pulseWidth) override { master._write(pulseWidth); slave._write(invertSlave ? invertPulseWidth(pulseWidth) : pulseWidth);  }
    int getAngle(bool slaveAngle) const { return slaveAngle ? slave.getAngle() : master.getAngle(); }
    int getAngle() const { return getAngle(false); }
    int getTarget(bool slaveAngle = false) const { return (slaveAngle && invertSlave) ? slave.config.maxAngle - animator->getTarget() : animator->getTarget(); } 
    int mapAngle(int angle) const override { return master.mapAngle(angle); } // mapping is based on master servo's config
    BowlingServo* getServo(bool getSlave = false) const { return getSlave ? &slave : &master; }   
};

#endif // _h_BowlingServo_
