#ifndef _h_PWMServo_
#define _h_PWMServo_    

#include "BowlingServo.h"

// concrete implementation of BowlingServo using PWM (e.g. for standard hobby servos)
class PWMBowlingServo : public BowlingServo {
    int pin;
    Servo servo;
public:
    PWMBowlingServo(int _pin, ServoAnimator *_animator = nullptr) : 
        pin(_pin), BowlingServo(_animator) { }

    void attach() override {
        servo.attach(pin);
    }
    void detach() override {
        servo.detach();
    }
    bool attached() override {
        return servo.attached();
    }
    void _write(int angle) override {
        servo.write(angle);
        curAngle = angle;
    }
};

#endif // _h_PWMServo_