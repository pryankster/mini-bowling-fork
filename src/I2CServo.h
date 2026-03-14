#ifndef _H_I2CServo_
#define _H_I2CServo_

#include "BowlingServo.h"
#include <Adafruit_PWMServoDriver.h>

class I2CServo : public BowlingServo {
    int pin;    // 0 .. 15
    bool isAttached;
    Adafruit_PWMServoDriver &servos;
public:
    I2CServo(Adafruit_PWMServoDriver &_servos, const char *_name, int _pin, const ServoConfig &_config, ServoAnimator *_animator = nullptr) : 
        BowlingServo(_name, _config, _animator), 
        servos(_servos), pin(_pin), isAttached(false)
        { }

    void attach() override ;
    void detach() override ;
    bool attached() override ;
    void _write(int angle) override ;
    void begin() override ;
};

#endif // _H_I2CServo_
