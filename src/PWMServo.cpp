#ifndef SERVO_MUX_ADDR
#include <Arduino.h>
#include <Servo.h>
#include "PWMServo.h"

static PWMServo _scissorServo(SCISSOR_SERVO_PIN);
static PWMServo _sliderServo(SLIDE_SERVO_PIN);
static PWMServo _leftRaiseServo(LEFT_RAISE_SERVO_PIN);
static PWMServo _rightRaiseServo(RIGHT_RAISE_SERVO_PIN);
static PWMServo _leftSweepServo(LEFT_SWEEP_SERVO_PIN);
static PWMServo _rightSweepServo(RIGHT_SWEEP_SERVO_PIN);
static PWMServo _ballReturnServo(BALL_RETURN_SERVO_PIN);

// assign globals.
BowlingServo& RawServos::scissor     = _scissorServo;
BowlingServo& RawServos::slider      = _sliderServo;
BowlingServo& RawServos::leftRaise   = _leftRaiseServo;
BowlingServo& RawServos::rightRaise  = _rightRaiseServo;
BowlingServo& RawServos::leftSweep   = _leftSweepServo;
BowlingServo& RawServos::rightSweep  = _rightSweepServo;
BowlingServo& RawServos::ballReturn  = _ballReturnServo;   

void
RawServos::begin() 
{
    // nothing to do for PWM servos since they don't require initialization like the I2C servos do, but we'll implement this function anyway since it's called by the rest of the code and we want to avoid #ifdefs everywhere.
}   

#endif // !SERVO_MUX_ADDR