#include <Arduino.h>
#define _H_ServoComponents_
#define _H_ServoComponents_    

#include "general_config.h"
#include "BowlingServo.h"

class BallDoor {
    BowlingServo &servo;
public:
    BallDoor(BowlingServo &s) : servo(s) {}
    void open() { servo.write(BALL_DOOR_OPEN_ANGLE); }
    void close() { servo.write(BALL_DOOR_CLOSED_ANGLE); }
    bool isOpen() const { return servo.getAngle() == BALL_DOOR_OPEN_ANGLE; }
    int getAngle() const { return servo.getAngle(); }
    void setAngle(int angle) const { servo.write(angle); }
    BowlingServo* getServo() const { return &servo; }
};

class RackScissors {
    BowlingServo &servo;
public:
    RackScissors(BowlingServo &s) : servo(s) { }
    void grab() { servo.write(SCISSOR_GRAB_ANGLE); }
    void drop() { servo.write(SCISSOR_DROP_ANGLE); }
    bool isGrabbing() const { return servo.getAngle() == SCISSOR_GRAB_ANGLE; }
    int getAngle() const { return servo.getAngle(); }
    void setAngle(int angle) const { servo.write(angle); }
    BowlingServo* getServo() const { return &servo; }
};

class RackSlider {
    BowlingServo &servo;
public:
    RackSlider(BowlingServo &s) : servo(s) { }
    void home() { servo.write(SLIDER_HOME_ANGLE); }
    void release() { servo.write(SLIDER_RELEASE_ANGLE); }
    bool isHome() const { return servo.getAngle() == SLIDER_HOME_ANGLE; }
    int getAngle() const { return servo.getAngle(); }
    void setAngle(int angle) const { servo.write(angle); }
    BowlingServo* getServo() const { return &servo; }
}; 

class RaiseServos : public ServoPair {
public:    
    RaiseServos(BowlingServo &_left, BowlingServo &_right, ServoAnimator *_animator = nullptr) : ServoPair("RaiseServos", _left, _right, true)
    {}
    void home() { write(RAISE_UP_ANGLE); }
    void pinSet() { write(RAISE_DOWN_ANGLE); }
    void grab() { write(RAISE_GRAB_ANGLE); }
    void drop() { write(RAISE_DROP_ANGLE); }
    bool isHome() const { return getAngle() == RAISE_UP_ANGLE; }
    bool isPinSet() const { return getAngle() == RAISE_DOWN_ANGLE; }
    bool isGrab() const { return getAngle() == RAISE_GRAB_ANGLE; }
    bool isDrop() const { return getAngle() == RAISE_DROP_ANGLE; }
};

class SweepServos : public ServoPair {
    ServoAnimator animator;
public:    
    SweepServos(BowlingServo &_left, BowlingServo &_right ) : ServoPair("SweepServos", _left, _right, true, &animator)
    {}
    void guard() { write(SWEEP_GUARD_ANGLE, SWEEP_TWEEN_MS); }
    void back() { write(SWEEP_BACK_ANGLE, SWEEP_TWEEN_MS); }
    void up() { write(SWEEP_UP_ANGLE, SWEEP_TWEEN_MS); }
    bool isGuard() const { return getAngle() == SWEEP_GUARD_ANGLE; }
    bool isBack() const { return getAngle() == SWEEP_BACK_ANGLE; }
    bool isUp() const { return getAngle() == SWEEP_UP_ANGLE; }
};

#define _H_ServoComponents_