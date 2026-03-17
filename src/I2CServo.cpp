#ifdef SERVO_MUX_ADDR
#include <Arduino.h>
#include "I2CServo.h"

static ServoConfig s180Config = {
	0, 180, 
    72, 440
};

static ServoConfig s270Config = {
	0, 270,
    105, 488
};

static Adafruit_PWMServoDriver servos;
static bool servosInitialized = false;

static I2CServo _scissorServo(servos, "scissor", SCISSOR_SERVO_PIN, s180Config);
static I2CServo _sliderServo(servos, "slide", SLIDE_SERVO_PIN, s180Config);
static I2CServo _leftRaiseServo(servos, "leftraise", LEFT_RAISE_SERVO_PIN, s270Config);
static I2CServo _rightRaiseServo(servos, "rightraise", RIGHT_RAISE_SERVO_PIN, s270Config);
static I2CServo _leftSweepServo(servos, "leftsweep", LEFT_SWEEP_SERVO_PIN, s180Config);
static I2CServo _rightSweepServo(servos, "rightsweep", RIGHT_SWEEP_SERVO_PIN, s180Config);
static I2CServo _ballReturnServo(servos, "balldoor", BALL_RETURN_SERVO_PIN, s180Config);

// assign globals.
BowlingServo& RawServos::scissor    = _scissorServo;
BowlingServo& RawServos::slider     = _sliderServo;
BowlingServo& RawServos::leftRaise  = _leftRaiseServo;
BowlingServo& RawServos::rightRaise = _rightRaiseServo;
BowlingServo& RawServos::leftSweep  = _leftSweepServo;
BowlingServo& RawServos::rightSweep = _rightSweepServo;
BowlingServo& RawServos::ballReturn = _ballReturnServo;   

void
RawServos::begin() 
{
	if (!servosInitialized) {
		servos.begin();
		// TODO: write some code to verify the oscillator frequency
		// can use the high-speed counter on the ESP-32, but the output of the PCA9685 is 5v, and the ESP32 is not 5v tolerant, so we skip.
		servos.setOscillatorFrequency(25000000);  
		servos.setPWMFreq(50);  // Analog servos run at ~50 Hz updates
		servosInitialized = true;
	}	
}   

void 
I2CServo::attach() {
	if (!isAttached) {
		_write(curPulseWidth > 0 ? curPulseWidth : config.minPulse); 
		isAttached = true;
	}
}

void 
I2CServo::detach() {
	isAttached = false;
	// fully off.
	servos.setPWM(pin, 0, 4096);
}

bool
I2CServo::attached() {
	return isAttached;
}		

void 
I2CServo::_write(int angle) {
	curPulseWidth = angle;
	servos.setPWM(pin, 0, curPulseWidth);
}	

void 
I2CServo::begin() {
	// nothing to do.
}

#endif // !SERVO_MUX_ADDR
