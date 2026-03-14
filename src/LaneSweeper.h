#ifndef _H_LaneSweeper_
#define _H_LaneSweeper_

#include "BowlingServo.h"   

class LaneSweeper {
    BowlingServo &leftServo;
    BowlingServo &rightServo;   
public:
    LaneSweeper(BowlingServo &leftServo, BowlingServo &rightServo) : leftServo(leftServo), rightServo(rightServo) {}

    void begin();
    void loop();
};

#endif // _H_LaneSweeper_

#if 0
// Sweep positions (start at guard so attach doesn't jump to 90)
int sweepCurL = SWEEP_GUARD_ANGLE;
int sweepCurR = 180 - SWEEP_GUARD_ANGLE;

// Sweep tween state (smooth animation like Everything script)
int sweepStartL = SWEEP_GUARD_ANGLE, sweepStartR = 180 - SWEEP_GUARD_ANGLE;
int sweepTargetL = SWEEP_GUARD_ANGLE, sweepTargetR = 180 - SWEEP_GUARD_ANGLE;
unsigned long sweepStartMs = 0;
unsigned long sweepDurationMs = SWEEP_TWEEN_MS;
bool sweepAnimating = false;

// Raise positions (initialized from config)
int raiseLeftPos = RAISE_DROP_ANGLE;
int raiseRightPos = 180 - RAISE_DROP_ANGLE;

// Sweep Clear state machine (shared by sweep sequence + pin drop pre/post clear)
enum SweepClearPhase {
  SCLEAR_IDLE = 0,
  SCLEAR_RAISE_UP,
  SCLEAR_RAISE_WAIT,
  SCLEAR_SWEEP_BACK,
  SCLEAR_SWEEP_WAIT,
  SCLEAR_SWEEP_GUARD,
  SCLEAR_SWEEP_GUARD_WAIT,
  SCLEAR_DONE
};
SweepClearPhase sweepClearPhase = SCLEAR_IDLE;
bool sweepClearActive = false;
unsigned long sweepClearPhaseMs = 0;

void startSweepTo(int leftDeg, int rightDeg, unsigned long durMs = SWEEP_TWEEN_MS) {
  ensureSweepAttached();
  leftDeg = constrain(leftDeg, 0, 180);
  rightDeg = constrain(rightDeg, 0, 180);
  sweepStartL = sweepCurL;
  sweepStartR = sweepCurR;
  sweepTargetL = leftDeg;
  sweepTargetR = rightDeg;
  sweepStartMs = millis();
  sweepDurationMs = (durMs == 0) ? 1UL : durMs;
  sweepAnimating = !((sweepStartL == sweepTargetL) && (sweepStartR == sweepTargetR));
  if (!sweepAnimating) {
    LeftSweepServo.write(sweepTargetL);
    RightSweepServo.write(sweepTargetR);
    sweepCurL = sweepTargetL;
    sweepCurR = sweepTargetR;
  }
}

void updateSweepTween() {
  if (!sweepAnimating) return;
  unsigned long now = millis();
  unsigned long elapsed = now - sweepStartMs;
  if (elapsed >= sweepDurationMs) {
    sweepCurL = sweepTargetL;
    sweepCurR = sweepTargetR;
    LeftSweepServo.write(sweepCurL);
    RightSweepServo.write(sweepCurR);
    sweepAnimating = false;
    return;
  }
  float t = (float)elapsed / (float)sweepDurationMs;
  int newL = sweepStartL + (int)((sweepTargetL - sweepStartL) * t + 0.5f);
  int newR = sweepStartR + (int)((sweepTargetR - sweepStartR) * t + 0.5f);
  if (newL != sweepCurL) {
    sweepCurL = newL;
    LeftSweepServo.write(sweepCurL);
  }
  if (newR != sweepCurR) {
    sweepCurR = newR;
    RightSweepServo.write(sweepCurR);
  }
}

#endif // 0