#include <Arduino.h>
#include "PinTurret.h"
#include "Sensor.h"

#include "general_config.h"

const int PinTurret::PinPositions[11] = {
    PIN_POS_0, PIN_POS_1, PIN_POS_2, PIN_POS_3, PIN_POS_4,
    PIN_POS_5, PIN_POS_6, PIN_POS_7, PIN_POS_8, PIN_POS_9, PIN_POS_10
};

PinTurret::PinTurret(AccelStepper &_stepper, Sensor &_hallSensor, int _enablePin) : 
    Loopable("PinTurret", 200),
    stepper(_stepper), hallSensor(_hallSensor), enablePin(_enablePin)
{
}

void 
PinTurret::begin() 
{
    if (enablePin != -1)
    {
        stepper.setEnablePin(enablePin);
        stepper.setPinsInverted(false, false, true); // Enable pin is active LOW
        stepper.enableOutputs();
    }
    moving = false;
    targetPos = 0;
    homingPhase = HOME_IDLE;
    homing = false;

    loadPhase = TLOAD_IDLE;
    loadActive = false;
    loading = false;
    loadedCount = 0;
    nowCatching = 1;
    pinArmed = true;

    // Initialize stepper (but don't move)
    stepper.setMaxSpeed(TURRET_NORMAL_MAXSPEED);
    stepper.setAcceleration(TURRET_NORMAL_ACCEL);
}

void PinTurret::loop()
{
    homingFSM();
    loadFSM();  
}

void PinTurret::enableOutputs()
{
    if (enablePin != -1)
    {
        stepper.enableOutputs();
    }
}

void PinTurret::goTo(long pos)
{
    enableOutputs();
    if (targetPos != pos)
    {
        targetPos = pos;
        stepper.moveTo(targetPos);
        moving = true;
    }
}

long PinTurret::goToSlot(int slot)
{
    if (slot < 1) slot = 1;
    if (slot > 10) slot = 10;
    auto target = PinPositions[slot];
    goTo(target);
    return target;
}

void PinTurret::moveRelative(long steps)
{
    long newPos = stepper.currentPosition() + steps;
    goTo(newPos);
}

void PinTurret::startHoming()
{
    Serial.println(F(">> Starting homing sequence..."));
    homing = true;
    homingPhase = HOME_PREP_MOVE_TO_SLOT1;
    stepper.setAcceleration(3000);
    stepper.setMaxSpeed(500);
    goTo(PinPositions[1]);
}

void PinTurret::homingFSM()
{
    if (!homing)
        return;

    auto hallState = hallSensor.read();

    switch (homingPhase) {
    case HOME_PREP_MOVE_TO_SLOT1:
        if (!hallState) {
            // Hall sensor triggered during prep move - stop and back off
            stepper.stop();
            stepper.setCurrentPosition(stepper.currentPosition());
            moving = false;
            Serial.println(F(">> Magnet found during prep! Backing off..."));
            homingPhase = HOME_BACKOFF;
            goTo(stepper.currentPosition() - 150);
        } else if (stepper.distanceToGo() == 0) {
            Serial.println(F(">> Advancing to find magnet..."));
            homingPhase = HOME_ADVANCE_TO_SWITCH;
        }
        break;

    case HOME_ADVANCE_TO_SWITCH:
        if (hallState == HIGH) {
            if (stepper.distanceToGo() == 0) {
                goTo(stepper.currentPosition() + 10);
            }
        } else {
            Serial.println(F(">> Magnet found! Backing off..."));
            homingPhase = HOME_BACKOFF;
            goTo(stepper.currentPosition() - 150);
        }
        break;

    case HOME_BACKOFF:
        if (stepper.distanceToGo() == 0) {
            Serial.println(F(">> Creeping to find precise position..."));
            stepper.setMaxSpeed(100);
            homingPhase = HOME_CREEP_TO_SWITCH;
        }
        break;

    case HOME_CREEP_TO_SWITCH:
        if (hallState == HIGH) {
            if (stepper.distanceToGo() == 0) {
                goTo(stepper.currentPosition() + 2);
            }
        }
        else
        {
            Serial.println(F(">> Precise position found!"));
            stepper.setCurrentPosition(TURRET_HOME_ADJUSTER);
            stepper.setMaxSpeed(500);
            stepper.setAcceleration(3000);
            goTo(PinPositions[1]);
            homingPhase = HOME_SETZERO_AND_MOVE_SLOT1;
        }
        break;

    case HOME_SETZERO_AND_MOVE_SLOT1:
        if (stepper.distanceToGo() == 0)
        {
            homingPhase = HOME_DONE;
        }
        break;

    case HOME_DONE:
        homing = false;
        homingPhase = HOME_IDLE;
        stepper.setMaxSpeed(TURRET_NORMAL_MAXSPEED);
        stepper.setAcceleration(TURRET_NORMAL_ACCEL);
        Serial.println(F(">> HOMING COMPLETE"));
        Serial.print(F("   Position: "));
        Serial.println(stepper.currentPosition());
        break;

    default:
        break;
    }
}

void PinTurret::loadFSM() 
{
#if 0
  if (!loading) return;

  unsigned long now = millis();

  if (loadPhase >= TLOAD_WAIT_CATCH && loadPhase <= TLOAD_WAIT_TENTH) {
    // Detect pin arrival
    if (pinArmed && hallSensor.read() == LOW) {
      queuedPins++;
      pinArmed = false;
    }
  }

  switch (loadPhase) {

    case TLOAD_HOMING:
      if (!homing) {
        Serial.print(F("   Homing complete. Moving to slot "));
        Serial.print(nowCatching);
        Serial.println(F("..."));
        queuedPins = 0;
        stepper.setMaxSpeed(TURRET_NORMAL_MAXSPEED);
        stepper.setAcceleration(TURRET_NORMAL_ACCEL);
        goTo(PinPositions[nowCatching]);
        loadPhase = TLOAD_MOVE_TO_SLOT1;
      }
      break;

    case TLOAD_MOVE_TO_SLOT1:
      if (!moving) {
        Serial.print(F("   At slot "));
        Serial.print(nowCatching);
        Serial.println(F(". Starting pin loading..."));
        pinArmed = true;  // Always arm - if pin already blocking, detect immediately
        // Start conveyor
        conveyor.On();
        Serial.println(F("   Conveyor ON - Feed pins into turret"));
        if (loadedCount >= 9) {
          // Already have 9 pins, just need the 10th
          Serial.println(F("   9 pins already loaded. Waiting for 10th pin..."));
          queuedPins = 0;
          loadPhase = TLOAD_WAIT_TENTH;
        } else {
          Serial.print(F("   Waiting for pin at slot "));
          Serial.println(nowCatching);
          loadPhase = TLOAD_WAIT_CATCH;
        }
      }
      break;

    case TLOAD_WAIT_CATCH:
      if (queuedPins > 0) {
        queuedPins--;
        loadedCount++;
        pinsLoaded = loadedCount;
        Serial.print(F("   Pin caught! ("));
        Serial.print(loadedCount);
        Serial.println(F("/9)"));

        if (loadedCount < 9) {
          phaseStart = now;
          loadPhase = TLOAD_CATCH_DELAY;
        } else {
          phaseStart = now;
          loadPhase = TLOAD_NINTH_SETTLE;
        }
      }
      break;

    case TLOAD_CATCH_DELAY:
      if (now - phaseStart >= CATCH_DELAY_MS) {
        nowCatching++;
        Serial.print(F("   Advancing to slot "));
        Serial.println(nowCatching);
        stepper.setMaxSpeed(TURRET_NORMAL_MAXSPEED);
        stepper.setAcceleration(TURRET_NORMAL_ACCEL);
        goTo(PinPositions[nowCatching]);
        loadPhase = TLOAD_ADVANCING;
      }
      break;

    case TLOAD_ADVANCING:
      if (!moving) {
        Serial.print(F("   Waiting for pin at slot "));
        Serial.println(nowCatching);
        loadPhase = TLOAD_WAIT_CATCH;
      }
      break;

    case TLOAD_NINTH_SETTLE:
      if (now - phaseStart >= NINTH_SETTLE_MS) {
        Serial.println(F("   9 pins loaded. Waiting for 10th pin..."));
        queuedPins = 0;
        pinArmed = true;  // Re-arm: if pin already blocking sensor, detect immediately
        loadPhase = TLOAD_WAIT_TENTH;
      }
      break;

    case TLOAD_WAIT_TENTH:
      if (queuedPins > 0) {
        queuedPins--;
        Serial.println(F("   10th pin detected! Preparing deck for release..."));
        // Ensure sliding deck is at home/catch so pins fall in properly
        slider.moveHome();
        
        ensureSliderAttached();
        SlideServo.write(SLIDER_HOME_ANGLE);
        sliderAngle = SLIDER_HOME_ANGLE;
        // Ensure scissor is in grab position to hold pins on deck
        ensureScissorAttached();
        ScissorsServo.write(SCISSOR_GRAB_ANGLE);
        scissorAngle = SCISSOR_GRAB_ANGLE;
        Serial.println(F("   Sliding deck home, scissor grab. Moving to release..."));
        long releasePos = PinPositions[10] + TURRET_PIN10_RELEASE_OFFSET;
        stepper.setMaxSpeed(TURRET_SPRING_MAXSPEED);
        stepper.setAcceleration(TURRET_SPRING_ACCEL);
        turretGoTo(releasePos);
        turretLoadPhase = TLOAD_MOVE_RELEASE;
      }
      break;

    case TLOAD_MOVE_RELEASE:
      if (!turretMoving) {
        Serial.println(F("   At release position - dwelling..."));
        tlPhaseStartMs = now;
        turretLoadPhase = TLOAD_RELEASE_DWELL;
      }
      break;

    case TLOAD_RELEASE_DWELL:
      if (now - tlPhaseStartMs >= RELEASE_DWELL_MS) {
        turretPinsLoaded = 0;  // Pins released to deck
        Serial.println(F("   Release complete. Re-homing turret..."));
        conveyor.off();
        stepper.setMaxSpeed(TURRET_NORMAL_MAXSPEED);
        stepper.setAcceleration(TURRET_NORMAL_ACCEL);
        startTurretHome();
        turretLoadPhase = TLOAD_POST_HOMING;
      }
      break;

    case TLOAD_POST_HOMING:
      if (!homingActive) {
        turretLoadPhase = TLOAD_DONE;
      }
      break;

    case TLOAD_DONE:
      turretLoadActive = false;
      turretLoadPhase = TLOAD_IDLE;
      Serial.println(F(">> Turret load sequence COMPLETE"));
      Serial.println(F("   10 pins loaded and released to deck"));
      Serial.println(F(""));
      break;

    default:
      break;
  }
#endif
}
