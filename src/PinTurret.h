#ifndef _H_PinTurret_
#define _H_PinTurret_

#include "Loopable.h"
#include <AccelStepper.h>
#include <Sensor.h>

// =====================================================
// TURRET STATE
// =====================================================

class PinTurret : public Loopable {
public:
  // Homing state machine
    enum HomingPhase {
        HOME_IDLE = 0,
        HOME_PREP_MOVE_TO_SLOT1,
        HOME_ADVANCE_TO_SWITCH,
        HOME_BACKOFF,
        HOME_CREEP_TO_SWITCH,
        HOME_SETZERO_AND_MOVE_SLOT1,
        HOME_DONE
    };

    // Turret Load state machine
    enum LoadPhase {
        TLOAD_IDLE = 0,
        TLOAD_HOMING,
        TLOAD_MOVE_TO_SLOT1,
        TLOAD_WAIT_CATCH,
        TLOAD_CATCH_DELAY,
        TLOAD_ADVANCING,
        TLOAD_NINTH_SETTLE,
        TLOAD_WAIT_TENTH,
        TLOAD_MOVE_RELEASE,
        TLOAD_RELEASE_DWELL,
        TLOAD_POST_HOMING,
        TLOAD_DONE
    };

    LoadPhase loadPhase = TLOAD_IDLE;
    bool loadActive = false;
    int loadedCount = 0;
    int nowCatching = 1;

    // persisent pin count (survives sequence stop/restart)
    int pinsLoaded = 0;

public:
    PinTurret(AccelStepper &_stepper, Sensor &_hallSensor, int _enablePin = -1);
    void begin();
    void loop();

private:
    AccelStepper &stepper;
    Sensor &hallSensor;
    int enablePin;

    static const int PinPositions[11];

    bool moving;
    long targetPos;
    HomingPhase homingPhase;
    bool homing;
    bool loading;

    int queuedPins;
    bool pinArmed;
    long phaseStart;

public:
    void goTo(long pos);
    long goToSlot(int slot);
    void moveRelative(long steps);
    void startHoming();
    void enableOutputs();
    void disableOutputs();

    int getCurrentPosition() const { return stepper.currentPosition(); }    
    int getTargetPosition() const { return targetPos; } 
    bool isMoving() const { return moving; }
    bool isHoming() const { return homing; }

    // TODO: clamp slot to 1..10 
    long getPosition(int slot) const { return PinPositions[slot]; }

private:
    void homingFSM();
    void loadFSM();
};

#endif // _H_PinTurret_