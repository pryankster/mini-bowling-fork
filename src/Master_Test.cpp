// =====================================================
// MASTER TEST SCRIPT v1.2.2 - Pinsetter Component Tester
// Consolidated test script for all pinsetter components
//
// Type 'help' for main menu, 'back' to return from sub-menus
// All inputs (sensors) are continuously monitored
// =====================================================

#include <Adafruit_NeoPixel.h>
#include <AccelStepper.h>

// #include "general_config.h"

#include "Sensor.h"
#include "BowlingServo.h"
#include "ServoComponents.h"
#include "Conveyor.h"
#include "LaneSweeper.h"
#include "PinTurret.h"
#include "BowlingServo.h"
#include "Menu.h"
#include "PinRack.h" 
#include "Cli.h"
#include "LoopTimer.h"
#include "Lighting.h"
#include "LEDAnimation.h"

// TODO: Move me somewhere else - this is needed by multiple files
#ifndef STEP_ENABLE_PIN
#define STEP_ENABLE_PIN -1
#endif

Cli cli;

// =====================================================
// OBJECTS
// build up objects for Lane control.  Start with sensors, and servos, then build up to higher-level abstractions that use them.
// =====================================================

// sensors
Sensor hallSensor("Hall Sensor");
FlapDetectSensor irSensor("IR Sensor"); 
DebounceSensor ballTrigSensor("Ball Trigger");
DebounceSensor ballSpeedSensor("Ball Speed"); // 50ms debounce for ball speed sensor to filter out noise

// lane sweep servos - they must always move together, so we encapsulate them in a helper class.
SweepServos sweeper(RawServos::leftSweep, RawServos::rightSweep);

// ball door state tracking (since we don't have a sensor for it, we track based on commands sent to the servo)
BallDoor ballDoor( RawServos::ballReturn);

// conveyor and pinwheel 
Conveyor conveyor ( MOTOR_RELAY_PIN, CONVEYOR_ACTIVE_HIGH );

// turret stepper motor
AccelStepper stepper( AccelStepper::DRIVER, STEP_PIN, DIR_PIN );

// pin turret
PinTurret pinTurret ( stepper, hallSensor, STEP_ENABLE_PIN );

// main driver for pin raising/lowering and sweeping - we encapsulate the related components in a helper class.
RaiseServos raiseServos(RawServos::leftRaise, RawServos::rightRaise);
RackScissors scissors( RawServos::scissor );
RackSlider slider( RawServos::slider );

// PinRack pinRack( raiseServos, sweeper, conveyor, ballDoor, pinTurret );

FrameLEDS frameLEDs;

LEDAnimationManager::StripSelect laneStripSelect = LEDAnimationManager::STRIP_BOTH;
LEDAnimationManager::StripSelect deckStripSelect = LEDAnimationManager::STRIP_BOTH;

LEDAnimationManager& lightingManager = LEDAnimationManager::instance; // define the singleton instance

// =====================================================
// HELPER FUNCTIONS
// =====================================================

struct LEDColor { 
  const char *name; 
  uint32_t color; 
};

constexpr static LEDColor LEDColors[] = {
  {"WHITE", LEDStrip::C_WHITE() },
  {"RED", LEDStrip::C_RED() },
  {"GREEN", LEDStrip::C_GREEN() },
  {"BLUE", LEDStrip::C_BLUE() },
  {"YELLOW", LEDStrip::C_YELLOW() },
  {"PURPLE", LEDStrip::C_PURPLE() },
  {"ORANGE", LEDStrip::C_ORANGE() },
  {"BLACK", LEDStrip::C_OFF() },
  {nullptr, 0 }
};

const LEDColor *matchColor(const char *cmd)
{
  for (int i=0; LEDColors[i].name != nullptr; i++) {
    if (strncasecmp(cmd, LEDColors[i].name, strlen(cmd))==0) {
      return &(LEDColors[i]);
    }
  }
  return nullptr; // invalid color
} 

struct SpeedResult
{
    static constexpr double MPS_TO_MPH = 2.2369362920544;
    static constexpr double MPS_TO_KMPH = 3.6;
    static constexpr double SENSOR_DISTANCE_METERS = BALL_SENSOR_DISTANCE_CM / 100.0;
    static constexpr double MICROSECONDS_TO_SECONDS = 1e-6;

    double meters_per_second;
  public:
    double metersPerSecond() const { return meters_per_second; };
    double milesPerHour() const { return meters_per_second * MPS_TO_MPH; }
    double kmPerHour() const { return meters_per_second * MPS_TO_KMPH; }  

    SpeedResult(unsigned long delta_us) {
        double delta_seconds = delta_us * MICROSECONDS_TO_SECONDS;
        meters_per_second = SENSOR_DISTANCE_METERS / delta_seconds;
    }
};

static void showPairServoAngle(Stream &out, ServoPair *servo, const char* positionName = nullptr) 
{
  bool animating = sweeper.animating();
  bool attached = sweeper.attached();

  out.print(F(">>  "));
  out.print(servo->getName());
  if (positionName != nullptr) {
    out.print(F(" ("));
    out.print(positionName);
    out.print(F(")"));
  }

  out.print(F(": Current: L="));
  out.print(servo->getAngle());
  if (animating) {
    out.print(F(" (moving -> "));
    out.print(servo->getTarget());
    out.print(F(")"));
  } else if (!servo->attached()) {
    out.print(F(" (disengaged)"));
  }
  out.print(F(", R="));
  out.print(servo->getAngle(true));
  if (animating) {
    out.print(F(" (moving -> "));
    out.print(servo->getTarget(true));
  } else if (!servo->attached()) {
    out.print(F(" (disengaged)"));
  } 
  out.println();
}

static void showServoAngle(Stream &out, BowlingServo *servo, const char* positionName = nullptr) 
{
  bool animating = sweeper.animating();
  bool attached = sweeper.attached();

  out.print(F(">>  "));
  out.print(servo->getName());
  out.print(F(" - "));
  out.print(positionName);

  out.print(F(": Current: "));
  out.print(servo->getAngle());
  if (animating) {
    out.print(F(" (moving -> "));
    out.print(servo->getTarget());
    out.print(F(")"));
  } else if (!servo->attached()) {
    out.print(F(" (disengaged)"));
  }
  out.println();
}

void ensureBallDoorAttached() {
  if (!RawServos::ballReturn.attached()) RawServos::ballReturn.attach();
}

void ensureScissorAttached() {
  if (!RawServos::scissor.attached()) RawServos::scissor.attach();
}

void ensureSliderAttached() {
  if (!RawServos::slider.attached()) RawServos::slider.attach();
}

void ensureSweepAttached() {
  if (!RawServos::leftSweep.attached() || !RawServos::rightSweep.attached()) {
      sweeper.attach(); // attach the pair, which will attach both servos
      sweeper.guard();
  }
}

void ensureRaiseAttached() {
  raiseServos.attach(); // attach the pair, which will attach both servos
}

#define STRINGIFY_IMPL(s) #s
#define S(s) STRINGIFY_IMPL(s)

// =====================================================
// MAIN MENU
// =====================================================

#if 0

// Pin Drop state machine (uses sweep clear for pre/post clear)
enum PinDropPhase {
  PDROP_IDLE = 0,
  PDROP_PRECLEAR_WAIT,
  PDROP_SCISSOR_OPEN,
  PDROP_RAISE_DOWN,
  PDROP_SLIDER_RELEASE,
  PDROP_RAISE_UP,
  PDROP_SLIDER_HOME,
  PDROP_POSTCLEAR_WAIT,
  PDROP_DONE
};
PinDropPhase pinDropPhase = PDROP_IDLE;
bool pinDropActive = false;
bool pinDropPostClear = false;
unsigned long pinDropPhaseStartMs = 0;

// Sequence menu prompt state (interactive y/n questions)
enum SequencePrompt {
  SEQPROMPT_NONE = 0,
  SEQPROMPT_PD_PRECLEAR,
  SEQPROMPT_PD_POSTCLEAR,
  SEQPROMPT_TL_CONFIRM,
  SEQPROMPT_TL_RESUME
};
SequencePrompt seqPrompt = SEQPROMPT_NONE;
bool pinDropPreClear = false;

// Turret Load state machine
enum TurretLoadPhase {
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
TurretLoadPhase turretLoadPhase = TLOAD_IDLE;
bool turretLoadActive = false;
int tlLoadedCount = 0;
int tlNowCatching = 1;

// Persistent turret pin count (survives sequence stop/restart)
int turretPinsLoaded = 0;
unsigned long tlPhaseStartMs = 0;

int tlQueuedPins = 0;
#endif
enum LEDTarget { LED_NONE, LED_DECK, LED_LANE };
LEDTarget ledAnimTarget = LED_NONE;
const LEDColor *currentDeckColor = matchColor("WHITE");
const LEDColor *currentLaneColor = matchColor("WHITE");

// forward declare input monitoring callbacks
void onHallChange(Sensor& sensor, int state);
void onIRChange(Sensor& sensor, int state);
void onBallTriggerChange(Sensor& sensor, int state);
void onBallSpeedChange(Sensor& sensor, int state);

// =====================================================
// SETUP
// =====================================================

// forward declare menus 
extern const Menu mainMenu;
extern const Menu sensorMenu;
extern const Menu conveyorMenu;
extern const Menu sweepMenu;
extern const Menu scissorMenu;
extern const Menu sliderMenu;
extern const Menu raiseMenu;
extern const Menu ballDoorMenu;
extern const Menu turretMenu;
extern const Menu frameLEDMenu;
extern const Menu laneLEDMenu;
extern const Menu deckLEDMenu;  
extern const Menu raiseMenu;

static void handleStopAllSequencesCommand(Stream &out, const MenuItem *const item, int argc, const char **argv);

constexpr MenuItem anyMenuItems[] = {
  MenuItem("back","b", "Return to main menu", mainMenu ),
  MenuItem(nullptr,"q", nullptr, mainMenu ),
  MenuItem("help","h", "Help", Menu::handleHelpCommand ),
  MenuItem(nullptr,"?", nullptr, Menu::handleHelpCommand ),
  MenuItem("stop","x", "Stop all sequences", handleStopAllSequencesCommand ),
  Menu::EOL
};

void setup() {
  Serial.begin(SCOREMORE_BAUD);
  delay(1000);

  Serial.println();
  Serial.println(F("========================================"));
  Serial.println(F("   MASTER TEST SCRIPT " MASTER_TEST_VERSION ));
  Serial.println(F("   Pinsetter Component Tester"));
  Serial.println(F("========================================"));
  Serial.println();
  Serial.println(F("All components start OFF/neutral."));
  Serial.println(F("Sensors are continuously monitored."));
  Serial.println();

  // initialize hardware components
  conveyor.begin();

  frameLEDs.begin(FRAME_LED1_PIN, FRAME_LED2_PIN);

  // Initialize inputs
  hallSensor.begin(HALL_EFFECT_PIN, INPUT_PULLUP);
  irSensor.begin(IR_SENSOR_PIN, INPUT);
  ballTrigSensor.begin( BALL_SENSOR_PIN, INPUT_PULLUP);
  ballSpeedSensor.begin( BALL_SPEED_PIN, INPUT_PULLUP);

  hallSensor.onChange(onHallChange);  // Update sensor enabled state
  irSensor.onChange(onIRChange);
  ballTrigSensor.onChange(onBallTriggerChange);
  ballSpeedSensor.onChange(onBallSpeedChange);

  pinTurret.begin();

  lightingManager.begin();

  lightingManager.setDeckBrightness(DECK_LED_BRIGHTNESS);
  lightingManager.setLaneBrightness(LED_BRIGHTNESS_NORMAL);

  // currentDeckColor = matchColor("WHITE");
  // currentLaneColor = matchColor("WHITE");

  // NOTE: Servos are NOT attached at startup.
  // They will be attached lazily when first needed (menu entry or sequence).

  // this is needed for I2C servos to initialize the shared I2C bus and set the PWM frequency, but it doesn't actually attach any servos or move them to any position, so it's safe to call here at startup.
  RawServos::begin();

  Menu::setNextMenu(Serial, &mainMenu);
  Menu::setAnyMenuItems(anyMenuItems); // set common menu items for all menus (e.g., back/help)

  cli.setup("CMD> ");
}

// =====================================================
// MAIN LOOP
// =====================================================

LoopableProxy menuLoopProxy("MenuLoop", INT_MAX, [](){ Menu::loop(Serial); });
LoopableProxy stepperLoopProxy("Stepper", 0, [](){ stepper.run(); });

BowlingServo *directServoControl = nullptr;
void handleDirectServoControl(Stream &out, BowlingServo *servo);

void loop() {

  Loopable::loopAll();

  if (directServoControl != nullptr) {
    handleDirectServoControl(Serial, directServoControl);
  } else {
    Menu::handleInput(Serial, cli);
  }

#if 0
  updateSweepTween();

  if (homingActive) {
    runHomingFSM();
  }

  if (sweepClearActive) {
    runSweepClearFSM();
  }

  if (pinDropActive) {
    runPinDropFSM();
  }

  if (turretLoadActive) {
    runTurretLoadFSM();
  }

  // Check turret movement complete (suppress during automated sequences)
  if (turretMoving && stepper.distanceToGo() == 0) {
    turretMoving = false;
    if (!turretLoadActive) {
      Serial.println(F(">> Movement complete"));
    }
  }

  #endif
}

// =====================================================
// INPUT MONITORING
// =====================================================

void onHallChange(Sensor& sensor, int state) 
{
    Serial.println(F(""));
    Serial.print(F(">>> HALL EFFECT: "));
    if (state == LOW) {
        Serial.println(F("MAGNET DETECTED"));
    } else {
        Serial.println(F("MAGNET RELEASED"));
    }
}

void onIRChange(Sensor& sensor, int state)
{
    FlapDetectSensor& irSensor = (FlapDetectSensor&)sensor;  // Downcast to access flap count

    Serial.println(F(""));
    Serial.print(F(">>> IR SENSOR (Pin " S(IR_SENSOR_PIN) "): "));
    if (state == LOW) {
        Serial.println(F("BEAM BLOCKED (pin detected)"));
    } else {
        Serial.println(F("BEAM CLEAR"));
    }

    if (irSensor.getFlapCount() >= IR_FLAP_COUNT) {
        irSensor.setEnabled(false);  // Auto-disable on flap detection to prevent flooding
        Serial.println(F(""));
        Serial.println(F(">>> WARNING: IR sensor flapping detected!"));
        Serial.println(F(">>> IR monitoring auto-disabled."));
        Serial.println(F(">>> Use sensor menu to re-enable."));
    }
}

unsigned long ballTriggerNow = 0;

void onBallTriggerChange(Sensor& sensor, int state)
{
    if (state == LOW) {
        // Ball just detected, reset speed sensor debounce
        ballSpeedSensor.setEnabled(false);
        ballSpeedSensor.setEnabled(true);
        ballTriggerNow = micros();
    } 
  #if 0
    Serial.println(F(""));
    Serial.print(F(">>> BALL TRIGGER (" S(BALL_SENSOR_PIN) "): "));
    if (state == LOW) {
        Serial.println(F("BALL DETECTED"));
    } else {
        Serial.println(F("NO BALL"));
    }
  #endif
}

void onBallSpeedChange(Sensor& sensor, int state)
{
    unsigned long ballSpeed = micros();
    if (state == LOW && ballTriggerNow > 0) {
        ballSpeed = ballSpeed - ballTriggerNow;
        if (ballSpeed < BALL_SPEED_TIMEOUT_US) {
            SpeedResult speed(ballSpeed);
            Serial.println(F(""));
            Serial.print(F(">>> BALL SPEED: "));
            Serial.print(speed.metersPerSecond(), 3);
            Serial.print(F(" m/s ("));
            Serial.print(speed.milesPerHour(), 3);
            Serial.print(F(" mph / "));
            Serial.print(speed.kmPerHour(), 3);
            Serial.println(F(")"));
        } else {
            Serial.println(F(">>> BALL SPEED: UNKNOWN (trigger timeout)"));
        }
    }
#if 0
    Serial.println(F(""));
    Serial.print(F(">>> BALL SPEED (" S(BALL_SPEED_PIN) "): "));
    if (state == LOW) {
        Serial.println(F("BEAM BLOCKED"));
    } else {
        Serial.println(F("BEAM CLEAR"));
    }
#endif
}

// =====================================================
// COMMAND PROCESSING
// =====================================================

// TODO: fixme.
static void handleStopAllSequencesCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    out.println(F(""));
    out.println(F(">>> STOPPING ALL SEQUENCES"));
#if 0
  if (sweepClearActive) {
    sweepClearActive = false;
    sweepClearPhase = SCLEAR_IDLE;
    Serial.println(F(">> Sweep clear STOPPED"));
  }

  if (pinDropActive) {
    pinDropActive = false;
    pinDropPhase = PDROP_IDLE;
    Serial.println(F(">> Pin drop sequence STOPPED"));
  }

  if (turretLoadActive) {
    turretLoadActive = false;
    turretLoadPhase = TLOAD_IDLE;
    conveyor.off();
    Serial.print(F(">> Turret load sequence STOPPED ("));
    Serial.print(turretPinsLoaded);
    Serial.println(F(" pins in turret)"));
  }

  if (homingActive) {
    homingActive = false;
    homingPhase = HOME_IDLE;
    Serial.println(F(">> Homing STOPPED"));
  }

  stepper.stop();
  stepper.setCurrentPosition(stepper.currentPosition());
  turretMoving = false;
  seqPrompt = SEQPROMPT_NONE;
  Serial.println(F(""));
#endif
}

// =====================================================
// MAIN MENU
// =====================================================

void printSensorStatus(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
  out.println(F(""));
  out.println(F("======== SENSOR STATUS ========"));
  out.print(F("Hall Effect (pin " S(HALL_EFFECT_PIN) "):     "));
  if (hallSensor.read() == LOW) {
    out.println(F("LOW (magnet detected)"));
  } else {
    out.println(F("HIGH (no magnet)"));
  }
  out.print(F("IR Sensor (pin " S(IR_SENSOR_PIN) "):       "));
  if (irSensor.read() == LOW) {
    out.println(F("LOW (beam blocked)"));
  } else {
    out.println(F("HIGH (beam clear)"));
  }
  out.print(F("Ball Trigger (pin " S(BALL_SENSOR_PIN) "):    "));
  if (ballTrigSensor.read() == LOW) {
    out.println(F("LOW (ball detected)"));
  } else {
    out.println(F("HIGH (no ball)"));
  }
  out.print(F("Ball Speed (pin " S(BALL_SPEED_PIN) "):      "));
  if (ballSpeedSensor.read() == LOW) {
    out.println(F("LOW (beam blocked)"));
  } else {
    out.println(F("HIGH (beam clear)"));
  }
  out.println(F("==============================="));
  out.println(F(""));
}

static void directUsage(Stream &out) 
{
    out.println(F(">> ERROR: Servo name required. Valid options: raise (both), sweep (both), scissor, slider, ballreturn, leftraise, rightraise, leftsweep, rightsweep"));
}

// usage: servo <name> 
// once in direct servo control, loops for single character commands: w to increase angle, s to decrease, a to attach, d to detach, q to quit back to main menu.  Prints current angle after each command.
void handleDirectServoCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{
    String servoName;   
    if (argc < 2) {
        directUsage(out);
        return;
    } 
    bool warn = false;
    if (strcasecmp(argv[1], "scissor") == 0) {
        directServoControl = &RawServos::scissor;
    } else if (strcasecmp(argv[1], "slider") == 0) {
        directServoControl = &RawServos::slider;
    } else if (strcasecmp(argv[1], "leftraise") == 0) {
        directServoControl = &RawServos::leftRaise;
    } else if (strcasecmp(argv[1], "rightraise") == 0) {
        directServoControl = &RawServos::rightRaise;
    } else if (strcasecmp(argv[1], "leftsweep") == 0) {
        directServoControl = &RawServos::leftSweep;
    } else if (strcasecmp(argv[1], "rightSweeep") == 0) {
        directServoControl = &RawServos::rightSweep;
    } else if (strcasecmp(argv[1], "ballreturn") == 0) {
        directServoControl = &RawServos::ballReturn;
    } else if (strcasecmp(argv[1], "raise") == 0) {
        directServoControl = &raiseServos;
    } else if (strcasecmp(argv[1], "sweep") == 0) {
        directServoControl = &sweeper;
    } else {
        directUsage(out);
        return;
    }         
    out.println(F(">> Entering DIRECT SERVO CONTROL mode"));
    out.println(F(">> Usage: <servo> <angle> (e.g., 'sv leftraise 90')"));
    out.println(F(">> Once in direct control, use commands:"));
    out.println(F("   w - increase angle by 5 degrees"));
    out.println(F("   s - decrease angle by 5 degrees"));
    out.println(F("   a - attach servo"));
    out.println(F("   d - detach servo"));
    out.println(F("   q - quit back to main menu"));  
    out.println();
    if (warn)
      out.println(F(">> Note: For sweep and raise servos, controlling them individually may cause mechanical issues since they are designed to move together. Use with caution!"));
    out.println();
    out.println(F(">> Servo is currently detached for safety. Use 'a' to attach and begin control."));

    directServoControl->attach(); // attach for direct control
}

void handleDirectServoControl(Stream &out, BowlingServo *servo)
{
    static int incr = 1; // degrees to change per command, adjustable with number keys
    auto angle = servo->getAngle();
    if (out.available()) {
        char c = tolower(out.read());
        switch(c) {
            case 'q': 
            case 'x': 
            case 'b': 
                out.println(F("\n>> Exiting direct servo control"));
                servo->detach(); // detach for safety when exiting direct control
                directServoControl = nullptr;
                return;
            case 'a': 
                servo->attach();
                out.println(F("\n>> Servo attached"));
                break;
            case 'd': 
                servo->detach();
                out.println(F("\n>> Servo detached"));
                break;
            case 'w': 
                angle = servo->getAngle() + incr;
                break;
            case 's': 
                angle = servo->getAngle() - incr;
                break;
            default:
                if (c >= '1' && c <= '9') {
                    incr = (c - '0'); // change increment based on number key
                    out.print(F("\n>> Increment set to "));
                    out.print(incr);
                    out.println(F(" degrees"));
                }
                break;
        }
        if (angle != servo->getAngle()) {
            angle = constrain(angle, 0, 180);
            servo->write(angle);
            out.print(F("\r>> "));
            out.print(servo->getName());
            out.print(F(": angle: "));
            out.println(angle);
            out.print(F(" (incr: "));
            out.print(incr);
            out.print(F(")  (w/s incr/decr servo, a/d to attach/detach, 1-9 change increment, q to quit)     ")); // extra spaces to clear any leftover text from previous
        }
    }
}

constexpr MenuItem mainMenuItems[] = {
  MenuItem("Enter component name to test:"),
  Menu::BLANK_LINE,
  MenuItem("conveyor", "co", "Conveyor relay (pin " S(MOTOR_RELAY_PIN) ")", conveyorMenu ),
  MenuItem("sweep","sw", "Sweep servos (pins " S(LEFT_SWEEP_PIN) ", "  S(RIGHT_SWEEP_PIN) ")", sweepMenu),
  MenuItem("balldoor","bd", "Ball return door (pin " S(BALL_RETURN_PIN) ")", ballDoorMenu),
  MenuItem("laneled","ll", "Lane LED strips (pins " S(LANE_PIN_L) ", " S(LANE_PIN_R) ")", laneLEDMenu),
  MenuItem("deckled","dl", "Deck LED strips (pins " S(DECK_PIN_L) ", " S(DECK_PIN_R) ")", deckLEDMenu),
  MenuItem("scissor","sc", "Scissor servo (pin " S(SCISSOR_PIN) ")", scissorMenu),
  MenuItem("slider","sl", "Sliding deck servo (pin " S(SLIDE_PIN) ")", sliderMenu),
  MenuItem("raise","ra", "Raise servos (pins " S(LEFT_RAISE_PIN) ", " S(RIGHT_RAISE_PIN) ")", raiseMenu),
  MenuItem("turret","tu", "Turret stepper (pins " S(STEP_PIN) ", " S(DIR_PIN) ")", turretMenu),
  MenuItem("frameled","fl", "Frame indicator LEDs (" S(FRAME_LED1_PIN) " ," S(FRAME_LED2_PIN) ")", frameLEDMenu),
  MenuItem("sensor","se", "Sensor monitoring settings", sensorMenu ),
  MenuItem("sequence","sq", "Run automated sequences"),
  MenuItem("servo","sv", "Direct servo control (attach/move/detach)", handleDirectServoCommand),
  Menu::BLANK_LINE,
  MenuItem("status","s", "Show all sensor states"),
  Menu::BLANK_LINE,
  MenuItem("Sensors monitored: Hall(" S(HALL_EFFECT_PIN) "), IR(" S(IR_SENSOR_PIN) "), BallTrig(" S(BALL_SENSOR_PIN) "), BallSpd(" S(BALL_SPEED_PIN) ")"),
  Menu::EOL
};

constexpr Menu mainMenu( "MAIN MENU", mainMenuItems );

// =====================================================
// SENSOR MENU
// =====================================================

void handleHallCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{
    bool enabled = hallSensor.isEnabled();
    enabled = !enabled;
    hallSensor.setEnabled(enabled);
    out.print(F(">> Hall effect monitoring: "));
    out.println(enabled ? "ENABLED" : "DISABLED");
}

void handleIrCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{
    bool enabled = irSensor.isEnabled();
    enabled = !enabled;
    irSensor.setEnabled(enabled);
    out.print(F(">> IR sensor monitoring: "));
    out.println(enabled ? "ENABLED" : "DISABLED");
} 

void handleBallCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{
    bool enabled = ballTrigSensor.isEnabled();
    enabled = !enabled;
    ballTrigSensor.setEnabled(enabled);
    out.print(F(">> Ball trigger monitoring: "));
    out.println(enabled ? "ENABLED" : "DISABLED");
} 

void handleSpeedCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{
    bool enabled = ballSpeedSensor.isEnabled();
    enabled = !enabled;
    ballSpeedSensor.setEnabled(enabled);
    out.print(F(">> Ball speed monitoring: "));
    out.println(enabled ? "ENABLED" : "DISABLED");
}

void handleAllOnCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{
    hallSensor.setEnabled(true);
    irSensor.setEnabled(true);    // resets flap count and re-enables IR monitoring if it was auto-disabled due to flapping
    ballTrigSensor.setEnabled(true);
    ballSpeedSensor.setEnabled(true); 
    out.println(F(">> All sensors ENABLED"));
}

void handleAllOffCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{
    hallSensor.setEnabled(false);
    irSensor.setEnabled(false);
    ballTrigSensor.setEnabled(false);
    ballSpeedSensor.setEnabled(false);
    out.println(F(">> All sensors DISABLED"));
}

constexpr MenuItem sensorMenuItems[] = {
  MenuItem("Toggle monitoring of individual sensors. Use 'status' to see pin states."),
  Menu::BLANK_LINE,
  MenuItem("hall", nullptr, "Toggle Hall effect monitoring", handleHallCommand),
  MenuItem("ir", nullptr, "Toggle IR sensor monitoring", handleIrCommand),
  MenuItem("ball", nullptr, "Toggle Ball trigger monitoring", handleBallCommand),
  MenuItem("speed", nullptr, "Toggle Ball speed monitoring", handleSpeedCommand ),
  Menu::BLANK_LINE,
  MenuItem("Bulk:"),
  MenuItem("allon", nullptr, "Enable all sensors", handleAllOnCommand),
  MenuItem("alloff", nullptr, "Disable all sensors", handleAllOffCommand),
  Menu::BLANK_LINE,
  MenuItem("status", "s", "Show enabled/disabled + pin states", printSensorStatus),
  Menu::EOL
};

constexpr Menu sensorMenu( "SENSOR SETTINGS", sensorMenuItems);

// =====================================================
// CONVEYOR MENU
// =====================================================

void handleConveyorOnCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
   conveyor.on();
   out.println(F(">> Conveyor ON"));
}

void handleConveyorOffCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{
  conveyor.off();
  out.println(F(">> Conveyor OFF"));
}

void handleConveyorStatusCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{
  out.print(F("Conveyor: "));
  out.println(conveyor.isOn() ? "ON" : "OFF");
}

constexpr MenuItem conveyorMenuItems[] = {
  MenuItem("on", "1", "Turn conveyor ON", handleConveyorOnCommand),
  MenuItem("off", "0", "Turn conveyor OFF", handleConveyorOffCommand),
  MenuItem("status", "s", "Show current status", handleConveyorStatusCommand ),
  Menu::EOL
};

constexpr Menu conveyorMenu( "CONVEYOR TEST (pin " S(MOTOR_RELAY_PIN) ")", conveyorMenuItems);

// =====================================================
// SWEEP MENU
// =====================================================

void handleSweepHomeCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{
  ensureSweepAttached();
  sweeper.back();
  showPairServoAngle(out, &sweeper, "HOME");
}

void handleSweepUpCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{ 
  ensureSweepAttached();
  sweeper.up();
  showPairServoAngle(out, &sweeper, "UP");
}

void handleSweepGuardCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{
  ensureSweepAttached();
  sweeper.guard();
  showPairServoAngle(out, &sweeper, "GUARD");
}

void handleSweepBackCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{
  ensureSweepAttached();
  sweeper.back();
  showPairServoAngle(out, &sweeper, "BACK");
}

void handleSweepAngleCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{ 
  if (argc != 2) {
    out.println(F(">> ERROR: Invalid command format. Usage: a [angle]"));
    return;
  }
  int angle = atoi(argv[1]);
  angle = constrain(angle, 0, 180);

  ensureSweepAttached();
  sweeper.write(angle);

  showPairServoAngle(out, &sweeper, "set");
}

void handleSweepDisengageCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{
  sweeper.detach();
  out.println(F(">> Sweep servos DISENGAGED"));
}

void handleSweepStatusCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{
    showPairServoAngle(out, &sweeper, nullptr);
}

constexpr MenuItem sweepMenuItems[] = {
    MenuItem("presets:"),
    MenuItem("home", "ho", "Home/Back position preset (L=" S(SWEEP_BACK_ANGLE) ", R=" S(180 - SWEEP_BACK_ANGLE) ")", handleSweepHomeCommand),
    MenuItem("up", "u", "Up position preset (L=" S(SWEEP_UP_ANGLE) ", R=" S(180 - SWEEP_UP_ANGLE) ")", handleSweepUpCommand),
    MenuItem("guard", "g", "Guard position preset (L=" S(SWEEP_GUARD_ANGLE) ", R=" S(180 - SWEEP_GUARD_ANGLE) ")", handleSweepGuardCommand),
    MenuItem("back", "b", "Back position preset (L=" S(SWEEP_BACK_ANGLE) ", R=" S(180 - SWEEP_BACK_ANGLE) ")", handleSweepBackCommand),
    Menu::BLANK_LINE,
    MenuItem("Custom angle (both servos move together):"),
    MenuItem("angle", "a", "Custom angle (e.g., a 50 -> (L=50, R=130))", handleSweepAngleCommand),
    Menu::BLANK_LINE,
    MenuItem("disengage", "de", "Detach servos", handleSweepDisengageCommand),
    MenuItem("status", "s", "Show current angles/status", handleSweepStatusCommand),
    Menu::EOL
};

constexpr Menu sweepMenu( "SWEEP TEST (pins " S(LEFT_SWEEP_SERVO) ", " S(RIGHT_SWEEP_SERVO) ")", sweepMenuItems );

// =====================================================
// BALL DOOR MENU
// =====================================================

void handleBallDoorHomeCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{
    ensureBallDoorAttached();
    ballDoor.close();
    showServoAngle(out, ballDoor.getServo(), "HOME");
}

void handleBallDoorOpenCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    ensureBallDoorAttached();
    ballDoor.open();
    showServoAngle(out, ballDoor.getServo(), "OPEN");
}

void handleBallDoorCloseCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    ensureBallDoorAttached();
    ballDoor.close();
    showServoAngle(out,ballDoor.getServo(), "CLOSE");
}

void handleBallDoorAngleCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    if (argc != 2) {
      out.println(F(">> ERROR: Invalid command format. Usage: a [angle]"));
      return;
    }
    int angle = atoi(argv[1]);
    angle = constrain(angle, 0, 180);
    // writes directly to servo (no tweening) since it's just a test menu
    ensureBallDoorAttached();
    RawServos::ballReturn.write(angle);
    showServoAngle(out,ballDoor.getServo());
}

void handleBallDoorDisengageCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    RawServos::ballReturn.detach();
    out.println(F(">> Ball door servo DISENGAGED"));
}

void handleBallDoorStatusCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    showServoAngle(out, ballDoor.getServo(), 
        ballDoor.getAngle() <= BALL_DOOR_CLOSED_ANGLE+10  ? "CLOSED" 
        : (ballDoor.getAngle() >= BALL_DOOR_OPEN_ANGLE-10 ? "OPEN" : nullptr) 
    );
}

// TODO: is there really any difference between "home" and "close" for the ball door? Maybe just one command is enough.
constexpr MenuItem ballDoorMenuItems[] = {
  MenuItem("home","ho", "Home/Closed position preset (angle " S(BALL_DOOR_CLOSED_ANGLE) " deg)", handleBallDoorCloseCommand),
  MenuItem("open","o", "Open position preset (angle " S(BALL_DOOR_OPEN_ANGLE) " deg)", handleBallDoorOpenCommand),
  MenuItem("close","c", "Closed position preset (angle " S(BALL_DOOR_CLOSED_ANGLE) " deg)", handleBallDoorCloseCommand),
  MenuItem("Custom angle:"),
  MenuItem("angle", "a", "Custom angle (e.g., a 45 -> angle 45 deg)", handleBallDoorAngleCommand),
  Menu::BLANK_LINE,
  MenuItem("disengage", "de", "Detach servo", handleBallDoorDisengageCommand),
  MenuItem("status", "s", "Show current angle/status", handleBallDoorStatusCommand),
  Menu::EOL
};

constexpr Menu ballDoorMenu( "BALL DOOR TEST (pin " S(BALL_RETURN_PIN) ")", ballDoorMenuItems );

// =====================================================
// LANE LED MENU
// =====================================================
void stripSelectUsage(Stream &out)
{
    out.println(F(">> ERROR: Invalid strip selection. Valid options: left, right, both"));
}

// Strip selection commands
void handleLaneStripSelectCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{
    if (argc != 2) {
      out.println(F(">> ERROR: Invalid command format. Usage: strip [left|right|both]"));
      return;
    }
    if (strncasecmp(argv[1],"left", strlen(argv[1]))==0) {
      laneStripSelect = LEDAnimationManager::STRIP_LEFT;
      out.println(F(">> Selected: LEFT strip only"));
    } else if (strncasecmp(argv[1],"right", strlen(argv[1]))==0) {
      laneStripSelect = LEDAnimationManager::STRIP_RIGHT;
      out.println(F(">> Selected: RIGHT strip only"));
    } else if (strncasecmp(argv[1],"both", strlen(argv[1]))==0) {
      laneStripSelect = LEDAnimationManager::STRIP_BOTH;
      out.println(F(">> Selected: BOTH strips"));
      return;
    } else {
      stripSelectUsage(out);
      return;
    }
}

void handleLaneOnCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    lightingManager.fillLaneColor(currentLaneColor->color, laneStripSelect);

    out.print(F(">> Lane LEDs ON ("));
    out.print(currentLaneColor->name);
    out.print(F(") ["));
    out.print(getStripSelectName(laneStripSelect));
    out.println(F("]"));
}

void handleLaneOffCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    lightingManager.setLaneAnim(nullptr, laneStripSelect); // stop any animation on the strip(s) before turning off
    lightingManager.fillLaneColor(LEDStrip::C_OFF(), laneStripSelect);
    out.print(F(">> Lane LEDs OFF ["));
    out.print(getStripSelectName(laneStripSelect));
    out.println(F("]"));
}

void colorUsage(Stream &out)
{
    out.println(F(">> ERROR: Invalid command format. Usage: color [colorname]"));
    out.println(F("Valid colors: "));
    for (int i=0; LEDColors[i].name != nullptr; i++) {
      out.print(F(" "));
      out.print(LEDColors[i].name);
    }
    out.println();
}

void HandleLaneColorCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
  if (argc != 2) {
    colorUsage(out);
    return;
  }
  auto c = matchColor(argv[1]);
  if (c == nullptr) {
    colorUsage(out);
    return;
  }
  currentLaneColor = c; 
  lightingManager.fillLaneColor(currentLaneColor->color, laneStripSelect);
}

WipeAnimation wipeAnim( LEDStrip::C_WHITE(), LEDStrip::C_OFF(), WIPE_FRAME_MS );
FlashAnimation flashAnim( LEDStrip::C_WHITE(), LEDStrip::C_OFF(), FLASH_COUNT, FLASH_ON_MS );
CometAnimation cometAnim( LEDStrip::C_WHITE(), COMET_LEN, COMET_FRAME_MS);
RainbowAnimation rainbowAnim(RAINBOW_FRAME_MS);

void HandleLaneWipeAnimCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
  wipeAnim.setColor(currentLaneColor->color);
  lightingManager.setLaneAnim( &wipeAnim, laneStripSelect );
  out.print(F(">> Wipe animation: "));
  out.println(currentLaneColor->name);
}

void HandleLaneStrikeAnimCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
  lightingManager.setLaneBrightness(LED_BRIGHTNESS_STRIKE, laneStripSelect);
  wipeAnim.setColor(LEDStrip::C_RED());
  lightingManager.setLaneAnim( &wipeAnim, laneStripSelect );
  out.println(F(">> Strike animation"));
  // TODO: strike animation should chain to a flash animation.
}

void HandleLaneFlashAnimCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    lightingManager.setLaneBrightness(LED_BRIGHTNESS_STRIKE, laneStripSelect);
    flashAnim.setColor(currentLaneColor->color);
    lightingManager.setLaneAnim( &flashAnim, laneStripSelect );
    out.println(F(">> Flash animation"));
}

void HandleLaneCometAnimCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    lightingManager.setLaneBrightness(LED_BRIGHTNESS_STRIKE, laneStripSelect);
    cometAnim.setColor(currentLaneColor->color);
    lightingManager.setLaneAnim( &cometAnim, laneStripSelect );
    out.println(F(">> Comet animation"));
}

void HandleLaneRainbowAnimCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
  lightingManager.setLaneAnim( &rainbowAnim, laneStripSelect );
  out.println(F(">> Rainbow animation"));
}     

void HandleLaneStopAnimCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    lightingManager.setLaneBrightness(LED_BRIGHTNESS_NORMAL, laneStripSelect);
    lightingManager.fillLaneColor(currentLaneColor->color, laneStripSelect);
    out.println(F(">> Animation stopped"));
}

void HandleLaneBrightnessCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
  if (argc != 2) {
    out.println(F(">> ERROR: Invalid command format. Usage: br [0-255]"));
    return; 
  }
  auto br = constrain(atoi(argv[1]), 0, 255);
  lightingManager.setLaneBrightness(br, laneStripSelect);
  out.print(F(">> Brightness: "));
  out.println(br);
}

void HandleLaneStatusCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)  
{
    out.print(F("Color: "));
    out.print(currentLaneColor->name);
    out.print(F(", Brightness: "));
    if ( laneStripSelect == LEDAnimationManager::STRIP_BOTH) {
      out.print(lightingManager.getLaneBrightness(LEDAnimationManager::STRIP_LEFT));
      out.print(F("/"));
    out.print(lightingManager.getLaneBrightness(laneStripSelect));
    out.print(F(", Target: "));
    out.println(getStripSelectName(laneStripSelect));
  }
}

constexpr MenuItem laneLEDMenuItems[] = {
  MenuItem("Strip Selection:"),
  MenuItem("strip", "s", "Select strip to control (left, right, both)", handleLaneStripSelectCommand),
  Menu::BLANK_LINE,
  MenuItem("On/Off:"),
  MenuItem("on", "1", "Turn LEDs ON (current color)", handleLaneOnCommand),
  MenuItem("off", "0", "Turn LEDs OFF", handleLaneOffCommand),
  MenuItem("Color:"),
  MenuItem("color", "c", "Set color (e.g., color red)", HandleLaneColorCommand),
  MenuItem("Animations:"),
  MenuItem("wipe", "wi", "Start wipe animation", HandleLaneWipeAnimCommand),
  MenuItem("strike", "st", "Start strike animation", HandleLaneStrikeAnimCommand),
  MenuItem("flash", "fl", "Start flash animation", HandleLaneFlashAnimCommand),
  MenuItem("comet", "cm", "Start comet animation", HandleLaneCometAnimCommand),
  MenuItem("rainbow", "rb", "Start rainbow animation", HandleLaneRainbowAnimCommand),
  MenuItem("stop", "x", "Stop animation (return to solid color)", HandleLaneStopAnimCommand),
  MenuItem("Settings:"),
  MenuItem("brightness", "br", "Set brightness (0-255)", HandleLaneBrightnessCommand),
  MenuItem("status","s", "Show current status/settings", HandleLaneStatusCommand),
  Menu::EOL
};

constexpr Menu laneLEDMenu( "LANE LED TEST (pins " S(LANE_PIN_L) ", " S(LANE_PIN_R) ")", laneLEDMenuItems );

// =====================================================
// DECK LED MENU
// =====================================================

// Strip selection commands
void handleDeckStripSelectCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{
    if (argc != 2) {
      out.println(F(">> ERROR: Invalid command format. Usage: strip [left|right|both]"));
      return;
    }
    if (strncasecmp(argv[1],"left", strlen(argv[1]))==0) {
      laneStripSelect = LEDAnimationManager::STRIP_LEFT;
      out.println(F(">> Selected: LEFT strip only"));
    } else if (strncasecmp(argv[1],"right", strlen(argv[1]))==0) {
      laneStripSelect = LEDAnimationManager::STRIP_RIGHT;
      out.println(F(">> Selected: RIGHT strip only"));
    } else if (strncasecmp(argv[1],"both", strlen(argv[1]))==0) {
      laneStripSelect = LEDAnimationManager::STRIP_BOTH;
      out.println(F(">> Selected: BOTH strips"));
      return;
    } else {
      stripSelectUsage(out);
      return;
    }
}

void handleDeckOnCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    lightingManager.fillDeckColor(currentDeckColor->color, laneStripSelect);

    out.print(F(">> Deck LEDs ON ("));
    out.print(currentDeckColor->name);
    out.print(F(") ["));
    out.print(getStripSelectName(laneStripSelect));
    out.println(F("]"));
}

void handleDeckOffCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    lightingManager.setDeckAnim(nullptr, laneStripSelect); // stop any animation on the strip(s) before turning off
    lightingManager.fillDeckColor(LEDStrip::C_OFF(), laneStripSelect);
    out.print(F(">> Deck LEDs OFF ["));
    out.print(getStripSelectName(laneStripSelect));
    out.println(F("]"));
}

void HandleDeckColorCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
  if (argc != 2) {
    colorUsage(out);
    return;
  }
  auto c = matchColor(argv[1]);
  if (c == nullptr) {
    colorUsage(out);
    return;
  }
  currentDeckColor = c; 
  lightingManager.fillDeckColor(currentDeckColor->color, laneStripSelect);
}


void HandleDeckWipeAnimCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
  wipeAnim.setColor(currentDeckColor->color);
  lightingManager.setDeckAnim( &wipeAnim, laneStripSelect );
  out.print(F(">> Wipe animation: "));
  out.println(currentDeckColor->name);
}

void HandleDeckStrikeAnimCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
  lightingManager.setDeckBrightness(LED_BRIGHTNESS_STRIKE, laneStripSelect);
  wipeAnim.setColor(LEDStrip::C_RED());
  lightingManager.setDeckAnim( &wipeAnim, laneStripSelect );
  out.println(F(">> Strike animation"));
  // TODO: strike animation should chain to a flash animation.
}

void HandleDeckFlashAnimCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    lightingManager.setDeckBrightness(LED_BRIGHTNESS_STRIKE, laneStripSelect);
    flashAnim.setColor(currentDeckColor->color);
    lightingManager.setDeckAnim( &flashAnim, laneStripSelect );
    out.println(F(">> Flash animation"));
}

void HandleDeckCometAnimCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    lightingManager.setDeckBrightness(LED_BRIGHTNESS_STRIKE, laneStripSelect);
    cometAnim.setColor(currentDeckColor->color);
    lightingManager.setDeckAnim( &cometAnim, laneStripSelect );
    out.println(F(">> Comet animation"));
}

void HandleDeckRainbowAnimCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
  lightingManager.setDeckAnim( &rainbowAnim, laneStripSelect );
  out.println(F(">> Rainbow animation"));
}     

void HandleDeckStopAnimCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    lightingManager.setDeckBrightness(LED_BRIGHTNESS_NORMAL, laneStripSelect);
    lightingManager.fillDeckColor(currentDeckColor->color, laneStripSelect);
    out.println(F(">> Animation stopped"));
}

void HandleDeckBrightnessCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
  if (argc != 2) {
    out.println(F(">> ERROR: Invalid command format. Usage: br [0-255]"));
    return; 
  }
  auto br = constrain(atoi(argv[1]), 0, 255);
  lightingManager.setDeckBrightness(br, laneStripSelect);
  out.print(F(">> Brightness: "));
  out.println(br);
}

void HandleDeckStatusCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)  
{
    out.print(F("Color: "));
    out.print(currentDeckColor->name);
    out.print(F(", Brightness: "));
    if ( laneStripSelect == LEDAnimationManager::STRIP_BOTH) {
      out.print(lightingManager.getDeckBrightness(LEDAnimationManager::STRIP_LEFT));
      out.print(F("/"));
    out.print(lightingManager.getDeckBrightness(laneStripSelect));
    out.print(F(", Target: "));
    out.println(getStripSelectName(laneStripSelect));
  }
}


constexpr MenuItem deckLEDMenuItems[] = {
  MenuItem("Strip Selection:"),
  MenuItem("strip", "s", "Select strip to control (left, right, both)", handleDeckStripSelectCommand),
  Menu::BLANK_LINE,
  MenuItem("On/Off:"),
  MenuItem("on", "1", "Turn LEDs ON (current color)", handleDeckOnCommand),
  MenuItem("off", "0", "Turn LEDs OFF", handleDeckOffCommand),
  MenuItem("Color:"),
  MenuItem("color", "c", "Set color (e.g., color red)", HandleDeckColorCommand),
  MenuItem("Animations:"),
  MenuItem("wipe", "wi", "Start wipe animation", HandleDeckWipeAnimCommand),
  MenuItem("strike", "st", "Start strike animation", HandleDeckStrikeAnimCommand),
  MenuItem("flash", "fl", "Start flash animation", HandleDeckFlashAnimCommand),
  MenuItem("comet", "cm", "Start comet animation", HandleDeckCometAnimCommand),
  MenuItem("rainbow", "rb", "Start rainbow animation", HandleDeckRainbowAnimCommand),
  MenuItem("stop", "x", "Stop animation (return to solid color)", HandleDeckStopAnimCommand),
  MenuItem("Settings:"),
  MenuItem("brightness", "br", "Set brightness (0-255)", HandleDeckBrightnessCommand),
  MenuItem("status","s", "Show current status/settings", HandleDeckStatusCommand),
  Menu::EOL
};

constexpr Menu deckLEDMenu( "DECK LED TEST (pins " S(DECK_PIN_L) ", " S(DECK_PIN_R) ")", deckLEDMenuItems );

#if 0

void printDeckLEDMenu() {
  Serial.println(F(""));
  Serial.println(F("===== DECK LED TEST (pins 50,51) ====="));
  Serial.println(F("Strip Selection:"));
  Serial.println(F("  left (l)  - Control LEFT strip only (pin 50)"));
  Serial.println(F("  right (r) - Control RIGHT strip only (pin 51)"));
  Serial.println(F("  both (bo) - Control BOTH strips (default)"));
  Serial.println(F(""));
  Serial.println(F("On/Off:"));
  Serial.println(F("  on (1)  - LEDs on (current color)"));
  Serial.println(F("  off (0) - LEDs off"));
  Serial.println(F(""));
  Serial.println(F("Colors:"));
  Serial.println(F("  white (w), red (re), green (g), blue (bl)"));
  Serial.println(F("  yellow (y), purple (p), orange (o)"));
  Serial.println(F(""));
  Serial.println(F("Animations:"));
  Serial.println(F("  wipe (wi)   - Color wipe"));
  Serial.println(F("  strike (st) - Strike effect"));
  Serial.println(F("  flash (fl)  - Flash effect"));
  Serial.println(F("  comet (cm)  - Comet effect"));
  Serial.println(F("  rainbow (rb)- Rainbow cycle"));
  Serial.println(F("  stop (x)    - Stop animation"));
  Serial.println(F(""));
  Serial.println(F("Settings:"));
  Serial.println(F("  br80        - Set brightness (0-255)"));
  Serial.println(F(""));
  Serial.println(F("  status (s)  - Show status"));
  Serial.println(F("  back (b)    - Return to main menu"));
  Serial.println(F("========================================"));
  Serial.println(F(""));
}

void handleDeckLEDMenu(String cmd) {
  // Strip selection commands
  if (cmd == "left" || cmd == "l") {
    deckStripSelect = STRIP_LEFT;
    Serial.println(F(">> Selected: LEFT strip only"));
    return;
  }
  else if (cmd == "right" || cmd == "r") {
    deckStripSelect = STRIP_RIGHT;
    Serial.println(F(">> Selected: RIGHT strip only"));
    return;
  }
  else if (cmd == "both" || cmd == "bo") {
    deckStripSelect = STRIP_BOTH;
    Serial.println(F(">> Selected: BOTH strips"));
    return;
  }

  if (cmd == "on" || cmd == "1") {
    animMode = ANIM_IDLE;
    deckSetColor(currentDeckColor);
    deckShowSelected();
    Serial.print(F(">> Deck LEDs ON ("));
    Serial.print(deckColorName);
    Serial.print(F(") ["));
    Serial.print(getStripSelectName(deckStripSelect));
    Serial.println(F("]"));
  }
  else if (cmd == "off" || cmd == "0") {
    animMode = ANIM_IDLE;
    deckSetColor(C_OFF());
    deckShowSelected();
    Serial.print(F(">> Deck LEDs OFF ["));
    Serial.print(getStripSelectName(deckStripSelect));
    Serial.println(F("]"));
  }
  else if (cmd == "white" || cmd == "w") {
    currentDeckColor = C_WHITE(); deckColorName = "WHITE";
    animMode = ANIM_IDLE; deckSetColor(currentDeckColor); deckShowSelected();
    Serial.println(F(">> Color: WHITE"));
  }
  else if (cmd == "red" || cmd == "re") {
    currentDeckColor = C_RED(); deckColorName = "RED";
    animMode = ANIM_IDLE; deckSetColor(currentDeckColor); deckShowSelected();
    Serial.println(F(">> Color: RED"));
  }
  else if (cmd == "green" || cmd == "g") {
    currentDeckColor = C_GREEN(); deckColorName = "GREEN";
    animMode = ANIM_IDLE; deckSetColor(currentDeckColor); deckShowSelected();
    Serial.println(F(">> Color: GREEN"));
  }
  else if (cmd == "blue" || cmd == "bl") {
    currentDeckColor = C_BLUE(); deckColorName = "BLUE";
    animMode = ANIM_IDLE; deckSetColor(currentDeckColor); deckShowSelected();
    Serial.println(F(">> Color: BLUE"));
  }
  else if (cmd == "yellow" || cmd == "y") {
    currentDeckColor = C_YELLOW(); deckColorName = "YELLOW";
    animMode = ANIM_IDLE; deckSetColor(currentDeckColor); deckShowSelected();
    Serial.println(F(">> Color: YELLOW"));
  }
  else if (cmd == "purple" || cmd == "p") {
    currentDeckColor = C_PURPLE(); deckColorName = "PURPLE";
    animMode = ANIM_IDLE; deckSetColor(currentDeckColor); deckShowSelected();
    Serial.println(F(">> Color: PURPLE"));
  }
  else if (cmd == "orange" || cmd == "o") {
    currentDeckColor = C_ORANGE(); deckColorName = "ORANGE";
    animMode = ANIM_IDLE; deckSetColor(currentDeckColor); deckShowSelected();
    Serial.println(F(">> Color: ORANGE"));
  }
  else if (cmd == "wipe" || cmd == "wi") {
    ledAnimTarget = LED_DECK;
    startWipeAnim(currentDeckColor);
    Serial.println(F(">> Wipe animation"));
  }
  else if (cmd == "strike" || cmd == "st") {
    ledAnimTarget = LED_DECK;
    deckSetBrightnessSelected(40);
    startWipeAnim(C_RED());
    Serial.println(F(">> Strike animation"));
  }
  else if (cmd == "flash" || cmd == "fl") {
    ledAnimTarget = LED_DECK;
    startFlashAnim(currentDeckColor);
    Serial.println(F(">> Flash animation"));
  }
  else if (cmd == "comet" || cmd == "cm") {
    ledAnimTarget = LED_DECK;
    startCometAnim();
    Serial.println(F(">> Comet animation"));
  }
  else if (cmd == "rainbow" || cmd == "rb") {
    ledAnimTarget = LED_DECK;
    startRainbowAnim();
    Serial.println(F(">> Rainbow animation"));
  }
  else if (cmd == "stop" || cmd == "x") {
    animMode = ANIM_IDLE;
    deckSetBrightnessSelected(DECK_LED_BRIGHTNESS);
    deckSetColor(currentDeckColor);
    deckShowSelected();
    Serial.println(F(">> Animation stopped"));
  }
  else if (cmd.startsWith("br")) {
    int br = cmd.substring(2).toInt();
    br = constrain(br, 0, 255);
    deckSetBrightnessSelected(br);
    deckShowSelected();
    Serial.print(F(">> Brightness: "));
    Serial.println(br);
  }
  else if (cmd == "status" || cmd == "s") {
    Serial.print(F("Color: "));
    Serial.print(deckColorName);
    Serial.print(F(", Brightness: "));
    Serial.print(deckL.getBrightness());
    Serial.print(F(", Target: "));
    Serial.println(getStripSelectName(deckStripSelect));
  }
  else {
    Serial.print(F("Unknown: "));
    Serial.println(cmd);
  }
}
#endif

// =====================================================
// SCISSOR MENU
// =====================================================

void handleScissorHomeCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{
    scissors.drop();
    showServoAngle(out,scissors.getServo(), "HOME");
}

void handleScissorGrabCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{    
    scissors.grab();
    showServoAngle(out,scissors.getServo(), "GRAB");
}

void handleScissorDropCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{
    scissors.drop();
    showServoAngle(out,scissors.getServo(), "DROP");
}

void handleScissorAngleCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    if (argc != 2) {
      out.println(F(">> ERROR: Invalid command format. Usage: a [angle]"));
      return;
    }
    int angle = atoi(argv[1]);
    angle = constrain(angle, 0, 180);
    scissors.setAngle(angle);
    showServoAngle(out,scissors.getServo(), "DROP");
}

class ScissorCycleTimer : public LoopTimer {
    int cycleAngle1, cycleAngle2;
public:
    ScissorCycleTimer() : LoopTimer("ScissorCycler", 0, SCISSOR_CYCLE_MS) {}

    bool onTimer() override {

        if ( scissors.getAngle() == cycleAngle1 ) {
            scissors.setAngle(cycleAngle2);
        } else {
            scissors.setAngle(cycleAngle1);
        }
        Serial.print(F(">> Cycle: "));
        Serial.print(scissors.getAngle());
        Serial.println(F(" (x to stop)"));
        return true; // keep timer running
    }

    void enable() override {
        enable( SCISSOR_GRAB_ANGLE, SCISSOR_DROP_ANGLE );
    }

    void enable(int angle1, int angle2)
    {
        cycleAngle1 = angle1;
        cycleAngle2 = angle2;
        scissors.setAngle(cycleAngle1);
        LoopTimer::enable();
    }
};

ScissorCycleTimer scissorCycler;

void handleScissorCycleCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    // Parse optional custom angles: "cycle 90 140" or "cy 90 140" etc.
    int angle1 = SCISSOR_GRAB_ANGLE;
    int angle2 = SCISSOR_DROP_ANGLE;

    if (argc == 3) {
      angle1 = atoi(argv[1]);
      angle2 = atoi(argv[2]);
      angle1 = constrain(angle1, 0, 180);
      angle2 = constrain(angle2, 0, 180);
    } else if (argc != 1) {
      out.println(F(">> ERROR: Invalid command format. Usage: cycle [angle1] [angle2]"));
      return;
    }

    scissorCycler.enable(angle1, angle2);

    Serial.print(F(">> Cycling "));
    Serial.print(angle1);
    Serial.print(F("/"));
    Serial.print(angle2);
    Serial.print(F(" ("));
    Serial.print(scissorCycler.getInterval() / 1000.0, 1);
    Serial.println(F("s interval)..."));
}

void handleScissorStopCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    scissorCycler.disable();
    out.print(F(">> Cycle stopped"));
}

void handleScissorDisengageCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    scissorCycler.disable();
    RawServos::scissor.detach();
    out.println(F(">> Scissor servo DISENGAGED"));
}
    
void handleScissorStatusCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    showServoAngle(out, scissors.getServo(), 
        scissors.getAngle() > SCISSOR_GRAB_ANGLE-10 ? "GRAB" 
        : (scissors.getAngle() < SCISSOR_DROP_ANGLE+10 ? "DROP" : nullptr) 
    );  
}

constexpr MenuItem scissorMenuItems[] = {
  MenuItem("home","ho", "Home position preset (angle " S(SCISSOR_DROP_ANGLE) " deg)", handleScissorHomeCommand),
  MenuItem("grab","g", "Grab/closed position preset (angle " S(SCISSOR_GRAB_ANGLE) " deg)", handleScissorGrabCommand),
  MenuItem("drop","d", "Drop/open position preset (angle " S(SCISSOR_DROP_ANGLE) " deg)", handleScissorDropCommand),
  MenuItem("Custom angle:"),
  MenuItem("a", nullptr, "Set custom angle (e.g., a 120 -> angle 120 deg)", handleScissorAngleCommand),
  Menu::BLANK_LINE,
  MenuItem("cycle", "cy", "Cycle between grab/drop positions every " S(SCISSOR_CYCLE_MS) " ms", handleScissorCycleCommand),
  MenuItem("cycle 90 140  Cycle between custom angles (e.g., cycle,90,140)"),
  Menu::BLANK_LINE,
  MenuItem("stop","x", "Stop cycling", handleScissorStopCommand),
  MenuItem("disengage","de", "Detach servo", handleScissorDisengageCommand),
  MenuItem("status","s", "Show current angle/status", handleScissorStatusCommand),
  Menu::EOL
};

constexpr Menu scissorMenu( "SCISSOR TEST (pin " S(SCISSOR_SERVO_PIN) ")", scissorMenuItems );

// =====================================================
// SLIDER MENU
// =====================================================

void handleSliderHomeCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    ensureSliderAttached();
    slider.home();
    showServoAngle(out, slider.getServo(), "HOME");
}

void handleSliderReleaseCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    ensureSliderAttached();
    slider.release();
    showServoAngle(out, slider.getServo(), "RELEASE");
}

void handleSliderAngleCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
  if (argc != 2) {
    out.println(F(">> ERROR: Invalid command format. Usage: a [angle]"));
    return;
  }
  int angle = atoi(argv[1]);
  angle = constrain(angle, 0, 180);
  // writes directly to servo (no tweening) since it's just a test menu
  ensureSliderAttached();
  RawServos::slider.write(angle);

  showServoAngle(out, slider.getServo(), "RELEASE");
} 

void handleSliderDisengageCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
  RawServos::slider.detach();
  out.println(F(">> Sliding deck servo DISENGAGED"));
}

void handleSliderStatusCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
  showServoAngle(out, slider.getServo(), 
    slider.getAngle() >= SLIDER_HOME_ANGLE-10 ? "HOME/CATCH" 
    : (slider.getAngle() <= SLIDER_RELEASE_ANGLE+10 ? "RELEASE" : nullptr) 
  );  
}

constexpr MenuItem sliderMenuItems[] = {
  MenuItem("home","ho", "Home/Catch position preset (angle " S(SLIDER_HOME_ANGLE) " deg)", handleSliderHomeCommand),
  MenuItem("release","re", "Release position preset (angle " S(SLIDER_RELEASE_ANGLE) " deg)", handleSliderReleaseCommand),
  MenuItem("Custom angle:"),
  MenuItem("a", nullptr, "Set custom angle (e.g., a 120 -> angle 120 deg)", handleSliderAngleCommand),
  Menu::BLANK_LINE,
  MenuItem("disengage","de", "Detach servo", handleSliderDisengageCommand),
  MenuItem("status","s", "Show current angle/status", handleSliderStatusCommand),
  Menu::EOL
};

constexpr Menu sliderMenu( "SLIDING DECK TEST", sliderMenuItems );

// =====================================================
// RAISE MENU
// =====================================================

void handleRaiseHomeCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{ 
    ensureRaiseAttached();
    raiseServos.home();
    showPairServoAngle(out, &raiseServos, "HOME");
}

void HandleRaisePinSetCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{   
    ensureRaiseAttached();
    raiseServos.pinSet();
    showPairServoAngle(out, &raiseServos, "PINSET");
}

void HandleRaiseGrabCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{   
    ensureRaiseAttached();
    raiseServos.grab();
    showPairServoAngle(out, &raiseServos, "GRAB");
}
void HandleRaiseDropCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{    
    ensureRaiseAttached();
    raiseServos.drop();
    showPairServoAngle(out, &raiseServos, "DROP");
}

void HandleRaiseAngleCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{ 
    if (argc != 2) {
      out.println(F(">> ERROR: Invalid command format. Usage: a [angle]"));
      return;
    } 
    int angle = atoi(argv[1]);
    angle = constrain(angle, 0, 180);

    ensureRaiseAttached();
    raiseServos.write(angle);
    showPairServoAngle(out, &raiseServos, "DROP");
}

void HandleRaiseDisengageCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    raiseServos.detach();
    Serial.println(F(">> Raise servos DISENGAGED"));
}

void HandleRaiseStatusCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    showPairServoAngle(out, &raiseServos, 
        raiseServos.isHome() ? "HOME" 
        : (raiseServos.isPinSet() ? "PINSET" 
        : (raiseServos.isGrab() ? "GRAB" 
        : (raiseServos.isDrop() ? "DROP" : nullptr)))); 
}

constexpr MenuItem raiseMenuItems[] = {
  MenuItem("Presets (both servos move together):"),
  MenuItem("home","ho", "Home/Up position preset (L=" S(RAISE_UP_ANGLE) ", R=" S(180 - RAISE_UP_ANGLE) ")", handleRaiseHomeCommand),
  MenuItem("up", nullptr, nullptr, handleRaiseHomeCommand),
  MenuItem("pinset","ps", "Pin set position preset (L=" S(RAISE_PINSET_ANGLE) ", R=" S(180 - RAISE_PINSET_ANGLE) ")", HandleRaisePinSetCommand),
  MenuItem("grab","g", "Grab position preset (L=" S(RAISE_GRAB_ANGLE) ", R=" S(180 - RAISE_GRAB_ANGLE) ")", HandleRaiseGrabCommand),
  MenuItem("drop","dr", "Drop position preset (L=" S(RAISE_DROP_ANGLE) ", R=" S(180 - RAISE_DROP_ANGLE) ")", HandleRaiseDropCommand),
  MenuItem("Custom angle:"),
  MenuItem("a", nullptr, "Set custom angle (e.g., a60 -> L=60, R=120)", HandleRaiseAngleCommand),
  Menu::BLANK_LINE,
  MenuItem("disengage","de", "Detach servos", HandleRaiseDisengageCommand),
  MenuItem("status","s", "Show current angle/status", HandleRaiseStatusCommand),
  Menu::EOL
};

constexpr Menu raiseMenu( "RAISE TEST (pins " S(LEFT_RAISE_PIN) ", " S(RIGHT_RAISE_PIN) ")", raiseMenuItems );

// =====================================================
// TURRET MENU
// =====================================================

void handleTurretHomingCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{
    if (!hallSensor.isEnabled()) {
      out.println(F(">> ERROR: Hall sensor monitoring is disabled."));
      out.println(F(">> Homing requires the Hall sensor."));
      out.println(F(">> Re-enable it in the sensor menu first."));
    } else {
      pinTurret.startHoming();
    }
}

void handleTurretMoveToSlotCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{
    int slot = atoi(argv[0]);
    out.print(F(">> Moving to slot "));
    out.print(slot);
    out.print(F(": "));
    out.println(pinTurret.getPosition(slot));
    pinTurret.goToSlot(slot);
}

void handleTurretMoveToReleaseCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{   
    out.print(F(">> Moving to release position: "));
    out.println(pinTurret.getPosition(10));
    pinTurret.goToSlot(10);
}

void handleTurretJogCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{ 
  stepper.setMaxSpeed(TURRET_NORMAL_MAXSPEED);
  stepper.setAcceleration(TURRET_NORMAL_ACCEL);

  if (strcmp(argv[0], "+") == 0) {
    out.println(F(">> Jog +50"));  
    pinTurret.moveRelative(50);
  } else if (strcmp(argv[0], "-") == 0) {
    out.println(F(">> Jog -50"));
    pinTurret.moveRelative(-50);
  } else if (strcmp(argv[0], "++") == 0) {
    out.println(F(">> Jog +200"));
    pinTurret.moveRelative(200);
  } else if (strcmp(argv[0], "--") == 0)  {
    out.println(F(">> Jog -200"));
    pinTurret.moveRelative(-200);
  }
}

void handleTurretStopCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    stepper.stop();
    stepper.setCurrentPosition(stepper.currentPosition());
    // TODO:: reset pinTurret state, too.
    out.println(F(">> EMERGENCY STOP"));
}

void handleTurretZeroCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    stepper.setCurrentPosition(0);
    // TOOD: reset pinTurret state, too.
    Serial.println(F(">> Position zeroed"));
}

#ifdef STEPPER_ENABLE_PIN
void handleTurretDisengageCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    stepper.stop();
    stepper.disableOutputs();
    turretMoving = false;
    homingActive = false;
    homingPhase = HOME_IDLE;
    Serial.println(F(">> Turret stepper DISENGAGED"));
}
#endif

void handleTurretStatusCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    out.println(F(""));
    out.print(F("Position: "));
    out.println( pinTurret.getCurrentPosition() );
    out.print(F("Target: "));
    out.println( pinTurret.getTargetPosition() );
    out.print(F("Moving: "));
    out.println( pinTurret.isMoving() ? "YES" : "NO");
    out.print(F("Homing: "));
    out.println( pinTurret.isHoming() ? "YES" : "NO");
    out.println(F(""));
}

constexpr MenuItem turretMenuItems[] = {
  MenuItem("Homing:"),
  MenuItem("home", "ho", "Run homing sequence", handleTurretHomingCommand),
  Menu::BLANK_LINE,
  MenuItem("Slot positions:"),
  // this shows up in the menu, but doesn't actually have a function associated with it.
  MenuItem("1-9","","Move to slot 1-9"),
  // these don't show up in the menu, but they do have a function that moves to the appropriate slot based on the command
  MenuItem(nullptr, "1", nullptr, handleTurretMoveToSlotCommand),
  MenuItem(nullptr, "2", nullptr, handleTurretMoveToSlotCommand),
  MenuItem(nullptr, "3", nullptr, handleTurretMoveToSlotCommand),
  MenuItem(nullptr, "4", nullptr, handleTurretMoveToSlotCommand),
  MenuItem(nullptr, "5", nullptr, handleTurretMoveToSlotCommand),
  MenuItem(nullptr, "6", nullptr, handleTurretMoveToSlotCommand),
  MenuItem(nullptr, "7", nullptr, handleTurretMoveToSlotCommand),
  MenuItem(nullptr, "8", nullptr, handleTurretMoveToSlotCommand),
  MenuItem(nullptr, "9", nullptr, handleTurretMoveToSlotCommand),
  MenuItem( "0", nullptr, "Move to release position", handleTurretMoveToReleaseCommand),
  Menu::BLANK_LINE,
  MenuItem("Manual jog:"),
  MenuItem("+", nullptr, "Jog forward 50 steps", handleTurretJogCommand),
  MenuItem("-", nullptr, "Jog backward 50 steps", handleTurretJogCommand),
  MenuItem("++", nullptr, "Jog forward 200 steps", handleTurretJogCommand),
  MenuItem("--", nullptr, "Jog backward 200 steps", handleTurretJogCommand),
  Menu::BLANK_LINE,
  MenuItem("Utility:"),
  MenuItem("stop", "x", "Emergency stop", handleTurretStopCommand),
  MenuItem("zero", "z", "Zero current position", handleTurretZeroCommand),
#ifdef STEPPER_ENABLE_PIN
  MenuItem("disengage", "de", "Disable stepper", handleTurretDisengageCommand),
#endif
  MenuItem("status", "s", "Show status", handleTurretStatusCommand),
  Menu::EOL
};

constexpr Menu turretMenu("TURRET MENU", turretMenuItems);

#if 0

// =====================================================
// SEQUENCE MENU
// =====================================================

void printSequenceMenu() {
  Serial.println(F(""));
  Serial.println(F("======== SEQUENCE MENU ========"));
  Serial.println(F("  sweep (sw)      - Clear pins from lane"));
  Serial.println(F("  pindrop (pd)    - Drop pins from deck"));
  Serial.println(F("  turretload (tl) - Load turret with 10 pins"));
  Serial.println(F(""));
  Serial.println(F("  stop (x)        - Stop running sequence"));
  Serial.println(F("  back (b)        - Return to main menu"));
  Serial.println(F("==============================="));
  Serial.println(F(""));
}

void handleSequenceMenu(String cmd) {
  // If a prompt is active, route input to the prompt handler
  if (seqPrompt != SEQPROMPT_NONE) {
    if (cmd == "y" || cmd == "yes") {
      if (seqPrompt == SEQPROMPT_PD_PRECLEAR) {
        pinDropPreClear = true;
        seqPrompt = SEQPROMPT_PD_POSTCLEAR;
        Serial.println(F("Clear pins after dropping? (y/n)"));
      } else if (seqPrompt == SEQPROMPT_PD_POSTCLEAR) {
        pinDropPostClear = true;
        seqPrompt = SEQPROMPT_NONE;
        startPinDrop(pinDropPreClear, pinDropPostClear);
      } else if (seqPrompt == SEQPROMPT_TL_CONFIRM) {
        seqPrompt = SEQPROMPT_NONE;
        startTurretLoad();
      } else if (seqPrompt == SEQPROMPT_TL_RESUME) {
        seqPrompt = SEQPROMPT_NONE;
        startTurretLoad();
      }
    } else if (cmd == "n" || cmd == "no") {
      if (seqPrompt == SEQPROMPT_PD_PRECLEAR) {
        pinDropPreClear = false;
        seqPrompt = SEQPROMPT_PD_POSTCLEAR;
        Serial.println(F("Clear pins after dropping? (y/n)"));
      } else if (seqPrompt == SEQPROMPT_PD_POSTCLEAR) {
        pinDropPostClear = false;
        seqPrompt = SEQPROMPT_NONE;
        startPinDrop(pinDropPreClear, pinDropPostClear);
      } else if (seqPrompt == SEQPROMPT_TL_CONFIRM) {
        seqPrompt = SEQPROMPT_NONE;
        Serial.println(F(">> Turret load cancelled"));
      } else if (seqPrompt == SEQPROMPT_TL_RESUME) {
        seqPrompt = SEQPROMPT_NONE;
        turretPinsLoaded = 0;
        Serial.println(F(">> Pin count reset to 0. Turret load cancelled."));
        Serial.println(F(">> Clear the turret manually if needed, then try again."));
      }
    } else {
      Serial.println(F(">> Please enter 'y' or 'n'"));
    }
    return;
  }

  if (cmd == "sweep" || cmd == "sw") {
    if (sweepClearActive || pinDropActive || turretLoadActive) {
      Serial.println(F(">> A sequence is already running"));
      return;
    }
    Serial.println(F(""));
    Serial.println(F(">> Starting sweep clear..."));
    startSweepClear();
  }
  else if (cmd == "pindrop" || cmd == "pd") {
    seqPrompt = SEQPROMPT_PD_PRECLEAR;
    Serial.println(F("Clear lane before dropping? (y/n)"));
  }
  else if (cmd == "turretload" || cmd == "tl") {
    if (turretPinsLoaded > 0) {
      Serial.print(F("System shows "));
      Serial.print(turretPinsLoaded);
      Serial.print(F(" pins in turret (at slot "));
      Serial.print(turretPinsLoaded);
      Serial.println(F(")."));
      Serial.println(F("Is this correct? Continue loading? (y/n)"));
      seqPrompt = SEQPROMPT_TL_RESUME;
    } else {
      seqPrompt = SEQPROMPT_TL_CONFIRM;
      Serial.println(F("Verify turret is empty - no pins loaded."));
      Serial.println(F("Ready to proceed? (y/n)"));
    }
  }
  else {
    Serial.print(F("Unknown: "));
    Serial.println(cmd);
    Serial.println(F("Type 'help' or 'h' for menu"));
  }
}

// =====================================================
// SWEEP CLEAR SEQUENCE
// =====================================================

void startSweepClear() {
  if (sweepClearActive) {
    Serial.println(F(">> Sweep already running"));
    return;
  }
  sweepClearActive = true;

  // Check if deck is already up
  if (raiseLeftPos == RAISE_UP_ANGLE && raiseRightPos == (180 - RAISE_UP_ANGLE)) {
    // Deck already up, skip raise
    Serial.println(F("   Phase: Sweep back"));
    startSweepTo(SWEEP_BACK_ANGLE, 180 - SWEEP_BACK_ANGLE);
    sweepClearPhase = SCLEAR_SWEEP_BACK;
  } else {
    Serial.println(F("   Phase: Raise deck up"));
    ensureRaiseAttached();
    LeftRaiseServo.write(RAISE_UP_ANGLE);
    RightRaiseServo.write(180 - RAISE_UP_ANGLE);
    raiseLeftPos = RAISE_UP_ANGLE;
    raiseRightPos = 180 - RAISE_UP_ANGLE;
    sweepClearPhaseMs = millis();
    sweepClearPhase = SCLEAR_RAISE_UP;
  }
}

void runSweepClearFSM() {
  if (!sweepClearActive) return;

  unsigned long now = millis();

  switch (sweepClearPhase) {

    case SCLEAR_RAISE_UP:
      sweepClearPhase = SCLEAR_RAISE_WAIT;
      break;

    case SCLEAR_RAISE_WAIT:
      if (now - sweepClearPhaseMs >= PDROP_RAISE_SETTLE_MS) {
        Serial.println(F("   Phase: Sweep back"));
        startSweepTo(SWEEP_BACK_ANGLE, 180 - SWEEP_BACK_ANGLE);
        sweepClearPhase = SCLEAR_SWEEP_BACK;
      }
      break;

    case SCLEAR_SWEEP_BACK:
      sweepClearPhase = SCLEAR_SWEEP_WAIT;
      break;

    case SCLEAR_SWEEP_WAIT:
      if (!sweepAnimating) {
        Serial.println(F("   Phase: Sweep to guard"));
        startSweepTo(SWEEP_GUARD_ANGLE, 180 - SWEEP_GUARD_ANGLE);
        sweepClearPhase = SCLEAR_SWEEP_GUARD;
      }
      break;

    case SCLEAR_SWEEP_GUARD:
      sweepClearPhase = SCLEAR_SWEEP_GUARD_WAIT;
      break;

    case SCLEAR_SWEEP_GUARD_WAIT:
      if (!sweepAnimating) {
        sweepClearPhase = SCLEAR_DONE;
      }
      break;

    case SCLEAR_DONE:
      sweepClearActive = false;
      sweepClearPhase = SCLEAR_IDLE;
      Serial.println(F(">> Sweep clear COMPLETE"));
      Serial.println(F(""));
      break;

    default:
      break;
  }
}

// =====================================================
// PIN DROP SEQUENCE
// =====================================================

void startPinDrop(bool preClear, bool postClear) {
  if (pinDropActive) {
    Serial.println(F(">> Pin drop already running"));
    return;
  }
  if (turretLoadActive || sweepClearActive) {
    Serial.println(F(">> ERROR: Another sequence is running"));
    return;
  }
  pinDropPostClear = postClear;
  pinDropActive = true;
  Serial.println(F(""));
  Serial.println(F(">> Starting pin drop sequence..."));
  if (preClear) {
    startSweepClear();
    pinDropPhase = PDROP_PRECLEAR_WAIT;
  } else {
    Serial.println(F("   Phase: Scissor open (skipping pre-clear)"));
    ensureScissorAttached();
    ScissorsServo.write(SCISSOR_DROP_ANGLE);
    scissorAngle = SCISSOR_DROP_ANGLE;
    ensureRaiseAttached();
    ensureSliderAttached();
    pinDropPhaseStartMs = millis();
    pinDropPhase = PDROP_SCISSOR_OPEN;
  }
}

void runPinDropFSM() {
  if (!pinDropActive) return;

  unsigned long now = millis();

  switch (pinDropPhase) {

    case PDROP_PRECLEAR_WAIT:
      if (!sweepClearActive) {
        Serial.println(F("   Phase: Scissor open"));
        ensureScissorAttached();
        ScissorsServo.write(SCISSOR_DROP_ANGLE);
        scissorAngle = SCISSOR_DROP_ANGLE;
        ensureRaiseAttached();
        ensureSliderAttached();
        pinDropPhaseStartMs = now;
        pinDropPhase = PDROP_SCISSOR_OPEN;
      }
      break;

    case PDROP_SCISSOR_OPEN:
      if (now - pinDropPhaseStartMs >= PDROP_SETTLE_MS) {
        Serial.println(F("   Phase: Raise to down/set position"));
        LeftRaiseServo.write(RAISE_DOWN_ANGLE);
        RightRaiseServo.write(180 - RAISE_DOWN_ANGLE);
        raiseLeftPos = RAISE_DOWN_ANGLE;
        raiseRightPos = 180 - RAISE_DOWN_ANGLE;
        pinDropPhaseStartMs = now;
        pinDropPhase = PDROP_RAISE_DOWN;
      }
      break;

    case PDROP_RAISE_DOWN:
      if (now - pinDropPhaseStartMs >= PDROP_RAISE_SETTLE_MS) {
        Serial.println(F("   Phase: Sliding deck release"));
        SlideServo.write(SLIDER_RELEASE_ANGLE);
        sliderAngle = SLIDER_RELEASE_ANGLE;
        pinDropPhaseStartMs = now;
        pinDropPhase = PDROP_SLIDER_RELEASE;
      }
      break;

    case PDROP_SLIDER_RELEASE:
      if (now - pinDropPhaseStartMs >= PDROP_DROP_MS) {
        Serial.println(F("   Phase: Raise up (slider still extended)"));
        LeftRaiseServo.write(RAISE_UP_ANGLE);
        RightRaiseServo.write(180 - RAISE_UP_ANGLE);
        raiseLeftPos = RAISE_UP_ANGLE;
        raiseRightPos = 180 - RAISE_UP_ANGLE;
        pinDropPhaseStartMs = now;
        pinDropPhase = PDROP_RAISE_UP;
      }
      break;

    case PDROP_RAISE_UP:
      if (now - pinDropPhaseStartMs >= PDROP_RAISE_SETTLE_MS) {
        Serial.println(F("   Phase: Sliding deck home"));
        SlideServo.write(SLIDER_HOME_ANGLE);
        sliderAngle = SLIDER_HOME_ANGLE;
        pinDropPhaseStartMs = now;
        pinDropPhase = PDROP_SLIDER_HOME;
      }
      break;

    case PDROP_SLIDER_HOME:
      if (now - pinDropPhaseStartMs >= PDROP_SETTLE_MS) {
        if (pinDropPostClear) {
          startSweepClear();
          pinDropPhase = PDROP_POSTCLEAR_WAIT;
        } else {
          pinDropPhase = PDROP_DONE;
        }
      }
      break;

    case PDROP_POSTCLEAR_WAIT:
      if (!sweepClearActive) {
        pinDropPhase = PDROP_DONE;
      }
      break;

    case PDROP_DONE:
      pinDropActive = false;
      pinDropPhase = PDROP_IDLE;
      Serial.println(F(">> Pin drop sequence COMPLETE"));
      Serial.println(F(""));
      break;

    default:
      break;
  }
}

// =====================================================
// TURRET LOAD SEQUENCE
// =====================================================

void startTurretLoad() {
  if (turretLoadActive) {
    Serial.println(F(">> Turret load already running"));
    return;
  }
  if (homingActive) {
    Serial.println(F(">> ERROR: Homing already in progress"));
    return;
  }
  if (pinDropActive) {
    Serial.println(F(">> ERROR: Pin drop sequence is running"));
    return;
  }
  if (!hallSensor.isEnabled()) {
    Serial.println(F(">> ERROR: Hall sensor monitoring is disabled"));
    Serial.println(F(">> Turret load requires the Hall sensor."));
    Serial.println(F(">> Re-enable it in the sensor menu first."));
    return;
  }

  turretLoadActive = true;
  turretLoadPhase = TLOAD_HOMING;
  tlLoadedCount = turretPinsLoaded;
  tlNowCatching = (turretPinsLoaded < 9) ? turretPinsLoaded + 1 : 9;
  tlQueuedPins = 0;

  Serial.println(F(""));
  if (turretPinsLoaded > 0) {
    Serial.print(F(">> Resuming turret load from "));
    Serial.print(turretPinsLoaded);
    Serial.println(F(" pins..."));
  } else {
    Serial.println(F(">> Starting turret load sequence..."));
  }
  Serial.println(F("   Phase: Homing turret"));
  ConveyorOff();
  conveyorIsOn = false;
  startTurretHome();
}

void runTurretLoadFSM() {
  if (!turretLoadActive) return;

  unsigned long now = millis();

  // IR debounce (runs during catching phases, including waiting for 10th pin)
  if (turretLoadPhase >= TLOAD_WAIT_CATCH && turretLoadPhase <= TLOAD_WAIT_TENTH) {
    int raw = digitalRead(IR_SENSOR_PIN);
    if (raw != tlIrLastRaw) { tlIrLastChange = now; tlIrLastRaw = raw; }
    if ((now - tlIrLastChange) > DEBOUNCE_MS) {
      if (tlIrStable != raw) tlIrStable = raw;
    }
    if (tlIrStable == HIGH) tlPinArmed = true;

    // Detect pin arrival
    if (tlPinArmed && tlIrStable == LOW) {
      tlQueuedPins++;
      tlPinArmed = false;
    }
  }

  switch (turretLoadPhase) {

    case TLOAD_HOMING:
      if (!homingActive) {
        Serial.print(F("   Homing complete. Moving to slot "));
        Serial.print(tlNowCatching);
        Serial.println(F("..."));
        tlQueuedPins = 0;
        stepper.setMaxSpeed(TURRET_NORMAL_MAXSPEED);
        stepper.setAcceleration(TURRET_NORMAL_ACCEL);
        turretGoTo(PinPositions[tlNowCatching]);
        turretLoadPhase = TLOAD_MOVE_TO_SLOT1;
      }
      break;

    case TLOAD_MOVE_TO_SLOT1:
      if (!turretMoving) {
        Serial.print(F("   At slot "));
        Serial.print(tlNowCatching);
        Serial.println(F(". Starting pin loading..."));
        // Initialize IR state
        tlIrLastRaw = digitalRead(IR_SENSOR_PIN);
        tlIrStable = tlIrLastRaw;
        tlIrLastChange = now;
        tlPinArmed = true;  // Always arm - if pin already blocking, detect immediately
        // Start conveyor
        ConveyorOn();
        conveyorIsOn = true;
        Serial.println(F("   Conveyor ON - Feed pins into turret"));
        if (tlLoadedCount >= 9) {
          // Already have 9 pins, just need the 10th
          Serial.println(F("   9 pins already loaded. Waiting for 10th pin..."));
          tlQueuedPins = 0;
          turretLoadPhase = TLOAD_WAIT_TENTH;
        } else {
          Serial.print(F("   Waiting for pin at slot "));
          Serial.println(tlNowCatching);
          turretLoadPhase = TLOAD_WAIT_CATCH;
        }
      }
      break;

    case TLOAD_WAIT_CATCH:
      if (tlQueuedPins > 0) {
        tlQueuedPins--;
        tlLoadedCount++;
        turretPinsLoaded = tlLoadedCount;
        Serial.print(F("   Pin caught! ("));
        Serial.print(tlLoadedCount);
        Serial.println(F("/9)"));

        if (tlLoadedCount < 9) {
          tlPhaseStartMs = now;
          turretLoadPhase = TLOAD_CATCH_DELAY;
        } else {
          tlPhaseStartMs = now;
          turretLoadPhase = TLOAD_NINTH_SETTLE;
        }
      }
      break;

    case TLOAD_CATCH_DELAY:
      if (now - tlPhaseStartMs >= CATCH_DELAY_MS) {
        tlNowCatching++;
        Serial.print(F("   Advancing to slot "));
        Serial.println(tlNowCatching);
        stepper.setMaxSpeed(TURRET_NORMAL_MAXSPEED);
        stepper.setAcceleration(TURRET_NORMAL_ACCEL);
        turretGoTo(PinPositions[tlNowCatching]);
        turretLoadPhase = TLOAD_ADVANCING;
      }
      break;

    case TLOAD_ADVANCING:
      if (!turretMoving) {
        Serial.print(F("   Waiting for pin at slot "));
        Serial.println(tlNowCatching);
        turretLoadPhase = TLOAD_WAIT_CATCH;
      }
      break;

    case TLOAD_NINTH_SETTLE:
      if (now - tlPhaseStartMs >= NINTH_SETTLE_MS) {
        Serial.println(F("   9 pins loaded. Waiting for 10th pin..."));
        tlQueuedPins = 0;
        tlPinArmed = true;  // Re-arm: if pin already blocking sensor, detect immediately
        turretLoadPhase = TLOAD_WAIT_TENTH;
      }
      break;

    case TLOAD_WAIT_TENTH:
      if (tlQueuedPins > 0) {
        tlQueuedPins--;
        Serial.println(F("   10th pin detected! Preparing deck for release..."));
        // Ensure sliding deck is at home/catch so pins fall in properly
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
        ConveyorOff();
        conveyorIsOn = false;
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
}
#endif

// =====================================================
// FRAME LED MENU
// =====================================================

void HandleFrameLED1OnCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    Serial.println(F(">> LED1 ON"));
    frameLEDs.setLED(1,true);
}

void HandleFrameLED1OffCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    Serial.println(F(">> LED1 OFF"));
    frameLEDs.setLED(1,false);
}

void HandleFrameLED2OnCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    Serial.println(F(">> LED2 ON"));
    frameLEDs.setLED(2,true);
}

void HandleFrameLED2OffCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    Serial.println(F(">> LED2 OFF"));
    frameLEDs.setLED(2,false);
}

void HandleFrameLEDsOnCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    Serial.println(F(">> Both LEDs ON"));
    frameLEDs.setLED(1,true);
    frameLEDs.setLED(2,true);
}

void HandleFrameLEDsOffCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    Serial.println(F(">> Both LEDs OFF"));
    frameLEDs.setLED(1,false);
    frameLEDs.setLED(2,false);
}

void HandleFrameLEDsBlinkCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    Serial.println(F(">> Blinking both LEDs"));
    frameLEDs.setBlinkMode(FrameLEDS::FBLINK_BOTH);
}

void HandleFrameLEDsBlinkAltCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    Serial.println(F(">> Alternating blink"));
    frameLEDs.setBlinkMode(FrameLEDS::FBLINK_ALT);
}

void HandleFrameLEDsStopCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    frameLEDs.setLED(1,false);
    frameLEDs.setLED(2,false);
    Serial.println(F(">> Stopped"));
}

void HandleFrameLEDStatusCommand(Stream &out, const MenuItem *const item, int argc, const char **argv)
{
    out.print(F("LED1 (pin " S(FRAME_LED1_PIN) ": "));
    out.println(frameLEDs.getLED(1) ? "ON" : "OFF");
    out.print(F("LED2 (pin " S(FRAME_LED2_PIN) ": "));
    out.println(digitalRead(FRAME_LED2_PIN) == HIGH ? "ON" : "OFF");
    out.print(F("Blink mode: "));
    if (frameLEDs.getBlinkMode() == FrameLEDS::FBLINK_NONE) {
      Serial.println(F("NONE"));
    } else if (frameLEDs.getBlinkMode() == FrameLEDS::FBLINK_BOTH) {
      Serial.println(F("BOTH"));
    } else {
      Serial.println(F("ALTERNATING"));
    }
}

constexpr MenuItem frameLEDMenuItems[] = {
  MenuItem("Individual:"),
  MenuItem("1on", nullptr, "LED1 (pin " S(FRAME_LED1_PIN) ") on", HandleFrameLED1OnCommand),
  MenuItem("1off", nullptr, "LED1 (pin " S(FRAME_LED1_PIN) ") off", HandleFrameLED1OffCommand),
  MenuItem("2on", nullptr, "LED2 (pin " S(FRAME_LED2_PIN) ") on", HandleFrameLED2OnCommand),
  MenuItem("2off", nullptr, "LED2 (pin " S(FRAME_LED2_PIN) ") off", HandleFrameLED2OffCommand),
  Menu::BLANK_LINE,
  MenuItem("Both:"),
  MenuItem("on", nullptr, "Both LEDs on", HandleFrameLEDsOnCommand),
  MenuItem("off", "0", "Both LEDs off", HandleFrameLEDsOffCommand),
  Menu::BLANK_LINE,
  MenuItem("Animations:"),
  MenuItem("blink", "bl", "Both blink together", HandleFrameLEDsBlinkCommand),
  MenuItem("alt", "a", "Alternating blink", HandleFrameLEDsBlinkAltCommand),
  MenuItem("stop", "x", "Stop animation", HandleFrameLEDsStopCommand),
  Menu::BLANK_LINE,
  MenuItem("status","s","Show status", HandleFrameLEDStatusCommand),
  MenuItem("back","b","Return to main menu"),
  Menu::EOL
};  

constexpr Menu frameLEDMenu("FRAME LED TEST (pins " S(FRAME_LED1_PIN) "," S(FRAME_LED2_PIN) ")", frameLEDMenuItems);