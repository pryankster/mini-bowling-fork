#include "Lighting.h"
#include <Adafruit_NeoPixel.h>

// =====================================================
// ENUM HELPER FUNCTIONS
// =====================================================

const char* getBlinkModeStr(FrameLEDS::BlinkMode mode) 
{
    switch (mode) {
        case FrameLEDS::FBLINK_NONE: return "NONE";
        case FrameLEDS::FBLINK_BOTH: return "BOTH";
        case FrameLEDS::FBLINK_ALT: return "ALT";
        default: return "UNKNOWN";
    }
}

const char *getStripSelectName(LEDAnimationManager::StripSelect sel)
{
    switch (sel) {
        case LEDAnimationManager::STRIP_LEFT: return "LEFT";
        case LEDAnimationManager::STRIP_RIGHT: return "RIGHT";
        case LEDAnimationManager::STRIP_BOTH: return "BOTH";
        default: return "UNKNOWN";
    }
}
// =====================================================
// FRAME LEDs
// =====================================================

void 
FrameLEDS::setBlinkMode(BlinkMode mode) 
{
    blinkMode = mode;
    blinkLastMS = millis();
    blinkState = false;
    digitalWrite(FRAME_LED1_PIN, LOW);
    digitalWrite(FRAME_LED2_PIN, LOW);
    led1 = led2 = false;
}

void 
FrameLEDS::setLED(int n, bool onOff) 
{
    blinkMode = FBLINK_NONE; // stop any blinking if we're manually setting an LED state
    if (n == 1) {
        digitalWrite(FRAME_LED1_PIN, onOff ? HIGH : LOW);
        led1 = onOff;
    } else if (n == 2) {
        digitalWrite(FRAME_LED2_PIN, onOff ? HIGH : LOW);
        led2 = onOff;
    }
}

void 
FrameLEDS::begin(int pin1, int pin2)
{
    pinMode(pin1, OUTPUT);
    pinMode(pin2, OUTPUT);
    // side effect of turning off LEDs.
    setBlinkMode(FBLINK_NONE);
}

bool 
FrameLEDS::getLED(int n) const 
{
    return n == 1 ? led1 : (n == 2 ? led2 : false);
}

void 
FrameLEDS::loop()
{
    if (blinkMode == FBLINK_NONE)
        return;

    auto now = millis();
    if (now - blinkLastMS >= FRAME_BLINK_INTERVAL) {
        blinkLastMS = now;
        blinkState = !blinkState;

        if (blinkMode == FBLINK_BOTH) {
            digitalWrite(FRAME_LED1_PIN, blinkState ? HIGH : LOW);
            digitalWrite(FRAME_LED2_PIN, blinkState ? HIGH : LOW);
            led1 = led2 = blinkState ? true : false;
        } else if (blinkMode == FBLINK_ALT) {
            digitalWrite(FRAME_LED1_PIN, blinkState ? HIGH : LOW);
            digitalWrite(FRAME_LED2_PIN, blinkState ? LOW : HIGH);
            led1 = blinkState ? true : false;
            led2 = blinkState ? false : true;
        }
    }
}

// =====================================================
// LEDs STRIPS (deck/lane)
// =====================================================

LEDStrip LEDStrip::deckLeft("Deck Left", DECK_LED_LENGTH_L, DECK_PIN_L );
LEDStrip LEDStrip::deckRight("Deck Right", DECK_LED_LENGTH_R, DECK_PIN_R );
LEDStrip LEDStrip::laneLeft("Lane Left", LANE_LED_LENGTH_L, LANE_PIN_L );
LEDStrip LEDStrip::laneRight("Lane Right", LANE_LED_LENGTH_R, LANE_PIN_R );

void LEDStrip::begin() 
{
    strip.begin();
    all(0);
    needShow = true;
}

// fill all LEDs with a solid color
void 
LEDStrip::all(uint32_t color)
{
    int count = getCount();
    for (auto i = 0; i < count; ++i) {
        setPixelColor(i,color);
    }   
    needShow = true;
}

void
LEDStrip::loop()
{
    if (needShow) { strip.show(); }
    needShow = false;
}

void 
LEDStrip::setBrightness(uint8_t brightness)
{
    strip.setBrightness(brightness);
    needShow = true;
}

int
LEDStrip::getBrightness()
{
    return strip.getBrightness();
}

// =====================================================
// LED ANIMATION FUNCTIONS
// =====================================================

bool 
LEDStripAnimation::loop(LEDStrip& strip) 
{
    auto ms = millis();
    auto elapsed = ms - strip.lastFrameTime;
    bool done = false;
    if (elapsed > frameInterval) {
        // Serial.printf("frameInterval: %lu ms, elapsed: %lu ms %lu ms total\n", frameInterval, elapsed, ms - startTime);
        strip.lastFrameTime = ms;
        done = apply(strip, ms - strip.startTime);
    }
    return done;
}

// declare singleton instance of LEDAnimationManager
LEDAnimationManager LEDAnimationManager::instance;

void 
LEDAnimationManager::begin()
{
    deckL.begin(); deckR.begin(); laneL.begin(); laneR.begin();
}

void 
LEDAnimationManager::applyAnimToStrip(LEDStripAnimation* &anim, LEDStrip& strip) 
{
    if (anim) {
        // Serial.printf("Applying animation %s to strip %s\n", anim->getName(), strip.getName());
        if (anim->loop(strip)) {
            // animation is done, so we clear it.
            // TODO: end of animation callback here.
            // Serial.printf("Animation %s is done on strip %s\n", anim->getName(), strip.getName());
            anim = nullptr;
        }
    } 
}   

void 
LEDAnimationManager::setDeckAnim(LEDStripAnimation* anim, StripSelect select) 
{
    if (select == STRIP_BOTH || select == STRIP_LEFT) {
        deckAnimL = anim;
        if (anim) anim->begin(deckL);
    }
    if (select == STRIP_BOTH || select == STRIP_RIGHT) {
        deckAnimR = anim;   
        if (anim) anim->begin(deckR);
    }
}

void 
LEDAnimationManager::setLaneAnim(LEDStripAnimation* anim, StripSelect select) 
{
    if (select == STRIP_BOTH || select == STRIP_LEFT) {
        laneAnimL = anim;
        if (anim) anim->begin(laneL);
    }
    if (select == STRIP_BOTH || select == STRIP_RIGHT) {
        laneAnimR = anim;
        if (anim) anim->begin(laneR);
    }
}

void 
LEDAnimationManager::setDeckBrightness(uint8_t brightness, StripSelect select) 
{
    if (select == STRIP_BOTH || select == STRIP_LEFT) deckL.setBrightness(brightness);
    if (select == STRIP_BOTH || select == STRIP_RIGHT) deckR.setBrightness(brightness);
}   

void 
LEDAnimationManager::setLaneBrightness(uint8_t brightness, StripSelect select) 
{
    if (select == STRIP_BOTH || select == STRIP_LEFT) laneL.setBrightness(brightness);
    if (select == STRIP_BOTH || select == STRIP_RIGHT) laneR.setBrightness(brightness);
}   

int 
LEDAnimationManager::getDeckBrightness(StripSelect select) 
{
    if (select == STRIP_BOTH || select == STRIP_LEFT) deckL.getBrightness();
    return deckR.getBrightness();
}   

int 
LEDAnimationManager::getLaneBrightness(StripSelect select) 
{
    if (select == STRIP_BOTH || select == STRIP_LEFT) return laneL.getBrightness();
    return laneR.getBrightness();
}   

void 
LEDAnimationManager::fillLaneColor(uint32_t color, StripSelect select) 
{
    if (select == STRIP_BOTH || select == STRIP_LEFT) laneL.all(color);
    if (select == STRIP_BOTH || select == STRIP_RIGHT) laneR.all(color);
}   

void 
LEDAnimationManager::fillDeckColor(uint32_t color, StripSelect select) 
{
    if (select == STRIP_BOTH || select == STRIP_LEFT) deckL.all(color);
    if (select == STRIP_BOTH || select == STRIP_RIGHT) deckR.all(color);
}   

void LEDAnimationManager::loop() 
{
    applyAnimToStrip(deckAnimL, deckL);
    applyAnimToStrip(deckAnimR, deckR);
    applyAnimToStrip(laneAnimL, laneL);     
    applyAnimToStrip(laneAnimR, laneR);     
}