#ifndef _H_Lighting_
#define _H_Lighting_

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>

#include "Loopable.h"
#include "general_config.h"

class FrameLEDS : public Loopable
{
public:
    const int FRAME_BLINK_INTERVAL = 500; // ms
    enum BlinkMode { FBLINK_NONE, FBLINK_BOTH, FBLINK_ALT };
private:
    BlinkMode blinkMode;
    unsigned long blinkLastMS;
    bool blinkState;
    bool led1, led2;

  public:
    FrameLEDS() : Loopable("Frame LEDs"), blinkLastMS(0), blinkState(false), blinkMode(FBLINK_NONE), led1(false), led2(false) { }

    BlinkMode getBlinkMode() const { return blinkMode; }

    void setBlinkMode(BlinkMode mode);

    void setLED(int n, bool onOff);
    bool getLED(int n ) const ;
    void begin(int pin1, int pin2);
    void loop() override;
};

class LEDStrip : public Loopable
{
    int pin;
    Adafruit_NeoPixel strip;
    bool needShow;
    // for animations.
    friend class LEDStripAnimation;
    unsigned long lastFrameTime;
    unsigned long startTime;
    
public:
    void needFrame() {}

public:
    LEDStrip(const char* _name, int _count, int _pin) : Loopable(_name, 1000), strip(_count, _pin, NEO_GRB + NEO_KHZ800), pin(_pin), needShow(false) { }

    int getCount() const { return strip.numPixels(); }  

    void begin();
    // fill all LEDs with a solid color
    void all(uint32_t color);

    void setPixelColor(int index, uint32_t color)
    {
        strip.setPixelColor(index, color);
        needShow = true;
    }   

    void show()
    {
        needShow = true;
    }

    void loop();

    void setBrightness(uint8_t brightness);
    int getBrightness();

    // helper functions to extract RGB components from a 32-bit color value
    static int getRed(uint32_t color) { return (color >> 16) & 0xFF; }
    static int getGreen(uint32_t color) { return (color >> 8) & 0xFF; }
    static int getBlue(uint32_t color) { return color & 0xFF; }

    static constexpr uint32_t Color(uint8_t r, uint8_t g, uint8_t b) { 
        // not using Adafruit_NeoPixel::Color() here because that function is not constexpr, and we want to be able to use these color functions in compile-time contexts like static initializers. 
        // return Adafruit_NeoPixel::Color(r, g, b); 
        return ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
    }

    static constexpr uint32_t C_WHITE() { return Color(255, 255, 255); }
    static constexpr uint32_t C_RED()   { return Color(255, 0, 0); }
    static constexpr uint32_t C_GREEN() { return Color(0, 255, 0); }
    static constexpr uint32_t C_BLUE()  { return Color(0, 0, 255); }
    static constexpr uint32_t C_YELLOW(){ return Color(255, 255, 0); }
    static constexpr uint32_t C_PURPLE(){ return Color(128, 0, 128); }
    static constexpr uint32_t C_ORANGE(){ return Color(255, 165, 0); }
    static constexpr uint32_t C_OFF()   { return Color(0, 0, 0); }

    static LEDStrip deckLeft, deckRight, laneLeft, laneRight;
};

// =====================================================
// LED ANIMATION FUNCTIONS
// =====================================================

class LEDStripAnimation
{
protected:
    // unsigned long startTime;
    // unsigned long lastFrameTime;
    unsigned long frameInterval;
    const char *name;

    LEDStripAnimation(const char *_name, unsigned long _frameInterval) : name(_name), frameInterval(_frameInterval) { }

public:
    virtual const char* getName() const { return name; }

    // derived classes can override this, but they must call the base class begin() to initialize the timer
    virtual void begin(LEDStrip &strip) { 
        strip.startTime = millis(); strip.lastFrameTime = strip.startTime; 
    } 

    // returns true if animation is complete.
    virtual bool apply(LEDStrip& strip, unsigned long elapsed) = 0;

    bool loop(LEDStrip& strip);

    virtual ~LEDStripAnimation() { }

};

// singleton.
class LEDAnimationManager : Loopable
{
public:
    enum StripSelect { STRIP_BOTH, STRIP_LEFT, STRIP_RIGHT };

private:
    LEDStripAnimation* deckAnimL;   
    LEDStripAnimation* deckAnimR;   
    LEDStripAnimation* laneAnimL;
    LEDStripAnimation* laneAnimR;

    LEDStrip& deckL;
    LEDStrip& deckR;      
    LEDStrip& laneL;
    LEDStrip& laneR;

    // private ctor.  See LEDAnimationManager::instance below.
    LEDAnimationManager() 
        : Loopable("LEDAnimationManager", 999), 
        deckAnimL(nullptr), deckAnimR(nullptr), laneAnimL(nullptr), laneAnimR(nullptr),
        deckL(LEDStrip::deckLeft), 
        deckR(LEDStrip::deckRight), 
        laneL(LEDStrip::laneLeft), 
        laneR(LEDStrip::laneRight)
        { }

    void applyAnimToStrip(LEDStripAnimation* &anim, LEDStrip& strip);

public:

    void begin();

    void setDeckAnim(LEDStripAnimation* anim, StripSelect select = STRIP_BOTH);
    void setLaneAnim(LEDStripAnimation* anim, StripSelect select = STRIP_BOTH);
    void setDeckBrightness(uint8_t brightness, StripSelect select = STRIP_BOTH);
    void setLaneBrightness(uint8_t brightness, StripSelect select = STRIP_BOTH);
    int getDeckBrightness(StripSelect select = STRIP_BOTH);
    int getLaneBrightness(StripSelect select = STRIP_BOTH);
    void fillLaneColor(uint32_t color, StripSelect select = STRIP_BOTH);
    void fillDeckColor(uint32_t color, StripSelect select = STRIP_BOTH);

    void loop() override;

    static LEDAnimationManager instance;
};

// enum helper functions
const char* getBlinkModeStr(FrameLEDS::BlinkMode mode);
const char *getStripSelectName(LEDAnimationManager::StripSelect sel);

#endif // _H_Lighting_
