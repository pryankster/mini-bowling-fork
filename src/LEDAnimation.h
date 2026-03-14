#ifndef _H_LEDAnimation_
#define _H_LEDAnimation_

#include "Lighting.h"

#if 0
class SolidColorAnim : public LEDStripAnimation {
    uint32_t color;
public:
    SolidColorAnim(uint32_t _color) : LEDStripAnimation("SolidColor", 0), color(_color) { }

    void begin(LEDStrip &strip) override;
    bool apply(LEDStrip& strip, unsigned long elapsed) override;

    void setColor(uint32_t _color) { color = _color; }  
};
#endif

class WipeAnimation : public LEDStripAnimation {
    uint32_t color, bgColor;
public:
    WipeAnimation( uint32_t _color, uint32_t _bgColor, unsigned long _frameInterval, bool loop = false ) 
        : LEDStripAnimation("Wipe", _frameInterval), color(_color), bgColor(_bgColor) { }

    void setColor(uint32_t _color, uint32_t _bgColor = 0) { color = _color; bgColor = _bgColor; }

    void begin(LEDStrip &strip) override;

    // called every frameInterval ms, with the elapsed time since the animation started.  Returns true if the animation is complete.
    bool apply(LEDStrip& strip, unsigned long elapsed) override;
};

class FlashAnimation : public LEDStripAnimation {
    uint32_t color;
    uint32_t altColor;
    int cycles;
public:
    FlashAnimation(uint32_t _color, uint32_t _altColor, unsigned long _cycles, unsigned long _frameInterval) 
        : LEDStripAnimation("Flash", _frameInterval),
        color(_color), altColor(_altColor), cycles(_cycles) { }

    void setColor(uint32_t _color, uint32_t _altColor = 0) { color = _color; altColor = _altColor; }

    void begin(LEDStrip &strip) override;

    // called every frameInterval ms, with the elapsed time since the animation started.  Returns true if the animation is complete.
    bool apply(LEDStrip& strip, unsigned long elapsed) override;
};

class CometAnimation : public LEDStripAnimation {
    uint32_t color;
    int cometLength;
public:
    CometAnimation(uint32_t _color, int _cometLength, unsigned long _frameInterval) 
        : LEDStripAnimation("Comet", _frameInterval), 
        color(_color), cometLength(_cometLength) { }

    void setColor(uint32_t _color) { color = _color; }

    void begin(LEDStrip &strip) override;
    bool apply(LEDStrip& strip, unsigned long elapsed) override;
};  

class RainbowAnimation : public LEDStripAnimation {
public:
    RainbowAnimation(unsigned long _frameInterval) : LEDStripAnimation("Rainbow",_frameInterval) { }

    bool apply(LEDStrip& strip, unsigned long elapsed) override;
    static uint32_t wheel(byte wheelPos);
};  

#endif // _H_LEDAnimation_