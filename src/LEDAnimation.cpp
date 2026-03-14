#include <Arduino.h>
#include "LEDAnimation.h"

#if 0
void SolidColorAnimation::begin(LEDStrip &strip) 
{
    LEDStripAnimation::begin(strip);
    strip.all(color);
}   

bool 
SolidColorAnimation::apply(LEDStrip& strip, unsigned long elapsed)
{
    // we don't actally need to do anything here since the color is solid and doesn't change, 
    // but we'll return true immediately to indicate that the animation is 'complete' after the initial setup.
    return true; 
}
#endif

void WipeAnimation::begin(LEDStrip &strip) 
{
    LEDStripAnimation::begin(strip);
    strip.all(bgColor);
}

bool WipeAnimation::apply(LEDStrip& strip, unsigned long elapsed) 
{
    float t = (float) elapsed / (float)frameInterval;
    int n = (int)(t + 0.5f);

    for (int i = 0; i < n; i++) {
        strip.setPixelColor(i, (i < n) ? color : bgColor);
    }
    return (n >= strip.getCount());
}

void 
FlashAnimation::begin(LEDStrip &strip) 
{
    LEDStripAnimation::begin(strip);
    strip.all(color);
}

// called every frameInterval ms, with the elapsed time since the animation started.  Returns true if the animation is complete.
bool FlashAnimation::apply(LEDStrip& strip, unsigned long elapsed) 
{
    int frame = (int)(elapsed / frameInterval);
    uint32_t currentColor = ((frame & 1) == 0) ? color : altColor;
    strip.all(currentColor);
    return frame > cycles * 2;
}

void CometAnimation::begin(LEDStrip &strip) 
{
    LEDStripAnimation::begin(strip);
    strip.all(0);
}

bool CometAnimation::apply(LEDStrip& strip, unsigned long elapsed) 
{
    float t = (float) elapsed / (float)frameInterval;
    int headIndex = (int)(t + 0.5f);
    int tailIndex = headIndex - cometLength;
    // Serial.printf("CometAnimation: elapsed=%lu ms, t= %.2f, headIndex=%d, tailIndex=%d\n", elapsed, t, headIndex, tailIndex);
    int cnt = strip.getCount();
    for (int i = 0; i < cnt; i++) {
        if (i >= tailIndex && i <= headIndex) {
            auto bright = ((i - headIndex) * 255) / cometLength;
            // comet tail is gradient of color.
            u_int32_t c = LEDStrip::Color( LEDStrip::getRed(color) * bright / 255, LEDStrip::getGreen(color) * bright / 255, LEDStrip::getBlue(color) * bright / 255);
            strip.setPixelColor(cnt - i, color);
        } else {
            strip.setPixelColor(cnt - i, 0);
        }
    }
    return headIndex >= strip.getCount() + cometLength;
}

bool RainbowAnimation::apply(LEDStrip& strip, unsigned long elapsed)
{
    auto offset = (elapsed / frameInterval) % 255; // Adjust speed of rainbow animation
    for (int i = 0; i < strip.getCount(); i++) {
        strip.setPixelColor(i, wheel((i + offset) & 255));
    }
    return false; // Rainbow animation runs indefinitely
}

uint32_t RainbowAnimation::wheel(byte wheelPos) 
{
    wheelPos = 255 - wheelPos;
    if (wheelPos < 85) {
        return Adafruit_NeoPixel::Color(255 - wheelPos * 3, 0, wheelPos * 3);
    }
    if (wheelPos < 170) {
        wheelPos -= 85;
        return Adafruit_NeoPixel::Color(0, wheelPos * 3, 255 - wheelPos * 3);
    }
    wheelPos -= 170;
    return Adafruit_NeoPixel::Color(wheelPos * 3, 255 - wheelPos * 3, 0);
}