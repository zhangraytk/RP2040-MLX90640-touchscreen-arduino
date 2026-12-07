#include "../thermal_app/ThermalFrame.h"

#include <cassert>
#include <limits>

int main() {
    assert(displayedPixelIndex(0, 0, 9) == 23 * 32);
    assert(displayedPixelIndex(287, 0, 9) == 23 * 32 + 31);
    assert(displayedPixelIndex(0, 215, 9) == 0);
    assert(displayedPixelIndex(287, 215, 9) == 31);
    assert(displayedPixelIndex(140, 108, 9) == 11 * 32 + 15);
    assert(displayedPixelIndex(400, 500, 9) == 31);

    ThermalFrame frame{};
    for (float& value : frame.pixels) value = 20;
    assert(hasValidTemperatures(frame));
    summarizeTemperatures(frame);
    assert(frame.minimum == 20 && frame.maximum == 20 && frame.average == 20);
    assert(plotTemperature(20, frame) == 90);

    frame.pixels[0] = std::numeric_limits<float>::infinity();
    assert(!hasValidTemperatures(frame));
    const uint16_t marked[] = {0, 0xffff, 0xffff, 0xffff, 0xffff};
    repairCalibratedBadPixels(frame, marked);
    assert(hasValidTemperatures(frame));
    assert(frame.pixels[0] == 20);
    frame.pixels[0] = 19;
    frame.pixels[1] = std::numeric_limits<float>::quiet_NaN();
    assert(!hasValidTemperatures(frame));
    frame.pixels[1] = 21;
    assert(hasValidTemperatures(frame));
    summarizeTemperatures(frame);
    assert(frame.minimum == 19 && frame.maximum == 21 && frame.average == 20);
    assert(plotTemperature(19, frame) == 0);
    assert(plotTemperature(20, frame) == 90);
    assert(plotTemperature(21, frame) == 180);
}
