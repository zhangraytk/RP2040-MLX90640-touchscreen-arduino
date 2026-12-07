#include "../thermal_app/ThermalFrame.h"

#include <cassert>
#include <limits>

int main() {
    ThermalFrame frame{};
    for (float& value : frame.pixels) value = 20;
    assert(hasValidTemperatures(frame));
    summarizeTemperatures(frame);
    assert(frame.minimum == 20 && frame.maximum == 20 && frame.average == 20);
    assert(plotTemperature(20, frame) == 90);

    frame.pixels[0] = std::numeric_limits<float>::infinity();
    assert(!hasValidTemperatures(frame));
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
