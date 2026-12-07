#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

struct ThermalFrame {
    static constexpr std::size_t pixelCount = 32 * 24;
    float pixels[pixelCount];
    float maximum;
    float minimum;
    float average;
    uint32_t capturedAt;
};

inline bool hasValidTemperatures(const ThermalFrame& frame) {
    for (float value : frame.pixels) {
        if (!std::isfinite(value) || value < -40.0f || value > 300.0f) return false;
    }
    return true;
}

inline void summarizeTemperatures(ThermalFrame& frame) {
    frame.maximum = frame.minimum = frame.pixels[0];
    float sum = 0;
    for (float value : frame.pixels) {
        if (value > frame.maximum) frame.maximum = value;
        if (value < frame.minimum) frame.minimum = value;
        sum += value;
    }
    frame.average = sum / ThermalFrame::pixelCount;
}

inline int plotTemperature(float temperature, const ThermalFrame& frame) {
    const float span = frame.maximum - frame.minimum;
    if (span <= 0.001f) return 90;
    const float scaled = 180.0f * (temperature - frame.minimum) / span;
    if (scaled <= 0) return 0;
    if (scaled >= 180) return 180;
    return static_cast<int>(scaled);
}
