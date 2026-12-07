#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

struct ThermalFrame {
    static constexpr std::size_t width = 32;
    static constexpr std::size_t height = 24;
    static constexpr std::size_t pixelCount = width * height;
    float pixels[pixelCount];
    float maximum;
    float minimum;
    float average;
    uint32_t capturedAt;
};

inline bool isValidTemperature(float value) {
    return std::isfinite(value) && value >= -40.0f && value <= 300.0f;
}

inline void repairCalibratedBadPixels(ThermalFrame& frame, const uint16_t (&marked)[5]) {
    for (uint16_t pixel : marked) {
        if (pixel >= ThermalFrame::pixelCount) break;
        const int x = pixel % ThermalFrame::width;
        const int y = pixel / ThermalFrame::width;
        constexpr int offsets[4][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
        float total = 0;
        int count = 0;
        for (const auto& offset : offsets) {
            const int nx = x + offset[0];
            const int ny = y + offset[1];
            if (nx < 0 || nx >= static_cast<int>(ThermalFrame::width)
                    || ny < 0 || ny >= static_cast<int>(ThermalFrame::height)) continue;
            const float neighbor = frame.pixels[ny * ThermalFrame::width + nx];
            if (isValidTemperature(neighbor)) {
                total += neighbor;
                ++count;
            }
        }
        if (count > 0) frame.pixels[pixel] = total / count;
    }
}

inline bool hasValidTemperatures(const ThermalFrame& frame) {
    for (float value : frame.pixels) {
        if (!isValidTemperature(value)) return false;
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

inline std::size_t displayedPixelIndex(int x, int y, int scale) {
    const int column = x < 0 ? 0 : x / scale;
    const int row = y < 0 ? 0 : y / scale;
    const std::size_t sourceColumn = column < static_cast<int>(ThermalFrame::width)
        ? column : ThermalFrame::width - 1;
    const std::size_t displayRow = row < static_cast<int>(ThermalFrame::height)
        ? row : ThermalFrame::height - 1;
    return (ThermalFrame::height - 1 - displayRow) * ThermalFrame::width + sourceColumn;
}

inline int plotTemperature(float temperature, const ThermalFrame& frame) {
    const float span = frame.maximum - frame.minimum;
    if (span <= 0.001f) return 90;
    const float scaled = 180.0f * (temperature - frame.minimum) / span;
    if (scaled <= 0) return 0;
    if (scaled >= 180) return 180;
    return static_cast<int>(scaled);
}
