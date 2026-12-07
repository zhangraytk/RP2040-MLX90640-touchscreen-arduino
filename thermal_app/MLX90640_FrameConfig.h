#pragma once

#include <cstdint>

namespace mlxFrameConfig {
constexpr uint16_t statusRegister = 0x8000;
constexpr uint16_t controlRegister = 0x800d;
constexpr uint16_t ramStart = 0x0400;
constexpr uint16_t dataReady = 0x0008;
constexpr unsigned readyTimeoutMs = 500;

constexpr uint16_t alternatingChess(uint16_t previous) {
    constexpr uint16_t subpageSelection = 0x0070;
    constexpr uint16_t repeatSubpage = 0x0008;
    constexpr uint16_t dataHold = 0x0004;
    constexpr uint16_t refreshMask = 0x0380;
    constexpr uint16_t chessPattern = 0x1000;
    constexpr uint16_t enableSubpages = 0x0001;
    constexpr uint16_t refresh4Hz = 3 << 7;
    return (previous & ~(subpageSelection | repeatSubpage | dataHold | refreshMask))
        | chessPattern | enableSubpages | refresh4Hz;
}
}
