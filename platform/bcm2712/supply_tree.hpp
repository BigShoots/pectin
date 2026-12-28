#pragma once
#include "firmware_tree.hpp"

// The power supply as the bootloader describes it. This is what the supply is rated for, not what the Pi draws.
namespace pectin::supply {

inline constexpr uint32_t volts = 5; // the only voltage that a Pi 5 asks for

// In milliamperes. Zero if the bootloader doesn't say.
inline uint32_t rated_current(firmware::Tree t) noexcept {
    const auto v = t.get("/chosen/power", "max_current");
    return v.bytes && v.size == 4 ? firmware::load_be32(v.bytes) : 0;
}
constexpr uint32_t watts(uint32_t milliamperes) noexcept {
    return static_cast<uint32_t>(uint64_t(milliamperes) * volts / 1000);
}
} // namespace pectin::supply
