// SPDX-License-Identifier: MIT
#pragma once
#include <stdint.h>
namespace pectin::mbox {
struct Telemetry { uint32_t board_rev; };
inline void query_telemetry(Telemetry &) {}
inline bool get_board_mac(uint8_t *) { return false; }
}
