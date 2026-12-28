#pragma once
#include "firmware_tree.hpp"

// What the firmware and the board say about the USB-C port.
namespace pectin::usb::port {

inline constexpr uint64_t base = 0x1000480000, bytes = 0x10000;
inline constexpr uint32_t interrupt = 73 + 32;

// Whether cmdline.txt loads a Linux module. As in systemd, modules-load and modules_load are the same option, and
// repeated ones add up.
template<size_t N>
bool loads(firmware::FdtValue arguments, const char (&module)[N]) noexcept {
    constexpr char option[] = "modules_load=";
    constexpr uint32_t option_length = sizeof option - 1;
    const auto *s = arguments.bytes;
    uint32_t end = 0;
    while (s && end < arguments.size && s[end]) ++end;
    const auto space = [](uint8_t c) { return c == ' ' || c == '\t' || c == '\n' || c == '\r'; };
    for (uint32_t i = 0; i < end;) {
        if (space(s[i])) {
            ++i;
            continue;
        }
        uint32_t n = 0;
        while (n < option_length && i + n < end && (s[i + n] == '-' ? '_' : s[i + n]) == option[n]) ++n;
        const bool list = n == option_length;
        for (i += n; i < end && !space(s[i]);) {
            const uint32_t start = i;
            while (i < end && !space(s[i]) && s[i] != ',') ++i;
            uint32_t same = 0;
            while (same < N - 1 && start + same < i && s[start + same] == static_cast<uint8_t>(module[same])) ++same;
            if (list && same == N - 1 && start + same == i) return true;
            if (i < end && s[i] == ',') ++i;
        }
    }
    return false;
}

// The same two settings as on Raspberry Pi OS. dtoverlay=dwc2 in config.txt switches the controller on, and
// modules-load=dwc2,g_ether in cmdline.txt makes it a network adapter. Without a dr_mode the overlay sets otg,
// either role. The driver only does the device's, so just host leaves the port alone.
inline bool enabled(firmware::Tree t) noexcept {
    constexpr auto node = "/axi/usb@480000";
    const auto mode = t.get(node, "dr_mode");
    return firmware::text(t.get(node, "compatible"), "brcm,bcm2835-usb") &&
           firmware::cells(t.get(node, "reg"), {uint32_t(base >> 32), uint32_t(base), 0, uint32_t(bytes)}) &&
           firmware::cells(t.get(node, "interrupts"), {0, interrupt - 32, 4}) &&
           firmware::text(t.get(node, "status"), "okay") &&
           (firmware::text(mode, "peripheral") || firmware::text(mode, "otg")) &&
           loads(t.get("/chosen", "bootargs"), "g_ether");
}

// Two locally administered addresses, one for each end of the cable, that stay the same across restarts. They
// come from the board's Ethernet address and differ from it, and from each other, in the first byte. False if
// the board has no address of its own.
inline bool addresses(const uint8_t (&board)[6], uint8_t (&device)[6], uint8_t (&host)[6]) noexcept {
    if ((board[0] & 3) || !(board[0] | board[1] | board[2])) return false;
    for (unsigned i = 0; i < 6; ++i) device[i] = host[i] = board[i];
    device[0] |= 2;
    host[0] = device[0] ^ 0x10;
    return true;
}

// Apple's network function sets the local bit and inverts the last byte of the address it is given.
inline void for_apple(uint8_t (&address)[6]) noexcept { address[5] = static_cast<uint8_t>(~address[5]); }

// "Raspberry Pi 5" from "Raspberry Pi 5 (Model B, Rev 1.1)". Returns the length with the final zero.
template<unsigned N>
unsigned model(char (&out)[N], const char *name, unsigned length) noexcept {
    unsigned n = 0;
    while (n + 1 < N && n < length && name[n] && !(name[n] == ' ' && n + 1 < length && name[n + 1] == '(')) {
        out[n] = name[n];
        ++n;
    }
    out[n] = 0;
    return n + 1;
}
} // namespace pectin::usb::port
