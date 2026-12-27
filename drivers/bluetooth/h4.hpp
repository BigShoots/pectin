#pragma once
#include <stdint.h>

namespace pectin::bt {

// Bluetooth Core, Vol 4, Parts A and E §5.4. Payloads are opaque, even
// when they contain bytes identical to a command or completion header.
struct H4Data {
    uint16_t remaining;
    uint8_t header, low, type;

    bool idle() const { return !remaining && !header; }

    bool consume(uint8_t b) {
        if (remaining) {
            --remaining;
        } else if (header) {
            if (--header == 0) {
                if (type == 3) remaining = b; // synchronous
                else remaining = low | ((type == 5 ? b & 0x3f : b) << 8);
            } else if (header == 1) {
                low = b;
            }
        } else {
            if (b != 2 && b != 3 && b != 5) return false;
            type = b;
            header = b == 3 ? 3 : 4;
        }
        return true;
    }
};

inline constexpr uint16_t kReset = 0x0c03;
inline constexpr uint16_t kReadChipVersion = 0xfc79;
inline constexpr uint16_t kLeCreateConnectionCancel = 0x200e;

// Observe only commands actually sent to the chip. BlueTool's local
// firmware probe never goes over this wire.
struct H4Commands {
    H4Data data;
    uint8_t header, remaining;
    uint16_t opcode;

    // The next byte starts a packet.
    bool idle() const { return !remaining && !header && data.idle(); }

    // Returns the opcode with the last byte of a command, otherwise 0.
    uint16_t command(uint8_t b) {
        if (remaining) return --remaining ? 0 : opcode;
        if (!header) {
            if (!data.consume(b) && b == 1) header = 3;
        } else if (--header == 2) {
            opcode = b;
        } else if (header == 1) {
            opcode |= uint16_t(b) << 8;
        } else {
            remaining = b;
            return remaining ? 0 : opcode;
        }
        return 0;
    }
};

struct ChipReports {
    uint32_t queries, replies, substituted;
    uint32_t cancels, cancelReplies, withheld;
    uint32_t completionsWithheld;
    uint32_t openCancels;
    bool completionDue; // a reply was withheld, its connection complete may follow
    uint8_t status, chip, length;

    void sent(uint16_t opcode) {
        if (opcode == kReadChipVersion) ++queries;
        if (opcode == kLeCreateConnectionCancel) { ++cancels; ++openCancels; }
        if (opcode == kReset) { openCancels = 0; completionDue = false; }
    }
};

// Command Complete events, and LE events after a withheld reply, must wait for
// the rest of the packet.
// The serial worker reserves room for one complete event before reading.
struct H4Receive {
    H4Data data;
    uint8_t packet[3 + 255];
    uint16_t used;
    uint8_t passthrough;

    // The next byte starts a packet.
    bool idle() const { return !used && !passthrough && data.idle(); }

    template<class Write>
    void receive(uint8_t b, ChipReports &report, Write write) {
        if (passthrough) {
            --passthrough;
            write(&b, 1);
            return;
        }
        if (!used && (data.consume(b) || b != 4)) {
            write(&b, 1);
            return;
        }
        packet[used++] = b;
        if (used < 3) return;
        const unsigned length = packet[2];
        if (used == 3 && packet[1] != 0x0e && !(packet[1] == 0x3e && report.completionDue)) {
            passthrough = length;
        } else if (used < 3 + length) {
            return;
        } else if (packet[1] == 0x0e && length >= 4 && packet[4] == 0x0e && packet[5] == 0x20) {
            ++report.cancelReplies;
            // If a device connects just after a scan has started, the chip adds
            // this reply and then a cancelled connection, both unasked.
            // bluetoothd restarts on a reply to a command it did not send, and
            // can lose the record of a paired device that it is saving.
            if (!report.openCancels) {
                ++report.withheld;
                report.completionDue = true;
                used = 0;
                return;
            }
            --report.openCancels;
            report.completionDue = false;
        } else if (packet[1] == 0x3e && length >= 2 && (packet[3] == 0x01 || packet[3] == 0x0a)) {
            // bluetoothd would take the cancelled connection for the end of its
            // next attempt, try again while that one is running and restart. If
            // macOS has sent a cancel meanwhile, the event may be its own.
            const bool unasked = report.completionDue && !report.openCancels && packet[4] == 0x02;
            report.completionDue = false;
            if (unasked) {
                ++report.completionsWithheld;
                used = 0;
                return;
            }
        } else if (packet[1] == 0x0e && length >= 4 && packet[4] == 0x79 && packet[5] == 0xfc) {
            ++report.replies;
            report.status = packet[6];
            report.length = length;
            report.chip = length >= 5 ? packet[7] : 0;
            // Keep the existing macOS controller mapping and compatibility
            // response for a failed or incomplete version query.
            if (report.status || length < 5) {
                ++report.substituted;
                static constexpr uint8_t response[] = {
                    4, 0x0e, 10, 1, 0x79, 0xfc, 0, 0x5c, 0, 0, 0, 0, 0
                };
                write(response, sizeof(response));
                used = 0;
                return;
            }
            packet[7] = 0x5c;
        }
        write(packet, used);
        used = 0;
    }
};

} // namespace pectin::bt
