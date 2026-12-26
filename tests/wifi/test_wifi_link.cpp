#include "cyw43455_link.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <vector>

// Runs the real ControlLink against a simulated firmware and SDIO time limit.
namespace {

using namespace pectin;
using namespace pectin::wifi;

#define CHECK(condition) do { \
    if (!(condition)) { \
        std::fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition); \
        std::abort(); \
    } \
} while (false)

constexpr uint64_t kTransportLimitUs = 7000000; // Bcm2712Host::begin_firmware_probe
constexpr unsigned kAllChannels = 36;
constexpr uint8_t kSsid[]{'P', 'i', '5'};
constexpr uint8_t kBssid[]{2, 0x7a, 0xa4, 0x93, 0xcd, 0xe0};
constexpr uint8_t kRsn[]{48, 20, 1, 0, 0, 0x0f, 0xac, 4, 1, 0, 0, 0x0f, 0xac, 4, 1, 0, 0, 0x0f, 0xac, 2, 0, 0};
constexpr uint16_t kChannel100 = 0xd064;

struct Firmware {
    struct Packet {
        uint64_t at;
        std::vector<uint8_t> bytes;
    };
    std::deque<Packet> frames;
    std::vector<uint8_t> reading;
    size_t read_offset = 0;
    uint8_t credit = 8;
    uint64_t deadline = 0;
    uint64_t channel_us = 110000;
    unsigned visible_from_scan = 0; // Number of the first scan that finds the network. 0 is never.
    std::vector<unsigned> scans;    // Channels in each scan.
    unsigned joins = 0;

    bool alive() const { return test_clock_us < deadline; }
    bool ready() const { return !frames.empty() && frames.front().at <= test_clock_us; }

    void push(uint64_t at, uint8_t channel, const std::vector<uint8_t> &body) {
        std::vector<uint8_t> frame(kSdpcmHeader + body.size());
        pack_sdpcm_control(frame.data(), static_cast<uint16_t>(frame.size()), 0);
        frame[5] = channel;
        frame[9] = credit;
        std::copy(body.begin(), body.end(), frame.begin() + kSdpcmHeader);
        frames.push_back({at, frame});
    }

    void push_scan_event(uint64_t at, uint32_t status, uint16_t id, const std::vector<uint8_t> &record) {
        constexpr unsigned bdc = 4, message = 24, payload = 48;
        std::vector<uint8_t> body(bdc + message + payload + 12 + record.size());
        body[0] = 0x20;
        auto *event = &body[bdc];
        const uint8_t header[]{0x88, 0x6c, 0x80, 0x01};
        std::copy(header, header + 4, event + 12);
        event[20] = 0x10;
        event[21] = 0x18;
        event[23] = 1;
        auto *fields = event + message;
        const auto big_endian = [&](unsigned at_byte, uint32_t value) {
            for (unsigned i = 0; i < 4; ++i) fields[at_byte + i] = static_cast<uint8_t>(value >> (24 - 8 * i));
        };
        const uint32_t bytes = static_cast<uint32_t>(12 + record.size());
        big_endian(4, kEscanEvent);
        big_endian(8, status);
        big_endian(20, bytes);
        auto *result = fields + payload;
        store_le32(result, bytes);
        store_le16(result + 8, id);
        store_le16(result + 10, record.empty() ? 0 : 1);
        std::copy(record.begin(), record.end(), result + 12);
        push(at, kSdpcmEventChannel, body);
    }

    static std::vector<uint8_t> network() {
        std::vector<uint8_t> bss(128 + sizeof(kRsn));
        store_le32(&bss[0], 109);
        store_le32(&bss[4], static_cast<uint32_t>(bss.size()));
        std::copy(kBssid, kBssid + 6, &bss[8]);
        bss[18] = sizeof(kSsid);
        std::copy(kSsid, kSsid + sizeof(kSsid), &bss[19]);
        store_le16(&bss[72], kChannel100);
        store_le16(&bss[78], static_cast<uint16_t>(-50));
        bss[88] = 100;
        store_le16(&bss[116], 128);
        store_le32(&bss[120], sizeof(kRsn));
        std::copy(kRsn, kRsn + sizeof(kRsn), &bss[128]);
        return bss;
    }

    void command(const uint8_t *frame) {
        credit = static_cast<uint8_t>(frame[4] + 9);
        const uint8_t *bcdc = frame + kSdpcmHeader, *data = bcdc + kBcdcHeader;
        std::vector<uint8_t> reply(kBcdcHeader + 1500);
        std::copy(bcdc, bcdc + kBcdcHeader, reply.begin());
        store_le32(&reply[8], load_le32(bcdc + 8) & 0xffff0000u);
        store_le32(&reply[12], 0);
        push(test_clock_us, kSdpcmControlChannel, reply);
        if (load_le32(bcdc) != kSetIovar) return;
        const auto *name = reinterpret_cast<const char *>(data);
        if (!std::strcmp(name, "join")) ++joins;
        if (std::strcmp(name, "escan")) return;
        const auto *request = data + sizeof("escan");
        const uint16_t id = load_le16(request + 6);
        const unsigned listed = load_le32(request + kEscanV2Bytes - 4) & 0xffffu;
        scans.push_back(listed ? listed : kAllChannels);
        const uint64_t end = test_clock_us + scans.back() * channel_us;
        if (visible_from_scan && scans.size() >= visible_from_scan)
            push_scan_event(end, kEventPartial, id, network());
        push_scan_event(end, kEventSuccess, id, {});
    }
};

Firmware *firmware = nullptr;

} // namespace

namespace pectin::sdio {
Bcm2712Host::~Bcm2712Host() = default;
void Bcm2712Host::begin_firmware_probe() noexcept { firmware->deadline = test_clock_us + kTransportLimitUs; }
bool Dat1Interrupt::start() noexcept { return true; }
bool Dat1Interrupt::rearm_after_drain() noexcept { return true; }
bool Dat1Interrupt::wait(uint64_t) noexcept { return true; }
} // namespace pectin::sdio

namespace pectin::wifi {
bool Backplane::read32(uint32_t address, uint32_t &value) noexcept {
    test_clock_us += 20;
    constexpr uint32_t status = 0x20, frame_ready = 1u << 6;
    value = address == status && firmware->ready() ? frame_ready : 0;
    return firmware->alive();
}

bool Backplane::write32(uint32_t, uint32_t) noexcept {
    test_clock_us += 20;
    return firmware->alive();
}

bool Backplane::fifo(sdio::Direction direction, uint8_t *data, uint32_t size) noexcept {
    test_clock_us += 50;
    if (!firmware->alive()) return false;
    auto &radio = *firmware;
    if (direction == sdio::Direction::Write) {
        radio.command(data);
        return true;
    }
    std::memset(data, 0, size);
    if (radio.read_offset >= radio.reading.size()) {
        if (!radio.ready()) return true;
        radio.reading = radio.frames.front().bytes;
        radio.frames.pop_front();
        radio.read_offset = 0;
    }
    const size_t count = std::min<size_t>(size, radio.reading.size() - radio.read_offset);
    std::memcpy(data, &radio.reading[radio.read_offset], count);
    radio.read_offset += size;
    return true;
}
} // namespace pectin::wifi

namespace {

struct Result {
    bool joined;
    bool transport_alive;
    std::vector<unsigned> scans;
    unsigned joins;
};

Result join(unsigned visible_from_scan, uint64_t channel_us, unsigned candidates) {
    Firmware radio;
    radio.visible_from_scan = visible_from_scan;
    radio.channel_us = channel_us;
    firmware = &radio;
    sdio::Bcm2712Host host;
    Backplane bus(host);
    ControlLink link(bus);
    host.begin_firmware_probe();
    (void)link.ready(0); // Allocates the buffers. The simulation has no ready mailbox.
    host.begin_firmware_probe();
    uint16_t channels[10];
    for (unsigned i = 0; i < candidates; ++i) channels[i] = static_cast<uint16_t>(kChannel100 + 4 * i);
    const uint8_t pmk[32]{};
    StationBss selected;
    const bool joined = link.join_native({kSsid, sizeof(kSsid)}, {}, kAnyBssid, selected, false, false,
                                         pmk, sizeof(pmk), false, nullptr, nullptr, nullptr, nullptr,
                                         channels, candidates);
    CHECK(!joined || same_bytes(selected.bssid, kBssid, sizeof(kBssid)));
    const bool alive = link.service();
    return {joined, alive, radio.scans, radio.joins};
}

void test_join_scans() {
    using Scans = std::vector<unsigned>;
    const auto first = join(1, 110000, 1);
    CHECK(first.joined && first.transport_alive && first.joins == 1 && first.scans == Scans({1}));
    const auto second = join(2, 110000, 1);
    CHECK(second.joined && second.scans == Scans({1, 1}));
    const auto full = join(3, 110000, 1);
    CHECK(full.joined && full.scans == Scans({1, 1, kAllChannels}));
}

void test_missing_network_keeps_transport() {
    for (const uint64_t channel_us : {80000u, 110000u, 160000u, 250000u}) {
        for (const unsigned candidates : {0u, 1u, 10u}) {
            const auto result = join(0, channel_us, candidates);
            CHECK(!result.joined && !result.joins && result.transport_alive);
            CHECK(std::count(result.scans.begin(), result.scans.end(), kAllChannels) == 1);
        }
    }
}

} // namespace

int main() {
    test_join_scans();
    test_missing_network_keeps_transport();
    std::puts("native Wi-Fi link tests passed");
}
