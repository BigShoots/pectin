#include "card_queue.hpp"
#include <cassert>
#include <cstdio>
#include <cstring>

using namespace pectin;
using namespace pectin::sdhci;

struct Information {
    uint8_t bytes[2 * card::page]{};

    Information(unsigned length, unsigned count) { put(2, length, 2); bytes[4] = uint8_t(count); }
    void put(unsigned at, uint32_t value, unsigned size) {
        for (unsigned i = 0; i < size; ++i) bytes[at + i] = uint8_t(value >> 8 * i);
    }
    void extension(unsigned at, unsigned code, uint32_t address, unsigned next, unsigned sets = 1) {
        put(at, code, 2);
        put(at + 40, next, 2);
        bytes[at + 42] = uint8_t(sets);
        put(at + 44, address, 4);
    }
    card::Functions parse(unsigned size = 2 * card::page) const { return card::functions(bytes, size); }
};

static Information usual() {
    Information i(112, 2);
    i.extension(16, 1, 1 << 18, 64);
    i.extension(64, 2, 2 << 18 | 512, 0);
    return i;
}

static void general_information() {
    auto found = usual().parse(card::page);
    assert(found.power.valid && found.power.function == 1 && !found.power.offset);
    assert(found.performance.valid && found.performance.function == 2 && found.performance.offset == 512);
    static_assert(card::extension({2, 512, true}, card::queue_enable, 1) == (2u << 27 | 774u << 9));
    static_assert(card::extension({}, 0, 512) == 511);

    const auto refused = [](auto change, unsigned size = 2 * card::page) {
        auto i = usual();
        change(i);
        const auto f = i.parse(size);
        return !f.power.valid && !f.performance.valid;
    };
    assert(refused([](auto &i) { i.put(0, 1, 2); }));                       // unknown layout
    assert(refused([](auto &i) { i.put(2, 0, 2); }));
    assert(refused([](auto &i) { i.put(2, 1025, 2); }));
    assert(refused([](auto &i) { i.put(2, 0xffff, 2); }));
    assert(refused([](auto &i) { i.put(2, 600, 2); }, card::page));         // longer than what was read
    assert(refused([](auto &i) { i.put(2, 111, 2); }));                     // the last extension is cut off
    assert(refused([](auto &i) { i.put(16 + 40, 16, 2); }));                // a loop
    assert(refused([](auto &i) { i.put(16 + 40, 63, 2); }));                // overlapping extensions
    assert(refused([](auto &i) { i.put(16 + 40, 0xfff0, 2); }));
    assert(refused([](auto &i) { i.extension(64, 1, 1 << 18, 0); }));       // two power functions
    assert(refused([](auto &i) { i.extension(64, 2, 2 << 18 | 256, 0); })); // registers across a page
    assert(refused([](auto &i) { i.extension(16, 1, 1 << 18 | 510, 64); }));
    assert(refused([](auto &i) { i.extension(64, 2, 1u << 31, 0); }));

    auto two = usual();
    two.extension(64, 2, 2 << 18, 0, 2);                                    // not one register set
    assert(two.parse().power.valid && !two.parse().performance.valid);
    auto one = usual();
    one.bytes[4] = 1;
    assert(one.parse().power.valid && !one.parse().performance.valid);

    // Any content stays within the bytes that were read.
    uint32_t seed = 1;
    for (unsigned round = 0; round < 200000; ++round) {
        auto i = usual();
        for (unsigned n = 0; n < 4; ++n) {
            seed = seed * 1664525 + 1013904223;
            i.bytes[seed >> 8 & 127] = uint8_t(seed >> 24);
        }
        uint8_t exact[card::page];
        memcpy(exact, i.bytes, sizeof exact);
        const auto f = card::functions(exact, sizeof exact);
        assert(!f.performance.valid || !(f.performance.offset % card::page));
    }
}

static void support() {
    uint8_t power[card::page]{}, performance[card::page]{};
    power[card::power_status] = 0x10;
    performance[card::cache_support] = 1;
    assert(!card::queue_tasks(power, performance));
    performance[card::queue_depth] = 1;
    assert(card::queue_tasks(power, performance) == 2);
    performance[card::queue_depth] = 31;
    assert(card::queue_tasks(power, performance) == 32);
    performance[card::queue_depth] = 32;
    assert(!card::queue_tasks(power, performance));
    performance[card::queue_depth] = 31;
    performance[card::cache_support] = 0xfe;
    assert(!card::queue_tasks(power, performance));
    performance[card::cache_support] = 1;
    power[card::power_status] = 0xef;
    assert(!card::queue_tasks(power, performance));
}

static card::Identity made(unsigned maker, unsigned oem, unsigned revision, unsigned year, unsigned month,
                           const char *name = "CARD1") {
    const auto c = [&](int i) { return uint32_t(uint8_t(name[i])); };
    const uint32_t cid[4] = {0x12340000u | (year - 2000) << 4 | month, c(4) << 24 | revision << 16 | 0xabcd,
                             c(0) << 24 | c(1) << 16 | c(2) << 8 | c(3), maker << 16 | oem};
    return card::Identity(cid);
}

static void policy() {
    using sd::Queueing;
    const auto good = made(0xad, 0x4c53, 0x10, 2024, 9), other = made(0x03, 0x5344, 0x80, 2024, 1);
    assert(good.manufacturer == 0xad && good.oem == 0x4c53 && good.revision == 0x10 && good.year == 2024 &&
           good.month == 9 && good.name == 0x43415244);
    assert(card::may_queue(Queueing::trusted, good) && card::may_queue(Queueing::capable, good));
    assert(!card::may_queue(Queueing::off, good));
    assert(!card::may_queue(Queueing::trusted, other) && card::may_queue(Queueing::capable, other));

    assert(!card::trusted(made(0xad, 0x4c53, 0x0f, 2026, 1)));
    assert(!card::trusted(made(0xad, 0x4c54, 0x10, 2026, 1)));
    assert(!card::trusted(made(0x74, 0x4a60, 0x20, 2026, 3)));
    assert(card::trusted(made(0x74, 0x4a60, 0x20, 2026, 4)));
    assert(card::trusted(made(0x74, 0x4a60, 0x21, 2025, 1)));   // a newer revision counts before the date
    assert(!card::trusted(made(0x74, 0x4a60, 0x1f, 2027, 1)));  // hardware before firmware revision
    assert(card::trusted(made(0x74, 0x4a60, 0x20, 2027, 1)));   // year before month

    const auto bad = [](const card::Identity &c) { return !card::may_queue(Queueing::capable, c); };
    for (unsigned year = 2018; year < 2025; ++year) {
        assert(bad(made(0x9f, 0x5449, 0, year, 5)) == (year >= 2019 && year <= 2022));
        assert(bad(made(0x1b, 0x534d, 0, year, 5)) == (year == 2023));
        assert(bad(made(0x03, 0x5344, 0, year, 5)) == (year == 2019 || year == 2020));
    }
    assert(bad(made(0x12, 0x3456, 0, 2022, 2, "ASTC\0")) && !bad(made(0x12, 0x3456, 0, 2022, 3, "ASTC\0")));
    assert(!bad(made(0x12, 0x3456, 0, 2022, 2, "OTHER")));
}

int main() {
    general_information();
    support();
    policy();
    puts("PASS SD extension registers and queueing policy");
}
