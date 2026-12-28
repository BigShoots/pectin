#include "watchdog.hpp"

#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <vector>

using namespace pectin::watchdog;

namespace {

struct Write { uint32_t offset, value; };

// The registers of one block. The counter runs on while stop() waits.
struct Block {
    uint32_t values[16]{};
    std::vector<Write> writes;
    void (*on_write)(uint32_t) = nullptr;

    void wr32(uint32_t offset, uint32_t value) {
        if (on_write) on_write(offset);
        writes.push_back({offset, value});
        values[offset / 4] = value;
    }
    uint32_t rd32(uint32_t offset) { return offset == kCounter ? values[1] += 7 : values[offset / 4]; }
};
using Dog = Watchdog<Block>;

Dog *running;

void test_not_armed_by_itself() {
    Dog dog;
    dog.schedule(1000);
    for (int i = 0; i < 5; ++i) dog.tick();
    assert(dog.ticks() == 5 && !dog.armed() && dog.power().writes.empty());
}

void test_interrupt() {
    Dog dog;
    dog.timer().values[1] = 0xffffff00u;      // the counter overflows every 71 minutes
    dog.tick();
    const auto &writes = dog.timer().writes;
    assert(writes.size() == 2 && writes[0].offset == kStatus && writes[0].value == kMatch);
    assert(writes[1].offset == kCompare && writes[1].value == 0xffffff00u + 7u + kPeriodUs);
    static_assert(kPeriodUs == 5000000 && kIntId == 32 + 67);
}

void test_countdown() {
    static_assert(kLimit / 65536 == 15 && kLimit < 1u << 20);
    static_assert(2ull * kPeriodUs < 15000000);     // one late interrupt does no harm
    Dog dog;
    dog.power().values[kControl / 4] = 0x112u;      // another action is selected
    dog.arm();
    const auto &writes = dog.power().writes;
    // The full countdown first: arming with an old value could reset at once.
    assert(writes.size() == 2 && writes[0].offset == kCountdown && writes[0].value == 0x5a0f0000u);
    assert(writes[1].offset == kControl && writes[1].value == 0x5a000122u && dog.armed());
    dog.tick();
    assert(writes.size() == 3 && writes[2].offset == kCountdown && writes[2].value == 0x5a0f0000u);
}

void test_stop_is_final() {
    Dog dog;
    dog.arm();
    dog.stop();
    const auto before = dog.power().writes.size();
    dog.tick();
    dog.arm();
    dog.stop();
    // The countdown isn't touched again and not turned off either.
    assert(dog.power().writes.size() == before);

    Dog early;
    early.stop();
    early.arm();
    assert(early.power().writes.empty() && !early.armed());
}

// A core that never finishes its refill can delay a restart by a millisecond only.
void test_stop_is_bounded() {
    Dog dog;
    dog.arm();
    running = &dog;
    dog.power().on_write = [](uint32_t) {
        const uint32_t begin = running->timer().values[1];
        running->stop();
        const uint32_t waited = running->timer().values[1] - begin;
        assert(waited >= 1000 && waited < 1100);
    };
    dog.tick();
}

}  // namespace

int main() {
    test_not_armed_by_itself();
    test_interrupt();
    test_countdown();
    test_stop_is_final();
    test_stop_is_bounded();
    puts("[WATCHDOG-TEST] PASS");
}
