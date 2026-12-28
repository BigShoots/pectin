#pragma once
/* The hardware watchdog of the Raspberry Pi 5: it restarts the board when macOS stops completely.
 *
 * The power manager counts down from 15 seconds and resets the chip at zero. As on a Mac, an
 * interrupt refills the countdown at regular intervals, not a thread, so a busy kernel can't miss
 * it. The interrupt comes from a compare channel of the BCM2712 system timer. */

#include <stdint.h>

namespace pectin::watchdog {

/* Power manager. It ignores writes without the password. */
inline constexpr uint64_t kPowerPhys = 0x107d200000ULL;
inline constexpr uint32_t kPassword = 0x5a000000u;
inline constexpr uint32_t kControl = 0x1cu;
inline constexpr uint32_t kCountdown = 0x24u;         /* 20 bits, 65536 ticks per second */
inline constexpr uint32_t kActionMask = 0x30u;
inline constexpr uint32_t kFullReset = 0x20u;
inline constexpr uint32_t kLimit = 15u << 16;

/* System timer at 1 MHz. Channel 3 is free. XNU's PL031 driver, which reads this page as its clock,
 * writes to channels 0 and 1. */
inline constexpr uint64_t kTimerPhys = 0x107c003000ULL;
inline constexpr uint32_t kStatus = 0x00u;            /* write 1 to clear a match */
inline constexpr uint32_t kCounter = 0x04u;
inline constexpr uint32_t kCompare = 0x18u;
inline constexpr uint32_t kMatch = 1u << 3;
inline constexpr uint32_t kIntId = 99u;               /* GIC SPI 67 */
inline constexpr uint32_t kPeriodUs = 5000000u;

template<class Registers>
class Watchdog {
    Registers power_{}, timer_{};
    uint32_t ticks_ = 0, writers_ = 0;
    bool armed_ = false, stopped_ = false;

    /* Either stop() sees this writer and waits, or the writer sees that it was stopped. */
    void refill(bool arm) noexcept {
        __atomic_fetch_add(&writers_, 1u, __ATOMIC_SEQ_CST);
        if (!__atomic_load_n(&stopped_, __ATOMIC_SEQ_CST)) {
            power_.wr32(kCountdown, kPassword | kLimit);
            if (arm) {
                const uint32_t control = power_.rd32(kControl) & 0x00ffffffu & ~kActionMask;
                power_.wr32(kControl, kPassword | control | kFullReset);
                __atomic_store_n(&armed_, true, __ATOMIC_RELEASE);
            }
        }
        __atomic_fetch_sub(&writers_, 1u, __ATOMIC_SEQ_CST);
    }

public:
    Registers &power() noexcept { return power_; }
    Registers &timer() noexcept { return timer_; }
    uint32_t ticks() const noexcept { return __atomic_load_n(&ticks_, __ATOMIC_ACQUIRE); }
    bool armed() const noexcept { return __atomic_load_n(&armed_, __ATOMIC_ACQUIRE); }

    void schedule(uint32_t us) noexcept {
        timer_.wr32(kStatus, kMatch);
        timer_.wr32(kCompare, timer_.rd32(kCounter) + us);
        (void)timer_.rd32(kStatus);     /* the line is low before the handler returns */
    }

    /* Whether the firmware has started the countdown. */
    bool running() noexcept { return power_.rd32(kControl) & kFullReset; }

    /* In the interrupt. Without a refill, the Pi restarts when the countdown ends. */
    void tick(bool wanted) noexcept {
        schedule(kPeriodUs);
        if (armed() && wanted) refill(false);
        __atomic_fetch_add(&ticks_, 1u, __ATOMIC_RELEASE);
    }

    void arm() noexcept { refill(true); }

    /* Before the firmware restarts the board or turns it off. It uses the same countdown with a few
     * microseconds, and a refill from another core would put that off. The countdown keeps running,
     * so the board also restarts if the firmware never gets there. A core that failed during a
     * refill must not hold this up. */
    void stop() noexcept {
        __atomic_store_n(&stopped_, true, __ATOMIC_SEQ_CST);
        const uint32_t begin = timer_.rd32(kCounter);
        while (__atomic_load_n(&writers_, __ATOMIC_SEQ_CST) && timer_.rd32(kCounter) - begin < 1000u) {}
    }
};

/* Refills a countdown that the firmware has started, which config.txt asks for with
 * kernel_watchdog_timeout or dtparam=watchdog. With an open_timeout other than 0, the refills end after
 * that many seconds unless watchdogd has checked in. */
void take_over(uint32_t open_timeout) noexcept;

/* Starts the watchdog if the firmware hasn't, and the service for watchdogd. */
void start() noexcept;

}  // namespace pectin::watchdog
