#include "watchdog.hpp"
#include "vma2_kpi.hpp"
#include "watchdog_service.hpp"

namespace pectin::watchdog {
namespace {

Watchdog<MmioRegion> dog;
PlatformHaltFn next_halt;

void interrupt(OSObject *, void *, IOService *, int) noexcept {
    dog.tick();
    enforce_checkins();
}

int halt(unsigned type) noexcept {
    dog.stop();
    return next_halt(type);
}

int64_t relay(bool enable) noexcept {
    register uint64_t x0 __asm__("x0") = 0x77770008ULL;
    register uint64_t x1 __asm__("x1") = kIntId;
    register uint64_t x2 __asm__("x2") = enable ? 1u : 0u;
    __asm__ volatile("hvc #0" : "+r"(x0) : "r"(x1), "r"(x2) : "memory");
    return static_cast<int64_t>(x0);
}

bool start_timer() noexcept {
    IORegistryEntry *entry = kpi_IOBSDRegistryEntryForDeviceTree("/arm-io/watchdog");
    if (!entry) return false;
    auto *nub = static_cast<IOService *>(kpi_OSMetaClassBase_metaCast(entry, "IOService"));
    if (!nub || kpi_IOService_registerInterrupt(nub, 0, reinterpret_cast<OSObject *>(nub), interrupt, nullptr) !=
                    kIOReturnSuccess) {
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(entry));
        return false;
    }
    dog.schedule(1000u);
    if (kpi_IOService_enableInterrupt(nub, 0) == kIOReturnSuccess && relay(true) == 0) {
        for (unsigned ms = 0; ms < 100u && !dog.ticks(); ++ms) kpi_IOSleep(1u);
        if (dog.ticks()) return true;
    }
    (void)kpi_IOService_unregisterInterrupt(nub, 0);
    return false;
}

}  // namespace

void start() noexcept {
    if (dog.armed()) return;    /* XNU looks for the disk again if it can't mount it */
    /* XNU calls this pointer to restart or to turn off. ApplePSCI, which asks the firmware, put itself
     * there the same way. The countdown starts only once the interrupt that refills it has arrived. */
    next_halt = kpi_PE_halt_restart;
    if (!next_halt || !dog.power().map(kPowerPhys, 0x28u) || !dog.timer().map(kTimerPhys, 0x1cu) || !start_timer()) {
        klog("[pectin:watchdog] off: the Pi won't restart by itself after a freeze\n");
        return;
    }
    __atomic_store_n(&kpi_PE_halt_restart, halt, __ATOMIC_RELEASE);
    dog.arm();
    klog("[pectin:watchdog] on: restarts the Pi 15 s after a freeze\n");
    publish_service();
}

}  // namespace pectin::watchdog
