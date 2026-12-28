#include "boot_device.hpp"
#include "power_supply.hpp"
#include "supply_tree.hpp"
#include "vma2_kpi.hpp"

extern "C" pectin::IOService *kpi_IOPMPowerSource_powerSource();

namespace pectin::supply {
namespace {
void put(OSDictionary *details, const char *key, OSObject *value) noexcept {
    if (!value) return;
    kpi_OSDictionary_setObject(details, key, value);
    kpi_OSObject_release(value);
}
} // namespace

// powerd reads AdapterDetails from Apple's IOPMPowerSource. Without a battery it takes nothing else from it, so
// the energy settings stay those of a desktop Mac.
void publish() noexcept {
    const uint32_t current = bootdev::supply_current();
    if (!current) return;
    auto *entry = kpi_IOBSDRegistryEntryForDeviceTree("/arm-io/usb-c");
    auto *provider = entry ? static_cast<IOService *>(kpi_OSMetaClassBase_metaCast(entry, "IOService")) : nullptr;
    auto *source = provider ? kpi_IOPMPowerSource_powerSource() : nullptr;
    auto *details = source ? kpi_OSDictionary_withCapacity(4) : nullptr;
    if (!details) return;
    put(details, "Watts", kpi_OSNumber_withNumber(watts(current), 32));
    put(details, "Current", kpi_OSNumber_withNumber(current, 32));
    put(details, "AdapterVoltage", kpi_OSNumber_withNumber(volts * 1000, 32));
    put(details, "Description", kpi_OSString_withCString("5 V power supply"));
    kpi_IORegistryEntry_setPropObj(source, "AdapterDetails", reinterpret_cast<OSObject *>(details));
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(details));
    kpi_IORegistryEntry_setPropBool(source, "BatteryInstalled", false);
    kpi_IORegistryEntry_setPropBool(source, "ExternalConnected", true);
    if (kpi_IOService_attach(source, provider)) kpi_IOService_registerService(source, 0);
}
} // namespace pectin::supply
