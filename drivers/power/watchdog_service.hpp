#pragma once
/* The service through which Apple's watchdogd restarts a Mac whose desktop or another important
 * part of macOS has stopped answering. */

namespace pectin::watchdog {

/* Call once the hardware watchdog's interrupt runs. launchd then starts watchdogd. */
void publish_service() noexcept;

/* From that interrupt. Panics when watchdogd is overdue. */
void enforce_checkins() noexcept;

}  // namespace pectin::watchdog
