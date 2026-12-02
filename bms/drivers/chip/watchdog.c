#include "config/limits.h"
#include "sys/events/events.h"
#include "sys/logging/logging.h"

#include "hardware/watchdog.h"
#include "hardware/structs/watchdog.h"
#include "pico/stdlib.h"

#include <stdio.h>

// Scratch register 4 as watchdog_enable() left it. watchdog_reboot() rewrites
// it (0, or its own magic for a reboot to an address), so a change means a
// reboot has been armed: by the USB reset interface's "restart into flash"
// request (picotool reboot), for one.
static uint32_t enabled_scratch4;
static bool reboot_pending;

void init_watchdog() {
    bool was_watchdog = watchdog_enable_caused_reboot();

    if(was_watchdog) {
        // Give time to switch to programming mode in case we're stuck in a reboot loop
        sleep_ms(3000);
    }

    watchdog_enable(BMS_WATCHDOG_TIMEOUT_MS, 0); // second arg enables pause on debug
    enabled_scratch4 = watchdog_hw->scratch[4];

    if (was_watchdog) {
        warning_printf("Rebooted by Watchdog!\n");
        count_bms_event(ERR_BOOT_WATCHDOG, 0);
    } else {
        info_printf("Clean boot\n");
        count_bms_event(ERR_BOOT_NORMAL, 0);
    }
}

void feed_watchdog(void) {
    if(reboot_pending || watchdog_hw->scratch[4] != enabled_scratch4) {
        // watchdog_reboot() loaded its short delay as the reload value, so
        // feeding it would put the reboot off for ever. Let it expire.
        if(!reboot_pending) {
            reboot_pending = true;
            warning_printf("Reboot requested through the watchdog: restarting\n");
        }
        return;
    }
    watchdog_update();
}
