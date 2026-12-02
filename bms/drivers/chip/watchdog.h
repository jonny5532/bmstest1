void init_watchdog();
// Feeds the watchdog, unless a reboot has been armed through it
// (watchdog_reboot()), which it then lets happen.
void feed_watchdog(void);
