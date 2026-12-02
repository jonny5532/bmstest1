#include "events.h"
#include "../../lib/math.h"
#include "sys/logging/logging.h"

#include <stdio.h>

const char* EVENT_TYPE_NAMES[] = {
#define X(name, _1, _2) #name,
    EVENT_TYPES(X)
#undef X
};

const bms_event_level_t EVENT_TYPE_LEVELS[] = {
#define X(_1, level, _2) level,
    EVENT_TYPES(X)
#undef X
};

// Leeway times in deciseconds (tenths of a second)
const uint16_t EVENT_TYPE_LEEWAY[] = {
#define X(_1, level, leeway) ((level==LEVEL_WARNING) ? leeway : leeway/100),
    EVENT_TYPES(X)
#undef X
};

const char* EVENT_LEVELS[] = {
    "NONE",
    "INFO",
    "WARNING",
    "CRITICAL",
    "FATAL"
};

bms_event_slot_t bms_event_slots[ERR_HIGHEST] = {0};
uint16_t bms_event_log_next_index = 0;

uint16_t highest_level = LEVEL_NONE;

uint16_t get_highest_event_level() {
    return highest_level;
}

static void recalculate_highest_level() {
    highest_level = LEVEL_NONE;
    for(int i = 0; i < ERR_HIGHEST; i++) {
        if (bms_event_slots[i].level > highest_level) {
            highest_level = bms_event_slots[i].level;
        }
    }
}

void record_bms_event(bms_event_type_t type, uint64_t data, bool repeat) {
    if (type >= ERR_HIGHEST) return;

    bms_event_slot_t *slot = &bms_event_slots[type];
    millis_t now = millis();

    slot->timestamp = now;
    slot->data64 = data;
    // The condition is back (or still there)
    slot->ok_at = 0;
    if(slot->level == LEVEL_NONE || repeat) {
        // Only increment count if new event or repeating
        slot->count = sadd_u16(slot->count, 1);
    }

    bms_event_level_t new_level = EVENT_TYPE_LEVELS[type];

    if(new_level == LEVEL_WARNING && EVENT_TYPE_LEEWAY[type] > 0 && slot->count >= EVENT_TYPE_LEEWAY[type]) {
        // Escalate if warning event has occurred too many times
        new_level = LEVEL_FATAL;
    }

    if(slot->level < new_level) {
        slot->level = new_level;
        recalculate_highest_level();
        info_printf("Event %s raised: Level %s, Count %u, Data 0x%016llX\n",
            EVENT_TYPE_NAMES[type], EVENT_LEVELS[new_level], slot->count, (unsigned long long)data);
    }
}

void clear_bms_event(bms_event_type_t type) {
    if (type >= ERR_HIGHEST) return;

    bms_event_slot_t *slot = &bms_event_slots[type];
    if(slot->level == LEVEL_FATAL) {
        // Can't clear a fatal event, but note that its condition has gone,
        // for a fault reset (0 means not seen, so avoid it)
        millis_t now = millis();
        slot->ok_at = now ? now : 1;
        return;
    }

    if(slot->level != LEVEL_NONE) {
        info_printf("Event %s cleared: was Level %s, Count %u\n",
            EVENT_TYPE_NAMES[type], EVENT_LEVELS[slot->level], slot->count);
        slot->level = LEVEL_NONE;
        recalculate_highest_level();
    }
}

bool bms_event_needs_restart(bms_event_type_t type) {
    switch(type) {
        // Raised once at boot, or for a restart: no check ever clears them
        case ERR_RESTARTING:
        case ERR_BOARD_MISMATCH:
        // Contactor faults. Each one is a contactor, its auxiliary or drive,
        // or the precharge path failing (welded, not closing, precharge not
        // reaching the output voltage or not limiting the current). They are
        // only checked while the contactors are being driven, so they can't
        // be re-checked with the contactors open, and the next close would
        // be the test. Someone should look first.
        case ERR_CONTACTOR_POS_STUCK_OPEN:
        case ERR_CONTACTOR_POS_STUCK_CLOSED:
        case ERR_CONTACTOR_NEG_STUCK_OPEN:
        case ERR_CONTACTOR_NEG_STUCK_CLOSED:
        case ERR_CONTACTOR_PRE_STUCK_OPEN:
        case ERR_CONTACTOR_PRE_STUCK_CLOSED:
        case ERR_CONTACTOR_PRECHARGE_VOLTAGE_TOO_HIGH:
        case ERR_CONTACTOR_PRECHARGE_CURRENT_TOO_HIGH:
        case ERR_CONTACTOR_CLOSING_FAILED:
        // A blown or failing fuse. Only measured while closed: the check
        // reports it gone as soon as the contactors open.
        case ERR_FUSE_VOLTAGE_DROP_HIGH:
        // The supervisor cut the contactor drivers under the BMS. It latches
        // too, until the BMS restarts.
        case ERR_SUPERVISOR_DISABLED_CONTACTORS:
        // A cell went past its hard limit for seconds: the cell may be
        // damaged (plating above, copper dissolution below), so it wants a
        // person's look, not a remote reset
        case ERR_CELL_VOLTAGE_VERY_LOW:
        case ERR_CELL_VOLTAGE_VERY_HIGH:
            return true;
        default:
            return false;
    }
}

bool bms_event_condition_gone(bms_event_type_t type, millis_t max_age_ms) {
    if (type >= ERR_HIGHEST) return false;

    const bms_event_slot_t *slot = &bms_event_slots[type];
    return slot->ok_at != 0 && (millis_t)(millis() - slot->ok_at) <= max_age_ms;
}

void clear_fatal_bms_event(bms_event_type_t type) {
    if (type >= ERR_HIGHEST) return;

    bms_event_slot_t *slot = &bms_event_slots[type];
    if(slot->level != LEVEL_NONE) {
        info_printf("Event %s cleared by fault reset: was Level %s, Count %u, Data 0x%016llX\n",
            EVENT_TYPE_NAMES[type], EVENT_LEVELS[slot->level], slot->count,
            (unsigned long long)slot->data64);
        slot->level = LEVEL_NONE;
        slot->ok_at = 0;
        recalculate_highest_level();
    }
}

void print_bms_events() {
    for(int i = 0; i < ERR_HIGHEST; i++) {
        bms_event_slot_t *slot = &bms_event_slots[i];
        if (slot->count > 0) {
            debug_printf("Event %s: Level %s, Count %u, Last Timestamp %" PRIu32 ", Data 0x%016llX\n",
                   EVENT_TYPE_NAMES[i], EVENT_LEVELS[slot->level], slot->count, slot->timestamp, (unsigned long long)slot->data64);
        }
    }
}

millis_t last_tick_at;
void events_tick() {
    millis_t now = millis();
    // Get elapsed time in deciseconds
    uint16_t elapsed_ds = (now - last_tick_at)/100;
    // Update last tick time by the truncated elapsed time (to avoid drift)
    last_tick_at += elapsed_ds * 100;

    bool escalated = false;
    for(int i = 0; i < ERR_HIGHEST; i++) {
        bms_event_slot_t *slot = &bms_event_slots[i];
        if(EVENT_TYPE_LEVELS[i] != LEVEL_CRITICAL) {
            // Only critical type events can escalate
            continue;
        }

        uint16_t max_accumulator = EVENT_TYPE_LEEWAY[i];
        if(slot->level == LEVEL_CRITICAL) {
            // event currently critical, increment the accumulator
            if(sadd_u16(slot->accumulator, elapsed_ds) >= max_accumulator) {
                // we've hit the leeway limit, escalate
                slot->accumulator = max_accumulator;
                slot->level = LEVEL_FATAL;
                escalated = true;
                info_printf("Event %s escalated: Level %s, Data 0x%016llX\n",
                    EVENT_TYPE_NAMES[i], EVENT_LEVELS[LEVEL_FATAL], (unsigned long long)slot->data64);
            } else {
                // just increment
                slot->accumulator += elapsed_ds;
            }
        } else {
            // event noncritical, or already fatal, decrement accumulator
            slot->accumulator = ssub_u16(slot->accumulator, elapsed_ds);
        }
    }

    if(escalated) recalculate_highest_level();
}
