#pragma once

// Options:

// fixed length array with a slot for each event
//  - count number of occurences
//  - timestamp of last occurence
//  - adjustable level?
// a bit memory heavy, only stores one timestamp per event but does count
// repeats reliably, can have an external flag for current max level. harder
// to store event-specific data as it'll sit empty most of the time.

// ring buffer of events
//  - type
//  - timestamp
//  - level
//  - extra info
// more flexible, can store extra data per event, but events will eventually be rotated out.

// separate ring buffers for different event levels
//  - means old criticals won't get lost

// separate ring buffer for event timestamps+data?

// hmm, the fixed-event-list approach does require a sort, which is unideal.
// maybe we can do a lazy n^2 selection-sort.
// so could iterate list to start with, then selection-sort the remainder? (based on timestamp)
// should we ensure no two events have the same timestamp?

#include "../../sys/time/time.h"
#include "../../config/limits.h"

#include <stdint.h>

typedef struct {
    millis_t timestamp;
    union {
        uint8_t data8[8];
        uint16_t data16[4];
        uint32_t data32[2];
        uint64_t data64;
    };
    uint16_t count;
    uint16_t level;
    uint16_t accumulator;
    // For a FATAL event: when its check last found the condition gone (by
    // calling clear_bms_event()), if it has since the event was last raised;
    // 0 otherwise. Read by the fault reset (bms_event_condition_gone()).
    millis_t ok_at;
} bms_event_slot_t;

typedef enum {
    // Not in an error state
    LEVEL_NONE = 0,
    // Informational
    LEVEL_INFO = 1,
    // A cause for concern, but doesn't affect operation
    LEVEL_WARNING = 2,
    // Serious problem affecting operation, will trigger a fault state soon
    LEVEL_CRITICAL = 3,
    // In a fault state, operation ceases
    LEVEL_FATAL = 4
} bms_event_level_t;

// Pass a macro in as X to render the event list in different ways
//
// Format: X(name, level, escalate_after)
//
// where:
//  - name is the event name (ERR_ is prepended to the enum value)
//  - level is the initial event severity (although can escalate)
//  - escalate_after has different functions depending on level:
//    - for WARNING level events, it's the number of occurrences before
//      escalating to FATAL (zero means never escalate)
//    - for CRITICAL level events, it's the active time in milliseconds before
//      escalating to FATAL (zero means instant). Should be a multiple of 100ms.
//      Maximum 6553s.

// An event's ID (in the HMI's READ_EVENTS) is its place in this list, so
// adding, removing or moving one is a change to the HMI protocol: bump
// HMI_PROTOCOL_VERSION (protocols/hmi_serial/hmi_serial.h). The list is grouped
// by subsystem; within a group, limit events run from the lowest limit to the
// highest.

#define EVENT_TYPES(X)                                          \
    /* System */                                                \
    X(BOOT_NORMAL, LEVEL_INFO, 0)                               \
    X(BOOT_WATCHDOG, LEVEL_WARNING, 0)                          \
    X(LOOP_OVERRUN, LEVEL_WARNING, 0)                           \
    X(RESTARTING, LEVEL_FATAL, 0)                               \
    /* PCB revision strap doesn't match the board's revision */ \
    /* Data: (detected code << 16) | BMS_BOARD_REVISION      */ \
    X(BOARD_MISMATCH, LEVEL_FATAL, 0)                           \
    X(ESTOP_PRESSED, LEVEL_CRITICAL, 500)                       \
                                                                \
    /* Readings gone stale */                                   \
    X(SUPPLY_VOLTAGE_STALE, LEVEL_CRITICAL, 2000)               \
    X(BATTERY_VOLTAGE_STALE, LEVEL_CRITICAL, 2000)              \
    X(CURRENT_STALE, LEVEL_CRITICAL, 2000)                      \
    X(CELL_VOLTAGES_STALE, LEVEL_CRITICAL, CELL_VOLTAGES_STALE_ESCALATION_MS) \
    X(BATTERY_TEMPERATURE_STALE, LEVEL_CRITICAL, 20000)         \
                                                                \
    /* Supply voltages */                                       \
    X(SUPPLY_VOLTAGE_3V3_LOW, LEVEL_WARNING, 0)                 \
    X(SUPPLY_VOLTAGE_3V3_HIGH, LEVEL_WARNING, 0)                \
    X(SUPPLY_VOLTAGE_5V_LOW, LEVEL_WARNING, 0)                  \
    X(SUPPLY_VOLTAGE_5V_HIGH, LEVEL_WARNING, 0)                 \
    X(SUPPLY_VOLTAGE_12V_LOW, LEVEL_WARNING, 0)                 \
    X(SUPPLY_VOLTAGE_12V_HIGH, LEVEL_WARNING, 0)                \
    X(SUPPLY_VOLTAGE_CONTACTOR_VERY_LOW, LEVEL_CRITICAL, 5000)  \
    X(SUPPLY_VOLTAGE_CONTACTOR_LOW, LEVEL_WARNING, 0)           \
    X(SUPPLY_VOLTAGE_CONTACTOR_HIGH, LEVEL_WARNING, 0)          \
                                                                \
    /* Pack voltage and current */                              \
    X(BATTERY_VOLTAGE_VERY_LOW, LEVEL_CRITICAL, 1000)           \
    X(BATTERY_VOLTAGE_HIGH, LEVEL_WARNING, 0)                   \
    X(BATTERY_VOLTAGE_VERY_HIGH, LEVEL_CRITICAL, 1000)          \
    /* Checked against each cell read, so timed like the cells */ \
    X(VOLTAGE_MISMATCH, LEVEL_CRITICAL, CELL_VOLTAGE_FAULT_ESCALATION_MS) \
    X(LINK_VOLTAGE_MISMATCH, LEVEL_WARNING, 0)                  \
    X(FUSE_VOLTAGE_DROP_HIGH, LEVEL_CRITICAL, FUSE_DROP_FAULT_DELAY_MS) \
    X(OVERCURRENT_CHARGING, LEVEL_WARNING, 0)                   \
    X(OVERCURRENT_DISCHARGING, LEVEL_WARNING, 0)                \
                                                                \
    /* Cells */                                                 \
    X(CELL_VOLTAGE_VERY_LOW, LEVEL_CRITICAL, CELL_VOLTAGE_FAULT_ESCALATION_MS) \
    /* A cell below the soft minimum eventually escalates, */   \
    /* to stop a tiny discharge from depleting the pack.   */   \
    X(CELL_VOLTAGE_LOW, LEVEL_CRITICAL, CELL_VOLTAGE_LOW_ESCALATION_MS) \
    X(CELL_VOLTAGE_HIGH, LEVEL_WARNING, 0)                      \
    X(CELL_VOLTAGE_VERY_HIGH, LEVEL_CRITICAL, CELL_VOLTAGE_FAULT_ESCALATION_MS) \
    X(SOFT_CHARGE_BUFFER_EXCEEDED, LEVEL_CRITICAL, 1000)        \
    /* Data: up to 8 missing cell indices, lowest first, one */ \
    /* per byte from the LSB; unused bytes are 0xFF.          */ \
    X(CELL_MISSING, LEVEL_WARNING, 0)                           \
    /* A channel the cell map says is unpopulated reads above */ \
    /* SUPERVISOR_ABSENT_CHANNEL_MAX_mV, so a connected cell  */ \
    /* would go unchecked. Data: (physical channel << 16) | mV */ \
    X(ABSENT_CHANNEL_VOLTAGE, LEVEL_CRITICAL, CELL_VOLTAGE_FAULT_ESCALATION_MS) \
                                                                \
    /* Pack temperature */                                      \
    X(BATTERY_TEMPERATURE_VERY_LOW, LEVEL_CRITICAL, TEMPERATURE_FAULT_ESCALATION_MS) \
    X(BATTERY_TEMPERATURE_LOW, LEVEL_WARNING, 0)                \
    X(BATTERY_TEMPERATURE_HIGH, LEVEL_WARNING, 0)               \
    X(BATTERY_TEMPERATURE_VERY_HIGH, LEVEL_CRITICAL, TEMPERATURE_FAULT_ESCALATION_MS) \
    /* A thermistor the profile lists reads outside -40 to     */ \
    /* 115C (open or shorted), so the pack reads hot (and      */ \
    /* BATTERY_TEMPERATURE_VERY_HIGH is raised too). Data: bit */ \
    /* per faulty thermistor                                   */ \
    X(THERMISTOR_FAULT, LEVEL_CRITICAL, TEMPERATURE_FAULT_ESCALATION_MS) \
                                                                \
    /* BMBs */                                                  \
    X(BMB_READ_ERROR, LEVEL_WARNING, 0)                         \
    X(BMB_CRC_MISMATCH, LEVEL_WARNING, 0)                       \
    X(CELL_VOLTAGE_GLITCH, LEVEL_WARNING, 0)                    \
    /* Data: (0 thermistor / 1 BMB die) << 40 | index << 32 | */ \
    /* previous dC << 16 | new dC                             */ \
    X(BMB_TEMPERATURE_GLITCH, LEVEL_WARNING, 0)                 \
    X(BMB_PACK_MISMATCH, LEVEL_WARNING, 0)                      \
                                                                \
    /* Isolation */                                             \
    /* Open-contactor isolation below ISOLATION_LOW_OHMS_PER_V */ \
    /* (only once zeroed). Data: resistance in ohms           */ \
    X(ISOLATION_LOW, LEVEL_WARNING, 0)                          \
                                                                \
    /* Contactors */                                            \
    X(CONTACTOR_POS_STUCK_OPEN, LEVEL_WARNING, 20)              \
    X(CONTACTOR_POS_STUCK_CLOSED, LEVEL_CRITICAL, 0)            \
    X(CONTACTOR_NEG_STUCK_OPEN, LEVEL_WARNING, 20)              \
    X(CONTACTOR_NEG_STUCK_CLOSED, LEVEL_CRITICAL, 0)            \
    X(CONTACTOR_PRE_STUCK_OPEN, LEVEL_CRITICAL, 0)              \
    X(CONTACTOR_PRE_STUCK_CLOSED, LEVEL_CRITICAL, 0)            \
    X(CONTACTOR_PRECHARGE_VOLTAGE_TOO_HIGH, LEVEL_CRITICAL, 0)  \
    X(CONTACTOR_PRECHARGE_CURRENT_TOO_HIGH, LEVEL_CRITICAL, 0)  \
    X(CONTACTOR_POS_UNEXPECTED_OPEN, LEVEL_WARNING, 0)          \
    X(CONTACTOR_NEG_UNEXPECTED_OPEN, LEVEL_WARNING, 0)          \
    X(CONTACTOR_CLOSING_FAILED, LEVEL_WARNING, 20)              \
    /* Closing held off: the supervisor isn't enabling the   */ \
    /* contactor drivers. Data: see supervisor_event_data()  */ \
    X(SUPERVISOR_NOT_ENABLED, LEVEL_WARNING, 0)                 \
    /* The supervisor cut the contactor drivers while the    */ \
    /* contactors were being driven                          */ \
    X(SUPERVISOR_DISABLED_CONTACTORS, LEVEL_CRITICAL, 0)        \
                                                                \
    /* Inverter */                                              \
    X(INVERTER_DETECTED, LEVEL_INFO, 0)


typedef enum {
#define X(name, _1, _2) ERR_##name,
    EVENT_TYPES(X)
#undef X
    ERR_HIGHEST
} bms_event_type_t;


void record_bms_event(bms_event_type_t event_type, uint64_t data, bool repeat);
void clear_bms_event(bms_event_type_t type);

// Fault reset (operator request, see system.c). A FATAL event stays latched
// whatever its check finds later; these let a person clear one whose
// condition has gone, without a restart.

// Whether a FATAL event can only be cleared by restarting the BMS.
bool bms_event_needs_restart(bms_event_type_t type);
// Whether the event's check has found its condition gone since the event was
// last raised, no longer than max_age_ms ago.
bool bms_event_condition_gone(bms_event_type_t type, millis_t max_age_ms);
// Clears a FATAL event regardless. Only for the fault reset, after the checks
// above.
void clear_fatal_bms_event(bms_event_type_t type);
void print_bms_events();
uint16_t get_highest_event_level();
void events_tick();

extern const char* EVENT_TYPE_NAMES[];
extern const char* EVENT_LEVELS[];

extern bms_event_slot_t bms_event_slots[];

static inline int16_t get_event_count(bms_event_type_t type) {
    if(type >= ERR_HIGHEST) return 0;
    return bms_event_slots[type].count;
}

// Gets the current level of the specified event type.
static inline bms_event_level_t get_event_level(bms_event_type_t type) {
    if(type >= ERR_HIGHEST) return LEVEL_NONE;
    return (bms_event_level_t)bms_event_slots[type].level;
}

// Logs an event of the specified type with the provided data. Once raised,
// subsequent calls will not increase the count.
static inline void raise_bms_event(bms_event_type_t type, uint64_t data) {
    record_bms_event(type, data, false);
}

// Logs an event of the specified type with the provided data. Each call
// will increase the count.
static inline void count_bms_event(bms_event_type_t type, uint64_t data) {
    record_bms_event(type, data, true);
}

// Checks whether the first argument is true.
// If not, logs an event of the specified type and level, with the provided data.
// If the condition is true, clears any existing event of that type.
// Returns the value of the condition.
static inline bool confirm(bool success, bms_event_type_t event_type, uint64_t data) {
    if(!success) {
        raise_bms_event(
            event_type,
            data
        );
    } else {
        clear_bms_event(event_type);
    }

    return success;
}

// Like confirm(), but only logs/clears the event if do_confirm is true.
static inline bool check_or_confirm(bool success, bool do_confirm, bms_event_type_t event_type, uint64_t data) {
    if(do_confirm) return confirm(success, event_type, data);
    return success;
}
