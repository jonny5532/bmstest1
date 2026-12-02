#include "system.h"

#include "drivers/chip/nvm.h"
#include "drivers/sensors/ina228.h"
#include "sys/events/events.h"
#include "sys/logging/logging.h"
#include "config/limits.h"
#include "app/model.h"


// As the safety checks have it: in BMB slow mode the cells are read only
// every BMB3Y_SLOW_MODE_PERIOD_MS. Slow mode is never on while initializing.
#define CELL_VOLTAGE_STALE_MS(model) ((model)->cell_voltage_slow_mode ? \
    CELL_VOLTAGE_STALE_THRESHOLD_SLOW_MS : CELL_VOLTAGE_STALE_THRESHOLD_MS)

bool successfully_initialized(const bms_model_t *model) {
    // check we're getting readings from everything we need

    if(!millis_recent_enough(model->high_voltages.battery_millis, BATTERY_VOLTAGE_STALE_THRESHOLD_MS)) {
        return false;
    }

    if(!millis_recent_enough(model->high_voltages.output_millis, OUTPUT_VOLTAGE_STALE_THRESHOLD_MS)) {
        return false;
    }

    if(!millis_recent_enough(model->high_voltages.neg_contactor_millis, CONTACTOR_VOLTAGE_STALE_THRESHOLD_MS)) {
        return false;
    }

    if(!millis_recent_enough(model->high_voltages.pos_contactor_millis, CONTACTOR_VOLTAGE_STALE_THRESHOLD_MS)) {
        return false;
    }

#if IS_BMS_BOARD(REV1)
    if(!millis_recent_enough(model->high_voltages.link_millis, CONTACTOR_VOLTAGE_STALE_THRESHOLD_MS)) {
        return false;
    }
#endif

    if(!millis_recent_enough(model->current_millis, CURRENT_STALE_FAULT_THRESHOLD_MS)) {
        return false;
    }

    if(!millis_recent_enough(model->cell_voltage_millis, CELL_VOLTAGE_STALE_MS(model))) {
        return false;
    }

    if(!millis_recent_enough(model->temperature_millis, TEMPERATURE_STALE_THRESHOLD_MS(model))) {
        return false;
    }

    return true;
}

// How recently an event's check must have found its condition gone, for a
// fault reset. The slowest checks follow the cell reads, which in BMB slow
// mode come every BMB3Y_SLOW_MODE_PERIOD_MS; a check that stops altogether is
// caught by its readings' STALE event.
#define FAULT_RESET_CONDITION_MAX_AGE_MS CELL_VOLTAGE_STALE_THRESHOLD_SLOW_MS

// A person's request to leave FAULT without a restart. Clears the FATAL
// events only if every one of them can be cleared: its check has found its
// condition gone since it was last raised, and it isn't one that needs a
// restart (bms_event_needs_restart()). Otherwise clears nothing and says why.
// Returns whether the system may go to INACTIVE. Never closes anything.
static bool fault_reset(bms_model_t *model) {
    if(model->supervisor_millis != 0 && model->supervisor.state == SUP_STATE_LATCHED) {
        error_printf("Fault reset refused: the supervisor has latched (reasons 0x%04X) and stays so until the BMS restarts\n",
            model->supervisor.latch_reasons);
        return false;
    }

    if(model->calibration_sm.state != CALIBRATION_STATE_IDLE) {
        error_printf("Fault reset refused: a calibration is still running (state %d)\n",
            model->calibration_sm.state);
        return false;
    }

    if(!successfully_initialized(model)) {
        error_printf("Fault reset refused: not every reading is fresh (battery=%d output=%d neg=%d pos=%d current=%d cell=%d temp=%d)\n",
            millis_recent_enough(model->high_voltages.battery_millis, BATTERY_VOLTAGE_STALE_THRESHOLD_MS),
            millis_recent_enough(model->high_voltages.output_millis, OUTPUT_VOLTAGE_STALE_THRESHOLD_MS),
            millis_recent_enough(model->high_voltages.neg_contactor_millis, CONTACTOR_VOLTAGE_STALE_THRESHOLD_MS),
            millis_recent_enough(model->high_voltages.pos_contactor_millis, CONTACTOR_VOLTAGE_STALE_THRESHOLD_MS),
            millis_recent_enough(model->current_millis, CURRENT_STALE_FAULT_THRESHOLD_MS),
            millis_recent_enough(model->cell_voltage_millis, CELL_VOLTAGE_STALE_MS(model)),
            millis_recent_enough(model->temperature_millis, TEMPERATURE_STALE_THRESHOLD_MS(model)));
        return false;
    }

    bool refused = false;
    for(int i = 0; i < ERR_HIGHEST; i++) {
        if(bms_event_slots[i].level != LEVEL_FATAL) continue;

        if(bms_event_needs_restart(i)) {
            error_printf("Fault reset refused: %s can only be cleared by a restart\n", EVENT_TYPE_NAMES[i]);
            refused = true;
        } else if(!bms_event_condition_gone(i, FAULT_RESET_CONDITION_MAX_AGE_MS)) {
            // Some checks only run with each cell read (every ~41s in BMB
            // slow mode), so say when the event was last seen
            const bms_event_slot_t *slot = &bms_event_slots[i];
            if(slot->ok_at == 0) {
                error_printf("Fault reset refused: %s not found gone since it was last seen, %lus ago (Data 0x%016llX)\n",
                    EVENT_TYPE_NAMES[i], (unsigned long)((millis() - slot->timestamp) / 1000),
                    (unsigned long long)slot->data64);
            } else {
                error_printf("Fault reset refused: %s last found gone %lus ago, too long to trust\n",
                    EVENT_TYPE_NAMES[i], (unsigned long)((millis() - slot->ok_at) / 1000));
            }
            refused = true;
        }
    }
    if(refused) return false;

    for(int i = 0; i < ERR_HIGHEST; i++) {
        if(bms_event_slots[i].level == LEVEL_FATAL) {
            clear_fatal_bms_event(i);
        }
    }
    info_printf("Fault reset: inactive, contactors open\n");
    return true;
}


void system_sm_tick(bms_model_t *model) {
    system_sm_t *system_sm = &(model->system_sm);

    if(system_sm->state != SYSTEM_STATE_FAULT) {
        // Check for fatal events
        if(get_highest_event_level() == LEVEL_FATAL) {
            // Go straight to fault state
            model->operating = false; // TODO: avoid setting this if RESTARTING?
            nvm_schedule_save_persistent_fast(model);
            error_printf("FAULT due to fatal events:\n");
            for(int i = 0; i < ERR_HIGHEST; i++) {
                if(bms_event_slots[i].level == LEVEL_FATAL) {
                    error_printf("  %s: Count %u, Data 0x%016llX\n",
                        EVENT_TYPE_NAMES[i], bms_event_slots[i].count,
                        (unsigned long long)bms_event_slots[i].data64);
                }
            }
            state_transition((sm_t*)system_sm, SYSTEM_STATE_FAULT);
        }
    }

    if(model->system_req == SYSTEM_REQUEST_FAULT_RESET && system_sm->state != SYSTEM_STATE_FAULT) {
        // Nothing to reset; don't leave it pending
        model->system_req = SYSTEM_REQUEST_NULL;
        info_printf("Fault reset: not in fault\n");
    }

    switch(system_sm->state) {
        case SYSTEM_STATE_UNINITIALIZED:
            state_transition((sm_t*)system_sm, SYSTEM_STATE_INITIALIZING);
            break;
        case SYSTEM_STATE_INITIALIZING:
            if(successfully_initialized(model)) {
                // wait a few seconds for supervisor
                if(state_timeout((sm_t*)system_sm, 10000)) {
                    state_transition((sm_t*)system_sm, SYSTEM_STATE_INACTIVE);
                }
            } else if(state_timeout((sm_t*)system_sm, 10000)) {
                // TODO: raise a specific event too?
                error_printf("System init timeout: battery=%d output=%d neg=%d pos=%d current=%d cell=%d temp=%d\n",
                    millis_recent_enough(model->high_voltages.battery_millis, BATTERY_VOLTAGE_STALE_THRESHOLD_MS),
                    millis_recent_enough(model->high_voltages.output_millis, OUTPUT_VOLTAGE_STALE_THRESHOLD_MS),
                    millis_recent_enough(model->high_voltages.neg_contactor_millis, CONTACTOR_VOLTAGE_STALE_THRESHOLD_MS),
                    millis_recent_enough(model->high_voltages.pos_contactor_millis, CONTACTOR_VOLTAGE_STALE_THRESHOLD_MS),
                    millis_recent_enough(model->current_millis, CURRENT_STALE_THRESHOLD_MS),
                    millis_recent_enough(model->cell_voltage_millis, CELL_VOLTAGE_STALE_THRESHOLD_MS),
                    millis_recent_enough(model->temperature_millis, TEMPERATURE_STALE_THRESHOLD_MS(model)));
                state_transition((sm_t*)system_sm, SYSTEM_STATE_FAULT);
            }
            break;
        case SYSTEM_STATE_CALIBRATING:
            // TODO - use explicit set/clear flags rather than checking state?
            if(model->calibration_sm.state == CALIBRATION_STATE_IDLE) {
                // Calibration complete
                model->contactor_req = CONTACTORS_REQUEST_OPEN;
                state_transition((sm_t*)system_sm, SYSTEM_STATE_INACTIVE);
            } else if(state_timeout((sm_t*)system_sm, 120000)) {
                // Calibration timeout
                error_printf("System calibration timeout!\n");
                state_transition((sm_t*)system_sm, SYSTEM_STATE_FAULT);
            }
            break;
        case SYSTEM_STATE_INACTIVE:
            if(model->system_req == SYSTEM_REQUEST_RUN) {
                model->system_req = SYSTEM_REQUEST_NULL;
                model->operating = true;
                nvm_schedule_save_persistent_fast(model);
                state_transition((sm_t*)system_sm, SYSTEM_STATE_OPERATING);
            } else if(model->system_req == SYSTEM_REQUEST_CALIBRATE_OFFLINE_LONG) {
                model->system_req = SYSTEM_REQUEST_NULL;
                model->contactor_req = CONTACTORS_REQUEST_CALIBRATE;
                model->calibration_req = CALIBRATION_REQUEST_START_OFFLINE_LONG;
                state_transition((sm_t*)system_sm, SYSTEM_STATE_CALIBRATING);
            } else if(model->system_req == SYSTEM_REQUEST_CALIBRATE_OFFLINE_SHORT) {
                model->system_req = SYSTEM_REQUEST_NULL;
                model->calibration_req = CALIBRATION_REQUEST_START_OFFLINE_SHORT;
                state_transition((sm_t*)system_sm, SYSTEM_STATE_CALIBRATING);
            } else if(model->system_req == SYSTEM_REQUEST_CALIBRATE_ONLINE) {
                model->system_req = SYSTEM_REQUEST_NULL;
                model->calibration_req = CALIBRATION_REQUEST_START_ONLINE;
            } else if(model->system_req == SYSTEM_REQUEST_CALIBRATE_ISOLATION) {
                model->system_req = SYSTEM_REQUEST_NULL;
                model->calibration_req = CALIBRATION_REQUEST_START_ISOLATION;
                state_transition((sm_t*)system_sm, SYSTEM_STATE_CALIBRATING);
            }
            break;
        case SYSTEM_STATE_OPERATING:
            // Keep trying to close? (TODO: check failure count?)
            model->contactor_req = CONTACTORS_REQUEST_CLOSE;

            if(model->system_req == SYSTEM_REQUEST_STOP) {
                model->system_req = SYSTEM_REQUEST_NULL;
                // do we need a wait-for-open state?
                model->contactor_req = CONTACTORS_REQUEST_OPEN;
                model->operating = false;
                nvm_schedule_save_persistent_fast(model);
                state_transition((sm_t*)system_sm, SYSTEM_STATE_INACTIVE);
            } else if(model->system_req == SYSTEM_REQUEST_CALIBRATE_ONLINE) {
                model->system_req = SYSTEM_REQUEST_NULL;
                model->calibration_req = CALIBRATION_REQUEST_START_ONLINE;
            }
            break;
        case SYSTEM_STATE_FAULT:
            model->contactor_req = CONTACTORS_REQUEST_FORCE_OPEN;

            if(model->system_req == SYSTEM_REQUEST_FAULT_RESET) {
                model->system_req = SYSTEM_REQUEST_NULL;
                if(fault_reset(model)) {
                    // Drop a calibration requested while in FAULT, so
                    // nothing closes until asked anew
                    model->calibration_req = CALIBRATION_REQUEST_NULL;
                    model->contactor_req = CONTACTORS_REQUEST_OPEN;
                    state_transition((sm_t*)system_sm, SYSTEM_STATE_INACTIVE);
                }
            }
            break;
    }
}
