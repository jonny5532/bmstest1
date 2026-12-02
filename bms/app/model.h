#pragma once

#include "sys/time/time.h"
#include "drivers/bmb3y/bmb3y.h"
#include "app/calibration/calibration.h"
#include "app/battery/balancing.h"
#include "app/state_machines/contactors.h"
#include "app/state_machines/system.h"
#include "app/estimators/ekf.h"
#include "app/estimators/ocv_learn.h"
#include "app/estimators/lifetime.h"
#include "config/limits.h"
#include "lib/math.h"
#include "lib/persist.h"
#include "shared/cell_map.h"
#include "shared/supervisor_protocol.h"

#include <stdint.h>
#include <stdio.h>

// How many raw thermistor words stored per BMB
#define BMB_RAW_TEMP_WORDS 3

// Persistent data (saved to NVM as raw bytes) 
// These are naturally aligned but unpadded, so you will need to manually add
// any necessary padding as reserved fields to maintain the layout (the compiler
// will enforce this via the PERSIST_BEGIN and PERSIST_END macros).

PERSIST_BEGIN

// 'Fast' persistent data (saved frequently)

typedef struct {
    uint32_t unused_capacity_mC; // was the capacity, which init overwrote from the profile at every
                                 // boot; now actual_capacity_mC in the slow data. Kept for the layout.
    float charge_used_Ah; // charge used in Ah
    bool operating; // Whether BMS should resume operating if restarted
    uint8_t reserved_9[3]; // compiler padding in older firmware, saved as whatever was there: don't reuse
    float current_bias_A; // current sensor bias learned by the SoC EKF

    // Lifetime throughput, bias-corrected (app/estimators/lifetime.h).
    uint32_t lifetime_charged_mAh;
    uint32_t lifetime_discharged_mAh;
    uint32_t lifetime_charged_Wh;
    uint32_t lifetime_discharged_Wh;
} bms_model_persistent_fast_t;

static const uint32_t BMS_MODEL_PERSISTENT_FAST_VERSION = 1;

// 'Slow' persistent data (saved infrequently)

typedef struct {
    // ADS1115 voltage calibration
    float battery_voltage_mul;
    float output_voltage_mul;
    float neg_contactor_mul;
    float neg_contactor_offset_mV;
    float pos_contactor_mul;

    // Current calibration
    int32_t current_offset;
} calibration_data_t;

typedef struct {
    calibration_data_t;

    uint16_t user_charge_current_limit_dA; // in 0.1A units, +1 offset (0 means inactive)
    uint16_t user_discharge_current_limit_dA; // in 0.1A units, +1 offset (0 means inactive)

    uint16_t cell_voltage_soft_min_mV;
    uint16_t cell_voltage_soft_max_mV;

    // User-configured working voltage range (zero for defaults)
    uint16_t cell_voltage_working_min_mV;
    uint16_t cell_voltage_working_max_mV;

    // Inverter voltage limit offsets (to account for discrepancies between BMS and inverter readings)
    // These values will increase the voltage limits sent to the inverter
    int16_t pack_voltage_limit_upper_offset_dV; // in 0.1V units
    int16_t pack_voltage_limit_lower_offset_dV; // in 0.1V units

    // Inverter SoC scaling
    int16_t soc_scaling_min; // in 0.01% units
    int16_t soc_scaling_max; // in 0.01% units

    // Balancing configuration
    uint32_t auto_balancing_period_ms;     // How long to wait between auto-balancing sessions. Zero to disable balancing.
    uint16_t balancing_periods_per_mV;     // How many balancing periods per mV
    uint16_t balance_min_offset_mV;        // Minimum voltage difference to balance
    uint16_t minimum_balancing_voltage_mV; // Minimum cell voltage to allow balancing
    uint16_t balancing_start_voltage_mV;   // Start balancing when highest cell reaches this voltage

    // Rev1 board calibration
    float pos_contactor_offset_mV; // offset for the direct pos contactor channel
    float link_voltage_mul;

    // Pack capacity used by the SOC estimator (mC)
    uint32_t actual_capacity_mC;

    // Isolation monitor zero in ADC counts, as calibrated
    float isolation_zero_counts;

    // Rev1: the pack voltage (cell sum, V) when pos_contactor_offset_mV was
    // calibrated. The offset comes from a mismatch between two dividers that
    // both sit at the pack voltage, so it scales with it. Zero in a save from
    // before this field: the offset is then used as it is, as before.
    float pos_contactor_offset_pack_V;

} bms_model_persistent_slow_t;

PERSIST_END


static const uint32_t BMS_MODEL_PERSISTENT_SLOW_VERSION = 2;

typedef struct supply_voltages {
    int32_t voltage_3V3_mV;
    millis_t voltage_3V3_millis;
    int32_t voltage_5V_mV;
    millis_t voltage_5V_millis;
    int32_t voltage_12V_mV;
    millis_t voltage_12V_millis;
    int32_t voltage_contactor_mV;
    millis_t voltage_contactor_millis;
} supply_voltages_t;

typedef struct high_voltages {
    float battery;
    float battery_deviation;
    millis_t battery_millis;
    float output;
    float output_deviation;
    millis_t output_millis;
    float pos_contactor;
    float pos_contactor_deviation;
    millis_t pos_contactor_millis;
    float neg_contactor;
    float neg_contactor_deviation;
    millis_t neg_contactor_millis;

    // Rev1 boards only
    // Link rail voltage (Link+ to Link-)
    float link;
    float link_deviation;
    millis_t link_millis;
    // Voltage drop across the F4 fuse / drive-unit jumper (OutPos - LinkPos)
    float fuse_drop;
    float fuse_drop_deviation;
    millis_t fuse_drop_millis;
} high_voltages_t;

typedef struct inverter_outputs {
    // The values that will get sent to the inverter

    int16_t soc; // in 0.01% units
    millis_t soc_millis;

    float battery_voltage;
    millis_t battery_voltage_millis;

    int32_t current_mA; // Positive current means battery is charging
    millis_t current_millis;

    float temperature_min;
    float temperature_max;
    millis_t temperature_millis;

    // Voltage limits for inverters that allow absorption charging to continue
    // at the limit. Some inverters may ignore these.
    int16_t min_voltage_limit_dV;
    int16_t max_voltage_limit_dV;
    // TODO: move everything to signed ints?
    uint16_t charge_current_limit_dA;
    uint16_t discharge_current_limit_dA;

    int16_t remaining_capacity_dAh;
    int16_t full_capacity_dAh;
} inverter_outputs_t;



// This entire structure will be zero-initialized at startup
typedef struct bms_model {
    // Positive current means battery is charging
    int32_t current_mA;
    millis_t current_millis;
    float current_filtered_mA;
    float current_deviation;

    int64_t charge_raw;
    millis_t charge_millis;

    float temperature_min;
    float temperature_max;
    millis_t temperature_millis;

    // Shunt temperature measurements (via the INA228: internal die temp, and
    // the external shunt NTC sensed through the VBUS pin)
    float shunt_die_temperature; // degrees C
    millis_t shunt_die_temperature_millis;
    float shunt_ntc_temperature; // degrees C
    float shunt_ntc_resistance_ohms;
    millis_t shunt_ntc_millis;

    // The controller chip's own temperature (internal ADC), degrees C
    float mcu_temperature;
    millis_t mcu_temperature_millis;

    high_voltages_t high_voltages;
    // float battery_voltage;
    // millis_t battery_voltage_millis;
    // float battery_voltage_deviation;

    // float output_voltage;
    // millis_t output_voltage_millis;
    // float output_voltage_deviation;

    // float pos_contactor_voltage;
    // millis_t pos_contactor_voltage_millis;
    // float pos_contactor_voltage_deviation;

    // float neg_contactor_voltage;
    // millis_t neg_contactor_voltage_millis;
    // float neg_contactor_voltage_deviation;

    uint16_t soc; // state of charge in 0.01% units (0=0%, 10000=100.00%)
    millis_t soc_millis;
    uint16_t soh; // state of health in 0.01% units (0=0%, 10000=100.00%)

    uint16_t soc_voltage_based;
    uint16_t soc_basic_count;
    uint16_t soc_fancy_count;

    union {
        bms_model_persistent_fast_t persistent_fast;
        bms_model_persistent_fast_t;
    };
    union {
        bms_model_persistent_slow_t persistent_slow;
        bms_model_persistent_slow_t;
    };

    uint32_t nvm_fast_saved_timestep;

    uint32_t working_capacity_mC; // actual capacity within working voltage range in mC

    system_sm_t system_sm;
    system_requests_t system_req;

    contactors_sm_t contactor_sm;
    contactors_requests_t contactor_req;

    balancing_sm_t balancing_sm;

    calibration_sm_t calibration_sm;
    calibration_requests_t calibration_req;

    // BATTERY DATA

    // Pack temperatures from the thermistors (1-2 per BMB)
    int16_t thermistor_temperatures_raw_dC[THERMISTOR_ARRAY_LEN]; // last reading, unfiltered
    float thermistor_temperatures[THERMISTOR_ARRAY_LEN]; // C, NaN until read
    millis_t thermistor_temperatures_millis;

    // Each BMB's own die temperature
    int16_t bmb_die_temperatures_raw_dC[NUM_MODULES]; // last reading, unfiltered
    float bmb_die_temperatures[NUM_MODULES]; // C, NaN until read
    millis_t bmb_die_temperatures_millis;


    ekf_t ekf;
    ocv_learn_t ocv_learn;
    lifetime_accum_t lifetime;

    // Aggregated cell voltage data
    int16_t cell_voltage_min_mV;
    int16_t cell_voltage_max_mV;
    int32_t cell_voltage_total_mV;
    millis_t cell_voltage_millis;
    
    // Individual cell voltages, which will remain static during balancing
    int16_t cell_voltages_mV[120];
    millis_t cell_voltages_millis; // individial cell voltages
    // Individual raw cell voltages, which will bounce around during balancing
    int16_t raw_cell_voltages_mV[120]; // are unstable during balancing
    millis_t raw_cell_voltages_millis;

    // The raw thermistor value slots from each BMB, which can be useful to
    // identify whether thermistors are present or faulty.
    uint16_t bmb_raw_temps[NUM_MODULES * BMB_RAW_TEMP_WORDS];

    bool cell_voltage_slow_mode; // only request BMB data infrequently

    // Current limits (the lower of these limits will be used)
    uint16_t temp_charge_current_limit_dA; // in 0.1A units
    uint16_t temp_discharge_current_limit_dA; // in 0.1A units
    uint16_t pack_voltage_charge_current_limit_dA; // in 0.1A units
    uint16_t pack_voltage_discharge_current_limit_dA; // in 0.1A units
    uint16_t cell_voltage_charge_current_limit_dA; // in 0.1A units
    uint16_t cell_voltage_discharge_current_limit_dA; // in 0.1A units
    uint16_t delta_charge_current_limit_dA; // in 0.1A units
    uint16_t working_charge_current_limit_dA; // in 0.1A units
    float working_charge_current_limit_filtered_dA;
    // The calculated final current limits
    uint16_t charge_current_limit_dA; // in 0.1A units
    uint16_t discharge_current_limit_dA; // in 0.1A units

    bool below_working_min; // Hysteresis flag
    bool above_delta_threshold; // Hysteresis flag for voltage delta

    // The amount of charge that has passed into the battery in excess of the
    // charge/discharge limits in the soft-limit region (slightly under or
    // overcharged). If this gets too large, we can cut off the battery to avoid
    // the problem worsening. We need a buffer to give some leeway during
    // inverter startup.
    int32_t soft_limit_charge_buffer_dC; // in 0.1C units

    // The amount of charge that has gone into/out of the battery beyond the
    // current limits.
    int32_t excess_charge_buffer_dC; // in 0.1C units
    int32_t excess_discharge_buffer_dC; // in 0.1C units

    supply_voltages_t supply_voltages;
    // int32_t supply_voltage_3V3_mV;
    // millis_t supply_voltage_3V3_millis;
    // int32_t supply_voltage_5V_mV;
    // millis_t supply_voltage_5V_millis;
    // int32_t supply_voltage_12V_mV;
    // millis_t supply_voltage_12V_millis;
    // int32_t supply_voltage_contactor_mV;
    // millis_t supply_voltage_contactor_millis;

    // Calibration constants
    // int32_t battery_voltage_mul; // convert raw ADC to mV (/4096)
    // int32_t output_voltage_mul; // convert raw ADC to mV (/4096)
    // int32_t neg_contactor_mul;
    // int32_t neg_contactor_offset_mV;
    // int32_t pos_contactor_mul; // actually only the bat+ to out- part
    //int32_t current_offset;

    inverter_outputs_t inverter_outputs;

    bool balancing_active; // whether balancing was requested during the past BMB cycle (and so whether any read voltages are unstable)

    // BMB communication diagnostics (0x33 module IDs etc).
    bmb3y_diagnostics_t bmb_diag;

    bool estop_pressed;
    // Detected via the aux contacts (note that this is actually the precharge bypass contactor)
    bool precharge_closed; 
    // Whether we should ignore a potential loop overrun at the end of this tick
    // (eg, due to a slow flash write). This is reset each tick.
    bool ignore_missed_deadline;

    // Isolation monitor (app/isolation.h). The terminal voltages to chassis are
    // live in any contactor state; the open_ values are the last reading taken
    // with the contactors open and settled, held while they are closed.
    float isolation_pos_to_chassis_V;
    float isolation_neg_to_chassis_V;
    float isolation_open_resistance_ohms;
    millis_t isolation_open_millis; // 0 = none this boot

    // PCB revision detected from the strap at boot (app/board_id.h)
    uint16_t board_id;
    uint16_t board_id_counts;

    // Last reply from the supervisor (protocols/internal_serial)
    sup_reply_t supervisor;
    millis_t supervisor_millis; // when it arrived (0 = never)
} bms_model_t;

extern bms_model_t model;

// The pack cell map, which is populated from the profile and sent to the
// supervisor.
static inline const cell_map_t *bms_cell_map(void) {
    static const cell_map_t map = {
        .chemistry = CHEMISTRY,
        .num_cells = NUM_CELLS,
        .num_modules = NUM_MODULES,
        .presence = CELL_PRESENCE_MASK,
    };
    return &map;
}

// Whether the supervisor is currently enabling the contactor drivers (CTR_EN),
// enforcing our cell map. Without that the contactors can't close, whatever
// the BMS drives.
static inline bool supervisor_contactors_enabled(const bms_model_t *model) {
    return millis_recent_enough(model->supervisor_millis, SUPERVISOR_REPLY_STALE_MS)
        && model->supervisor.version == SUP_PROTOCOL_VERSION
        && model->supervisor.state == SUP_STATE_ON
        && model->supervisor.chemistry == CHEMISTRY
        && model->supervisor.map_hash == cell_map_hash(bms_cell_map());
}

void model_tick(bms_model_t *model);
void store_cell_voltage(bms_model_t *model, uint8_t logical_index, int16_t voltage_mV);
void store_thermistor_temperature(bms_model_t *model, uint8_t thermistor_index, int16_t temp_dC, bool valid);
uint32_t thermistor_fault_mask(const bms_model_t *model);
void store_bmb_die_temperature(bms_model_t *model, uint8_t module_index, int16_t temp_dC);

static inline uint16_t get_cell_voltage_soft_min_mV(const bms_model_t *model) {
    return max(
        (model->cell_voltage_soft_min_mV > 0) ? model->cell_voltage_soft_min_mV : DEFAULT_CELL_VOLTAGE_SOFT_MIN_mV,
        CELL_VOLTAGE_HARD_MIN_mV + 25
    );
}

static inline uint16_t get_cell_voltage_soft_max_mV(const bms_model_t *model) {
    return min(
        (model->cell_voltage_soft_max_mV > 0) ? model->cell_voltage_soft_max_mV : DEFAULT_CELL_VOLTAGE_SOFT_MAX_mV,
        CELL_VOLTAGE_HARD_MAX_mV - 25
    );
}

static inline uint16_t get_cell_voltage_working_min_mV(const bms_model_t *model) {
    return max(
        (model->cell_voltage_working_min_mV > 0) ? model->cell_voltage_working_min_mV : DEFAULT_CELL_VOLTAGE_WORKING_MIN_mV,
        get_cell_voltage_soft_min_mV(model) + 25
    );
}

static inline uint16_t get_cell_voltage_working_max_mV(const bms_model_t *model) {
    return min(
        (model->cell_voltage_working_max_mV > 0) ? model->cell_voltage_working_max_mV : DEFAULT_CELL_VOLTAGE_WORKING_MAX_mV,
        get_cell_voltage_soft_max_mV(model) - 25
    );
}

// The capacity the SOC estimator uses: the one saved over the HMI, else the profile's
static inline bool isolation_zeroed(const bms_model_t *model) {
    return model->isolation_zero_counts > 0.0f;
}

// Whether every HV voltage channel this board measures has a saved calibration.
// The long offline calibration (system request 3) sets them all; until then the
// readings use the ADS1115 default multiplier. Saved, so it holds across restarts.
static inline bool hv_calibrated(const bms_model_t *model) {
    bool ok = model->battery_voltage_mul > 0.001f
        && model->output_voltage_mul > 0.001f
        && model->neg_contactor_mul > 0.001f
        && model->pos_contactor_mul > 0.001f;
#if IS_BMS_BOARD(REV1)
    ok = ok && model->link_voltage_mul > 0.001f;
#endif
    return ok;
}

// The pos contactor channel's offset correction (V) at a pack voltage of
// pack_V. The offset is a fraction of the pack voltage, so it is scaled from
// the pack voltage at calibration; a pack near 0 V then gets no correction.
// Without a fresh pack voltage, or a calibration voltage (a save from older
// firmware), the offset is used as it was calibrated.
static inline float pos_contactor_offset_V(const bms_model_t *model, float pack_V, bool pack_fresh) {
    float offset_V = 0.001f * model->pos_contactor_offset_mV;
    float cal_V = model->pos_contactor_offset_pack_V;
    // (written so that a NaN fails the checks)
    if(!(cal_V > 1.0f) || !pack_fresh || !(pack_V > -10000.0f && pack_V < 10000.0f)) {
        return offset_V;
    }
    float scale = pack_V / cal_V;
    if(scale < 0.0f) scale = 0.0f;
    if(scale > 1.5f) scale = 1.5f;
    return offset_V * scale;
}

// The isolation zero in use: the calibrated one, else the board default
static inline float get_isolation_zero_counts(const bms_model_t *model) {
    return isolation_zeroed(model) ? model->isolation_zero_counts : ISOLATION_ZERO_DEFAULT_COUNTS;
}

static inline uint32_t get_actual_capacity_mC(const bms_model_t *model) {
    return (model->actual_capacity_mC > 0) ? model->actual_capacity_mC
                                           : (uint32_t)(ACTUAL_CAPACITY_AH * 3600000.0 + 0.5);
}

static inline uint16_t get_minimum_balancing_voltage_mV(const bms_model_t *model) {
    return (model->minimum_balancing_voltage_mV > 0) ? model->minimum_balancing_voltage_mV : DEFAULT_MINIMUM_BALANCING_VOLTAGE_mV;
}
