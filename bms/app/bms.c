#include "bms.h"
#include "app/monitoring/counters.h"
#include "drivers/bmb3y/bmb3y.h"
#include "drivers/chip/nvm.h"
#include "drivers/chip/pwm.h"
#include "drivers/chip/watchdog.h"
#include "drivers/sensors/ina228.h"
#include "drivers/sensors/internal_adc.h"
#include "drivers/sensors/ads1115.h"
#include "hardware_checks.h"
#include "config/limits.h"
#include "config/pins.h"
#include "estimators/ekf.h"
#include "estimators/estimators.h"
#include "estimators/lifetime.h"
#include "calibration/calibration.h"
#include "state_machines/contactors.h"
#include "battery/balancing.h"
#include "battery/safety_checks.h"
#include "isolation.h"
#include "protocols/cli/cli.h"
#include "protocols/hmi_serial/hmi_serial.h"
#include "protocols/internal_serial/internal_serial.h"
#include "protocols/inverter/inverter.h"
#include "sys/events/events.h"
#include "sys/logging/logging.h"
#include "sys/time/time.h"
#include "model.h"

#ifndef VERBOSE_DEBUG
#define VERBOSE_DEBUG 0
#endif

#include "hardware/watchdog.h"
#include "pico/stdlib.h"
#include "../vendor/littlefs/lfs.h"

#include <stdio.h>

void read_supply_voltages(supply_voltages_t *supply_voltages) {
    supply_voltages->voltage_3V3_mV = internal_adc_read_3v3_mv();
    supply_voltages->voltage_3V3_millis = internal_adc_read_3v3_millis();
    supply_voltages->voltage_5V_mV = internal_adc_read_5v_mv();
    supply_voltages->voltage_5V_millis = internal_adc_read_5v_millis();
    supply_voltages->voltage_12V_mV = internal_adc_read_12v_mv();
    supply_voltages->voltage_12V_millis = internal_adc_read_12v_millis();
    supply_voltages->voltage_contactor_mV = internal_adc_read_contactor_mv();
    supply_voltages->voltage_contactor_millis = internal_adc_read_contactor_millis();
}

// should this go?
void read_inputs(bms_model_t *model) {
    // Read various inputs into the model. These are mostly gathered asynchronously 
    // so this is a quick process.

    // ADS1115 voltage readings

    // For differential readings, full scale should be 436V
    // const int32_t full_scale_mv = 436000;

    float battery_voltage_mul = effective_voltage_mul(model->battery_voltage_mul);
    model->high_voltages.battery_millis = ads1115_get_sample_millis(0);
    model->high_voltages.battery = ads1115_float_sample(0, battery_voltage_mul);
    model->high_voltages.battery_deviation = ads1115_float_deviation(0, battery_voltage_mul);

    float output_voltage_mul = effective_voltage_mul(model->output_voltage_mul);
    model->high_voltages.output_millis = ads1115_get_sample_millis(1);
    model->high_voltages.output = ads1115_float_sample(1, output_voltage_mul);
    model->high_voltages.output_deviation = ads1115_float_deviation(1, output_voltage_mul);

    float neg_contactor_mul = effective_voltage_mul(model->neg_contactor_mul);
    model->high_voltages.neg_contactor_millis = ads1115_get_sample_millis(2);
    model->high_voltages.neg_contactor = ads1115_float_sample(2, neg_contactor_mul) + (0.001f * model->neg_contactor_offset_mV);
    model->high_voltages.neg_contactor_deviation = ads1115_float_deviation(2, neg_contactor_mul);

    float pos_contactor_mul = effective_voltage_mul(model->pos_contactor_mul);

#if IS_BMS_BOARD(REV1)
    // Rev1 measures directly across the pos (Link Positive) contactor via
    // ADC B channel 6 (BatPos - LinkPos)
    model->high_voltages.pos_contactor_millis = ads1115_get_sample_millis(6);
    // Its offset scales with the pack voltage (see pos_contactor_offset_V)
    model->high_voltages.pos_contactor = ads1115_float_sample(6, pos_contactor_mul)
        + pos_contactor_offset_V(model, model->high_voltages.battery,
            millis_recent_enough(model->high_voltages.battery_millis, BATTERY_VOLTAGE_STALE_THRESHOLD_MS));
    model->high_voltages.pos_contactor_deviation = ads1115_float_deviation(6, pos_contactor_mul);

    // Link rail voltage (channel 7 measures LinkNeg - LinkPos, so negate)
    float link_voltage_mul = effective_voltage_mul(model->link_voltage_mul);
    model->high_voltages.link_millis = ads1115_get_sample_millis(7);
    model->high_voltages.link = -ads1115_float_sample(7, link_voltage_mul);
    model->high_voltages.link_deviation = ads1115_float_deviation(7, link_voltage_mul);

    // Drop across the F4 fuse / drive-unit jumper (channel 8, OutPos - LinkPos)
    // Not calibrated: a blown fuse reads the whole link voltage against ~0V when
    // intact, so the default multiplier is plenty to tell them apart
    float fuse_drop_mul = ADS1115_DEFAULT_MUL;
    model->high_voltages.fuse_drop_millis = ads1115_get_sample_millis(8);
    model->high_voltages.fuse_drop = ads1115_float_sample(8, fuse_drop_mul);
    model->high_voltages.fuse_drop_deviation = ads1115_float_deviation(8, fuse_drop_mul);
#else
    // Positive contactor voltage has to be derived from the difference between (battery+
    // to output-) and (output+ to output-), since we can't sample relative to battery+.

    millis_t raw_bat_pos_to_out_neg_millis = ads1115_get_sample_millis(3);
    float raw_bat_plus_to_out_neg = ads1115_float_sample(3, pos_contactor_mul);
    
    model->high_voltages.pos_contactor_millis = raw_bat_pos_to_out_neg_millis < model->high_voltages.output_millis ? raw_bat_pos_to_out_neg_millis : model->high_voltages.output_millis;
    model->high_voltages.pos_contactor = raw_bat_plus_to_out_neg - model->high_voltages.output;
    model->high_voltages.pos_contactor_deviation = ads1115_float_deviation(3, pos_contactor_mul) + model->high_voltages.output_deviation;
#endif
    
    // Isolation monitor (channels 4/5, single-ended raw counts)
    if (ads1115_get_sample_millis(4) && ads1115_get_sample_millis(5)) {
        bool open_settled = model->contactor_sm.state == CONTACTORS_STATE_OPEN &&
                            state_time((sm_t*)&model->contactor_sm) >= ISOLATION_SETTLE_MS;
        isolation_update(model, ads1115_float_sample(4, 1.0f), ads1115_float_sample(5, 1.0f), open_settled);
    }

    // INA228 current and charge readings
    
    //if((timestep() & 0x7) == 0) {
        // Only query every 160ms or so (readings are available every 531ms but
        // we want to be sure we don't miss any). This is currently blocking due
        // to the I2C transaction but doesn't have to wait for the reading
        // itself.

        // This reads current, and also updates the charge accumulator if it is
        // a new reading

        extern ina228_t ina228_dev;
        ina228_read_current_async(&ina228_dev);
    //}

    /* Read supply voltages */

    read_supply_voltages(&model->supply_voltages);
    model->mcu_temperature = internal_adc_read_temperature_c();
    model->mcu_temperature_millis = internal_adc_read_temperature_millis();

    model->estop_pressed = gpio_get(PIN_ESTOP);

#if IS_PRECHARGE_ON_NEGATIVE()
    model->precharge_closed = gpio_get(PIN_AUX_CONTACTOR_FC_NEG);
#else
    model->precharge_closed = gpio_get(PIN_AUX_CONTACTOR_FC_POS);
#endif
    //printf("Pre: %d\n", model->precharge_closed);
}

uint32_t timings[10];
uint32_t max_timings[10];

// Full status dump: cells, events, supplies, temperatures, HV, current/SoC,
// limits and isolation. Printed by the "status" CLI command, and every 64
// ticks when VERBOSE_DEBUG is set.
void bms_print_status() {
    //isosnoop_print_buffer();
    uint32_t total = 0;
    for(int i=0; i<NUM_CELLS; i++) {
        debug_printf("[c%3d]: %4" PRIu32 " mV | ", i, (uint32_t)model.raw_cell_voltages_mV[i]);
        total += model.raw_cell_voltages_mV[i];
        if((i % 5) == 4) {
            debug_printf("\n");
        }
    }
    debug_printf("Total: %" PRIu32 "mV | Temps: %.1fC - %.1fC | Delta: %d mV %s%s\n\n", 
        total, 
        model.temperature_min, model.temperature_max, 
        (int)(model.cell_voltage_max_mV - model.cell_voltage_min_mV),
        model.cell_voltage_slow_mode ? " | Slow" : "",
        model.balancing_active ? " | Balancing" : ""
    );

    debug_printf("Now: %lu ms (uptime %llu ms)\n", (unsigned long)millis(), (unsigned long long)millis64());
    print_bms_events();
    inverter_debug_print();
    
    debug_printf("MCU: %3ld dC | 3V3: %4ld mV | 5V: %4ld mV | 12V: %5ld mV | CtrV: %5ld mV\n",
        get_temperature_c_times10(),
        model.supply_voltages.voltage_3V3_mV,
        model.supply_voltages.voltage_5V_mV,
        model.supply_voltages.voltage_12V_mV,
        model.supply_voltages.voltage_contactor_mV
    );

    {
        millis_t now = millis();
        debug_printf("Thermistors:");
        for(int i=0; i<NUM_THERMISTORS; i++) {
            debug_printf(" [%d]=%.1fC", i, model.thermistor_temperatures[i]);
        }
        debug_printf(" (age %lums)%s\n",
            model.thermistor_temperatures_millis ? (now - model.thermistor_temperatures_millis) : 0,
            thermistor_fault_mask(&model) ? " FAULT" : "");
        debug_printf("BMB die:");
        for(int i=0; i<NUM_MODULES; i++) {
            debug_printf(" [%d]=%.1fC", i, model.bmb_die_temperatures[i]);
        }
        debug_printf(" (age %lums) | ShuntDie: %.1fC (age %lums) | ShuntNTC: %.1fC / %.0f ohm (age %lums)\n",
            model.bmb_die_temperatures_millis ? (now - model.bmb_die_temperatures_millis) : 0,
            model.shunt_die_temperature,
            model.shunt_die_temperature_millis ? (now - model.shunt_die_temperature_millis) : 0,
            model.shunt_ntc_temperature,
            model.shunt_ntc_resistance_ohms,
            model.shunt_ntc_millis ? (now - model.shunt_ntc_millis) : 0
        );
    }

    if (!hv_calibrated(&model)) {
        debug_printf("HV: not calibrated, default multipliers (run the long offline calibration once)\n");
    }
    debug_printf("Batt: %6.3fV (%3.3f) | Out: %6.3fV (%3.3f) | NegCtr: %6.3fV (%3.3f) | PosCtr: %6.3fV (%3.3f)\n",
        model.high_voltages.battery,
        model.high_voltages.battery_deviation,
        model.high_voltages.output,
        model.high_voltages.output_deviation,
        model.high_voltages.neg_contactor,
        model.high_voltages.neg_contactor_deviation,
        model.high_voltages.pos_contactor,
        model.high_voltages.pos_contactor_deviation
    );
#if IS_BMS_BOARD(REV1)
    debug_printf("Link: %6.3fV (%3.3f) | Fuse: %6.3fV (%3.3f)\n",
        model.high_voltages.link,
        model.high_voltages.link_deviation,
        model.high_voltages.fuse_drop,
        model.high_voltages.fuse_drop_deviation
    );
#endif
    int64_t charge_mC = raw_charge_to_mC(model.charge_raw);
    debug_printf("Current: %6ld mA | Charge: %lld mC | SoC: %2.2f %% | SoC(VB): %2.2f %% | SoC(BC): %2.2f %% | SoC(FC): %2.2f %%\n",
        model.current_mA,
        charge_mC,
        model.soc / 100.0f,
        model.soc_voltage_based / 100.0f,
        model.soc_basic_count / 100.0f,
        model.soc_fancy_count / 100.0f
    );
    debug_printf("Lifetime: in %lu mAh / %lu Wh | out %lu mAh / %lu Wh\n",
        (unsigned long)model.lifetime_charged_mAh, (unsigned long)model.lifetime_charged_Wh,
        (unsigned long)model.lifetime_discharged_mAh, (unsigned long)model.lifetime_discharged_Wh
    );
    debug_printf("Current filtered: %6f mA (%f)\n",
        model.current_filtered_mA,
        model.current_deviation
    );
    debug_printf("CV: %2.1f/%2.1f A | W: %2.1f A | T: %2.1f/%2.1f A | Inv. min: %2.1f V | Inv. max: %2.1f V\n\n",
        model.cell_voltage_charge_current_limit_dA / 10.0f,
        model.cell_voltage_discharge_current_limit_dA / 10.0f,
        model.working_charge_current_limit_dA / 10.0f,
        model.temp_charge_current_limit_dA / 10.0f,
        model.temp_discharge_current_limit_dA / 10.0f,
        model.inverter_outputs.min_voltage_limit_dV / 10.0f,
        model.inverter_outputs.max_voltage_limit_dV / 10.0f
    );

    /*
    char ascii[127-33+1];
    for(int i=33; i<=126; i++) {
        ascii[i-33] = (char)i;
    }
    for(int i=0;i<30;i++) {
        debug_printf("%.*s\n", 126-33+1, ascii);
    }
    */

    // printf("DUART0 RX: %lu, crcfail %lu | DUART1 RX: %lu, crcfail %lu\n",
    //     debug_counters.uart0_packets_received, debug_counters.uart0_crc_errors,
    //     debug_counters.uart1_packets_received, debug_counters.uart1_crc_errors
    // );

    debug_printf("Isolation: Pack+ %+.1f V, Pack- %+.1f V to chassis | midpoint %.1f, zero %.1f (%s)",
        model.isolation_pos_to_chassis_V,
        model.isolation_neg_to_chassis_V,
        (ads1115_float_sample(4, 1.0f) + ads1115_float_sample(5, 1.0f)) / 2.0f,
        get_isolation_zero_counts(&model),
        isolation_zeroed(&model) ? "calibrated" : "default, no events"
    );
    if (model.isolation_open_millis) {
        debug_printf(" | open: %.2f Mohm, %lus ago\n",
            model.isolation_open_resistance_ohms / 1e6f,
            (unsigned long)((millis() - model.isolation_open_millis) / 1000)
        );
    } else {
        debug_printf(" | open: none this boot\n");
    }
}

void bms_tick() {
    // The main tick function

    // Phase 0: Preamble

    watchdog_update();
    internal_adc_check();

    if(timestep() & 32) {
        gpio_put(PIN_LED, true);
    } else {
        gpio_put(PIN_LED, false);
    }

    timings[0] = time_us_32();

    // Phase 1: Read sensors

    read_inputs(&model);

    timings[1] = time_us_32();

    //model.cell_voltage_slow_mode = true;
    bmb3y_tick(&model);

    timings[2] = time_us_32();
    

    // For debugging, prepare for restart (zero current) if 'R' received on USB stdio

    // int c = stdio_getchar_timeout_us(0);
    // if(c != PICO_ERROR_TIMEOUT) {
    //     debug_printf("Received char '%c' on USB stdio\n", c);
    // }
    // if(c == 'R') {
    //     debug_printf("Preparing to restart due to 'R' on USB stdio\n");
    //     count_bms_event(ERR_RESTARTING, 1);
    // } else if(c == 'T') {
    //     // Toggle system operational state
    //     if(model.system_sm.state == SYSTEM_STATE_INACTIVE) {
    //         debug_printf("Requesting operation mode\n");
    //         model.system_req = SYSTEM_REQUEST_RUN;
    //     } else if(model.system_sm.state == SYSTEM_STATE_OPERATING) {
    //         debug_printf("Requesting inactive mode\n");
    //         model.system_req = SYSTEM_REQUEST_STOP;
    //     }
    // } else if(c == 'C') {
    //     debug_printf("Requesting contactor calibration\n");
    //     model.system_req = SYSTEM_REQUEST_CALIBRATE_OFFLINE;
    // }

    cli_tick();

    timings[3] = time_us_32();

    // Phase 2: Update model

    static int64_t last_charge_raw = 0;
    static millis_t last_charge_millis = 0;
    millis_t now = millis();
    if(now - model.soc_millis >= 1000) {
        float charge_Ah = raw_charge_to_Ah(model.charge_raw - last_charge_raw);
        // Before ekf_tick, so with the bias its prediction step takes out
        lifetime_accumulate(&model, charge_Ah, (now - last_charge_millis) * 0.001,
                            ekf_bias_A(&model), model.cell_voltage_total_mV * 0.001);
        last_charge_millis = now;
        uint32_t soc = ekf_tick(
            &model,
            charge_Ah,
            model.current_mA,
            model.cell_voltage_total_mV / NUM_CELLS
        );
        if(soc != 0xFFFFFFFF) {
            model.soc = (uint16_t)soc;
            model.soc_millis = now;
        }
        last_charge_raw = model.charge_raw;
    }


    model.soc_voltage_based = voltage_based_soc_estimate(&model);
    model.soc_basic_count = basic_count_soc_estimate(&model);
    model.soc_fancy_count = fancy_count_soc_estimate(&model);

    timings[4] = time_us_32();

    model_tick(&model);

    timings[5] = time_us_32();

    // Phase 3: Checks

    confirm_battery_safety(&model);
    confirm_hardware_integrity(&model);
    events_tick();

    timings[6] = time_us_32();

    // Phase 4: Update state machines

    system_sm_tick(&model);
    contactor_sm_tick(&model);
    calibration_sm_tick(&model);

    timings[7] = time_us_32();

    // Phase 5: Comms

    nvm_tick(&model);
    inverter_tick(&model.inverter_outputs);
    internal_serial_tick(&model);
    hmi_serial_tick(&model);

    timings[8] = time_us_32();

#if VERBOSE_DEBUG
    // Phase 6: Debug output

    if((timestep() & 0x3f) == 32) {
        debug_printf("\033[2J\033[H"); // Clear terminal
        bms_print_status();
    }
#endif

    timings[9] = time_us_32();

    for(int i=0; i<9; i++) {
        uint32_t delta = timings[i+1] - timings[i];
        if(delta > max_timings[i]) {
            max_timings[i] = delta;
        }
    }

    if((timestep() & 0x3ff) == 33) {
#if VERBOSE_DEBUG
        debug_printf("Max timings (us): ");
        for(int i=0; i<9; i++) {
            debug_printf("%lu ", max_timings[i]);
            max_timings[i] = 0;
        }
        debug_printf("\n");
#else
        for(int i=0; i<9; i++) {
            max_timings[i] = 0;
        }
#endif
    }

}

uint32_t average_loop_time_256_ms = 0;
uint32_t loop_counter = 0;

void synchronize_time() {
    uint32_t prev = millis();
    update_millis();

    int32_t delta = millis() - prev;
    if(delta <= 20) {
        sleep_ms(20 - delta);
    } else if(model.ignore_missed_deadline) {
        debug_printf("Notice: loop overran but ignored (%ld ms)\n", delta);
    } else {
        // took too long!
        debug_printf("Warning: loop overran (%ld ms)\n", delta);
        count_bms_event(ERR_LOOP_OVERRUN, delta);
    }
    model.ignore_missed_deadline = false;
    update_millis();
    update_timestep();

    // average_loop_time_256_ms += delta;
    // loop_counter++;
    // if(loop_counter >= 256) {
    //     printf("Average loop time over last 256 ticks: %lu/256 ms\n", average_loop_time_256_ms);
    //     average_loop_time_256_ms = 0;
    //     loop_counter = 0;
    // }
}
