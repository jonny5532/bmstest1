#pragma once

#include "app/model.h"

// cal mul value should be around 0.013 Volts/count
#define MIN_CALIBRATION_MUL 0.008f
#define MAX_CALIBRATION_MUL 0.018f

// offset should be within a few volts
#define MIN_NEG_CONTACTOR_OFFSET_MV -5000
#define MAX_NEG_CONTACTOR_OFFSET_MV 5000
// The pos contactor channel measures between two nodes at the full pack
// voltage, so a small mismatch between its two dividers shows up as an offset
// that grows with the pack: a rev 1.1 board read -5.78 V closed at 353 V
// (2026-12-01, ~1.6 %). An open contactor reads about half the pack, far above.
#define MIN_POS_CONTACTOR_OFFSET_MV -10000
#define MAX_POS_CONTACTOR_OFFSET_MV 10000

// The current offset is the sensor's reading at zero current, in raw counts
// (4 per mA), within +/-200 (50 mA). Beyond that it is a real current or a
// fault, and the limit catches one in particular: with the shunt unplugged the
// rev 1.1 board's INA237/INA238 read 592 (148 mA), and 0 once it was plugged in
// (2026-12-01).
#define MAX_CURRENT_OFFSET 200

bool calibrate_battery_voltage(bms_model_t *model, int32_t raw_val, float sample_count);
bool calibrate_output_voltage(bms_model_t *model, int32_t raw_val, float sample_count);
bool calibrate_neg_contactor(bms_model_t *model, int32_t raw_val, float sample_count);
bool calibrate_pos_contactor(bms_model_t *model, int32_t raw_val, float sample_count);
#if IS_BMS_BOARD(REV1)
bool calibrate_link_voltage(bms_model_t *model, int32_t raw_val, float sample_count);
#endif
// Accept the offset if it is within +/-MAX_CURRENT_OFFSET
bool calibrate_current_offset(bms_model_t *model, int32_t raw_offset);
// Zero the isolation monitor from the summed readings of its two channels
bool calibrate_isolation_zero(bms_model_t *model, int32_t raw_pos, int32_t raw_neg, float sample_count);
