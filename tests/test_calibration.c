#include <stddef.h>
#include <setjmp.h>
#include <stdarg.h>
#include <cmocka.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

#include "app/model.h"
#include "app/calibration/common.h"

// Mock globals
millis64_t stored_millis64 = 0;
millis_t stored_millis = 0;

#include "sys/logging/logging.h"
void logging_printf(log_level_t level, const char *format, ...) {
    (void)level;
    (void)format;
}

void ekf_reset_bias(bms_model_t *model) {
    (void)model;
}

#define N_SAMPLES 64.0f
#define MUL_EPSILON 1e-6f

// Values the contactor fields hold before calibration, to check they are left
// alone when calibration fails
#define PRIOR_MUL 0.0123f
#define PRIOR_OFFSET_MV 42.0f

static bms_model_t cal_model;

static int setup(void **state) {
    (void)state;
    memset(&cal_model, 0, sizeof(model));
    // Fresh cell voltages to calibrate against
    stored_millis = 5000;
    cal_model.cell_voltage_millis = 4000;
    cal_model.cell_voltage_total_mV = 353000;
    cal_model.neg_contactor_mul = PRIOR_MUL;
    cal_model.neg_contactor_offset_mV = PRIOR_OFFSET_MV;
    cal_model.pos_contactor_mul = PRIOR_MUL;
    cal_model.pos_contactor_offset_mV = PRIOR_OFFSET_MV;
    return 0;
}

// Raw accumulator value for a closed contactor reading a few counts per sample
static int32_t small_raw(void) {
    return (int32_t)(5 * N_SAMPLES);
}

// Raw accumulator value far outside the allowed offset range (~65-80V)
static int32_t large_raw(void) {
    return (int32_t)(5000 * N_SAMPLES);
}

static void assert_float_near(float actual, float expected) {
    assert_true(fabsf(actual - expected) < MUL_EPSILON);
}

// ============================================================================
// effective_voltage_mul
// ============================================================================

static void test_effective_mul_falls_back_to_default(void **state) {
    (void)state;
    assert_float_near(effective_voltage_mul(0.0f), ADS1115_DEFAULT_MUL);
    assert_float_near(effective_voltage_mul(0.0123f), 0.0123f);
}

// ============================================================================
// Negative contactor
// ============================================================================

static void test_neg_uses_default_for_uncalibrated_battery_mul(void **state) {
    (void)state;
    // e.g. online calibration with contactors closed, where battery voltage
    // has never been calibrated
    cal_model.battery_voltage_mul = 0.0f;
    cal_model.output_voltage_mul = ADS1115_DEFAULT_MUL * 1.02f;

    assert_true(calibrate_neg_contactor(&cal_model, small_raw(), N_SAMPLES));

    float expected_mul = (ADS1115_DEFAULT_MUL + cal_model.output_voltage_mul) / 2.0f;
    assert_float_near(cal_model.neg_contactor_mul, expected_mul);
    assert_float_near(cal_model.neg_contactor_offset_mV, -(small_raw() * expected_mul * 1000.0f / N_SAMPLES));
}

static void test_neg_offset_out_of_range_leaves_model_unchanged(void **state) {
    (void)state;
    cal_model.battery_voltage_mul = 0.0f;
    cal_model.output_voltage_mul = 0.0f;

    assert_false(calibrate_neg_contactor(&cal_model, large_raw(), N_SAMPLES));

    assert_float_near(cal_model.neg_contactor_mul, PRIOR_MUL);
    assert_float_near(cal_model.neg_contactor_offset_mV, PRIOR_OFFSET_MV);
}

static void test_neg_mul_out_of_range_leaves_model_unchanged(void **state) {
    (void)state;
    cal_model.battery_voltage_mul = 0.05f;
    cal_model.output_voltage_mul = 0.05f;

    assert_false(calibrate_neg_contactor(&cal_model, small_raw(), N_SAMPLES));

    assert_float_near(cal_model.neg_contactor_mul, PRIOR_MUL);
    assert_float_near(cal_model.neg_contactor_offset_mV, PRIOR_OFFSET_MV);
}


// ============================================================================
// The cell sum is the reference: it must be recent
// ============================================================================

static void test_battery_needs_fresh_cell_voltages(void **state) {
    (void)state;
    int32_t raw = (int32_t)(353.0f * N_SAMPLES / 0.013f);
    cal_model.cell_voltage_millis = 0;  // never read
    assert_false(calibrate_battery_voltage(&cal_model, raw, N_SAMPLES));
    cal_model.cell_voltage_millis = stored_millis - CELL_VOLTAGE_STALE_THRESHOLD_MS - 1;
    assert_false(calibrate_battery_voltage(&cal_model, raw, N_SAMPLES));
    assert_float_near(cal_model.battery_voltage_mul, 0.0f);
    cal_model.cell_voltage_millis = stored_millis - 100;
    assert_true(calibrate_battery_voltage(&cal_model, raw, N_SAMPLES));
}

static void test_output_needs_fresh_cell_voltages(void **state) {
    (void)state;
    int32_t raw = (int32_t)(353.0f * N_SAMPLES / 0.013f);
    cal_model.cell_voltage_millis = stored_millis - CELL_VOLTAGE_STALE_THRESHOLD_MS - 1;
    assert_false(calibrate_output_voltage(&cal_model, raw, N_SAMPLES));
    assert_float_near(cal_model.output_voltage_mul, 0.0f);
}

// ============================================================================
// Positive contactor (rev1 measures it directly and calibrates its offset)
// ============================================================================

#if IS_BMS_BOARD(REV1)

static void test_pos_uses_default_for_uncalibrated_battery_mul(void **state) {
    (void)state;
    cal_model.battery_voltage_mul = 0.0f;
    cal_model.link_voltage_mul = ADS1115_DEFAULT_MUL * 1.02f;

    assert_true(calibrate_pos_contactor(&cal_model, small_raw(), N_SAMPLES));

    // Previously this was link_voltage_mul / 2, i.e. half scale
    float expected_mul = (ADS1115_DEFAULT_MUL + cal_model.link_voltage_mul) / 2.0f;
    assert_float_near(cal_model.pos_contactor_mul, expected_mul);
    assert_float_near(cal_model.pos_contactor_offset_mV, -(small_raw() * expected_mul * 1000.0f / N_SAMPLES));
}

static void test_pos_uses_default_for_uncalibrated_link_mul(void **state) {
    (void)state;
    // e.g. long calibration where link calibration failed
    cal_model.battery_voltage_mul = ADS1115_DEFAULT_MUL * 0.98f;
    cal_model.link_voltage_mul = 0.0f;

    assert_true(calibrate_pos_contactor(&cal_model, small_raw(), N_SAMPLES));

    float expected_mul = (cal_model.battery_voltage_mul + ADS1115_DEFAULT_MUL) / 2.0f;
    assert_float_near(cal_model.pos_contactor_mul, expected_mul);
}

static void test_pos_offset_out_of_range_leaves_model_unchanged(void **state) {
    (void)state;
    cal_model.battery_voltage_mul = 0.0f;
    cal_model.link_voltage_mul = 0.0f;

    assert_false(calibrate_pos_contactor(&cal_model, large_raw(), N_SAMPLES));

    assert_float_near(cal_model.pos_contactor_mul, PRIOR_MUL);
    assert_float_near(cal_model.pos_contactor_offset_mV, PRIOR_OFFSET_MV);
}

static void test_pos_mul_out_of_range_leaves_model_unchanged(void **state) {
    (void)state;
    cal_model.battery_voltage_mul = 0.05f;
    cal_model.link_voltage_mul = 0.05f;

    assert_false(calibrate_pos_contactor(&cal_model, small_raw(), N_SAMPLES));

    assert_float_near(cal_model.pos_contactor_mul, PRIOR_MUL);
    assert_float_near(cal_model.pos_contactor_offset_mV, PRIOR_OFFSET_MV);
}

// A rev 1.1 board's pos contactor read -5.78 V closed at 353 V (its two
// dividers differ by ~1.6 %); that is an offset to calibrate out, not a fault
static void test_pos_accepts_a_divider_mismatch_offset(void **state) {
    (void)state;
    cal_model.battery_voltage_mul = 0.016075f;
    cal_model.link_voltage_mul = 0.015946f;
    int32_t raw = (int32_t)(-361 * N_SAMPLES);  // -5.78 V at ~0.016 V/count

    assert_true(calibrate_pos_contactor(&cal_model, raw, N_SAMPLES));
    assert_true(fabsf(cal_model.pos_contactor_offset_mV - 5778.0f) < 20.0f);
}

static void test_pos_rejects_more_than_10V(void **state) {
    (void)state;
    cal_model.battery_voltage_mul = 0.016f;
    cal_model.link_voltage_mul = 0.016f;

    assert_false(calibrate_pos_contactor(&cal_model, (int32_t)(-700 * N_SAMPLES), N_SAMPLES));  // -11.2 V
    assert_float_near(cal_model.pos_contactor_offset_mV, PRIOR_OFFSET_MV);
}

static void test_pos_accepts_a_positive_offset(void **state) {
    (void)state;
    cal_model.battery_voltage_mul = 0.016f;
    cal_model.link_voltage_mul = 0.016f;
    assert_true(calibrate_pos_contactor(&cal_model, (int32_t)(361 * N_SAMPLES), N_SAMPLES));
    assert_true(fabsf(cal_model.pos_contactor_offset_mV + 5776.0f) < 20.0f);
}

static void test_pos_saves_the_pack_voltage(void **state) {
    (void)state;
    cal_model.battery_voltage_mul = 0.016f;
    cal_model.link_voltage_mul = 0.016f;
    assert_true(calibrate_pos_contactor(&cal_model, (int32_t)(-361 * N_SAMPLES), N_SAMPLES));
    assert_true(fabsf(cal_model.pos_contactor_offset_pack_V - 353.0f) < 1e-3f);
}

static void test_pos_needs_fresh_cell_voltages(void **state) {
    (void)state;
    cal_model.battery_voltage_mul = 0.016f;
    cal_model.link_voltage_mul = 0.016f;
    cal_model.cell_voltage_millis = 0;
    assert_false(calibrate_pos_contactor(&cal_model, (int32_t)(-361 * N_SAMPLES), N_SAMPLES));
    assert_float_near(cal_model.pos_contactor_offset_mV, PRIOR_OFFSET_MV);
    assert_float_near(cal_model.pos_contactor_offset_pack_V, 0.0f);
}

// The offset comes from a divider mismatch, a fraction of the pack voltage:
// calibrated at 353 V, a closed contactor reads -5.78 V there and about
// -4.72 V at 288 V. The correction follows, so both read ~0.
static void test_pos_offset_scales_with_the_pack(void **state) {
    (void)state;
    cal_model.pos_contactor_offset_mV = 5780.0f;
    cal_model.pos_contactor_offset_pack_V = 353.0f;
    assert_true(fabsf(pos_contactor_offset_V(&cal_model, 353.0f, true) - 5.78f) < 1e-4f);
    float at_288 = pos_contactor_offset_V(&cal_model, 288.0f, true);
    assert_true(fabsf(-5.78f * 288.0f / 353.0f + at_288) < 1e-4f);
    assert_true(fabsf(pos_contactor_offset_V(&cal_model, 403.0f, true) - 5.78f * 403.0f / 353.0f) < 1e-4f);
    // A pack at 0 V gets no correction (a channel stuck at 0 then reads closed)
    assert_float_near(pos_contactor_offset_V(&cal_model, 0.0f, true), 0.0f);
    // Nonsense pack voltages are clamped
    assert_float_near(pos_contactor_offset_V(&cal_model, -50.0f, true), 0.0f);
    assert_true(fabsf(pos_contactor_offset_V(&cal_model, 2000.0f, true) - 5.78f * 1.5f) < 1e-4f);
}

// Saves from older firmware have no pack voltage: the offset is used as it
// was, and the same without a recent pack voltage reading
static void test_pos_offset_without_a_pack_voltage_is_used_as_is(void **state) {
    (void)state;
    cal_model.pos_contactor_offset_mV = 5780.0f;
    cal_model.pos_contactor_offset_pack_V = 0.0f;
    assert_true(fabsf(pos_contactor_offset_V(&cal_model, 288.0f, true) - 5.78f) < 1e-4f);
    cal_model.pos_contactor_offset_pack_V = 353.0f;
    assert_true(fabsf(pos_contactor_offset_V(&cal_model, 288.0f, false) - 5.78f) < 1e-4f);
    assert_true(fabsf(pos_contactor_offset_V(&cal_model, NAN, true) - 5.78f) < 1e-4f);
}

#endif

int main(void) {
    const struct CMUnitTest tests[] = {
        cmocka_unit_test_setup(test_effective_mul_falls_back_to_default, setup),
        cmocka_unit_test_setup(test_neg_uses_default_for_uncalibrated_battery_mul, setup),
        cmocka_unit_test_setup(test_neg_offset_out_of_range_leaves_model_unchanged, setup),
        cmocka_unit_test_setup(test_neg_mul_out_of_range_leaves_model_unchanged, setup),
        cmocka_unit_test_setup(test_battery_needs_fresh_cell_voltages, setup),
        cmocka_unit_test_setup(test_output_needs_fresh_cell_voltages, setup),
#if IS_BMS_BOARD(REV1)
        cmocka_unit_test_setup(test_pos_uses_default_for_uncalibrated_battery_mul, setup),
        cmocka_unit_test_setup(test_pos_uses_default_for_uncalibrated_link_mul, setup),
        cmocka_unit_test_setup(test_pos_offset_out_of_range_leaves_model_unchanged, setup),
        cmocka_unit_test_setup(test_pos_mul_out_of_range_leaves_model_unchanged, setup),
        cmocka_unit_test_setup(test_pos_accepts_a_divider_mismatch_offset, setup),
        cmocka_unit_test_setup(test_pos_rejects_more_than_10V, setup),
        cmocka_unit_test_setup(test_pos_accepts_a_positive_offset, setup),
        cmocka_unit_test_setup(test_pos_saves_the_pack_voltage, setup),
        cmocka_unit_test_setup(test_pos_needs_fresh_cell_voltages, setup),
        cmocka_unit_test_setup(test_pos_offset_scales_with_the_pack, setup),
        cmocka_unit_test_setup(test_pos_offset_without_a_pack_voltage_is_used_as_is, setup),
#endif
    };
    return cmocka_run_group_tests(tests, NULL, NULL);
}
