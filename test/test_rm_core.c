/* test_rm_core.c */
#include "unity.h"
#include "sample_ring.h"
#include "app_rm_core.h"
#include "hal_platform.h"
#include "hal_adc.h"
#include "hal_uart.h"
#include "hal_time.h"
#include "hal_gpio.h"
#include "fault_det.h"
#include "median_filter.h"
#include "pt100.h"
#include "alarm_sm.h"
#include "modbus_ctx.h"
#include "pd_proc.h"

#include <stdio.h>
#include <string.h>

static app_ctx_t s_test_app;

/* Helper: same rounding logic as app_rm_core.c centi_to_deci_round */
static int16_t test_centi_to_deci(int32_t cc)
{
    if (cc >= 0) { return (int16_t)((cc + 5) / 10); }
    return (int16_t)((cc - 5) / 10);
}

void mcu_tim_1hz_irq_handler(void)
{
    uint16_t counts = 0U;
    int32_t now_s = (int32_t)hal_time_sec();

    if (hal_adc_read(&counts)) {
        (void)app_on_1hz_tick_isr(&s_test_app, now_s, counts);
    }
}

static void write_text_file(const char *path, const char *content)
{
    FILE *fp = fopen(path, "w");
    TEST_ASSERT_NOT_NULL(fp);
    fputs(content, fp);
    fclose(fp);
}

void test_sample_ring_push_pop_and_wrap(void)
{
    sample_ring_t rb;
    adc_sample_t out;
    uint32_t i;

    sample_ring_init(&rb);
    TEST_ASSERT_TRUE(sample_ring_is_empty(&rb));
    TEST_ASSERT_FALSE(sample_ring_is_full(&rb));
    TEST_ASSERT_EQUAL_UINT32(0U, (uint32_t)sample_ring_count(&rb));
    TEST_ASSERT_FALSE(sample_ring_pop(&rb, &out));

    for (i = 0U; i < (SAMPLE_RING_CAP - 1U); i++) {
        TEST_ASSERT_TRUE(sample_ring_push(&rb, (int32_t)(100U + i), (uint16_t)(2000U + i)));
    }

    TEST_ASSERT_TRUE(sample_ring_is_full(&rb));
    TEST_ASSERT_EQUAL_UINT32((uint32_t)(SAMPLE_RING_CAP - 1U), (uint32_t)sample_ring_count(&rb));
    TEST_ASSERT_FALSE(sample_ring_push(&rb, 999, 1234U));
    TEST_ASSERT_EQUAL_UINT32(1U, rb.drop_count);

    for (i = 0U; i < 10U; i++) {
        TEST_ASSERT_TRUE(sample_ring_pop(&rb, &out));
        TEST_ASSERT_EQUAL_INT32((int32_t)(100U + i), out.t_s);
        TEST_ASSERT_EQUAL_UINT16((uint16_t)(2000U + i), out.adc_counts);
    }

    /* Push 10 more to verify ring buffer wrap-around */
    for (i = 0U; i < 10U; i++) {
        TEST_ASSERT_TRUE(sample_ring_push(&rb, (int32_t)(500U + i), (uint16_t)(3000U + i)));
    }
    TEST_ASSERT_TRUE(sample_ring_is_full(&rb));

    for (i = 10U; i < (SAMPLE_RING_CAP - 1U); i++) {
        TEST_ASSERT_TRUE(sample_ring_pop(&rb, &out));
        TEST_ASSERT_EQUAL_INT32((int32_t)(100U + i), out.t_s);
        TEST_ASSERT_EQUAL_UINT16((uint16_t)(2000U + i), out.adc_counts);
    }
    for (i = 0U; i < 10U; i++) {
        TEST_ASSERT_TRUE(sample_ring_pop(&rb, &out));
        TEST_ASSERT_EQUAL_INT32((int32_t)(500U + i), out.t_s);
        TEST_ASSERT_EQUAL_UINT16((uint16_t)(3000U + i), out.adc_counts);
    }

    TEST_ASSERT_TRUE(sample_ring_is_empty(&rb));
}

void test_app_drain_samples_until_timestamp(void)
{
    app_ctx_t app;

    app_init(&app);
    TEST_ASSERT_TRUE(app_on_1hz_tick_isr(&app, 10, 2100U));
    TEST_ASSERT_TRUE(app_on_1hz_tick_isr(&app, 11, 2101U));
    TEST_ASSERT_TRUE(app_on_1hz_tick_isr(&app, 12, 2102U));

    app_drain_samples_until(&app, 11);
    TEST_ASSERT_EQUAL_UINT32(2U, app.processed_count);
    TEST_ASSERT_TRUE(app.has_last_sample);
    TEST_ASSERT_EQUAL_INT32(11, app.last_t_s);
    TEST_ASSERT_EQUAL_UINT32(1U, (uint32_t)sample_ring_count(&app.ring));

    TEST_ASSERT_TRUE(app_step_one_sample(&app));
    TEST_ASSERT_EQUAL_INT32(12, app.last_t_s);
    TEST_ASSERT_FALSE(app_step_one_sample(&app));
}

void test_hal_csv_replay_ordering_and_outputs(void)
{
    const char *adc_csv = "test_adc_fixture.csv";
    const char *req_csv = "test_req_fixture.csv";
    char *argv_fake[3];
    uint8_t byte = 0U;
    uint8_t rx_frame[16];
    uint16_t rx_len = 0U;
    uint8_t reply[3] = {0x11U, 0x04U, 0x02U};
    FILE *fp;
    char buf[512];
    size_t n;

    write_text_file(adc_csv,
                    "t_s,adc_counts\n"
                    "10,2110\n"
                    "11,2111\n");
    write_text_file(req_csv,
                    "t_s,frame_hex\n"
                    "10,11 04 00 00\n"
                    "12,11 03\n");

    argv_fake[0] = "run_tests";
    argv_fake[1] = (char *)adc_csv;
    argv_fake[2] = (char *)req_csv;

    app_init(&s_test_app);
    hal_gpio_init();
    hal_adc_init();
    hal_uart_init(19200U);

    TEST_ASSERT_TRUE(hal_platform_init(3, argv_fake));
    TEST_ASSERT_FALSE(hal_platform_is_done());

    /* Step 1: ADC at t_s=10 must precede Modbus request at t_s=10 (t_s <= t rule) */
    hal_platform_step();
    TEST_ASSERT_EQUAL_UINT32(10U, hal_time_sec());
    TEST_ASSERT_EQUAL_UINT32(10000000U, hal_time_us());
    TEST_ASSERT_EQUAL_UINT32(1U, (uint32_t)sample_ring_count(&s_test_app.ring));
    TEST_ASSERT_FALSE(hal_uart_rx(&byte));

    /* Step 2: Modbus request at t_s=10 now activates */
    hal_platform_step();
    TEST_ASSERT_EQUAL_UINT32(10U, hal_time_sec());
    rx_len = 0U;
    while (hal_uart_rx(&byte)) {
        TEST_ASSERT_LESS_THAN_UINT16(16U, rx_len);
        rx_frame[rx_len++] = byte;
    }
    TEST_ASSERT_EQUAL_UINT16(4U, rx_len);
    TEST_ASSERT_EQUAL_HEX8(0x11U, rx_frame[0]);
    TEST_ASSERT_EQUAL_HEX8(0x04U, rx_frame[1]);
    TEST_ASSERT_EQUAL_HEX8(0x00U, rx_frame[2]);
    TEST_ASSERT_EQUAL_HEX8(0x00U, rx_frame[3]);

    app_drain_samples_until(&s_test_app, (int32_t)hal_time_sec());
    TEST_ASSERT_EQUAL_UINT32(1U, s_test_app.processed_count);
    TEST_ASSERT_EQUAL_UINT16(3U, hal_uart_tx(reply, 3U));

    /* Step 3: ADC at t_s=11 runs before Modbus request at t_s=12 */
    hal_platform_step();
    TEST_ASSERT_EQUAL_UINT32(11U, hal_time_sec());
    TEST_ASSERT_TRUE(app_step_one_sample(&s_test_app));
    TEST_ASSERT_EQUAL_INT32(11, s_test_app.last_t_s);

    /* Step 4: Modbus request at t_s=12 activates; reply with len=0 logs '-' */
    hal_platform_step();
    TEST_ASSERT_EQUAL_UINT32(12U, hal_time_sec());
    rx_len = 0U;
    while (hal_uart_rx(&byte)) {
        rx_frame[rx_len++] = byte;
    }
    TEST_ASSERT_EQUAL_UINT16(2U, rx_len);
    TEST_ASSERT_EQUAL_HEX8(0x11U, rx_frame[0]);
    TEST_ASSERT_EQUAL_HEX8(0x03U, rx_frame[1]);
    TEST_ASSERT_EQUAL_UINT16(0U, hal_uart_tx(NULL, 0U));

    TEST_ASSERT_TRUE(hal_platform_is_done());

    hal_gpio_write(0U, HAL_GPIO_HIGH);
    hal_gpio_toggle(0U);
    hal_log_event(12, "TEST_EVENT", "NORMAL", "WARNING", "123");

    hal_platform_shutdown();

    fp = fopen("modbus_responses.csv", "r");
    TEST_ASSERT_NOT_NULL(fp);
    n = fread(buf, 1U, sizeof(buf) - 1U, fp);
    buf[n] = '\0';
    fclose(fp);
    TEST_ASSERT_EQUAL_STRING("t_s,frame_hex\n10,11 04 02\n12,-\n", buf);

    fp = fopen("events.csv", "r");
    TEST_ASSERT_NOT_NULL(fp);
    n = fread(buf, 1U, sizeof(buf) - 1U, fp);
    buf[n] = '\0';
    fclose(fp);
    TEST_ASSERT_EQUAL_STRING("t_s,event,from,to,value\n12,TEST_EVENT,NORMAL,WARNING,123\n", buf);

    (void)remove(adc_csv);
    (void)remove(req_csv);
    (void)remove("events.csv");
    (void)remove("modbus_responses.csv");
}

void test_app_timestamp_reject_and_gap(void)
{
    const char *adc_csv = "test_ts_adc_fixture.csv";
    const char *req_csv = "test_ts_req_fixture.csv";
    char *argv_fake[3];
    FILE *fp;
    char buf[512];
    size_t n;

    write_text_file(adc_csv,
                    "t_s,adc_counts\n"
                    "100,2100\n"
                    "100,2101\n"
                    "99,2102\n"
                    "108,2103\n");
    write_text_file(req_csv, "t_s,frame_hex\n");

    argv_fake[0] = "run_tests";
    argv_fake[1] = (char *)adc_csv;
    argv_fake[2] = (char *)req_csv;

    app_init(&s_test_app);
    TEST_ASSERT_TRUE(hal_platform_init(3, argv_fake));

    while (!hal_platform_is_done()) {
        hal_platform_step();
        while (app_step_one_sample(&s_test_app)) {
        }
    }
    hal_platform_shutdown();

    TEST_ASSERT_EQUAL_UINT32(2U, s_test_app.processed_count);
    TEST_ASSERT_EQUAL_UINT32(2U, s_test_app.rejected_count);
    TEST_ASSERT_EQUAL_INT32(108, s_test_app.last_t_s);

    fp = fopen("events.csv", "r");
    TEST_ASSERT_NOT_NULL(fp);
    n = fread(buf, 1U, sizeof(buf) - 1U, fp);
    buf[n] = '\0';
    fclose(fp);

    TEST_ASSERT_EQUAL_STRING(
        "t_s,event,from,to,value\n"
        "100,SAMPLE_REJECTED,,,2101\n"
        "99,SAMPLE_REJECTED,,,2102\n"
        "108,DATA_GAP,,,7\n",
        buf);

    (void)remove(adc_csv);
    (void)remove(req_csv);
    (void)remove("events.csv");
    (void)remove("modbus_responses.csv");
}

void test_fault_det_open_confirm_and_clear(void)
{
    fault_det_t fd;
    bool just_cleared = false;
    bool active;
    uint8_t i;

    fault_det_init(&fd);
    TEST_ASSERT_FALSE(fault_det_is_active(&fd));

    /* 1st and 2nd out-of-range high samples → NOT confirmed yet */
    active = fault_det_update(&fd, 4095U, &just_cleared);
    TEST_ASSERT_FALSE(active);
    TEST_ASSERT_FALSE(just_cleared);
    active = fault_det_update(&fd, 4090U, &just_cleared);
    TEST_ASSERT_FALSE(active);

    /* An in-range sample resets the streak */
    active = fault_det_update(&fd, 2100U, &just_cleared);
    TEST_ASSERT_FALSE(active);

    /* Now 3 consecutive >= 4090 → FAULT_OPEN confirms on 3rd */
    TEST_ASSERT_FALSE(fault_det_update(&fd, 4095U, &just_cleared));
    TEST_ASSERT_FALSE(fault_det_update(&fd, 4095U, &just_cleared));
    active = fault_det_update(&fd, 4095U, &just_cleared);
    TEST_ASSERT_TRUE(active);
    TEST_ASSERT_FALSE(just_cleared);
    TEST_ASSERT_EQUAL_INT(FAULT_OPEN, fault_det_active_type(&fd));

    /* 9 consecutive in-range samples: fault still active */
    for (i = 0U; i < 9U; i++) {
        active = fault_det_update(&fd, 2100U, &just_cleared);
        TEST_ASSERT_TRUE(active);
        TEST_ASSERT_FALSE(just_cleared);
    }

    /* 10th consecutive in-range sample → fault clears */
    active = fault_det_update(&fd, 2100U, &just_cleared);
    TEST_ASSERT_FALSE(active);
    TEST_ASSERT_TRUE(just_cleared);
    TEST_ASSERT_EQUAL_INT(FAULT_NONE, fault_det_active_type(&fd));

    /* Next in-range samples run clean (no fault) */
    active = fault_det_update(&fd, 2100U, &just_cleared);
    TEST_ASSERT_FALSE(active);
    TEST_ASSERT_FALSE(just_cleared);
}

void test_fault_det_short_resets_clear_counter(void)
{
    fault_det_t fd;
    bool just_cleared = false;
    bool active;
    uint8_t i;

    fault_det_init(&fd);

    /* Trigger a SHORT: 3 consecutive <= 5 */
    TEST_ASSERT_FALSE(fault_det_update(&fd, 2U, &just_cleared));
    TEST_ASSERT_FALSE(fault_det_update(&fd, 5U, &just_cleared));
    active = fault_det_update(&fd, 0U, &just_cleared);
    TEST_ASSERT_TRUE(active);
    TEST_ASSERT_EQUAL_INT(FAULT_SHORT, fault_det_active_type(&fd));

    /* 5 in-range: not yet cleared */
    for (i = 0U; i < 5U; i++) {
        (void)fault_det_update(&fd, 2100U, &just_cleared);
    }
    TEST_ASSERT_TRUE(fault_det_is_active(&fd));

    /* Another out-of-range resets the counter */
    active = fault_det_update(&fd, 0U, &just_cleared);
    TEST_ASSERT_TRUE(active);
    TEST_ASSERT_FALSE(just_cleared);

    /* Must now reach 10 more in-range before clearing */
    for (i = 0U; i < 9U; i++) {
        active = fault_det_update(&fd, 2100U, &just_cleared);
        TEST_ASSERT_TRUE(active);
    }
    active = fault_det_update(&fd, 2100U, &just_cleared);
    TEST_ASSERT_FALSE(active);
    TEST_ASSERT_TRUE(just_cleared);
}

void test_fault_det_stuck_confirm_and_clear(void)
{
    fault_det_t fd;
    bool just_cleared = false;
    bool active;
    uint16_t i;

    fault_det_init(&fd);

    /* 299 consecutive identical in-range samples → NOT stuck yet */
    for (i = 0U; i < FAULT_STUCK_CONSEC - 1U; i++) {
        active = fault_det_update(&fd, 2215U, &just_cleared);
        TEST_ASSERT_FALSE(active);
        TEST_ASSERT_FALSE(just_cleared);
    }

    /* 300th identical sample → FAULT_STUCK confirms */
    active = fault_det_update(&fd, 2215U, &just_cleared);
    TEST_ASSERT_TRUE(active);
    TEST_ASSERT_FALSE(just_cleared);
    TEST_ASSERT_EQUAL_INT(FAULT_STUCK, fault_det_active_type(&fd));

    /* Repeating stuck value never starts clear counter */
    for (i = 0U; i < 15U; i++) {
        active = fault_det_update(&fd, 2215U, &just_cleared);
        TEST_ASSERT_TRUE(active);
        TEST_ASSERT_FALSE(just_cleared);
    }

    /* Counting starts at the first changed value; 9 more (total 10) clears it */
    for (i = 0U; i < FAULT_CLEAR_CONSEC - 1U; i++) {
        active = fault_det_update(&fd, (uint16_t)(2200U + i), &just_cleared);
        TEST_ASSERT_TRUE(active);
        TEST_ASSERT_FALSE(just_cleared);
    }
    active = fault_det_update(&fd, 2210U, &just_cleared);
    TEST_ASSERT_FALSE(active);
    TEST_ASSERT_TRUE(just_cleared);
    TEST_ASSERT_EQUAL_INT(FAULT_NONE, fault_det_active_type(&fd));
}

void test_fault_det_oor_breaks_stuck_run(void)
{
    fault_det_t fd;
    bool just_cleared = false;
    uint16_t i;

    fault_det_init(&fd);

    /* 299 identical samples */
    for (i = 0U; i < FAULT_STUCK_CONSEC - 1U; i++) {
        TEST_ASSERT_FALSE(fault_det_update(&fd, 2215U, &just_cleared));
    }

    /* 1 out-of-range sample breaks the stuck run (not enough for OPEN either) */
    TEST_ASSERT_FALSE(fault_det_update(&fd, 4095U, &just_cleared));
    TEST_ASSERT_EQUAL_INT(FAULT_NONE, fault_det_active_type(&fd));

    /* Next 299 identical samples should NOT declare FAULT_STUCK */
    for (i = 0U; i < FAULT_STUCK_CONSEC - 1U; i++) {
        TEST_ASSERT_FALSE(fault_det_update(&fd, 2215U, &just_cleared));
    }
    /* 300th after reset declares FAULT_STUCK */
    TEST_ASSERT_TRUE(fault_det_update(&fd, 2215U, &just_cleared));
    TEST_ASSERT_EQUAL_INT(FAULT_STUCK, fault_det_active_type(&fd));
}

void test_range_gate_skips_filter_during_fault(void)
{
    const char *adc_csv = "test_rg_adc.csv";
    const char *req_csv = "test_rg_req.csv";
    char *argv_fake[3];
    FILE *fp;
    char buf[1024];
    size_t n;

    /* Sequence:
     * t=1      2100  in-range → processed (1st valid, no history)
     * t=2..4   4095  OPEN ×3  → fault onset logged on t=4 (3rd consecutive)
     * t=5      4095  OPEN     → still fault
     * t=6..15  2100 ×10       → clears on t=15 (10th consecutive in-range)
     * t=16     2100  in-range → processed normally after clear
     */
    write_text_file(adc_csv,
        "t_s,adc_counts\n"
        "1,2100\n"
        "2,4095\n"
        "3,4095\n"
        "4,4095\n"
        "5,4095\n"
        "6,2100\n7,2100\n8,2100\n9,2100\n10,2100\n"
        "11,2100\n12,2100\n13,2100\n14,2100\n15,2100\n"
        "16,2100\n");
    write_text_file(req_csv, "t_s,frame_hex\n");

    argv_fake[0] = "run_tests";
    argv_fake[1] = (char *)adc_csv;
    argv_fake[2] = (char *)req_csv;

    app_init(&s_test_app);
    TEST_ASSERT_TRUE(hal_platform_init(3, argv_fake));

    while (!hal_platform_is_done()) {
        hal_platform_step();
        while (app_step_one_sample(&s_test_app)) {
        }
    }
    hal_platform_shutdown();

    /* processed_count = 1 (t=1) + 1 (t=15 clears) + 1 (t=16) = 3 */
    TEST_ASSERT_EQUAL_UINT32(3U, s_test_app.processed_count);
    /* 11 samples blocked by confirmed fault: t=4,5 (OOR) + t=6..14 (9 in-range during fault) */
    TEST_ASSERT_EQUAL_UINT32(11U, s_test_app.fault_active_count);

    fp = fopen("events.csv", "r");
    TEST_ASSERT_NOT_NULL(fp);
    n = fread(buf, 1U, sizeof(buf) - 1U, fp);
    buf[n] = '\0';
    fclose(fp);

    /* Must contain fault onset and clear events */
    TEST_ASSERT_NOT_NULL(strstr(buf, "FAULT_OPEN"));
    TEST_ASSERT_NOT_NULL(strstr(buf, "FAULT_CLEAR"));

    (void)remove(adc_csv);
    (void)remove(req_csv);
    (void)remove("events.csv");
    (void)remove("modbus_responses.csv");
}

void test_median_filter_not_primed_until_5_samples(void)
{
    median_filter_t mf;
    uint16_t median = 0U;
    bool primed;
    uint8_t i;

    median_filter_reset(&mf);
    TEST_ASSERT_FALSE(median_filter_is_primed(&mf));

    /* First 4 pushes: not primed, sentinel returned */
    for (i = 0U; i < 4U; i++) {
        primed = median_filter_push(&mf, 2100U, &median);
        TEST_ASSERT_FALSE(primed);
        TEST_ASSERT_EQUAL_HEX16(0x8000U, median);
    }

    /* 5th push: primed, correct median returned */
    primed = median_filter_push(&mf, 2100U, &median);
    TEST_ASSERT_TRUE(primed);
    TEST_ASSERT_EQUAL_UINT16(2100U, median);
    TEST_ASSERT_TRUE(median_filter_is_primed(&mf));
}

void test_median_filter_spike_rejection(void)
{
    /* Window: [2100, 2102, 9999, 2101, 2103]
     * Sorted: [2100, 2101, 2102, 2103, 9999]
     * Median: 2102 (spike at 9999 is removed) */
    median_filter_t mf;
    uint16_t median = 0U;

    median_filter_reset(&mf);
    (void)median_filter_push(&mf, 2100U, &median);
    (void)median_filter_push(&mf, 2102U, &median);
    (void)median_filter_push(&mf, 9999U, &median); /* spike */
    (void)median_filter_push(&mf, 2101U, &median);
    (void)median_filter_push(&mf, 2103U, &median);

    TEST_ASSERT_TRUE(median_filter_is_primed(&mf));
    TEST_ASSERT_EQUAL_UINT16(2102U, median);
}

void test_median_filter_two_spike_rejection(void)
{
    /* Window: [2100, 1U, 1U, 2101, 2102]
     * Sorted: [1, 1, 2100, 2101, 2102]
     * Median: 2100 (two spikes low, median is still the central mass) */
    median_filter_t mf;
    uint16_t median = 0U;

    median_filter_reset(&mf);
    (void)median_filter_push(&mf, 2100U, &median);
    (void)median_filter_push(&mf, 6U,    &median); /* low spike */
    (void)median_filter_push(&mf, 6U,    &median); /* low spike */
    (void)median_filter_push(&mf, 2101U, &median);
    (void)median_filter_push(&mf, 2102U, &median);

    TEST_ASSERT_EQUAL_UINT16(2100U, median);
}

void test_median_filter_slides_correctly(void)
{
    /* After primed, the window slides: oldest element drops off.
     * Window after 7 pushes of [100,200,300,400,500,600,700]:
     * Last 5: [300,400,500,600,700] → sorted → median = 500 */
    median_filter_t mf;
    uint16_t median = 0U;

    median_filter_reset(&mf);
    (void)median_filter_push(&mf, 100U, &median);
    (void)median_filter_push(&mf, 200U, &median);
    (void)median_filter_push(&mf, 300U, &median);
    (void)median_filter_push(&mf, 400U, &median);
    (void)median_filter_push(&mf, 500U, &median); /* primes: median=300 */
    TEST_ASSERT_EQUAL_UINT16(300U, median);

    (void)median_filter_push(&mf, 600U, &median); /* window [200..600]: median=400 */
    TEST_ASSERT_EQUAL_UINT16(400U, median);

    (void)median_filter_push(&mf, 700U, &median); /* window [300..700]: median=500 */
    TEST_ASSERT_EQUAL_UINT16(500U, median);
}

void test_median_filter_reset_on_fault_clear(void)
{
    /* Simulate fault clearing mid-stream: filter must reset, re-prime
     * from scratch on the clearing sample. */
    const char *adc_csv = "test_mf_reset.csv";
    const char *req_csv = "test_mf_req.csv";
    char *argv_fake[3];

    /* t=1..4  : 2100 (4 samples, not primed yet)
     * t=5..7  : 4095 × 3 → FAULT_OPEN on 3rd consecutive sample
     * t=8..17 : 2100 × 10 → fault clears on t=17 (filter resets + 1st input)
     * t=18..21: 2100 × 4  → still not primed (need 4 more after clearing sample)
     * t=22    : 2100 → 5th after reset → primed */
    write_text_file(adc_csv,
        "t_s,adc_counts\n"
        "1,2100\n2,2100\n3,2100\n4,2100\n"
        "5,4095\n6,4095\n7,4095\n"
        "8,2100\n9,2100\n10,2100\n11,2100\n12,2100\n"
        "13,2100\n14,2100\n15,2100\n16,2100\n17,2100\n"
        "18,2100\n19,2100\n20,2100\n21,2100\n22,2100\n");
    write_text_file(req_csv, "t_s,frame_hex\n");

    argv_fake[0] = "run_tests";
    argv_fake[1] = (char *)adc_csv;
    argv_fake[2] = (char *)req_csv;

    app_init(&s_test_app);
    TEST_ASSERT_TRUE(hal_platform_init(3, argv_fake));

    while (!hal_platform_is_done()) {
        hal_platform_step();
        while (app_step_one_sample(&s_test_app)) {}
    }
    hal_platform_shutdown();

    /* Filter should be primed at t=22 (t=17 is 1st, 18..21 are 2..5 -> wait: 17,18,19,20,21 is 5th, 22 is 6th) */
    TEST_ASSERT_TRUE(s_test_app.filter_primed);
    TEST_ASSERT_EQUAL_UINT16(2100U, s_test_app.last_median);

    /* 1 confirmed fault sample (t=7) + 9 in-range during fault (t=8..16) */
    TEST_ASSERT_EQUAL_UINT32(1U + 9U, s_test_app.fault_active_count);

    (void)remove(adc_csv);
    (void)remove(req_csv);
    (void)remove("events.csv");
    (void)remove("modbus_responses.csv");
}

void test_pt100_counts_to_centi_c(void)
{
    int32_t temperature = APP_TEMPERATURE_INVALID;

    TEST_ASSERT_TRUE(pt100_counts_to_centi_c(219U, &temperature));
    TEST_ASSERT_INT32_WITHIN(5, -3998, temperature);

    TEST_ASSERT_TRUE(pt100_counts_to_centi_c(1023U, &temperature));
    TEST_ASSERT_INT32_WITHIN(5, -4, temperature);

    TEST_ASSERT_TRUE(pt100_counts_to_centi_c(1024U, &temperature));
    TEST_ASSERT_INT32_WITHIN(5, 1, temperature);

    TEST_ASSERT_TRUE(pt100_counts_to_centi_c(3021U, &temperature));
    TEST_ASSERT_INT32_WITHIN(5, 10135, temperature);

    TEST_ASSERT_TRUE(pt100_counts_to_centi_c(3959U, &temperature));
    TEST_ASSERT_INT32_WITHIN(5, 15005, temperature);

    temperature = 1234;
    TEST_ASSERT_FALSE(pt100_counts_to_centi_c(4096U, &temperature));
    TEST_ASSERT_EQUAL_INT32(1234, temperature);
    TEST_ASSERT_FALSE(pt100_counts_to_centi_c(1024U, NULL));
}

void test_app_pt100_conversion_waits_for_median(void)
{
    app_ctx_t app;
    uint8_t i;

    app_init(&app);
    TEST_ASSERT_EQUAL_INT32(APP_TEMPERATURE_INVALID, app.last_temperature_centi_c);

    for (i = 0U; i < MEDIAN_WIN - 1U; i++) {
        TEST_ASSERT_TRUE(app_on_1hz_tick_isr(&app, (int32_t)i + 1, 1024U));
        TEST_ASSERT_TRUE(app_step_one_sample(&app));
        TEST_ASSERT_EQUAL_INT32(APP_TEMPERATURE_INVALID,
                                app.last_temperature_centi_c);
    }

    TEST_ASSERT_TRUE(app_on_1hz_tick_isr(&app, 5, 1024U));
    TEST_ASSERT_TRUE(app_step_one_sample(&app));
    TEST_ASSERT_TRUE(app.filter_primed);
    TEST_ASSERT_EQUAL_INT32(1, app.last_temperature_centi_c);

    TEST_ASSERT_TRUE(app_on_1hz_tick_isr(&app, 6, 4095U));
    TEST_ASSERT_TRUE(app_step_one_sample(&app));
    TEST_ASSERT_TRUE(app_on_1hz_tick_isr(&app, 7, 4095U));
    TEST_ASSERT_TRUE(app_step_one_sample(&app));
    TEST_ASSERT_TRUE(app_on_1hz_tick_isr(&app, 8, 4095U));
    TEST_ASSERT_TRUE(app_step_one_sample(&app));
    TEST_ASSERT_EQUAL_INT32(APP_TEMPERATURE_INVALID,
                            app.last_temperature_centi_c);
}

void test_app_iir_smoothing_and_fault_recovery(void)
{
    static const uint16_t first_window[MEDIAN_WIN] = {
        1024U, 1100U, 1200U, 1300U, 1400U
    };
    app_ctx_t app;
    int32_t temperature;
    int32_t expected;
    int32_t previous;
    int32_t t_s = 1;
    uint8_t i;

    app_init(&app);
    TEST_ASSERT_EQUAL_UINT16(APP_IR0_UNPRIMED, app.last_ir0);

    for (i = 0U; i < MEDIAN_WIN - 1U; i++) {
        TEST_ASSERT_TRUE(app_on_1hz_tick_isr(&app, t_s++, first_window[i]));
        TEST_ASSERT_TRUE(app_step_one_sample(&app));
        TEST_ASSERT_FALSE(app.iir_primed);
        TEST_ASSERT_EQUAL_INT32(APP_TEMPERATURE_INVALID,
                                app.last_smoothed_temperature_centi_c);
        TEST_ASSERT_EQUAL_UINT16(APP_IR0_UNPRIMED, app.last_ir0);
    }

    TEST_ASSERT_TRUE(app_on_1hz_tick_isr(&app, t_s++, first_window[4]));
    TEST_ASSERT_TRUE(app_step_one_sample(&app));
    TEST_ASSERT_TRUE(app.filter_primed);
    TEST_ASSERT_TRUE(app.iir_primed);
    TEST_ASSERT_EQUAL_UINT16(1200U, app.last_median);
    TEST_ASSERT_TRUE(pt100_counts_to_centi_c(1200U, &temperature));
    TEST_ASSERT_EQUAL_INT32(temperature,
                            app.last_smoothed_temperature_centi_c);
    TEST_ASSERT_EQUAL_UINT16((uint16_t)test_centi_to_deci(temperature), app.last_ir0);

    previous = app.last_smoothed_temperature_centi_c;
    TEST_ASSERT_TRUE(pt100_counts_to_centi_c(1300U, &temperature));
    expected = previous + (temperature - previous) / 8;
    TEST_ASSERT_TRUE(app_on_1hz_tick_isr(&app, t_s++, 2000U));
    TEST_ASSERT_TRUE(app_step_one_sample(&app));
    TEST_ASSERT_EQUAL_UINT16(1300U, app.last_median);
    TEST_ASSERT_EQUAL_INT32(expected,
                            app.last_smoothed_temperature_centi_c);
    TEST_ASSERT_EQUAL_UINT16((uint16_t)test_centi_to_deci(expected), app.last_ir0);

    previous = app.last_smoothed_temperature_centi_c;
    TEST_ASSERT_TRUE(pt100_counts_to_centi_c(1400U, &temperature));
    expected = previous + (temperature - previous) / 8;
    TEST_ASSERT_TRUE(app_on_1hz_tick_isr(&app, t_s++, 2100U));
    TEST_ASSERT_TRUE(app_step_one_sample(&app));
    TEST_ASSERT_EQUAL_UINT16(1400U, app.last_median);
    TEST_ASSERT_EQUAL_INT32(expected,
                            app.last_smoothed_temperature_centi_c);
    TEST_ASSERT_EQUAL_UINT16((uint16_t)test_centi_to_deci(expected), app.last_ir0);

    TEST_ASSERT_TRUE(app_on_1hz_tick_isr(&app, t_s++, 4095U));
    TEST_ASSERT_TRUE(app_step_one_sample(&app));
    TEST_ASSERT_TRUE(app_on_1hz_tick_isr(&app, t_s++, 4095U));
    TEST_ASSERT_TRUE(app_step_one_sample(&app));
    TEST_ASSERT_TRUE(app_on_1hz_tick_isr(&app, t_s++, 4095U));
    TEST_ASSERT_TRUE(app_step_one_sample(&app));
    TEST_ASSERT_FALSE(app.iir_primed);
    TEST_ASSERT_EQUAL_UINT16(APP_IR0_UNPRIMED, app.last_ir0);

    for (i = 0U; i < FAULT_CLEAR_CONSEC - 1U; i++) {
        TEST_ASSERT_TRUE(app_on_1hz_tick_isr(&app, t_s++, 1024U));
        TEST_ASSERT_TRUE(app_step_one_sample(&app));
        TEST_ASSERT_EQUAL_UINT16(APP_IR0_UNPRIMED, app.last_ir0);
    }

    TEST_ASSERT_TRUE(app_on_1hz_tick_isr(&app, t_s++, 1024U));
    TEST_ASSERT_TRUE(app_step_one_sample(&app));
    TEST_ASSERT_FALSE(app.filter_primed);
    TEST_ASSERT_FALSE(app.iir_primed);
    TEST_ASSERT_EQUAL_UINT16(APP_IR0_UNPRIMED, app.last_ir0);

    for (i = 0U; i < MEDIAN_WIN - 2U; i++) {
        TEST_ASSERT_TRUE(app_on_1hz_tick_isr(&app, t_s++, 1024U));
        TEST_ASSERT_TRUE(app_step_one_sample(&app));
        TEST_ASSERT_FALSE(app.iir_primed);
        TEST_ASSERT_EQUAL_UINT16(APP_IR0_UNPRIMED, app.last_ir0);
    }

    TEST_ASSERT_TRUE(app_on_1hz_tick_isr(&app, t_s++, 1024U));
    TEST_ASSERT_TRUE(app_step_one_sample(&app));
    TEST_ASSERT_TRUE(app.iir_primed);
    TEST_ASSERT_TRUE(pt100_counts_to_centi_c(1024U, &temperature));
    TEST_ASSERT_EQUAL_INT32(temperature,
                            app.last_smoothed_temperature_centi_c);
    TEST_ASSERT_EQUAL_UINT16((uint16_t)test_centi_to_deci(temperature), app.last_ir0);
}

/* ================================================================== */
/*  Alarm State Machine tests                                          */
/* ================================================================== */

void test_alarm_sm_normal_to_warning(void)
{
    alarm_sm_t sm;
    uint8_t i;
    alarm_sm_init(&sm);

    /* Feed N-1 samples at warning threshold — should NOT transition */
    for (i = 0U; i < ALARM_DEFAULT_N_SAMPLES - 1U; i++) {
        TEST_ASSERT_FALSE(alarm_sm_update(&sm, ALARM_DEFAULT_W_DECI_C * 10,
                                          false, false));
        TEST_ASSERT_EQUAL_INT(ALARM_NORMAL, alarm_sm_state(&sm));
    }

    /* Nth sample triggers transition */
    TEST_ASSERT_TRUE(alarm_sm_update(&sm, ALARM_DEFAULT_W_DECI_C * 10,
                                     false, false));
    TEST_ASSERT_EQUAL_INT(ALARM_WARNING, alarm_sm_state(&sm));
}

void test_alarm_sm_normal_skips_to_alarm(void)
{
    alarm_sm_t sm;
    uint8_t i;
    alarm_sm_init(&sm);

    /* Feed N samples at alarm threshold — should skip WARNING */
    for (i = 0U; i < ALARM_DEFAULT_N_SAMPLES - 1U; i++) {
        TEST_ASSERT_FALSE(alarm_sm_update(&sm, ALARM_DEFAULT_A_DECI_C * 10,
                                          false, false));
        TEST_ASSERT_EQUAL_INT(ALARM_NORMAL, alarm_sm_state(&sm));
    }

    TEST_ASSERT_TRUE(alarm_sm_update(&sm, ALARM_DEFAULT_A_DECI_C * 10,
                                     false, false));
    TEST_ASSERT_EQUAL_INT(ALARM_ALARM, alarm_sm_state(&sm));
}

void test_alarm_sm_warning_to_alarm(void)
{
    alarm_sm_t sm;
    uint8_t i;
    alarm_sm_init(&sm);

    /* First get to WARNING state */
    for (i = 0U; i < ALARM_DEFAULT_N_SAMPLES; i++) {
        alarm_sm_update(&sm, ALARM_DEFAULT_W_DECI_C * 10, false, false);
    }
    TEST_ASSERT_EQUAL_INT(ALARM_WARNING, alarm_sm_state(&sm));

    /* Now escalate to ALARM */
    for (i = 0U; i < ALARM_DEFAULT_N_SAMPLES - 1U; i++) {
        TEST_ASSERT_FALSE(alarm_sm_update(&sm, ALARM_DEFAULT_A_DECI_C * 10,
                                          false, false));
        TEST_ASSERT_EQUAL_INT(ALARM_WARNING, alarm_sm_state(&sm));
    }

    TEST_ASSERT_TRUE(alarm_sm_update(&sm, ALARM_DEFAULT_A_DECI_C * 10,
                                     false, false));
    TEST_ASSERT_EQUAL_INT(ALARM_ALARM, alarm_sm_state(&sm));
}

void test_alarm_sm_hysteresis_clears_warning(void)
{
    alarm_sm_t sm;
    uint8_t i;
    int32_t below_hyst;
    alarm_sm_init(&sm);

    /* Get to WARNING */
    for (i = 0U; i < ALARM_DEFAULT_N_SAMPLES; i++) {
        alarm_sm_update(&sm, ALARM_DEFAULT_W_DECI_C * 10, false, false);
    }
    TEST_ASSERT_EQUAL_INT(ALARM_WARNING, alarm_sm_state(&sm));

    /* Temperature below (W - H) for N samples clears to NORMAL */
    below_hyst = (ALARM_DEFAULT_W_DECI_C - ALARM_DEFAULT_H_DECI_C) * 10 - 1;
    for (i = 0U; i < ALARM_DEFAULT_N_SAMPLES - 1U; i++) {
        TEST_ASSERT_FALSE(alarm_sm_update(&sm, below_hyst, false, false));
        TEST_ASSERT_EQUAL_INT(ALARM_WARNING, alarm_sm_state(&sm));
    }

    TEST_ASSERT_TRUE(alarm_sm_update(&sm, below_hyst, false, false));
    TEST_ASSERT_EQUAL_INT(ALARM_NORMAL, alarm_sm_state(&sm));
}

void test_alarm_sm_alarm_to_warning_not_normal(void)
{
    alarm_sm_t sm;
    uint8_t i;
    int32_t below_alarm_hyst;
    alarm_sm_init(&sm);

    /* Get to ALARM directly */
    for (i = 0U; i < ALARM_DEFAULT_N_SAMPLES; i++) {
        alarm_sm_update(&sm, ALARM_DEFAULT_A_DECI_C * 10, false, false);
    }
    TEST_ASSERT_EQUAL_INT(ALARM_ALARM, alarm_sm_state(&sm));

    /* Drop below (A - H) for N samples → WARNING, not NORMAL */
    below_alarm_hyst = (ALARM_DEFAULT_A_DECI_C - ALARM_DEFAULT_H_DECI_C) * 10 - 1;
    for (i = 0U; i < ALARM_DEFAULT_N_SAMPLES - 1U; i++) {
        TEST_ASSERT_FALSE(alarm_sm_update(&sm, below_alarm_hyst, false, false));
        TEST_ASSERT_EQUAL_INT(ALARM_ALARM, alarm_sm_state(&sm));
    }

    TEST_ASSERT_TRUE(alarm_sm_update(&sm, below_alarm_hyst, false, false));
    TEST_ASSERT_EQUAL_INT(ALARM_WARNING, alarm_sm_state(&sm));
}

void test_alarm_sm_fault_enters_sensor_fault(void)
{
    alarm_sm_t sm;
    uint8_t i;
    alarm_sm_init(&sm);

    /* Get to WARNING first */
    for (i = 0U; i < ALARM_DEFAULT_N_SAMPLES; i++) {
        alarm_sm_update(&sm, ALARM_DEFAULT_W_DECI_C * 10, false, false);
    }
    TEST_ASSERT_EQUAL_INT(ALARM_WARNING, alarm_sm_state(&sm));

    /* Fault immediately transitions WARNING -> SENSOR_FAULT */
    TEST_ASSERT_TRUE(alarm_sm_update(&sm, 0, true, false));
    TEST_ASSERT_EQUAL_INT(ALARM_SENSOR_FAULT, alarm_sm_state(&sm));

    /* While fault stays active, no transition */
    TEST_ASSERT_FALSE(alarm_sm_update(&sm, 0, true, false));
    TEST_ASSERT_EQUAL_INT(ALARM_SENSOR_FAULT, alarm_sm_state(&sm));

    /* Also verify ALARM -> SENSOR_FAULT immediately */
    alarm_sm_init(&sm);
    for (i = 0U; i < ALARM_DEFAULT_N_SAMPLES; i++) {
        alarm_sm_update(&sm, ALARM_DEFAULT_A_DECI_C * 10, false, false);
    }
    TEST_ASSERT_EQUAL_INT(ALARM_ALARM, alarm_sm_state(&sm));
    TEST_ASSERT_TRUE(alarm_sm_update(&sm, 0, true, false));
    TEST_ASSERT_EQUAL_INT(ALARM_SENSOR_FAULT, alarm_sm_state(&sm));
}

void test_alarm_sm_fault_clear_returns_normal(void)
{
    alarm_sm_t sm;
    alarm_sm_init(&sm);

    /* Enter SENSOR_FAULT */
    alarm_sm_update(&sm, 0, true, false);
    TEST_ASSERT_EQUAL_INT(ALARM_SENSOR_FAULT, alarm_sm_state(&sm));

    /* Clear returns to NORMAL immediately */
    TEST_ASSERT_TRUE(alarm_sm_update(&sm, 0, false, true));
    TEST_ASSERT_EQUAL_INT(ALARM_NORMAL, alarm_sm_state(&sm));

    /* Debounce counters should be reset — verify by needing full N samples */
    TEST_ASSERT_FALSE(alarm_sm_update(&sm, ALARM_DEFAULT_W_DECI_C * 10,
                                      false, false));
    TEST_ASSERT_EQUAL_INT(ALARM_NORMAL, alarm_sm_state(&sm));
}

void test_alarm_sm_debounce_reset_on_dip(void)
{
    alarm_sm_t sm;
    uint8_t i;
    alarm_sm_init(&sm);

    /* Feed N-1 above warning, then 1 below → counter resets */
    for (i = 0U; i < ALARM_DEFAULT_N_SAMPLES - 1U; i++) {
        alarm_sm_update(&sm, ALARM_DEFAULT_W_DECI_C * 10, false, false);
    }
    TEST_ASSERT_EQUAL_INT(ALARM_NORMAL, alarm_sm_state(&sm));

    /* One sample below warning resets debounce */
    alarm_sm_update(&sm, 0, false, false);
    TEST_ASSERT_EQUAL_INT(ALARM_NORMAL, alarm_sm_state(&sm));

    /* Now need full N samples again */
    for (i = 0U; i < ALARM_DEFAULT_N_SAMPLES - 1U; i++) {
        TEST_ASSERT_FALSE(alarm_sm_update(&sm, ALARM_DEFAULT_W_DECI_C * 10,
                                          false, false));
    }
    TEST_ASSERT_TRUE(alarm_sm_update(&sm, ALARM_DEFAULT_W_DECI_C * 10,
                                     false, false));
    TEST_ASSERT_EQUAL_INT(ALARM_WARNING, alarm_sm_state(&sm));
}

void test_alarm_sm_mixed_warn_then_alarm_enters_warning(void)
{
    alarm_sm_t sm;
    uint8_t i;
    alarm_sm_init(&sm);

    /* 9 samples in [W, A), then 1 sample >= A:
     * only 1 sample was >= A, while 10 consecutive were >= W,
     * so state must transition to WARNING (not skip to ALARM). */
    for (i = 0U; i < ALARM_DEFAULT_N_SAMPLES - 1U; i++) {
        TEST_ASSERT_FALSE(alarm_sm_update(&sm, ALARM_DEFAULT_W_DECI_C * 10,
                                          false, false));
    }
    TEST_ASSERT_TRUE(alarm_sm_update(&sm, ALARM_DEFAULT_A_DECI_C * 10,
                                     false, false));
    TEST_ASSERT_EQUAL_INT(ALARM_WARNING, alarm_sm_state(&sm));
}

void test_alarm_sm_end_to_end_pipeline(void)
{
    const char *adc_csv = "test_alarm_adc.csv";
    const char *req_csv = "test_alarm_req.csv";
    char *argv_fake[3];
    FILE *adc_fp;
    FILE *ev_fp;
    char buf[1024];
    size_t n;
    int32_t t = 1;

    adc_fp = fopen(adc_csv, "w");
    TEST_ASSERT_NOT_NULL(adc_fp);
    fputs("t_s,adc_counts\n", adc_fp);
    /* 14 samples at 2715 (~85.5 C) -> 4 to prime median+IIR, then 10 to trigger WARNING */
    for (; t <= 14; t++) {
        fprintf(adc_fp, "%d,2715\n", t);
    }
    /* Fault open on t=15..17 (3 consecutive) -> FAULT_OPEN + SENSOR_FAULT */
    fprintf(adc_fp, "%d,4095\n", t++);
    fprintf(adc_fp, "%d,4095\n", t++);
    fprintf(adc_fp, "%d,4095\n", t++);
    /* 10 good samples (t=18..27) -> FAULT_CLEAR + SENSOR_FAULT->NORMAL */
    for (;t <= 27; t++) {
        fprintf(adc_fp, "%d,2100\n", t);
    }
    fclose(adc_fp);

    write_text_file(req_csv, "t_s,frame_hex\n");
    argv_fake[0] = "run_tests";
    argv_fake[1] = (char *)adc_csv;
    argv_fake[2] = (char *)req_csv;

    app_init(&s_test_app);
    TEST_ASSERT_TRUE(hal_platform_init(3, argv_fake));
    while (!hal_platform_is_done()) {
        hal_platform_step();
        while (app_step_one_sample(&s_test_app)) {}
    }
    hal_platform_shutdown();

    TEST_ASSERT_EQUAL_INT(ALARM_NORMAL, alarm_sm_state(&s_test_app.alarm));

    ev_fp = fopen("events.csv", "r");
    TEST_ASSERT_NOT_NULL(ev_fp);
    n = fread(buf, 1U, sizeof(buf) - 1U, ev_fp);
    buf[n] = '\0';
    fclose(ev_fp);

    TEST_ASSERT_NOT_NULL(strstr(buf, "14,STATE,NORMAL,WARNING,"));
    TEST_ASSERT_NOT_NULL(strstr(buf, "17,FAULT_OPEN,,,\n"));
    TEST_ASSERT_NOT_NULL(strstr(buf, "17,STATE,WARNING,SENSOR_FAULT,"));
    TEST_ASSERT_NOT_NULL(strstr(buf, "27,FAULT_CLEAR,,,\n"));
    TEST_ASSERT_NOT_NULL(strstr(buf, "27,STATE,SENSOR_FAULT,NORMAL,"));

    (void)remove(adc_csv);
    (void)remove(req_csv);
    (void)remove("events.csv");
    (void)remove("modbus_responses.csv");
}

void test_alarm_sm_state_str(void)
{
    TEST_ASSERT_EQUAL_STRING("NORMAL",       alarm_sm_state_str(ALARM_NORMAL));
    TEST_ASSERT_EQUAL_STRING("WARNING",      alarm_sm_state_str(ALARM_WARNING));
    TEST_ASSERT_EQUAL_STRING("ALARM",        alarm_sm_state_str(ALARM_ALARM));
    TEST_ASSERT_EQUAL_STRING("SENSOR_FAULT", alarm_sm_state_str(ALARM_SENSOR_FAULT));
}

/* ================================================================== */
/*  Modbus RTU Server tests                                            */
/* ================================================================== */

static uint16_t build_mb_frame_with_crc(uint8_t *buf, const uint8_t *payload, uint16_t len)
{
    uint16_t crc;
    memcpy(buf, payload, len);
    crc = modbus_crc16(buf, len);
    buf[len]      = (uint8_t)(crc & 0xFFU);
    buf[len + 1U] = (uint8_t)((crc >> 8U) & 0xFFU);
    return (uint16_t)(len + 2U);
}

static uint16_t read_be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8U) | (uint16_t)p[1]);
}

void test_modbus_crc16_and_drops(void)
{
    /* Standard Modbus CRC-16 check vector: ASCII "123456789" -> 0x4B37 */
    static const uint8_t ascii_123456789[9] = {
        '1', '2', '3', '4', '5', '6', '7', '8', '9'
    };
    /* Spec vector: 01 03 00 00 00 0A -> CRC bytes C5 CD (0xCDC5) */
    static const uint8_t spec_vec[6] = {
        0x01U, 0x03U, 0x00U, 0x00U, 0x00U, 0x0AU
    };
    static const uint8_t read_ir8_payload[6] = {
        0x11U, 0x04U, 0x00U, 0x08U, 0x00U, 0x01U
    };
    uint8_t read_ir8_req[8];
    /* Known frames from data/modbus_requests.csv: */
    static const uint8_t valid_req[8] = {
        0x11U, 0x04U, 0x00U, 0x00U, 0x00U, 0x09U, 0x32U, 0x9CU
    };
    static const uint8_t valid_fc03[8] = {
        0x11U, 0x03U, 0x00U, 0x00U, 0x00U, 0x04U, 0x46U, 0x99U
    };
    static const uint8_t valid_fc16[13] = {
        0x11U, 0x10U, 0x00U, 0x00U, 0x00U, 0x02U, 0x04U,
        0x02U, 0xBCU, 0x03U, 0x84U, 0x67U, 0xA0U
    };
    static const uint8_t bad_crc_req[8] = {
        0x11U, 0x04U, 0x00U, 0x00U, 0x00U, 0x09U, 0x12U, 0x34U
    };
    static const uint8_t wrong_addr_req[8] = {
        0x12U, 0x04U, 0x00U, 0x00U, 0x00U, 0x09U, 0x32U, 0xAFU
    };
    static const uint8_t short_req[3] = { 0x11U, 0x04U, 0x00U };
    app_ctx_t app;
    uint8_t tx[MODBUS_BUF_SIZE];
    uint16_t tx_len;

    TEST_ASSERT_EQUAL_HEX16(0x4B37U, modbus_crc16(ascii_123456789, 9U));
    TEST_ASSERT_EQUAL_HEX16(0xCDC5U, modbus_crc16(spec_vec, 6U));
    TEST_ASSERT_EQUAL_HEX16(0x9C32U, modbus_crc16(valid_req, 6U));
    TEST_ASSERT_EQUAL_HEX16(0x9946U, modbus_crc16(valid_fc03, 6U));
    TEST_ASSERT_EQUAL_HEX16(0xA067U, modbus_crc16(valid_fc16, 11U));
    TEST_ASSERT_EQUAL_HEX16(0xFFFFU, modbus_crc16(ascii_123456789, 0U));

    app_init(&app);
    /* Bad CRC -> silent drop */
    tx_len = modbus_process_frame(&app.modbus, &app, bad_crc_req, 8U, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_UINT16(0U, tx_len);
    /* Wrong slave ID -> silent drop */
    tx_len = modbus_process_frame(&app.modbus, &app, wrong_addr_req, 8U, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_UINT16(0U, tx_len);
    /* Truncated -> silent drop */
    tx_len = modbus_process_frame(&app.modbus, &app, short_req, 3U, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_UINT16(0U, tx_len);
    TEST_ASSERT_EQUAL_UINT32(3U, app.modbus.req_drop_count);
    TEST_ASSERT_EQUAL_UINT32(1U, app.modbus.crc_err_count);

    /* Read IR8 via FC04 -> must report 1 (bad CRC count only) */
    (void)build_mb_frame_with_crc(read_ir8_req, read_ir8_payload, 6U);
    tx_len = modbus_process_frame(&app.modbus, &app, read_ir8_req, 8U, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_UINT16(7U, tx_len);
    TEST_ASSERT_EQUAL_UINT16(1U, read_be16(&tx[3]));
}

void test_modbus_fc03_read_holding_and_fc04_read_input(void)
{
    /* 11 03 00 00 00 04 46 99 -> read HR0..HR3 */
    static const uint8_t fc03_req[8] = {
        0x11U, 0x03U, 0x00U, 0x00U, 0x00U, 0x04U, 0x46U, 0x99U
    };
    /* 11 04 00 00 00 09 32 9C -> read IR0..IR8 */
    static const uint8_t fc04_req[8] = {
        0x11U, 0x04U, 0x00U, 0x00U, 0x00U, 0x09U, 0x32U, 0x9CU
    };
    app_ctx_t app;
    uint8_t tx[MODBUS_BUF_SIZE];
    uint16_t tx_len;
    uint8_t i;

    app_init(&app);

    /* FC03: default thresholds 850, 950, 30, 10 */
    tx_len = modbus_process_frame(&app.modbus, &app, fc03_req, 8U, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_UINT16(13U, tx_len);
    TEST_ASSERT_EQUAL_HEX8(0x11U, tx[0]);
    TEST_ASSERT_EQUAL_HEX8(0x03U, tx[1]);
    TEST_ASSERT_EQUAL_HEX8(0x08U, tx[2]);
    TEST_ASSERT_EQUAL_UINT16(850U, read_be16(&tx[3]));
    TEST_ASSERT_EQUAL_UINT16(950U, read_be16(&tx[5]));
    TEST_ASSERT_EQUAL_UINT16(30U,  read_be16(&tx[7]));
    TEST_ASSERT_EQUAL_UINT16(10U,  read_be16(&tx[9]));

    /* FC04 before priming: IR0..IR2 = 0x8000, IR3 = NORMAL(0), IR4 = NONE(0) */
    tx_len = modbus_process_frame(&app.modbus, &app, fc04_req, 8U, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_UINT16(23U, tx_len);
    TEST_ASSERT_EQUAL_HEX8(0x11U, tx[0]);
    TEST_ASSERT_EQUAL_HEX8(0x04U, tx[1]);
    TEST_ASSERT_EQUAL_HEX8(18U,   tx[2]);
    TEST_ASSERT_EQUAL_HEX16(0x8000U, read_be16(&tx[3]));
    TEST_ASSERT_EQUAL_HEX16(0x8000U, read_be16(&tx[5]));
    TEST_ASSERT_EQUAL_HEX16(0x8000U, read_be16(&tx[7]));
    TEST_ASSERT_EQUAL_UINT16(0U,     read_be16(&tx[9]));
    TEST_ASSERT_EQUAL_UINT16(0U,     read_be16(&tx[11]));

    /* Prime with 5 samples at 1024 (~0.01 C -> 0 deci-C), then check 60s window */
    for (i = 0U; i < MEDIAN_WIN; i++) {
        TEST_ASSERT_TRUE(app_on_1hz_tick_isr(&app, (int32_t)(i + 1U), 1024U));
        TEST_ASSERT_TRUE(app_step_one_sample(&app));
    }

    tx_len = modbus_process_frame(&app.modbus, &app, fc04_req, 8U, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_UINT16(23U, tx_len);
    TEST_ASSERT_EQUAL_UINT16(0U,     read_be16(&tx[3]));   /* IR0: 0.0 C */
    TEST_ASSERT_EQUAL_UINT16(0U,     read_be16(&tx[5]));   /* IR1: 60s min 0.0 C */
    TEST_ASSERT_EQUAL_UINT16(0U,     read_be16(&tx[7]));   /* IR2: 60s max 0.0 C */
    TEST_ASSERT_EQUAL_UINT16(0U,     read_be16(&tx[13]));  /* IR5: 0 events logged */
    TEST_ASSERT_EQUAL_UINT16(0U,     read_be16(&tx[15]));  /* IR6: uptime high word */
    TEST_ASSERT_EQUAL_UINT16(5U,     read_be16(&tx[17]));  /* IR7: uptime low word = 5 */

    /* Push warmer sample at t=66 (t=5 falls outside t_s > 66 - 60 = 6):
     * 60s min must exclude t=5 and match the new higher smoothed value. */
    TEST_ASSERT_TRUE(app_on_1hz_tick_isr(&app, 66, 2100U));
    TEST_ASSERT_TRUE(app_step_one_sample(&app));
    tx_len = modbus_process_frame(&app.modbus, &app, fc04_req, 8U, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_UINT16(23U, tx_len);
    TEST_ASSERT_EQUAL_UINT16(1U,  read_be16(&tx[13]));  /* IR5: 1 DATA_GAP event */
    TEST_ASSERT_EQUAL_UINT16(66U, read_be16(&tx[17]));  /* IR7: uptime = 66 */
    TEST_ASSERT_EQUAL_UINT16(read_be16(&tx[3]), read_be16(&tx[5])); /* only t=66 in window */
    TEST_ASSERT_EQUAL_UINT16(read_be16(&tx[3]), read_be16(&tx[7]));

    /* Trigger FAULT_OPEN (3x 4095) -> IR4 bit 0 = 0x0001, IR0 = 0x8000 */
    for (i = 0U; i < FAULT_OOR_CONFIRM; i++) {
        TEST_ASSERT_TRUE(app_on_1hz_tick_isr(&app, (int32_t)(67U + i), 4095U));
        TEST_ASSERT_TRUE(app_step_one_sample(&app));
    }
    tx_len = modbus_process_frame(&app.modbus, &app, fc04_req, 8U, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_HEX16(0x8000U, read_be16(&tx[3]));  /* IR0: invalid during fault */
    TEST_ASSERT_EQUAL_UINT16(3U,     read_be16(&tx[9]));  /* IR3: SENSOR_FAULT */
    TEST_ASSERT_EQUAL_UINT16(0x0001U, read_be16(&tx[11])); /* IR4: bit 0 = OPEN */
    TEST_ASSERT_EQUAL_UINT16(3U,     read_be16(&tx[13])); /* IR5: GAP + FAULT_OPEN + STATE */
}

void test_modbus_fc06_fc16_and_broadcast(void)
{
    /* FC06 write HR2 = 0 (46000): 11 06 00 02 00 00 2A 9A */
    static const uint8_t fc06_hyst0[8] = {
        0x11U, 0x06U, 0x00U, 0x02U, 0x00U, 0x00U, 0x2AU, 0x9AU
    };
    /* FC16 write HR0=700, HR1=900 (52200): 11 10 00 00 00 02 04 02 BC 03 84 67 A0 */
    static const uint8_t fc16_set_wa[13] = {
        0x11U, 0x10U, 0x00U, 0x00U, 0x00U, 0x02U, 0x04U,
        0x02U, 0xBCU, 0x03U, 0x84U, 0x67U, 0xA0U
    };
    /* FC06 write HR0=1000 (>= A=900, invalid -> ex 0x03): 11 06 00 00 03 E8 8B E4 */
    static const uint8_t fc06_bad_w[8] = {
        0x11U, 0x06U, 0x00U, 0x00U, 0x03U, 0xE8U, 0x8BU, 0xE4U
    };
    /* Broadcast FC16 write HR0=850, HR1=950 (53100): 00 10 00 00 00 02 04 03 52 03 B6 D7 80 */
    static const uint8_t bcast_fc16[13] = {
        0x00U, 0x10U, 0x00U, 0x00U, 0x00U, 0x02U, 0x04U,
        0x03U, 0x52U, 0x03U, 0xB6U, 0xD7U, 0x80U
    };
    /* Broadcast FC04 read (54061): 00 04 00 00 00 09 31 DD -> silent drop */
    static const uint8_t bcast_fc04[8] = {
        0x00U, 0x04U, 0x00U, 0x00U, 0x00U, 0x09U, 0x31U, 0xDDU
    };
    app_ctx_t app;
    uint8_t tx[MODBUS_BUF_SIZE];
    uint16_t tx_len;

    app_init(&app);

    /* FC06 H = 0 (46000) < min allowed 5 -> MUST reject with exception 0x03 */
    tx_len = modbus_process_frame(&app.modbus, &app, fc06_hyst0, 8U, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_UINT16(5U, tx_len);
    TEST_ASSERT_EQUAL_HEX8(0x86U, tx[1]);
    TEST_ASSERT_EQUAL_HEX8(MODBUS_EX_ILLEGAL_VAL, tx[2]);
    TEST_ASSERT_EQUAL_INT16(30, app.alarm.h_deci_c);

    /* FC06 valid write HR2 = 50 (within 5..100) -> 8-byte echo */
    {
        static const uint8_t fc06_hyst50_p[6] = {
            0x11U, 0x06U, 0x00U, 0x02U, 0x00U, 0x32U
        };
        uint8_t fc06_hyst50[8];
        (void)build_mb_frame_with_crc(fc06_hyst50, fc06_hyst50_p, 6U);
        tx_len = modbus_process_frame(&app.modbus, &app, fc06_hyst50, 8U, tx, sizeof(tx));
        TEST_ASSERT_EQUAL_UINT16(8U, tx_len);
        TEST_ASSERT_EQUAL_UINT8_ARRAY(fc06_hyst50, tx, 8U);
        TEST_ASSERT_EQUAL_INT16(50, app.alarm.h_deci_c);
    }

    /* FC06 N = 121 (> max 120) -> exception 0x03 */
    {
        static const uint8_t fc06_n121_p[6] = {
            0x11U, 0x06U, 0x00U, 0x03U, 0x00U, 121U
        };
        uint8_t fc06_n121[8];
        (void)build_mb_frame_with_crc(fc06_n121, fc06_n121_p, 6U);
        tx_len = modbus_process_frame(&app.modbus, &app, fc06_n121, 8U, tx, sizeof(tx));
        TEST_ASSERT_EQUAL_UINT16(5U, tx_len);
        TEST_ASSERT_EQUAL_HEX8(0x86U, tx[1]);
        TEST_ASSERT_EQUAL_HEX8(MODBUS_EX_ILLEGAL_VAL, tx[2]);
        TEST_ASSERT_EQUAL_UINT8(10U, app.alarm.n_samples);
    }

    /* FC16 valid write */
    tx_len = modbus_process_frame(&app.modbus, &app, fc16_set_wa, 13U, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_UINT16(8U, tx_len);
    TEST_ASSERT_EQUAL_INT16(700, app.alarm.w_deci_c);
    TEST_ASSERT_EQUAL_INT16(900, app.alarm.a_deci_c);

    /* FC06 invalid threshold ordering W >= A -> exception 0x03, HR0 unchanged */
    tx_len = modbus_process_frame(&app.modbus, &app, fc06_bad_w, 8U, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_UINT16(5U, tx_len);
    TEST_ASSERT_EQUAL_HEX8(0x86U, tx[1]);
    TEST_ASSERT_EQUAL_HEX8(MODBUS_EX_ILLEGAL_VAL, tx[2]);
    TEST_ASSERT_EQUAL_INT16(700, app.alarm.w_deci_c);

    /* Broadcast FC16 write -> applies values, 0-byte response */
    tx_len = modbus_process_frame(&app.modbus, &app, bcast_fc16, 13U, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_UINT16(0U, tx_len);
    TEST_ASSERT_EQUAL_INT16(850, app.alarm.w_deci_c);
    TEST_ASSERT_EQUAL_INT16(950, app.alarm.a_deci_c);

    /* Broadcast FC04 read -> silent ignore */
    tx_len = modbus_process_frame(&app.modbus, &app, bcast_fc04, 8U, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_UINT16(0U, tx_len);
}

void test_modbus_exceptions_01_02_03(void)
{
    /* FC05 unsupported -> ex 0x01 */
    static const uint8_t fc05_req[8] = {
        0x11U, 0x05U, 0x00U, 0x01U, 0xFFU, 0x00U, 0xDFU, 0x6AU
    };
    /* FC04 qty=10 (out of bounds for IR0..IR8) -> ex 0x02 */
    static const uint8_t fc04_oob[8] = {
        0x11U, 0x04U, 0x00U, 0x00U, 0x00U, 0x0AU, 0x72U, 0x9DU
    };
    /* FC04 qty=0 -> ex 0x03 */
    static const uint8_t fc04_qty0[8] = {
        0x11U, 0x04U, 0x00U, 0x00U, 0x00U, 0x00U, 0xF2U, 0x9AU
    };
    /* FC16 byte_count=3 != 2*qty(4) -> ex 0x03 */
    static const uint8_t fc16_bad_bc[13] = {
        0x11U, 0x10U, 0x00U, 0x00U, 0x00U, 0x02U, 0x03U,
        0x03U, 0x20U, 0x03U, 0x84U, 0x13U, 0xB2U
    };
    /* FC16 start=3, qty=2 -> ex 0x02 */
    static const uint8_t fc16_oob[13] = {
        0x11U, 0x10U, 0x00U, 0x03U, 0x00U, 0x02U, 0x04U,
        0x00U, 0x0AU, 0x00U, 0x0AU, 0x47U, 0x7FU
    };
    app_ctx_t app;
    uint8_t tx[MODBUS_BUF_SIZE];
    uint8_t custom_rx[16];
    uint16_t tx_len;
    uint16_t rx_len;
    static const uint8_t fc06_bad_n_payload[6] = {
        0x11U, 0x06U, 0x00U, 0x03U, 0x00U, 0x00U
    };

    app_init(&app);

    tx_len = modbus_process_frame(&app.modbus, &app, fc05_req, 8U, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_UINT16(5U, tx_len);
    TEST_ASSERT_EQUAL_HEX8(0x85U, tx[1]);
    TEST_ASSERT_EQUAL_HEX8(MODBUS_EX_ILLEGAL_FUNC, tx[2]);

    tx_len = modbus_process_frame(&app.modbus, &app, fc04_oob, 8U, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_UINT16(5U, tx_len);
    TEST_ASSERT_EQUAL_HEX8(0x84U, tx[1]);
    TEST_ASSERT_EQUAL_HEX8(MODBUS_EX_ILLEGAL_ADDR, tx[2]);

    tx_len = modbus_process_frame(&app.modbus, &app, fc04_qty0, 8U, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_UINT16(5U, tx_len);
    TEST_ASSERT_EQUAL_HEX8(0x84U, tx[1]);
    TEST_ASSERT_EQUAL_HEX8(MODBUS_EX_ILLEGAL_VAL, tx[2]);

    tx_len = modbus_process_frame(&app.modbus, &app, fc16_bad_bc, 13U, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_UINT16(5U, tx_len);
    TEST_ASSERT_EQUAL_HEX8(0x90U, tx[1]);
    TEST_ASSERT_EQUAL_HEX8(MODBUS_EX_ILLEGAL_VAL, tx[2]);

    tx_len = modbus_process_frame(&app.modbus, &app, fc16_oob, 13U, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_UINT16(5U, tx_len);
    TEST_ASSERT_EQUAL_HEX8(0x90U, tx[1]);
    TEST_ASSERT_EQUAL_HEX8(MODBUS_EX_ILLEGAL_ADDR, tx[2]);

    /* FC06 N=0 -> ex 0x03 */
    rx_len = build_mb_frame_with_crc(custom_rx, fc06_bad_n_payload, 6U);
    tx_len = modbus_process_frame(&app.modbus, &app, custom_rx, rx_len, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_UINT16(5U, tx_len);
    TEST_ASSERT_EQUAL_HEX8(0x86U, tx[1]);
    TEST_ASSERT_EQUAL_HEX8(MODBUS_EX_ILLEGAL_VAL, tx[2]);

    /* FC03 out-of-range (start=2, qty=3 -> 5 > HR_COUNT=4) -> ex 0x02 */
    {
        static const uint8_t fc03_oob[8] = {
            0x11U, 0x03U, 0x00U, 0x02U, 0x00U, 0x03U, 0xA6U, 0x9BU
        };
        tx_len = modbus_process_frame(&app.modbus, &app, fc03_oob, 8U, tx, sizeof(tx));
        TEST_ASSERT_EQUAL_UINT16(5U, tx_len);
        TEST_ASSERT_EQUAL_HEX8(0x83U, tx[1]);
        TEST_ASSERT_EQUAL_HEX8(MODBUS_EX_ILLEGAL_ADDR, tx[2]);
    }

    /* FC03 qty=0 -> ex 0x03 */
    {
        static const uint8_t fc03_qty0_p[6] = { 0x11U, 0x03U, 0x00U, 0x00U, 0x00U, 0x00U };
        rx_len = build_mb_frame_with_crc(custom_rx, fc03_qty0_p, 6U);
        tx_len = modbus_process_frame(&app.modbus, &app, custom_rx, rx_len, tx, sizeof(tx));
        TEST_ASSERT_EQUAL_UINT16(5U, tx_len);
        TEST_ASSERT_EQUAL_HEX8(0x83U, tx[1]);
        TEST_ASSERT_EQUAL_HEX8(MODBUS_EX_ILLEGAL_VAL, tx[2]);
    }

    /* FC03 / FC04 malformed length (5 bytes, valid CRC) -> ex 0x03 */
    {
        static const uint8_t fc03_badlen_p[5] = { 0x11U, 0x03U, 0x00U, 0x00U, 0x00U };
        rx_len = build_mb_frame_with_crc(custom_rx, fc03_badlen_p, 5U);
        tx_len = modbus_process_frame(&app.modbus, &app, custom_rx, rx_len, tx, sizeof(tx));
        TEST_ASSERT_EQUAL_UINT16(5U, tx_len);
        TEST_ASSERT_EQUAL_HEX8(0x83U, tx[1]);
        TEST_ASSERT_EQUAL_HEX8(MODBUS_EX_ILLEGAL_VAL, tx[2]);
    }

    /* FC06 out-of-range reg_addr=4 -> ex 0x02 */
    {
        static const uint8_t fc06_oob_p[6] = { 0x11U, 0x06U, 0x00U, 0x04U, 0x00U, 0x01U };
        rx_len = build_mb_frame_with_crc(custom_rx, fc06_oob_p, 6U);
        tx_len = modbus_process_frame(&app.modbus, &app, custom_rx, rx_len, tx, sizeof(tx));
        TEST_ASSERT_EQUAL_UINT16(5U, tx_len);
        TEST_ASSERT_EQUAL_HEX8(0x86U, tx[1]);
        TEST_ASSERT_EQUAL_HEX8(MODBUS_EX_ILLEGAL_ADDR, tx[2]);
    }

    /* FC06 bad length & negative hysteresis H=-1 -> ex 0x03 */
    {
        static const uint8_t fc06_badlen_p[5] = { 0x11U, 0x06U, 0x00U, 0x00U, 0x00U };
        static const uint8_t fc06_neg_h_p[6]  = { 0x11U, 0x06U, 0x00U, 0x02U, 0xFFU, 0xFFU };
        rx_len = build_mb_frame_with_crc(custom_rx, fc06_badlen_p, 5U);
        tx_len = modbus_process_frame(&app.modbus, &app, custom_rx, rx_len, tx, sizeof(tx));
        TEST_ASSERT_EQUAL_UINT16(5U, tx_len);
        TEST_ASSERT_EQUAL_HEX8(0x86U, tx[1]);
        TEST_ASSERT_EQUAL_HEX8(MODBUS_EX_ILLEGAL_VAL, tx[2]);

        rx_len = build_mb_frame_with_crc(custom_rx, fc06_neg_h_p, 6U);
        tx_len = modbus_process_frame(&app.modbus, &app, custom_rx, rx_len, tx, sizeof(tx));
        TEST_ASSERT_EQUAL_UINT16(5U, tx_len);
        TEST_ASSERT_EQUAL_HEX8(0x86U, tx[1]);
        TEST_ASSERT_EQUAL_HEX8(MODBUS_EX_ILLEGAL_VAL, tx[2]);
    }

    /* FC16 short frame (< 9 bytes), qty=0, and invalid thresholds (W >= A) -> ex 0x03 */
    {
        static const uint8_t fc16_short_p[6] = { 0x11U, 0x10U, 0x00U, 0x00U, 0x00U, 0x01U };
        static const uint8_t fc16_qty0_p[7]  = { 0x11U, 0x10U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
        static const uint8_t fc16_bad_wa[11] = {
            0x11U, 0x10U, 0x00U, 0x00U, 0x00U, 0x02U, 0x04U,
            0x03U, 0xE8U, 0x03U, 0x84U /* W=1000 >= A=900 */
        };
        rx_len = build_mb_frame_with_crc(custom_rx, fc16_short_p, 6U);
        tx_len = modbus_process_frame(&app.modbus, &app, custom_rx, rx_len, tx, sizeof(tx));
        TEST_ASSERT_EQUAL_UINT16(5U, tx_len);
        TEST_ASSERT_EQUAL_HEX8(0x90U, tx[1]);
        TEST_ASSERT_EQUAL_HEX8(MODBUS_EX_ILLEGAL_VAL, tx[2]);

        rx_len = build_mb_frame_with_crc(custom_rx, fc16_qty0_p, 7U);
        tx_len = modbus_process_frame(&app.modbus, &app, custom_rx, rx_len, tx, sizeof(tx));
        TEST_ASSERT_EQUAL_UINT16(5U, tx_len);
        TEST_ASSERT_EQUAL_HEX8(0x90U, tx[1]);
        TEST_ASSERT_EQUAL_HEX8(MODBUS_EX_ILLEGAL_VAL, tx[2]);

        rx_len = build_mb_frame_with_crc(custom_rx, fc16_bad_wa, 11U);
        tx_len = modbus_process_frame(&app.modbus, &app, custom_rx, rx_len, tx, sizeof(tx));
        TEST_ASSERT_EQUAL_UINT16(5U, tx_len);
        TEST_ASSERT_EQUAL_HEX8(0x90U, tx[1]);
        TEST_ASSERT_EQUAL_HEX8(MODBUS_EX_ILLEGAL_VAL, tx[2]);
    }
}

void test_modbus_app_poll_end_to_end(void)
{
    const char *adc_csv = "test_mb_adc.csv";
    const char *req_csv = "test_mb_req.csv";
    char *argv_fake[3];
    FILE *fp;
    char buf[512];
    size_t n;

    write_text_file(adc_csv,
                    "t_s,adc_counts\n"
                    "10,2100\n"
                    "11,2100\n");
    write_text_file(req_csv,
                    "t_s,frame_hex\n"
                    "10,11 03 00 00 00 04 46 99\n"
                    "11,11 04 00\n"
                    "12,00 10 00 00 00 02 04 03 52 03 B6 D7 80\n"
                    "13,11 05 00 01 FF 00 DF 6A\n");

    argv_fake[0] = "run_tests";
    argv_fake[1] = (char *)adc_csv;
    argv_fake[2] = (char *)req_csv;

    app_init(&s_test_app);
    TEST_ASSERT_TRUE(hal_platform_init(3, argv_fake));

    while (!hal_platform_is_done()) {
        hal_platform_step();
        while (app_step_one_sample(&s_test_app)) {}
        app_poll_modbus(&s_test_app, (int32_t)hal_time_sec());
    }
    hal_platform_shutdown();

    fp = fopen("modbus_responses.csv", "r");
    TEST_ASSERT_NOT_NULL(fp);
    n = fread(buf, 1U, sizeof(buf) - 1U, fp);
    buf[n] = '\0';
    fclose(fp);

    TEST_ASSERT_NOT_NULL(strstr(buf, "10,11 03 08 03 52 03 B6 00 1E 00 0A"));
    TEST_ASSERT_NOT_NULL(strstr(buf, "11,-\n"));
    TEST_ASSERT_NOT_NULL(strstr(buf, "12,-\n"));
    TEST_ASSERT_NOT_NULL(strstr(buf, "13,11 85 01"));

    (void)remove(adc_csv);
    (void)remove(req_csv);
    (void)remove("events.csv");
    (void)remove("modbus_responses.csv");
}

/* ================================================================== */
/*  Partial-Discharge (S1) tests                                       */
/* ================================================================== */

void test_pd_proc_baseline_threshold_and_empty(void)
{
    uint16_t samples[PD_CYCLE_SAMPLES];
    uint32_t bins[PD_NUM_BINS];
    pd_cycle_features_t feat;
    uint16_t i;

    for (i = 0U; i < PD_NUM_BINS; i++) {
        bins[i] = 0U;
    }

    /* Values 100..355: sorted[127] (128th smallest) = 227 */
    for (i = 0U; i < PD_CYCLE_SAMPLES; i++) {
        samples[i] = (uint16_t)(355U - i);
    }
    /* Clamp top sample to <= baseline + 150 (= 377) -> 0 pulses */
    for (i = 0U; i < PD_CYCLE_SAMPLES; i++) {
        if (samples[i] > (uint16_t)(227U + 150U)) {
            samples[i] = (uint16_t)(227U + 150U);
        }
    }

    TEST_ASSERT_TRUE(pd_process_cycle(samples, 3U, &feat, bins));
    TEST_ASSERT_EQUAL_UINT16(3U,   feat.cycle);
    TEST_ASSERT_EQUAL_UINT16(227U, feat.baseline);
    TEST_ASSERT_EQUAL_UINT16(0U,   feat.pulse_count);
    TEST_ASSERT_EQUAL_UINT16(0U,   feat.max_amp);
    TEST_ASSERT_EQUAL_UINT16(0U,   feat.mean_amp);
}

void test_pd_proc_pulses_phase_tiebreak_and_mean_floor(void)
{
    uint16_t samples[PD_CYCLE_SAMPLES];
    uint32_t bins[PD_NUM_BINS];
    pd_cycle_features_t feat;
    uint16_t i;

    for (i = 0U; i < PD_NUM_BINS; i++) {
        bins[i] = 0U;
    }
    for (i = 0U; i < PD_CYCLE_SAMPLES; i++) {
        samples[i] = 200U;
    }

    /* Pulse 1: pos 31 (bin 1) has flat peak 500 across 31 & 32 (bin 2).
     * First maximum is at 31 -> bin 1 (NOT bin 2). amp = 500 - 200 = 300. */
    samples[30] = 360U;
    samples[31] = 500U;
    samples[32] = 500U;

    /* Pulse 2: pos 96 (bin 6), amp = 351 - 200 = 151.
     * sum_amp = 451 -> mean_amp = 451 / 2 = 225 (rounded down). */
    samples[96] = 351U;

    TEST_ASSERT_TRUE(pd_process_cycle(samples, 7U, &feat, bins));
    TEST_ASSERT_EQUAL_UINT16(200U, feat.baseline);
    TEST_ASSERT_EQUAL_UINT16(2U,   feat.pulse_count);
    TEST_ASSERT_EQUAL_UINT16(300U, feat.max_amp);
    TEST_ASSERT_EQUAL_UINT16(225U, feat.mean_amp);
    TEST_ASSERT_EQUAL_UINT32(1U,   bins[1]);
    TEST_ASSERT_EQUAL_UINT32(0U,   bins[2]);
    TEST_ASSERT_EQUAL_UINT32(1U,   bins[6]);
}

void run_rm_core_tests(void)
{
    RUN_TEST(test_sample_ring_push_pop_and_wrap);
    RUN_TEST(test_app_drain_samples_until_timestamp);
    RUN_TEST(test_hal_csv_replay_ordering_and_outputs);
    RUN_TEST(test_app_timestamp_reject_and_gap);
    RUN_TEST(test_fault_det_open_confirm_and_clear);
    RUN_TEST(test_fault_det_short_resets_clear_counter);
    RUN_TEST(test_fault_det_stuck_confirm_and_clear);
    RUN_TEST(test_fault_det_oor_breaks_stuck_run);
    RUN_TEST(test_range_gate_skips_filter_during_fault);
    RUN_TEST(test_median_filter_not_primed_until_5_samples);
    RUN_TEST(test_median_filter_spike_rejection);
    RUN_TEST(test_median_filter_two_spike_rejection);
    RUN_TEST(test_median_filter_slides_correctly);
    RUN_TEST(test_median_filter_reset_on_fault_clear);
    RUN_TEST(test_pt100_counts_to_centi_c);
    RUN_TEST(test_app_pt100_conversion_waits_for_median);
    RUN_TEST(test_app_iir_smoothing_and_fault_recovery);
    /* Alarm SM tests */
    RUN_TEST(test_alarm_sm_normal_to_warning);
    RUN_TEST(test_alarm_sm_normal_skips_to_alarm);
    RUN_TEST(test_alarm_sm_warning_to_alarm);
    RUN_TEST(test_alarm_sm_hysteresis_clears_warning);
    RUN_TEST(test_alarm_sm_alarm_to_warning_not_normal);
    RUN_TEST(test_alarm_sm_fault_enters_sensor_fault);
    RUN_TEST(test_alarm_sm_fault_clear_returns_normal);
    RUN_TEST(test_alarm_sm_debounce_reset_on_dip);
    RUN_TEST(test_alarm_sm_mixed_warn_then_alarm_enters_warning);
    RUN_TEST(test_alarm_sm_end_to_end_pipeline);
    RUN_TEST(test_alarm_sm_state_str);
    /* Modbus RTU tests */
    RUN_TEST(test_modbus_crc16_and_drops);
    RUN_TEST(test_modbus_fc03_read_holding_and_fc04_read_input);
    RUN_TEST(test_modbus_fc06_fc16_and_broadcast);
    RUN_TEST(test_modbus_exceptions_01_02_03);
    RUN_TEST(test_modbus_app_poll_end_to_end);
    /* Partial-discharge (S1) tests */
    RUN_TEST(test_pd_proc_baseline_threshold_and_empty);
    RUN_TEST(test_pd_proc_pulses_phase_tiebreak_and_mean_floor);
}
