/* test_rm_core.c */
#include "unity.h"
#include "sample_ring.h"
#include "app_rm_core.h"
#include "hal_platform.h"
#include "hal_adc.h"
#include "hal_uart.h"
#include "hal_time.h"
#include "hal_gpio.h"

#include <stdio.h>
#include <string.h>

static app_ctx_t s_test_app;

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

void run_rm_core_tests(void)
{
    RUN_TEST(test_sample_ring_push_pop_and_wrap);
    RUN_TEST(test_app_drain_samples_until_timestamp);
    RUN_TEST(test_hal_csv_replay_ordering_and_outputs);
    RUN_TEST(test_app_timestamp_reject_and_gap);
}
