/* app_rm_core.c */
#include "app_rm_core.h"
#include "hal_uart.h"

void app_init(app_ctx_t *app)
{
    if (app == NULL) {
        return;
    }

    sample_ring_init(&app->ring);
    app->has_last_sample = false;
    app->last_t_s = 0;
    app->processed_count = 0U;
}

bool app_on_1hz_tick_isr(app_ctx_t *app, int32_t t_s, uint16_t raw_counts)
{
    if (app == NULL) {
        return false;
    }

    return sample_ring_push(&app->ring, t_s, raw_counts);
}

bool app_step_one_sample(app_ctx_t *app)
{
    adc_sample_t s;

    if (app == NULL) {
        return false;
    }

    if (!sample_ring_pop(&app->ring, &s)) {
        return false;
    }

    app->has_last_sample = true;
    app->last_t_s = s.t_s;
    app->processed_count++;
    return true;
}

void app_drain_samples_until(app_ctx_t *app, int32_t max_t_s)
{
    if (app == NULL) {
        return;
    }

    while (!sample_ring_is_empty(&app->ring)) {
        uint32_t t = app->ring.tail;
        if (app->ring.buf[t].t_s > max_t_s) {
            break;
        }
        if (!app_step_one_sample(app)) {
            break;
        }
    }
}

void app_poll_modbus(app_ctx_t *app, int32_t now_t_s)
{
    uint8_t byte = 0U;
    uint16_t rx_count = 0U;

    if (app == NULL) {
        return;
    }

    while (hal_uart_rx(&byte)) {
        rx_count++;
    }

    if (rx_count > 0U) {
        app_drain_samples_until(app, now_t_s);
        (void)hal_uart_tx(NULL, 0U);
    }
}
