/* app_rm_core.c */
#include "app_rm_core.h"
#include "hal_uart.h"
#include "hal_platform.h"

/* ------------------------------------------------------------------ */
/*  Integer-only helper: uint32 → decimal string (no sprintf/stdio)   */
/* ------------------------------------------------------------------ */
static void u32_to_str(uint32_t val, char *buf, size_t buf_size)
{
    char   tmp[12];
    size_t len = 0U;
    size_t i;

    if (buf == NULL || buf_size == 0U) {
        return;
    }

    if (val == 0U) {
        if (buf_size >= 2U) {
            buf[0] = '0';
            buf[1] = '\0';
        } else {
            buf[0] = '\0';
        }
        return;
    }

    while (val > 0U && len < sizeof(tmp)) {
        tmp[len++] = (char)('0' + (val % 10U));
        val /= 10U;
    }

    if (len >= buf_size) {
        len = buf_size - 1U;
    }

    for (i = 0U; i < len; i++) {
        buf[i] = tmp[len - 1U - i];
    }
    buf[len] = '\0';
}

static void reset_iir_filter(app_ctx_t *app)
{
    app->iir_primed = false;
    app->last_smoothed_temperature_centi_c = APP_TEMPERATURE_INVALID;
    app->last_ir0 = APP_IR0_UNPRIMED;
}

/* ------------------------------------------------------------------ */
/*  Public API                                                         */
/* ------------------------------------------------------------------ */

void app_init(app_ctx_t *app)
{
    if (app == NULL) {
        return;
    }

    sample_ring_init(&app->ring);
    fault_det_init(&app->fault_det);
    median_filter_reset(&app->median_filt);

    app->has_last_sample   = false;
    app->last_t_s          = 0;
    app->processed_count   = 0U;
    app->rejected_count    = 0U;
    app->fault_active_count = 0U;
    app->filter_primed     = false;
    app->last_median       = 0x8000U;
    app->last_temperature_centi_c = APP_TEMPERATURE_INVALID;
    reset_iir_filter(app);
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
    adc_sample_t  s;
    char          val_buf[16];
    bool          fault_active;
    bool          just_cleared = false;
    fault_type_t  prev_fault;
    uint16_t      median = 0x8000U;

    if (app == NULL) {
        return false;
    }

    if (!sample_ring_pop(&app->ring, &s)) {
        return false;
    }

    /* -------- Stage 1: Timestamp check -------------------------------- */
    if (app->has_last_sample) {
        if (s.t_s <= app->last_t_s) {
            u32_to_str((uint32_t)s.adc_counts, val_buf, sizeof(val_buf));
            hal_log_event(s.t_s, "SAMPLE_REJECTED", "", "", val_buf);
            app->rejected_count++;
            return true;   /* consumed; do NOT update last_t_s */
        }

        if ((s.t_s - app->last_t_s) > 1) {
            uint32_t missing = (uint32_t)(s.t_s - app->last_t_s - 1);
            u32_to_str(missing, val_buf, sizeof(val_buf));
            hal_log_event(s.t_s, "DATA_GAP", "", "", val_buf);
        }
    }

    app->has_last_sample = true;
    app->last_t_s        = s.t_s;

    /* -------- Stage 2: Range gate + fault detector -------------------- */
    prev_fault   = fault_det_active_type(&app->fault_det);
    fault_active = fault_det_update(&app->fault_det, s.adc_counts, &just_cleared);

    if (fault_active) {
        fault_type_t cur = fault_det_active_type(&app->fault_det);
        if (prev_fault == FAULT_NONE) {
            /* Fault just started — log onset */
            hal_log_event(s.t_s, fault_det_type_str(cur),
                          "HEALTHY", fault_det_type_str(cur), "");
        }
        app->last_temperature_centi_c = APP_TEMPERATURE_INVALID;
        reset_iir_filter(app);
        app->fault_active_count++;
        return true;   /* does NOT enter filter */
    }

    /* Log fault CLEAR and reset the median window */
    if (just_cleared) {
        hal_log_event(s.t_s, "FAULT_CLEAR",
                      fault_det_type_str(prev_fault), "HEALTHY", "");
        median_filter_reset(&app->median_filt);
        app->filter_primed = false;
        app->last_median   = 0x8000U;
        app->last_temperature_centi_c = APP_TEMPERATURE_INVALID;
        reset_iir_filter(app);
    }

    /* -------- Stage 3: Median-of-5 spike filter ----------------------- */
    app->filter_primed = median_filter_push(&app->median_filt,
                                             s.adc_counts, &median);
    app->last_median   = app->filter_primed ? median : 0x8000U;

    /* -------- Stage 4: PT100 / IEC 60751 conversion ------------------ */
    app->last_temperature_centi_c = APP_TEMPERATURE_INVALID;
    if (app->filter_primed) {
        if (!pt100_counts_to_centi_c(median, &app->last_temperature_centi_c)) {
            app->last_temperature_centi_c = APP_TEMPERATURE_INVALID;
            reset_iir_filter(app);
            u32_to_str((uint32_t)median, val_buf, sizeof(val_buf));
            hal_log_event(s.t_s, "PT100_CONVERSION_ERROR", "", "", val_buf);
        } else if (!app->iir_primed) {
            app->last_smoothed_temperature_centi_c =
                app->last_temperature_centi_c;
            app->iir_primed = true;
        } else {
            const int32_t difference = app->last_temperature_centi_c -
                app->last_smoothed_temperature_centi_c;
            app->last_smoothed_temperature_centi_c += difference / 8;
        }
    } else {
        reset_iir_filter(app);
    }

    if (app->iir_primed) {
        app->last_ir0 =
            (uint16_t)(int16_t)app->last_smoothed_temperature_centi_c;
    }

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
    uint8_t  byte = 0U;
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
