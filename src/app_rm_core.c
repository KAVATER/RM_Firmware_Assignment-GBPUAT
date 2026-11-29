/* app_rm_core.c */
#include "app_rm_core.h"
#include "alarm_sm.h"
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

static void app_log_event(app_ctx_t *app, int32_t t_s, const char *event,
                          const char *from_str, const char *to_str,
                          const char *value_str)
{
    hal_log_event(t_s, event, from_str, to_str, value_str);
    app->events_logged++;
}

static void hist_push(app_ctx_t *app, int32_t t_s, int16_t deci_c)
{
    app->hist[app->hist_head].t_s    = t_s;
    app->hist[app->hist_head].deci_c = deci_c;
    app->hist_head = (uint8_t)((app->hist_head + 1U) % APP_HIST_CAP);
    if (app->hist_count < APP_HIST_CAP) {
        app->hist_count++;
    }
}

void app_get_60s_minmax(const app_ctx_t *app, uint16_t *out_min, uint16_t *out_max)
{
    uint8_t i;
    bool found = false;
    int16_t min_v = 0;
    int16_t max_v = 0;
    int64_t cutoff;

    if (out_min != NULL) { *out_min = APP_IR0_UNPRIMED; }
    if (out_max != NULL) { *out_max = APP_IR0_UNPRIMED; }
    if (app == NULL || !app->has_last_sample || app->hist_count == 0U) {
        return;
    }

    cutoff = (int64_t)app->last_t_s - 60LL;
    for (i = 0U; i < app->hist_count; i++) {
        if ((int64_t)app->hist[i].t_s > cutoff) {
            int16_t v = app->hist[i].deci_c;
            if (!found) {
                min_v = v;
                max_v = v;
                found = true;
            } else {
                if (v < min_v) { min_v = v; }
                if (v > max_v) { max_v = v; }
            }
        }
    }

    if (found) {
        if (out_min != NULL) { *out_min = (uint16_t)min_v; }
        if (out_max != NULL) { *out_max = (uint16_t)max_v; }
    }
}

/* ------------------------------------------------------------------ */
/*  Half-away-from-zero rounding: centi-degrees → deci-degrees        */
/*  E.g.  8507 → 851,  -8507 → -851,  8505 → 851,  -8505 → -851    */
/* ------------------------------------------------------------------ */
static int16_t centi_to_deci_round(int32_t centi_c)
{
    int32_t deci;
    if (centi_c >= 0) {
        deci = (centi_c + 5) / 10;
    } else {
        deci = (centi_c - 5) / 10;
    }
    return (int16_t)deci;
}

/* ------------------------------------------------------------------ */
/*  Integer-only: centi-degrees → "XX.YY" string (e.g. 8507 → "85.07") */
/* ------------------------------------------------------------------ */
static void i32_to_2decimal_str(int32_t val, char *buf, size_t buf_size)
{
    uint32_t abs_val;
    uint32_t whole;
    uint32_t frac;
    char  tmp[16];
    size_t pos = 0U;
    size_t i;

    if (buf == NULL || buf_size < 6U) {
        if (buf != NULL && buf_size > 0U) {
            buf[0] = '\0';
        }
        return;
    }

    if (val < 0) {
        tmp[pos++] = '-';
        abs_val = (uint32_t)(-(val + 1)) + 1U;
    } else {
        abs_val = (uint32_t)val;
    }

    whole = abs_val / 100U;
    frac  = abs_val % 100U;

    /* whole part → digits */
    {
        char   digits[12];
        size_t dlen = 0U;
        uint32_t w = whole;

        if (w == 0U) {
            digits[dlen++] = '0';
        } else {
            while (w > 0U && dlen < sizeof(digits)) {
                digits[dlen++] = (char)('0' + (w % 10U));
                w /= 10U;
            }
        }
        for (i = 0U; i < dlen && pos < sizeof(tmp) - 4U; i++) {
            tmp[pos++] = digits[dlen - 1U - i];
        }
    }

    tmp[pos++] = '.';
    tmp[pos++] = (char)('0' + (frac / 10U));
    tmp[pos++] = (char)('0' + (frac % 10U));
    tmp[pos]   = '\0';

    for (i = 0U; i < pos && i < buf_size - 1U; i++) {
        buf[i] = tmp[i];
    }
    buf[i] = '\0';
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

    app->has_last_sample    = false;
    app->last_t_s           = 0;
    app->processed_count    = 0U;
    app->rejected_count     = 0U;
    app->events_logged      = 0U;
    app->fault_active_count = 0U;
    app->filter_primed      = false;
    app->last_median        = 0x8000U;
    app->last_temperature_centi_c = APP_TEMPERATURE_INVALID;
    app->hist_head          = 0U;
    app->hist_count         = 0U;
    reset_iir_filter(app);
    alarm_sm_init(&app->alarm);
    modbus_init(&app->modbus);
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
            app_log_event(app, s.t_s, "SAMPLE_REJECTED", "", "", val_buf);
            app->rejected_count++;
            return true;   /* consumed; do NOT update last_t_s */
        }

        if ((s.t_s - app->last_t_s) > 1) {
            uint32_t missing = (uint32_t)(s.t_s - app->last_t_s - 1);
            u32_to_str(missing, val_buf, sizeof(val_buf));
            app_log_event(app, s.t_s, "DATA_GAP", "", "", val_buf);
        }
    }

    app->has_last_sample = true;
    app->last_t_s        = s.t_s;

    /* -------- Stage 2: Range gate + fault detector -------------------- */
    prev_fault   = fault_det_active_type(&app->fault_det);
    fault_active = fault_det_update(&app->fault_det, s.adc_counts, &just_cleared);

    if (fault_active) {
        fault_type_t cur = fault_det_active_type(&app->fault_det);
        if (cur != prev_fault) {
            /* Fault just declared (or changed fault type) — log it */
            app_log_event(app, s.t_s, fault_det_type_str(cur), "", "", "");
        }
        /* Alarm SM: immediate transition to SENSOR_FAULT if not already there */
        {
            alarm_state_t prev_alarm = alarm_sm_state(&app->alarm);
            if (alarm_sm_update(&app->alarm, 0, true, false)) {
                app_log_event(app, s.t_s, "STATE",
                              alarm_sm_state_str(prev_alarm),
                              alarm_sm_state_str(alarm_sm_state(&app->alarm)),
                              "");
            }
        }
        app->last_temperature_centi_c = APP_TEMPERATURE_INVALID;
        reset_iir_filter(app);
        app->fault_active_count++;
        return true;   /* does NOT enter filter */
    }

    if (!fault_det_in_range(s.adc_counts)) {
        /* 1st or 2nd out-of-range sample before 3-sample confirmation:
         * does NOT enter median filter, does NOT declare a fault yet. */
        return true;
    }

    /* Log fault CLEAR and reset the median window */
    if (just_cleared) {
        app_log_event(app, s.t_s, "FAULT_CLEAR", "", "", "");
        /* Alarm SM: immediate return to NORMAL */
        {
            alarm_state_t prev_alarm = alarm_sm_state(&app->alarm);
            if (alarm_sm_update(&app->alarm, 0, false, true)) {
                app_log_event(app, s.t_s, "STATE",
                              alarm_sm_state_str(prev_alarm),
                              alarm_sm_state_str(alarm_sm_state(&app->alarm)),
                              "");
            }
        }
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
            app_log_event(app, s.t_s, "PT100_CONVERSION_ERROR", "", "", val_buf);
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
        int16_t deci = centi_to_deci_round(
            app->last_smoothed_temperature_centi_c);
        app->last_ir0 = (uint16_t)deci;
        hist_push(app, s.t_s, deci);

        /* -------- Stage 6: Alarm state machine ----------------------- */
        {
            alarm_state_t prev_alarm = alarm_sm_state(&app->alarm);
            if (alarm_sm_update(&app->alarm,
                                app->last_smoothed_temperature_centi_c,
                                false, false)) {
                char temp_str[16];
                i32_to_2decimal_str(
                    app->last_smoothed_temperature_centi_c,
                    temp_str, sizeof(temp_str));
                app_log_event(app, s.t_s, "STATE",
                              alarm_sm_state_str(prev_alarm),
                              alarm_sm_state_str(
                                  alarm_sm_state(&app->alarm)),
                              temp_str);
            }
        }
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
    bool     overflow = false;
    uint16_t tx_len = 0U;

    if (app == NULL) {
        return;
    }

    app->modbus.rx_len = 0U;
    while (hal_uart_rx(&byte)) {
        if (app->modbus.rx_len < MODBUS_BUF_SIZE) {
            app->modbus.rx_buf[app->modbus.rx_len++] = byte;
        } else {
            overflow = true;
        }
    }

    if (app->modbus.rx_len == 0U && !overflow) {
        return;
    }

    app_drain_samples_until(app, now_t_s);

    if (overflow) {
        app->modbus.req_drop_count++;
        app->modbus.rx_len = 0U;
        (void)hal_uart_tx(NULL, 0U);
        return;
    }

    tx_len = modbus_process_frame(&app->modbus, app,
                                  app->modbus.rx_buf, app->modbus.rx_len,
                                  app->modbus.tx_buf, MODBUS_BUF_SIZE);
    app->modbus.rx_len = 0U;

    if (tx_len > 0U) {
        (void)hal_uart_tx(app->modbus.tx_buf, tx_len);
    } else {
        (void)hal_uart_tx(NULL, 0U);
    }
}
