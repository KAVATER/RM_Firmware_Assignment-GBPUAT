/* alarm_sm.c – 4-state alarm state machine implementation */
#include "alarm_sm.h"
#include <stddef.h>

/* ------------------------------------------------------------------ */
/*  Init                                                               */
/* ------------------------------------------------------------------ */
void alarm_sm_init(alarm_sm_t *sm)
{
    if (sm == NULL) {
        return;
    }
    sm->state          = ALARM_NORMAL;
    sm->debounce_up    = 0U;
    sm->debounce_alarm = 0U;
    sm->debounce_down  = 0U;
    sm->w_deci_c       = ALARM_DEFAULT_W_DECI_C;
    sm->a_deci_c       = ALARM_DEFAULT_A_DECI_C;
    sm->h_deci_c       = ALARM_DEFAULT_H_DECI_C;
    sm->n_samples      = ALARM_DEFAULT_N_SAMPLES;
}

/* ------------------------------------------------------------------ */
/*  Helpers                                                            */
/* ------------------------------------------------------------------ */
static void reset_debounce(alarm_sm_t *sm)
{
    sm->debounce_up    = 0U;
    sm->debounce_alarm = 0U;
    sm->debounce_down  = 0U;
}

/* ------------------------------------------------------------------ */
/*  State update – called once per smoothed sample                     */
/* ------------------------------------------------------------------ */
bool alarm_sm_update(alarm_sm_t *sm,
                     int32_t     smoothed_centi_c,
                     bool        fault_active,
                     bool        just_cleared)
{
    alarm_state_t prev;
    int32_t w_cc;   /* warning threshold in centi-degrees */
    int32_t a_cc;   /* alarm   threshold in centi-degrees */
    int32_t wh_cc;  /* warning - hysteresis in centi-degrees */
    int32_t ah_cc;  /* alarm   - hysteresis in centi-degrees */

    if (sm == NULL) {
        return false;
    }

    prev = sm->state;

    /* ---- Sensor fault: immediate transition, no debounce ----------- */
    if (fault_active) {
        sm->state = ALARM_SENSOR_FAULT;
        reset_debounce(sm);
        return (prev != ALARM_SENSOR_FAULT);
    }

    /* ---- Fault just cleared: immediate return to NORMAL ------------ */
    if (just_cleared) {
        sm->state = ALARM_NORMAL;
        reset_debounce(sm);
        return (prev != ALARM_NORMAL);
    }

    /* ---- Normal temperature-based transitions ---------------------- */
    /* Convert thresholds from 0.1 °C → 0.01 °C for comparison */
    w_cc  = (int32_t)sm->w_deci_c  * 10;
    a_cc  = (int32_t)sm->a_deci_c  * 10;
    wh_cc = ((int32_t)sm->w_deci_c - (int32_t)sm->h_deci_c) * 10;
    ah_cc = ((int32_t)sm->a_deci_c - (int32_t)sm->h_deci_c) * 10;

    switch (sm->state) {

    case ALARM_NORMAL:
        /* Track >= A and >= W independently so 9 samples in [W, A) plus
         * 1 sample >= A transitions to WARNING, not directly to ALARM. */
        if (smoothed_centi_c >= a_cc) {
            sm->debounce_alarm++;
        } else {
            sm->debounce_alarm = 0U;
        }

        if (smoothed_centi_c >= w_cc) {
            sm->debounce_up++;
        } else {
            sm->debounce_up = 0U;
        }

        sm->debounce_down = 0U;

        if (sm->debounce_alarm >= sm->n_samples) {
            sm->state = ALARM_ALARM;
            reset_debounce(sm);
            return true;
        }
        if (sm->debounce_up >= sm->n_samples) {
            sm->state = ALARM_WARNING;
            reset_debounce(sm);
            return true;
        }
        break;

    case ALARM_WARNING:
        /* Check escalation to ALARM */
        if (smoothed_centi_c >= a_cc) {
            sm->debounce_up++;
            sm->debounce_down = 0U;
            if (sm->debounce_up >= sm->n_samples) {
                sm->state = ALARM_ALARM;
                reset_debounce(sm);
                return true;
            }
        }
        /* Check de-escalation to NORMAL */
        else if (smoothed_centi_c < wh_cc) {
            sm->debounce_down++;
            sm->debounce_up = 0U;
            if (sm->debounce_down >= sm->n_samples) {
                sm->state = ALARM_NORMAL;
                reset_debounce(sm);
                return true;
            }
        }
        /* In hysteresis band [W-H, A) — reset both counters */
        else {
            reset_debounce(sm);
        }
        break;

    case ALARM_ALARM:
        /* Check de-escalation to WARNING (never direct to NORMAL) */
        if (smoothed_centi_c < ah_cc) {
            sm->debounce_down++;
            sm->debounce_up = 0U;
            if (sm->debounce_down >= sm->n_samples) {
                sm->state = ALARM_WARNING;
                reset_debounce(sm);
                return true;
            }
        }
        /* Still in alarm zone — reset de-escalation counter */
        else {
            reset_debounce(sm);
        }
        break;

    case ALARM_SENSOR_FAULT:
        /* Should not reach here without fault_active or just_cleared
         * being set, but guard anyway — stay in SENSOR_FAULT. */
        break;
    }

    return false;
}

/* ------------------------------------------------------------------ */
/*  Accessors                                                          */
/* ------------------------------------------------------------------ */
alarm_state_t alarm_sm_state(const alarm_sm_t *sm)
{
    if (sm == NULL) {
        return ALARM_NORMAL;
    }
    return sm->state;
}

const char *alarm_sm_state_str(alarm_state_t st)
{
    switch (st) {
    case ALARM_NORMAL:       return "NORMAL";
    case ALARM_WARNING:      return "WARNING";
    case ALARM_ALARM:        return "ALARM";
    case ALARM_SENSOR_FAULT: return "SENSOR_FAULT";
    }
    return "UNKNOWN";
}
