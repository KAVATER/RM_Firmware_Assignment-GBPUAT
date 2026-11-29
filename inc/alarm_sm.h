/* alarm_sm.h – 4-state alarm state machine for temperature monitoring
 *
 * States:
 *   ALARM_NORMAL       – Temperature within safe bounds
 *   ALARM_WARNING      – Temperature >= warning threshold
 *   ALARM_ALARM        – Temperature >= alarm threshold
 *   ALARM_SENSOR_FAULT – Sensor fault active (open/short)
 *
 * Thresholds are stored in 0.1 °C (deci-degrees), matching Modbus HR0–HR3.
 * The smoothed temperature input is in 0.01 °C (centi-degrees).
 * Internally, thresholds are scaled *10 to compare in centi-degrees.
 *
 * Transition rules (N = debounce count, H = hysteresis):
 *   NORMAL  → WARNING       : T >= W   for N consecutive samples
 *   NORMAL  → ALARM         : T >= A   for N consecutive (skip WARNING)
 *   WARNING → ALARM         : T >= A   for N consecutive
 *   WARNING → NORMAL        : T < W-H  for N consecutive
 *   ALARM   → WARNING       : T < A-H  for N consecutive (never direct to NORMAL)
 *   any     → SENSOR_FAULT  : fault_active (immediate, no debounce)
 *   SENSOR_FAULT → NORMAL   : fault just cleared (immediate)
 *   Any transition resets all debounce counters.
 *
 * Zero float / zero malloc / C99.
 */
#ifndef ALARM_SM_H
#define ALARM_SM_H

#include <stdint.h>
#include <stdbool.h>

/* ---- Alarm states -------------------------------------------------- */
typedef enum {
    ALARM_NORMAL       = 0,
    ALARM_WARNING      = 1,
    ALARM_ALARM        = 2,
    ALARM_SENSOR_FAULT = 3
} alarm_state_t;

/* ---- Default thresholds (0.1 °C = deci-degrees) -------------------- */
#define ALARM_DEFAULT_W_DECI_C   850    /* 85.0 °C  warning threshold    */
#define ALARM_DEFAULT_A_DECI_C   950    /* 95.0 °C  alarm threshold      */
#define ALARM_DEFAULT_H_DECI_C    30    /*  3.0 °C  hysteresis           */
#define ALARM_DEFAULT_N_SAMPLES   10    /* debounce count                */

/* ---- Alarm SM context ---------------------------------------------- */
typedef struct {
    alarm_state_t state;

    /* Debounce counters — count consecutive samples meeting a condition */
    uint8_t       debounce_up;    /* counts toward escalation (WARNING)  */
    uint8_t       debounce_alarm; /* counts toward escalation (NORMAL→ALARM) */
    uint8_t       debounce_down;  /* counts toward de-escalation         */

    /* Thresholds (Modbus HR0–HR3), all in 0.1 °C (deci-degrees)        */
    int16_t       w_deci_c;       /* warning threshold                   */
    int16_t       a_deci_c;       /* alarm   threshold                   */
    int16_t       h_deci_c;       /* hysteresis                          */
    uint8_t       n_samples;      /* debounce sample count               */
} alarm_sm_t;

/* ---- API ----------------------------------------------------------- */

/* Initialise with default thresholds; state = NORMAL. */
void alarm_sm_init(alarm_sm_t *sm);

/* Feed one smoothed temperature sample (centi-degrees, 0.01 °C).
 *   fault_active  – true while a sensor fault is confirmed
 *   just_cleared  – true on the single sample that clears a fault
 * Returns true if a state transition occurred on this call. */
bool alarm_sm_update(alarm_sm_t *sm,
                     int32_t     smoothed_centi_c,
                     bool        fault_active,
                     bool        just_cleared);

/* Current alarm state. */
alarm_state_t alarm_sm_state(const alarm_sm_t *sm);

/* Human-readable label for a state (e.g. "NORMAL", "WARNING"). */
const char *alarm_sm_state_str(alarm_state_t st);

#endif /* ALARM_SM_H */
