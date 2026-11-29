/* app_rm_core.h */
#ifndef APP_RM_CORE_H
#define APP_RM_CORE_H

#include <stdint.h>
#include <stdbool.h>
#include "sample_ring.h"
#include "fault_det.h"
#include "median_filter.h"
#include "pt100.h"
#include "alarm_sm.h"
#include "modbus_ctx.h"

#define APP_TEMPERATURE_INVALID INT32_MIN
#define APP_IR0_UNPRIMED        0x8000U
#define APP_HIST_CAP            64U

typedef struct {
    int32_t t_s;
    int16_t deci_c;
} app_hist_entry_t;

typedef struct app_ctx_s {
    sample_ring_t    ring;
    bool             has_last_sample;
    int32_t          last_t_s;
    uint32_t         processed_count;    /* samples that passed ts+range gate   */
    uint32_t         rejected_count;     /* out-of-order / duplicate timestamps */
    uint32_t         events_logged;      /* total rows logged to events.csv     */
    fault_det_t      fault_det;          /* open/short/stuck detector           */
    uint32_t         fault_active_count; /* samples blocked by active fault     */
    median_filter_t  median_filt;        /* median-of-5 spike filter            */
    bool             filter_primed;      /* true once 5 in-range samples loaded */
    uint16_t         last_median;        /* last valid median (or 0x8000)       */
    int32_t          last_temperature_centi_c; /* 0.01 C, or APP_TEMPERATURE_INVALID */
    bool             iir_primed;         /* true once the smoothed value is initialized */
    int32_t          last_smoothed_temperature_centi_c; /* IIR y, or invalid sentinel */
    uint16_t         last_ir0;           /* signed deci-degrees or APP_IR0_UNPRIMED */
    app_hist_entry_t hist[APP_HIST_CAP]; /* 60 s valid smoothed temp history    */
    uint8_t          hist_head;
    uint8_t          hist_count;
    alarm_sm_t       alarm;              /* 4-state alarm state machine         */
    modbus_ctx_t     modbus;             /* Modbus RTU slave server             */
} app_ctx_t;

/* Compute min and max valid smoothed temperatures (0.1 C) with t_s > now - 60. */
void app_get_60s_minmax(const app_ctx_t *app, uint16_t *out_min, uint16_t *out_max);

void app_init(app_ctx_t *app);

/* Called from 1 Hz timer interrupt (or PC replay harness tick) */
bool app_on_1hz_tick_isr(app_ctx_t *app, int32_t t_s, uint16_t raw_counts);

/* Process one queued sample through timestamp check -> filter -> PT100 -> faults -> alarm */
bool app_step_one_sample(app_ctx_t *app);

/* Process samples with t_s <= max_t_s before serving a Modbus request at time max_t_s */
void app_drain_samples_until(app_ctx_t *app, int32_t max_t_s);

/* Poll UART RX, assemble Modbus RTU frame, process, and send reply */
void app_poll_modbus(app_ctx_t *app, int32_t now_t_s);

#endif /* APP_RM_CORE_H */
