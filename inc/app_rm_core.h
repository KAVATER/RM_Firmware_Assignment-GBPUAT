/* app_rm_core.h */
#ifndef APP_RM_CORE_H
#define APP_RM_CORE_H

#include <stdint.h>
#include <stdbool.h>
#include "sample_ring.h"
#include "fault_det.h"

typedef struct {
    sample_ring_t ring;
    bool          has_last_sample;
    int32_t       last_t_s;
    uint32_t      processed_count;
    uint32_t      rejected_count;
    fault_det_t   fault_det;         /* open/short/stuck detector           */
    uint32_t      fault_active_count; /* samples skipped while fault active */
    /* Forward declarations / state structs for your core modules:
     * signal_path_t  sig;
     * alarm_sm_t     alarm;
     * modbus_ctx_t   modbus;
     */
} app_ctx_t;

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
