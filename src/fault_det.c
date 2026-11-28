/* fault_det.c – Open / Short sensor fault detector */
#include "fault_det.h"
#include <stddef.h>

void fault_det_init(fault_det_t *fd)
{
    if (fd == NULL) {
        return;
    }
    fd->active = FAULT_NONE;
    fd->consec_in_range = 0U;
}

bool fault_det_is_active(const fault_det_t *fd)
{
    return (fd != NULL) && (fd->active != FAULT_NONE);
}

fault_type_t fault_det_active_type(const fault_det_t *fd)
{
    return (fd != NULL) ? fd->active : FAULT_NONE;
}

bool fault_det_update(fault_det_t *fd, uint16_t counts, bool *out_just_cleared)
{
    bool in_range;

    if (fd == NULL) {
        return false;
    }

    if (out_just_cleared != NULL) {
        *out_just_cleared = false;
    }

    in_range = (counts >= ADC_RANGE_LOW) && (counts <= ADC_RANGE_HIGH);

    if (!in_range) {
        /* Out-of-range: confirm fault immediately, reset clear counter */
        fd->active = (counts <= 5U) ? FAULT_SHORT : FAULT_OPEN;
        fd->consec_in_range = 0U;
        return true;  /* fault active */
    }

    /* In-range sample */
    if (fd->active == FAULT_NONE) {
        return false;  /* healthy path, no fault */
    }

    /* Fault is active — count toward clearing */
    fd->consec_in_range++;

    if (fd->consec_in_range >= FAULT_CLEAR_CONSEC) {
        /* Fault clears; this sample is the first valid filter input */
        fd->active = FAULT_NONE;
        fd->consec_in_range = 0U;
        if (out_just_cleared != NULL) {
            *out_just_cleared = true;
        }
        return false;  /* fault cleared — allow this sample into filter */
    }

    return true;  /* fault still active */
}

const char *fault_det_type_str(fault_type_t ft)
{
    switch (ft) {
        case FAULT_OPEN:  return "FAULT_OPEN";
        case FAULT_SHORT: return "FAULT_SHORT";
        default:          return "FAULT_NONE";
    }
}
