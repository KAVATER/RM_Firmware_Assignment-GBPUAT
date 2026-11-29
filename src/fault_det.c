/* fault_det.c – Open / Short / Stuck sensor fault detector */
#include "fault_det.h"
#include <stddef.h>

void fault_det_init(fault_det_t *fd)
{
    if (fd == NULL) {
        return;
    }
    fd->active            = FAULT_NONE;
    fd->consec_open       = 0U;
    fd->consec_short      = 0U;
    fd->consec_in_range   = 0U;
    fd->consec_stuck      = 0U;
    fd->prev_in_range     = 0U;
    fd->stuck_val         = 0U;
    fd->has_prev_in_range = false;
    fd->stuck_changed     = false;
}

bool fault_det_is_active(const fault_det_t *fd)
{
    return (fd != NULL) && (fd->active != FAULT_NONE);
}

fault_type_t fault_det_active_type(const fault_det_t *fd)
{
    return (fd != NULL) ? fd->active : FAULT_NONE;
}

bool fault_det_in_range(uint16_t counts)
{
    return (counts >= ADC_RANGE_LOW) && (counts <= ADC_RANGE_HIGH);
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

    in_range = fault_det_in_range(counts);

    if (!in_range) {
        /* An out-of-range sample breaks any stuck run & resets recovery */
        fd->consec_stuck      = 0U;
        fd->has_prev_in_range = false;
        fd->consec_in_range   = 0U;
        fd->stuck_changed     = false;

        if (counts >= 4090U) {
            fd->consec_short = 0U;
            if (fd->consec_open < FAULT_OOR_CONFIRM) {
                fd->consec_open++;
            }
            if (fd->consec_open >= FAULT_OOR_CONFIRM) {
                fd->active = FAULT_OPEN;
            }
        } else {
            /* counts <= 5 */
            fd->consec_open = 0U;
            if (fd->consec_short < FAULT_OOR_CONFIRM) {
                fd->consec_short++;
            }
            if (fd->consec_short >= FAULT_OOR_CONFIRM) {
                fd->active = FAULT_SHORT;
            }
        }
        return (fd->active != FAULT_NONE);
    }

    /* In-range sample breaks any OPEN / SHORT confirmation streak */
    fd->consec_open  = 0U;
    fd->consec_short = 0U;

    /* Healthy path: track consecutive identical values for FAULT_STUCK */
    if (fd->active == FAULT_NONE) {
        if (fd->has_prev_in_range && (counts == fd->prev_in_range)) {
            if (fd->consec_stuck < FAULT_STUCK_CONSEC) {
                fd->consec_stuck++;
            }
        } else {
            fd->prev_in_range     = counts;
            fd->has_prev_in_range = true;
            fd->consec_stuck      = 1U;
        }

        if (fd->consec_stuck >= FAULT_STUCK_CONSEC) {
            fd->active          = FAULT_STUCK;
            fd->stuck_val       = counts;
            fd->consec_in_range = 0U;
            fd->stuck_changed   = false;
            return true;
        }
        return false;
    }

    /* Fault is active: handle clearing */
    if (fd->active == FAULT_STUCK) {
        /* For STUCK, counting starts at the first changed value */
        if (!fd->stuck_changed) {
            if (counts != fd->stuck_val) {
                fd->stuck_changed   = true;
                fd->consec_in_range = 1U;
            }
        } else {
            fd->consec_in_range++;
        }
    } else {
        /* FAULT_OPEN or FAULT_SHORT */
        fd->consec_in_range++;
    }

    if (fd->consec_in_range >= FAULT_CLEAR_CONSEC) {
        fd->active            = FAULT_NONE;
        fd->consec_in_range   = 0U;
        fd->stuck_changed     = false;
        fd->prev_in_range     = counts;
        fd->has_prev_in_range = true;
        fd->consec_stuck      = 1U;
        if (out_just_cleared != NULL) {
            *out_just_cleared = true;
        }
        return false; /* clearing sample is the first valid filter input */
    }

    return true;
}

const char *fault_det_type_str(fault_type_t ft)
{
    switch (ft) {
    case FAULT_OPEN:  return "FAULT_OPEN";
    case FAULT_SHORT: return "FAULT_SHORT";
    case FAULT_STUCK: return "FAULT_STUCK";
    default:          return "FAULT_NONE";
    }
}
