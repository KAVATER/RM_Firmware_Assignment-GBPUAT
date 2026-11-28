/* sample_ring.c */
#include "sample_ring.h"

#define SAMPLE_RING_MASK (SAMPLE_RING_CAP - 1U)

void sample_ring_init(sample_ring_t *rb)
{
    size_t i;

    if (rb == NULL) {
        return;
    }

    for (i = 0U; i < SAMPLE_RING_CAP; i++) {
        rb->buf[i].t_s = 0;
        rb->buf[i].adc_counts = 0U;
        rb->buf[i].reserved = 0U;
    }

    rb->head = 0U;
    rb->tail = 0U;
    rb->drop_count = 0U;
}

bool sample_ring_is_empty(const sample_ring_t *rb)
{
    if (rb == NULL) {
        return true;
    }
    return rb->head == rb->tail;
}

bool sample_ring_is_full(const sample_ring_t *rb)
{
    if (rb == NULL) {
        return false;
    }
    return (((rb->head + 1U) & SAMPLE_RING_MASK) == rb->tail);
}

size_t sample_ring_count(const sample_ring_t *rb)
{
    if (rb == NULL) {
        return 0U;
    }
    return (size_t)((rb->head - rb->tail) & SAMPLE_RING_MASK);
}

bool sample_ring_push(sample_ring_t *rb, int32_t t_s, uint16_t adc_counts)
{
    uint32_t h;
    uint32_t next;

    if (rb == NULL) {
        return false;
    }

    h = rb->head;
    next = (h + 1U) & SAMPLE_RING_MASK;

    if (next == rb->tail) {
        rb->drop_count = rb->drop_count + 1U;
        return false;
    }

    rb->buf[h].t_s = t_s;
    rb->buf[h].adc_counts = adc_counts;
    rb->buf[h].reserved = 0U;

    /* Ensure sample fields are visible before advancing head */
    rb->head = next;
    return true;
}

bool sample_ring_pop(sample_ring_t *rb, adc_sample_t *out_sample)
{
    uint32_t t;

    if (rb == NULL) {
        return false;
    }

    t = rb->tail;
    if (t == rb->head) {
        return false;
    }

    if (out_sample != NULL) {
        *out_sample = rb->buf[t];
    }

    rb->tail = (t + 1U) & SAMPLE_RING_MASK;
    return true;
}
