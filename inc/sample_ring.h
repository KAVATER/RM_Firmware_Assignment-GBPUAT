/* sample_ring.h */
#ifndef SAMPLE_RING_H
#define SAMPLE_RING_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* Must be a power of 2; usable capacity is (SAMPLE_RING_CAP - 1) */
#define SAMPLE_RING_CAP 64U

typedef struct {
    int32_t  t_s;
    uint16_t adc_counts;
    uint16_t reserved;
} adc_sample_t;

typedef struct {
    adc_sample_t     buf[SAMPLE_RING_CAP];
    volatile uint32_t head;       /* Written only by producer (1 Hz ISR) */
    volatile uint32_t tail;       /* Written only by consumer (main loop) */
    volatile uint32_t drop_count; /* Incremented when full */
} sample_ring_t;

void sample_ring_init(sample_ring_t *rb);
bool sample_ring_is_empty(const sample_ring_t *rb);
bool sample_ring_is_full(const sample_ring_t *rb);
size_t sample_ring_count(const sample_ring_t *rb);

/* ISR producer call */
bool sample_ring_push(sample_ring_t *rb, int32_t t_s, uint16_t adc_counts);
/* Main-loop consumer call */
bool sample_ring_pop(sample_ring_t *rb, adc_sample_t *out_sample);

#endif /* SAMPLE_RING_H */