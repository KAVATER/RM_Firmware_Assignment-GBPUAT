/* median_filter.c – Median-of-5 spike filter */
#include "median_filter.h"
#include <stddef.h>
#include <string.h>

/* Sort 5 uint16_t values in-place using insertion sort.
 * 5 elements: max 10 comparisons, entirely on the stack, no recursion. */
static void sort5(uint16_t a[MEDIAN_WIN])
{
    uint8_t  i;
    uint8_t  j;
    uint16_t key;

    for (i = 1U; i < MEDIAN_WIN; i++) {
        key = a[i];
        j   = i;
        while ((j > 0U) && (a[j - 1U] > key)) {
            a[j] = a[j - 1U];
            j--;
        }
        a[j] = key;
    }
}

void median_filter_reset(median_filter_t *mf)
{
    uint8_t i;

    if (mf == NULL) {
        return;
    }

    for (i = 0U; i < MEDIAN_WIN; i++) {
        mf->buf[i] = 0U;
    }

    mf->head  = 0U;
    mf->count = 0U;
}

bool median_filter_is_primed(const median_filter_t *mf)
{
    return (mf != NULL) && (mf->count >= MEDIAN_WIN);
}

bool median_filter_push(median_filter_t *mf, uint16_t counts, uint16_t *out_median)
{
    uint16_t tmp[MEDIAN_WIN];
    uint8_t  i;

    if (out_median != NULL) {
        *out_median = 0x8000U;  /* sentinel: "not primed" */
    }

    if (mf == NULL) {
        return false;
    }

    /* Write into circular window */
    mf->buf[mf->head] = counts;
    mf->head = (uint8_t)((mf->head + 1U) % MEDIAN_WIN);

    if (mf->count < MEDIAN_WIN) {
        mf->count++;
    }

    if (mf->count < MEDIAN_WIN) {
        return false;   /* not primed yet */
    }

    /* Copy window to stack, sort, return middle element */
    for (i = 0U; i < MEDIAN_WIN; i++) {
        tmp[i] = mf->buf[i];
    }

    sort5(tmp);

    if (out_median != NULL) {
        *out_median = tmp[MEDIAN_WIN / 2U];  /* sorted[2] */
    }

    return true;
}
