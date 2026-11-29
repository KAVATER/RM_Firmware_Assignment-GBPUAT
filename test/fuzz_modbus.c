/* fuzz_modbus.c – Standalone Modbus RTU fuzzer (1.5M frames, ASan + UBSan) */
#include "app_rm_core.h"
#include "modbus_ctx.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FUZZ_FRAMES       1500000U
#define FUZZ_RX_MAX       300U
#define FUZZ_CANARY_BYTE  0xA5U

void mcu_tim_1hz_irq_handler(void) {}

static uint64_t s_rng = 0x9E3779B97F4A7C15ULL;

static uint32_t xorshift32(void)
{
    s_rng ^= s_rng >> 12;
    s_rng ^= s_rng << 25;
    s_rng ^= s_rng >> 27;
    return (uint32_t)((s_rng * 0x2545F4914F6CDD1DULL) >> 32);
}

static uint8_t rand_u8(void)
{
    return (uint8_t)(xorshift32() & 0xFFU);
}

static uint16_t rand_range(uint16_t lo, uint16_t hi)
{
    if (hi <= lo) {
        return lo;
    }
    return (uint16_t)(lo + (xorshift32() % (uint32_t)(hi - lo + 1U)));
}

static void stamp_crc(uint8_t *buf, uint16_t payload_len)
{
    uint16_t crc = modbus_crc16(buf, payload_len);
    buf[payload_len]      = (uint8_t)(crc & 0xFFU);
    buf[payload_len + 1U] = (uint8_t)((crc >> 8U) & 0xFFU);
}

static uint8_t pick_addr(void)
{
    uint32_t r = xorshift32() % 10U;
    if (r < 6U) { return MODBUS_SLAVE_ADDR; }
    if (r < 8U) { return MODBUS_BROADCAST_ADDR; }
    return rand_u8();
}

static uint8_t pick_fc(void)
{
    static const uint8_t fcs[6] = {
        MODBUS_FC_READ_HR, MODBUS_FC_READ_IR,
        MODBUS_FC_WRITE_SINGLE, MODBUS_FC_WRITE_MULTI,
        0x05U, 0x2BU
    };
    uint32_t r = xorshift32() % 8U;
    if (r < 6U) { return fcs[r]; }
    return rand_u8();
}

static uint16_t pick_interesting_u16(void)
{
    static const uint16_t vals[] = {
        0U, 1U, 2U, 3U, 4U, 8U, 9U, 10U, 123U, 125U, 126U,
        255U, 256U, 65535U, 0x8000U, 0x0352U, 0x03B6U, 0xFF00U
    };
    if ((xorshift32() % 3U) == 0U) {
        return (uint16_t)(xorshift32() & 0xFFFFU);
    }
    return vals[xorshift32() % (sizeof(vals) / sizeof(vals[0]))];
}

static void write_be16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8U);
    p[1] = (uint8_t)(v & 0xFFU);
}

int main(void)
{
    app_ctx_t app;
    /* Padded rx and tx buffers with guard canaries */
    uint8_t rx_area[16U + FUZZ_RX_MAX + 16U];
    uint8_t tx_area[16U + MODBUS_BUF_SIZE + 16U];
    uint8_t *rx = &rx_area[16];
    uint8_t *tx = &tx_area[16];
    uint32_t i;
    uint32_t ok_replies = 0U;
    uint32_t ex_replies = 0U;
    uint32_t dropped_or_silent = 0U;

    app_init(&app);
    /* Prime half the runs with valid temperature samples */
    for (i = 0U; i < MEDIAN_WIN; i++) {
        (void)app_on_1hz_tick_isr(&app, (int32_t)(i + 1U), 2500U);
        (void)app_step_one_sample(&app);
    }

    for (i = 0U; i < FUZZ_FRAMES; i++) {
        uint32_t mode = xorshift32() % 4U;
        uint16_t rx_len = 0U;
        uint16_t tx_cap = MODBUS_BUF_SIZE;
        uint16_t tx_len;
        uint16_t j;

        memset(rx_area, FUZZ_CANARY_BYTE, sizeof(rx_area));
        memset(tx_area, FUZZ_CANARY_BYTE, sizeof(tx_area));

        /* Periodically inject small tx_cap edge cases */
        if ((i % 97U) == 0U) {
            tx_cap = rand_range(0U, 12U);
        }

        if (mode == 0U) {
            /* Pure random bytes + length 0..FUZZ_RX_MAX */
            rx_len = rand_range(0U, FUZZ_RX_MAX);
            for (j = 0U; j < rx_len; j++) {
                rx[j] = rand_u8();
            }
        } else if (mode == 1U) {
            /* Valid CRC with arbitrary addr, fc, and random payload length */
            uint16_t pay_len = rand_range(2U, 260U);
            rx[0] = pick_addr();
            rx[1] = pick_fc();
            for (j = 2U; j < pay_len; j++) {
                rx[j] = rand_u8();
            }
            stamp_crc(rx, pay_len);
            rx_len = (uint16_t)(pay_len + 2U);
        } else if (mode == 2U) {
            /* Structured FC03 / FC04 / FC06 with valid CRC + boundary values */
            uint8_t fc = (xorshift32() % 3U == 0U) ? MODBUS_FC_READ_HR
                       : (xorshift32() % 2U == 0U) ? MODBUS_FC_READ_IR
                                                   : MODBUS_FC_WRITE_SINGLE;
            rx[0] = pick_addr();
            rx[1] = fc;
            write_be16(&rx[2], pick_interesting_u16());
            write_be16(&rx[4], pick_interesting_u16());
            stamp_crc(rx, 6U);
            rx_len = 8U;
        } else {
            /* Structured FC16 with tricky qty / byte_count / payload length */
            uint16_t start = pick_interesting_u16();
            uint16_t qty   = pick_interesting_u16();
            uint8_t  bc    = (xorshift32() % 2U == 0U) ? (uint8_t)(qty * 2U) : rand_u8();
            uint16_t pay_len = rand_range(7U, 250U);

            rx[0] = pick_addr();
            rx[1] = MODBUS_FC_WRITE_MULTI;
            write_be16(&rx[2], start);
            write_be16(&rx[4], qty);
            rx[6] = bc;
            for (j = 7U; j < pay_len; j++) {
                rx[j] = rand_u8();
            }
            stamp_crc(rx, pay_len);
            rx_len = (uint16_t)(pay_len + 2U);
        }

        tx_len = modbus_process_frame(&app.modbus, &app, rx, rx_len, tx, tx_cap);

        /* Verify buffer canaries untouched */
        for (j = 0U; j < 16U; j++) {
            if (rx_area[j] != FUZZ_CANARY_BYTE ||
                rx_area[16U + FUZZ_RX_MAX + j] != FUZZ_CANARY_BYTE ||
                tx_area[j] != FUZZ_CANARY_BYTE ||
                tx_area[16U + MODBUS_BUF_SIZE + j] != FUZZ_CANARY_BYTE) {
                fprintf(stderr, "CANARY CORRUPTION at frame %u\n", i);
                return 2;
            }
        }

        if (tx_len > tx_cap) {
            fprintf(stderr, "TX OVERFLOW at frame %u: tx_len=%u > tx_cap=%u\n",
                    i, tx_len, tx_cap);
            return 3;
        }

        if (tx_len == 0U) {
            dropped_or_silent++;
        } else {
            uint16_t resp_crc;
            uint16_t calc_crc;
            if (tx_len < 5U) {
                fprintf(stderr, "SHORT TX FRAME at frame %u: tx_len=%u\n", i, tx_len);
                return 4;
            }
            if (tx[0] != MODBUS_SLAVE_ADDR) {
                fprintf(stderr, "INVALID TX ADDR 0x%02X at frame %u\n", tx[0], i);
                return 5;
            }
            resp_crc = (uint16_t)((uint16_t)tx[tx_len - 2U] |
                                  ((uint16_t)tx[tx_len - 1U] << 8U));
            calc_crc = modbus_crc16(tx, (uint16_t)(tx_len - 2U));
            if (resp_crc != calc_crc) {
                fprintf(stderr, "BAD TX CRC at frame %u\n", i);
                return 6;
            }
            if ((tx[1] & 0x80U) != 0U) {
                ex_replies++;
            } else {
                ok_replies++;
            }
        }
    }

    printf("FUZZ PASS: %u frames | ok=%u | exceptions=%u | silent/dropped=%u\n",
           FUZZ_FRAMES, ok_replies, ex_replies, dropped_or_silent);
    return 0;
}
