/* modbus_ctx.c – Modbus RTU Slave Server implementation */
#include "modbus_ctx.h"
#include "app_rm_core.h"
#include <stddef.h>

#define MODBUS_MIN_FRAME_LEN      4U
#define MODBUS_READ_REQ_LEN       8U
#define MODBUS_WRITE_SINGLE_LEN   8U
#define MODBUS_WRITE_MULTI_MIN    9U
#define MODBUS_MAX_READ_REGS      125U
#define MODBUS_MAX_WRITE_REGS     123U

#define MODBUS_TEMP_MIN_DECI_C    0
#define MODBUS_TEMP_MAX_DECI_C    1500
#define MODBUS_HYST_MIN_DECI_C    5
#define MODBUS_HYST_MAX_DECI_C    100
#define MODBUS_MIN_DEBOUNCE       1U
#define MODBUS_MAX_DEBOUNCE       120U

/* ------------------------------------------------------------------ */
/*  Helpers                                                            */
/* ------------------------------------------------------------------ */
static uint16_t read_u16_be(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8U) | (uint16_t)p[1]);
}

static void write_u16_be(uint8_t *p, uint16_t val)
{
    p[0] = (uint8_t)(val >> 8U);
    p[1] = (uint8_t)(val & 0xFFU);
}

static uint16_t finalize_frame(uint8_t *tx_buf, uint16_t payload_len)
{
    uint16_t crc = modbus_crc16(tx_buf, payload_len);
    tx_buf[payload_len]      = (uint8_t)(crc & 0xFFU);        /* CRC Lo */
    tx_buf[payload_len + 1U] = (uint8_t)((crc >> 8U) & 0xFFU); /* CRC Hi */
    return (uint16_t)(payload_len + 2U);
}

static uint16_t build_exception(uint8_t *tx_buf, uint16_t tx_cap,
                                uint8_t addr, uint8_t fc, uint8_t ex_code)
{
    if (tx_buf == NULL || tx_cap < 5U) {
        return 0U;
    }
    tx_buf[0] = addr;
    tx_buf[1] = (uint8_t)(fc | 0x80U);
    tx_buf[2] = ex_code;
    return finalize_frame(tx_buf, 3U);
}

static uint16_t read_holding_reg(const app_ctx_t *app, uint16_t idx)
{
    switch (idx) {
    case 0U: return (uint16_t)app->alarm.w_deci_c;
    case 1U: return (uint16_t)app->alarm.a_deci_c;
    case 2U: return (uint16_t)app->alarm.h_deci_c;
    case 3U: return (uint16_t)app->alarm.n_samples;
    default: return 0U;
    }
}

static uint16_t sat_u16(uint32_t v)
{
    return (v > 65535U) ? 65535U : (uint16_t)v;
}

static uint16_t read_input_reg(const app_ctx_t *app, uint16_t idx)
{
    uint16_t min_60s;
    uint16_t max_60s;
    uint32_t uptime_s;

    switch (idx) {
    case 0U:
        return app->last_ir0;
    case 1U:
        app_get_60s_minmax(app, &min_60s, &max_60s);
        return min_60s;
    case 2U:
        app_get_60s_minmax(app, &min_60s, &max_60s);
        return max_60s;
    case 3U:
        return (uint16_t)alarm_sm_state(&app->alarm);
    case 4U:
        switch (fault_det_active_type(&app->fault_det)) {
        case FAULT_OPEN:  return 0x0001U;
        case FAULT_SHORT: return 0x0002U;
        case FAULT_STUCK: return 0x0004U;
        default:          return 0x0000U;
        }
    case 5U:
        return sat_u16(app->events_logged);
    case 6U:
        uptime_s = app->has_last_sample ? (uint32_t)app->last_t_s : 0U;
        return (uint16_t)(uptime_s >> 16U);
    case 7U:
        uptime_s = app->has_last_sample ? (uint32_t)app->last_t_s : 0U;
        return (uint16_t)(uptime_s & 0xFFFFU);
    case 8U:
        return sat_u16(app->modbus.crc_err_count);
    default:
        return 0U;
    }
}

static bool validate_and_commit_hr(modbus_ctx_t *mb, app_ctx_t *app,
                                   int16_t w_cand, int16_t a_cand,
                                   int16_t h_cand, uint16_t n_cand)
{
    if (w_cand < MODBUS_TEMP_MIN_DECI_C || w_cand > MODBUS_TEMP_MAX_DECI_C) {
        return false;
    }
    if (a_cand < MODBUS_TEMP_MIN_DECI_C || a_cand > MODBUS_TEMP_MAX_DECI_C) {
        return false;
    }
    if (w_cand >= a_cand) {
        return false;
    }
    if (h_cand < MODBUS_HYST_MIN_DECI_C || h_cand > MODBUS_HYST_MAX_DECI_C) {
        return false;
    }
    if (n_cand < MODBUS_MIN_DEBOUNCE || n_cand > MODBUS_MAX_DEBOUNCE) {
        return false;
    }

    app->alarm.w_deci_c  = w_cand;
    app->alarm.a_deci_c  = a_cand;
    app->alarm.h_deci_c  = h_cand;
    app->alarm.n_samples = (uint8_t)n_cand;
    mb->req_ok_count++;
    return true;
}

static void stage_hr_candidate(uint16_t reg_idx, uint16_t raw_val,
                               int16_t *w, int16_t *a, int16_t *h, uint16_t *n)
{
    switch (reg_idx) {
    case 0U: *w = (int16_t)raw_val; break;
    case 1U: *a = (int16_t)raw_val; break;
    case 2U: *h = (int16_t)raw_val; break;
    case 3U: *n = raw_val;          break;
    default: break;
    }
}

/* ------------------------------------------------------------------ */
/*  Public API                                                         */
/* ------------------------------------------------------------------ */

void modbus_init(modbus_ctx_t *mb)
{
    uint16_t i;
    if (mb == NULL) {
        return;
    }
    for (i = 0U; i < MODBUS_BUF_SIZE; i++) {
        mb->rx_buf[i] = 0U;
        mb->tx_buf[i] = 0U;
    }
    mb->rx_len         = 0U;
    mb->req_ok_count   = 0U;
    mb->req_err_count  = 0U;
    mb->req_drop_count = 0U;
    mb->crc_err_count  = 0U;
}

uint16_t modbus_crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;
    uint8_t  bit;

    if (data == NULL) {
        return 0U;
    }

    for (i = 0U; i < len; i++) {
        crc ^= (uint16_t)data[i];
        for (bit = 0U; bit < 8U; bit++) {
            if ((crc & 0x0001U) != 0U) {
                crc = (uint16_t)((crc >> 1U) ^ 0xA001U);
            } else {
                crc >>= 1U;
            }
        }
    }
    return crc;
}

uint16_t modbus_process_frame(modbus_ctx_t *mb,
                              struct app_ctx_s *app,
                              const uint8_t *rx_buf,
                              uint16_t rx_len,
                              uint8_t *tx_buf,
                              uint16_t tx_cap)
{
    uint16_t rx_crc;
    uint16_t calc_crc;
    uint8_t  addr;
    uint8_t  fc;
    bool     is_broadcast;

    if (mb == NULL || app == NULL || rx_buf == NULL || tx_buf == NULL) {
        return 0U;
    }

    /* 1. Minimum frame length & CRC-16 check */
    if (rx_len < MODBUS_MIN_FRAME_LEN) {
        mb->req_drop_count++;
        return 0U;
    }

    rx_crc = (uint16_t)((uint16_t)rx_buf[rx_len - 2U] |
                        ((uint16_t)rx_buf[rx_len - 1U] << 8U));
    calc_crc = modbus_crc16(rx_buf, (uint16_t)(rx_len - 2U));
    if (rx_crc != calc_crc) {
        mb->crc_err_count++;
        mb->req_drop_count++;
        return 0U;
    }

    /* 2. Slave address check */
    addr = rx_buf[0];
    if (addr != MODBUS_SLAVE_ADDR && addr != MODBUS_BROADCAST_ADDR) {
        mb->req_drop_count++;
        return 0U;
    }
    is_broadcast = (addr == MODBUS_BROADCAST_ADDR);
    fc = rx_buf[1];

    /* 3. Dispatch by function code */
    switch (fc) {
    case MODBUS_FC_READ_HR:
    case MODBUS_FC_READ_IR: {
        uint16_t start;
        uint16_t qty;
        uint16_t reg_limit;
        uint8_t  byte_count;
        uint16_t i;

        /* Broadcast reads are ignored with no reply */
        if (is_broadcast) {
            mb->req_drop_count++;
            return 0U;
        }
        if (rx_len != MODBUS_READ_REQ_LEN) {
            mb->req_err_count++;
            return build_exception(tx_buf, tx_cap, addr, fc,
                                   MODBUS_EX_ILLEGAL_VAL);
        }

        start     = read_u16_be(&rx_buf[2]);
        qty       = read_u16_be(&rx_buf[4]);
        reg_limit = (fc == MODBUS_FC_READ_HR) ? MODBUS_HR_COUNT : MODBUS_IR_COUNT;

        if (qty == 0U || qty > MODBUS_MAX_READ_REGS) {
            mb->req_err_count++;
            return build_exception(tx_buf, tx_cap, addr, fc,
                                   MODBUS_EX_ILLEGAL_VAL);
        }
        if (((uint32_t)start + (uint32_t)qty) > (uint32_t)reg_limit) {
            mb->req_err_count++;
            return build_exception(tx_buf, tx_cap, addr, fc,
                                   MODBUS_EX_ILLEGAL_ADDR);
        }

        byte_count = (uint8_t)(qty * 2U);
        if (tx_cap < (uint16_t)(5U + byte_count)) {
            return 0U;
        }

        tx_buf[0] = addr;
        tx_buf[1] = fc;
        tx_buf[2] = byte_count;
        for (i = 0U; i < qty; i++) {
            uint16_t val = (fc == MODBUS_FC_READ_HR)
                           ? read_holding_reg(app, (uint16_t)(start + i))
                           : read_input_reg(app, (uint16_t)(start + i));
            write_u16_be(&tx_buf[3U + (i * 2U)], val);
        }

        mb->req_ok_count++;
        return finalize_frame(tx_buf, (uint16_t)(3U + byte_count));
    }

    case MODBUS_FC_WRITE_SINGLE: {
        uint16_t reg_addr;
        uint16_t raw_val;
        int16_t  w_cand;
        int16_t  a_cand;
        int16_t  h_cand;
        uint16_t n_cand;

        if (rx_len != MODBUS_WRITE_SINGLE_LEN) {
            mb->req_err_count++;
            return is_broadcast ? 0U : build_exception(tx_buf, tx_cap, addr, fc,
                                                       MODBUS_EX_ILLEGAL_VAL);
        }

        reg_addr = read_u16_be(&rx_buf[2]);
        raw_val  = read_u16_be(&rx_buf[4]);

        if (reg_addr >= MODBUS_HR_COUNT) {
            mb->req_err_count++;
            return is_broadcast ? 0U : build_exception(tx_buf, tx_cap, addr, fc,
                                                       MODBUS_EX_ILLEGAL_ADDR);
        }

        w_cand = app->alarm.w_deci_c;
        a_cand = app->alarm.a_deci_c;
        h_cand = app->alarm.h_deci_c;
        n_cand = (uint16_t)app->alarm.n_samples;

        stage_hr_candidate(reg_addr, raw_val, &w_cand, &a_cand, &h_cand, &n_cand);

        if (!validate_and_commit_hr(mb, app, w_cand, a_cand, h_cand, n_cand)) {
            mb->req_err_count++;
            return is_broadcast ? 0U : build_exception(tx_buf, tx_cap, addr, fc,
                                                       MODBUS_EX_ILLEGAL_VAL);
        }

        if (is_broadcast || tx_cap < 8U) {
            return 0U;
        }
        /* FC06 response echoes request (addr, fc, reg_addr, raw_val, CRC) */
        tx_buf[0] = addr;
        tx_buf[1] = fc;
        write_u16_be(&tx_buf[2], reg_addr);
        write_u16_be(&tx_buf[4], raw_val);
        return finalize_frame(tx_buf, 6U);
    }

    case MODBUS_FC_WRITE_MULTI: {
        uint16_t start;
        uint16_t qty;
        uint8_t  byte_count;
        int16_t  w_cand;
        int16_t  a_cand;
        int16_t  h_cand;
        uint16_t n_cand;
        uint16_t i;

        if (rx_len < MODBUS_WRITE_MULTI_MIN) {
            mb->req_err_count++;
            return is_broadcast ? 0U : build_exception(tx_buf, tx_cap, addr, fc,
                                                       MODBUS_EX_ILLEGAL_VAL);
        }

        start      = read_u16_be(&rx_buf[2]);
        qty        = read_u16_be(&rx_buf[4]);
        byte_count = rx_buf[6];

        if (qty == 0U || qty > MODBUS_MAX_WRITE_REGS ||
            (uint16_t)byte_count != (uint16_t)(qty * 2U) ||
            rx_len != (uint16_t)(9U + (uint16_t)byte_count)) {
            mb->req_err_count++;
            return is_broadcast ? 0U : build_exception(tx_buf, tx_cap, addr, fc,
                                                       MODBUS_EX_ILLEGAL_VAL);
        }

        if (((uint32_t)start + (uint32_t)qty) > (uint32_t)MODBUS_HR_COUNT) {
            mb->req_err_count++;
            return is_broadcast ? 0U : build_exception(tx_buf, tx_cap, addr, fc,
                                                       MODBUS_EX_ILLEGAL_ADDR);
        }

        w_cand = app->alarm.w_deci_c;
        a_cand = app->alarm.a_deci_c;
        h_cand = app->alarm.h_deci_c;
        n_cand = (uint16_t)app->alarm.n_samples;

        for (i = 0U; i < qty; i++) {
            uint16_t reg_idx = (uint16_t)(start + i);
            uint16_t raw_val = read_u16_be(&rx_buf[7U + (i * 2U)]);
            stage_hr_candidate(reg_idx, raw_val,
                               &w_cand, &a_cand, &h_cand, &n_cand);
        }

        if (!validate_and_commit_hr(mb, app, w_cand, a_cand, h_cand, n_cand)) {
            mb->req_err_count++;
            return is_broadcast ? 0U : build_exception(tx_buf, tx_cap, addr, fc,
                                                       MODBUS_EX_ILLEGAL_VAL);
        }

        if (is_broadcast || tx_cap < 8U) {
            return 0U;
        }
        /* FC16 response: addr, fc, start, qty, CRC */
        tx_buf[0] = addr;
        tx_buf[1] = fc;
        write_u16_be(&tx_buf[2], start);
        write_u16_be(&tx_buf[4], qty);
        return finalize_frame(tx_buf, 6U);
    }

    default:
        mb->req_err_count++;
        return is_broadcast ? 0U : build_exception(tx_buf, tx_cap, addr, fc,
                                                   MODBUS_EX_ILLEGAL_FUNC);
    }
}
