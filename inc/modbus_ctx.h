/* modbus_ctx.h – Modbus RTU Slave Server (zero float / zero malloc / C99)
 *
 * Slave ID : 0x11 (17); Broadcast : 0x00 (writes only, silent)
 * CRC      : CRC-16/Modbus (0xA001, little-endian [LO, HI])
 *
 * Supported Function Codes:
 *   FC03 (0x03) – Read Holding Registers (HR0–HR3)
 *   FC04 (0x04) – Read Input Registers   (IR0–IR8)
 *   FC06 (0x06) – Write Single Holding Register
 *   FC16 (0x10) – Write Multiple Holding Registers
 *
 * Holding Registers (R/W, configuration — mirrors alarm_sm_t thresholds):
 *   HR0 : Warning threshold W   (int16_t, 0.1 °C, default 850, allowed 0..1500)
 *   HR1 : Alarm threshold A     (int16_t, 0.1 °C, default 950, allowed 0..1500, A > W)
 *   HR2 : Hysteresis H          (int16_t, 0.1 °C, default  30, allowed 5..100)
 *   HR3 : Debounce count N      (uint16_t, samples, default 10, allowed 1..120)
 *
 * Input Registers (RO, live telemetry):
 *   IR0 : Smoothed temperature  (int16_t, 0.1 °C, or 0x8000 unprimed/fault)
 *   IR1 : 60 s minimum temp     (int16_t, 0.1 °C, t_s > now - 60, or 0x8000)
 *   IR2 : 60 s maximum temp     (int16_t, 0.1 °C, t_s > now - 60, or 0x8000)
 *   IR3 : Alarm state           (0=NORMAL, 1=WARNING, 2=ALARM, 3=SENSOR_FAULT)
 *   IR4 : Fault flags           (bit 0=OPEN, bit 1=SHORT, bit 2=STUCK)
 *   IR5 : Events logged so far  (saturates at 65535)
 *   IR6 : Uptime high word      (last_t_s uint32 >> 16)
 *   IR7 : Uptime low word       (last_t_s uint32 & 0xFFFF)
 *   IR8 : Bad CRC frame count   (saturates at 65535)
 */
#ifndef MODBUS_CTX_H
#define MODBUS_CTX_H

#include <stdint.h>
#include <stdbool.h>

#define MODBUS_SLAVE_ADDR       0x11U
#define MODBUS_BROADCAST_ADDR   0x00U

#define MODBUS_FC_READ_HR       0x03U
#define MODBUS_FC_READ_IR       0x04U
#define MODBUS_FC_WRITE_SINGLE  0x06U
#define MODBUS_FC_WRITE_MULTI   0x10U

#define MODBUS_EX_ILLEGAL_FUNC  0x01U
#define MODBUS_EX_ILLEGAL_ADDR  0x02U
#define MODBUS_EX_ILLEGAL_VAL   0x03U

#define MODBUS_HR_COUNT         4U
#define MODBUS_IR_COUNT         9U

#define MODBUS_BUF_SIZE         256U

/* Forward declaration to avoid circular include with app_rm_core.h */
struct app_ctx_s;

typedef struct {
    uint8_t  rx_buf[MODBUS_BUF_SIZE];
    uint16_t rx_len;
    uint8_t  tx_buf[MODBUS_BUF_SIZE];
    uint32_t req_ok_count;
    uint32_t req_err_count;
    uint32_t req_drop_count;
    uint32_t crc_err_count;
} modbus_ctx_t;

void modbus_init(modbus_ctx_t *mb);

/* Compute standard Modbus CRC-16 (poly 0xA001, init 0xFFFF). */
uint16_t modbus_crc16(const uint8_t *data, uint16_t len);

/* Process one complete Modbus RTU frame in rx_buf[0..rx_len-1].
 * Returns response length written into tx_buf (0 if silent drop/broadcast). */
uint16_t modbus_process_frame(modbus_ctx_t *mb,
                              struct app_ctx_s *app,
                              const uint8_t *rx_buf,
                              uint16_t rx_len,
                              uint8_t *tx_buf,
                              uint16_t tx_cap);

#endif /* MODBUS_CTX_H */
