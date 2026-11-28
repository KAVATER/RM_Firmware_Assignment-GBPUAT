/* hal_wsl_mock.c */
#include "hal_platform.h"
#include "hal_adc.h"
#include "hal_uart.h"
#include "hal_time.h"
#include "hal_gpio.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MOCK_UART_MAX_FRAME 260U
#define MOCK_GPIO_MAX_PINS  16U
#define MOCK_LINE_BUF_SIZE  1024U

extern void mcu_tim_1hz_irq_handler(void);

typedef struct {
    bool     valid;
    int32_t  t_s;
    uint16_t adc_counts;
} mock_adc_row_t;

typedef struct {
    bool     valid;
    int32_t  t_s;
    uint8_t  bytes[MOCK_UART_MAX_FRAME];
    uint16_t len;
} mock_req_row_t;

static FILE *s_adc_file = NULL;
static FILE *s_req_file = NULL;
static FILE *s_events_file = NULL;
static FILE *s_resp_file = NULL;

static mock_adc_row_t s_next_adc;
static mock_req_row_t s_next_req;

static int32_t  s_mock_time_s = 0;
static bool     s_adc_ready = false;
static uint16_t s_adc_counts = 0U;

static bool     s_req_active = false;
static int32_t  s_active_req_t_s = 0;
static uint8_t  s_rx_buf[MOCK_UART_MAX_FRAME];
static uint16_t s_rx_len = 0U;
static uint16_t s_rx_pos = 0U;

static hal_gpio_state_t s_gpio_pins[MOCK_GPIO_MAX_PINS];

static int hex_nibble(char ch)
{
    if (ch >= '0' && ch <= '9') {
        return ch - '0';
    }
    if (ch >= 'a' && ch <= 'f') {
        return 10 + (ch - 'a');
    }
    if (ch >= 'A' && ch <= 'F') {
        return 10 + (ch - 'A');
    }
    return -1;
}

static const char *skip_ws(const char *p)
{
    while (*p != '\0' && isspace((unsigned char)*p)) {
        p++;
    }
    return p;
}

static void peek_next_adc(void)
{
    char line[MOCK_LINE_BUF_SIZE];

    s_next_adc.valid = false;
    s_next_adc.t_s = 0;
    s_next_adc.adc_counts = 0U;

    if (s_adc_file == NULL) {
        return;
    }

    while (fgets(line, (int)sizeof(line), s_adc_file) != NULL) {
        const char *p = skip_ws(line);
        char *end1 = NULL;
        char *end2 = NULL;
        long t_val;
        long cnt_val;

        if (*p == '\0') {
            continue;
        }

        t_val = strtol(p, &end1, 10);
        if (end1 == p) {
            continue;
        }

        end1 = (char *)skip_ws(end1);
        if (*end1 != ',') {
            continue;
        }

        cnt_val = strtol(end1 + 1, &end2, 10);
        if (end2 == (end1 + 1)) {
            continue;
        }

        if (cnt_val < 0L) {
            cnt_val = 0L;
        } else if (cnt_val > 65535L) {
            cnt_val = 65535L;
        }

        s_next_adc.t_s = (int32_t)t_val;
        s_next_adc.adc_counts = (uint16_t)cnt_val;
        s_next_adc.valid = true;
        return;
    }
}

static void peek_next_req(void)
{
    char line[MOCK_LINE_BUF_SIZE];

    s_next_req.valid = false;
    s_next_req.t_s = 0;
    s_next_req.len = 0U;

    if (s_req_file == NULL) {
        return;
    }

    while (fgets(line, (int)sizeof(line), s_req_file) != NULL) {
        const char *p = skip_ws(line);
        char *end = NULL;
        long t_val;
        uint16_t len = 0U;

        if (*p == '\0') {
            continue;
        }

        t_val = strtol(p, &end, 10);
        if (end == p) {
            continue;
        }

        end = (char *)skip_ws(end);
        if (*end != ',') {
            continue;
        }

        p = end + 1;
        while (*p != '\0') {
            int hi;
            int lo;
            unsigned int byte_val;

            p = skip_ws(p);
            if (*p == '\0') {
                break;
            }

            hi = hex_nibble(*p);
            if (hi < 0) {
                break;
            }
            p++;

            byte_val = (unsigned int)hi;
            lo = hex_nibble(*p);
            if (lo >= 0) {
                byte_val = (byte_val << 4U) | (unsigned int)lo;
                p++;
            }

            if (len < MOCK_UART_MAX_FRAME) {
                s_next_req.bytes[len] = (uint8_t)byte_val;
                len++;
            }
        }

        s_next_req.t_s = (int32_t)t_val;
        s_next_req.len = len;
        s_next_req.valid = true;
        return;
    }
}

bool hal_platform_init(int argc, char **argv)
{
    const char *adc_path = "data/temp_adc.csv";
    const char *req_path = "data/modbus_requests.csv";
    char hdr[MOCK_LINE_BUF_SIZE];

    hal_platform_shutdown();

    if (argc > 1 && argv != NULL && argv[1] != NULL && argv[1][0] != '\0') {
        adc_path = argv[1];
    }
    if (argc > 2 && argv != NULL && argv[2] != NULL && argv[2][0] != '\0') {
        req_path = argv[2];
    }

    s_mock_time_s = 0;
    s_adc_ready = false;
    s_adc_counts = 0U;
    s_req_active = false;
    s_active_req_t_s = 0;
    s_rx_len = 0U;
    s_rx_pos = 0U;
    memset(s_rx_buf, 0, sizeof(s_rx_buf));
    memset(s_gpio_pins, 0, sizeof(s_gpio_pins));

    s_adc_file = fopen(adc_path, "r");
    if (s_adc_file == NULL) {
        hal_platform_shutdown();
        return false;
    }

    s_req_file = fopen(req_path, "r");
    if (s_req_file == NULL) {
        hal_platform_shutdown();
        return false;
    }

    /* Skip CSV header rows and peek first data row from each */
    if (fgets(hdr, (int)sizeof(hdr), s_adc_file) != NULL) {
        peek_next_adc();
    }
    if (fgets(hdr, (int)sizeof(hdr), s_req_file) != NULL) {
        peek_next_req();
    }

    s_events_file = fopen("events.csv", "w");
    if (s_events_file == NULL) {
        hal_platform_shutdown();
        return false;
    }
    fprintf(s_events_file, "t_s,event,from,to,value\n");

    s_resp_file = fopen("modbus_responses.csv", "w");
    if (s_resp_file == NULL) {
        hal_platform_shutdown();
        return false;
    }
    fprintf(s_resp_file, "t_s,frame_hex\n");

    return true;
}

void hal_platform_step(void)
{
    if (s_req_active) {
        if (s_rx_pos >= s_rx_len) {
            (void)hal_uart_tx(NULL, 0U);
        } else {
            return;
        }
    }

    if (s_next_adc.valid && (!s_next_req.valid || s_next_adc.t_s <= s_next_req.t_s)) {
        s_mock_time_s = s_next_adc.t_s;
        s_adc_counts = s_next_adc.adc_counts;
        s_adc_ready = true;
        mcu_tim_1hz_irq_handler();
        peek_next_adc();
    } else if (s_next_req.valid) {
        s_mock_time_s = s_next_req.t_s;
        s_active_req_t_s = s_next_req.t_s;
        s_rx_len = s_next_req.len;
        s_rx_pos = 0U;
        if (s_rx_len > 0U) {
            memcpy(s_rx_buf, s_next_req.bytes, s_rx_len);
        }
        s_req_active = true;
        s_next_req.valid = false;
    }
}

bool hal_platform_is_done(void)
{
    return (!s_next_adc.valid && !s_next_req.valid && !s_req_active);
}

void hal_platform_shutdown(void)
{
    if (s_adc_file != NULL) {
        fclose(s_adc_file);
        s_adc_file = NULL;
    }
    if (s_req_file != NULL) {
        fclose(s_req_file);
        s_req_file = NULL;
    }
    if (s_events_file != NULL) {
        fclose(s_events_file);
        s_events_file = NULL;
    }
    if (s_resp_file != NULL) {
        fclose(s_resp_file);
        s_resp_file = NULL;
    }

    s_next_adc.valid = false;
    s_next_req.valid = false;
    s_req_active = false;
    s_adc_ready = false;
    s_rx_len = 0U;
    s_rx_pos = 0U;
}

void hal_log_event(int32_t t_s, const char *event, const char *from_str,
                   const char *to_str, const char *value_str)
{
    if (s_events_file == NULL) {
        return;
    }

    fprintf(s_events_file, "%ld,%s,%s,%s,%s\n",
            (long)t_s,
            (event != NULL) ? event : "",
            (from_str != NULL) ? from_str : "",
            (to_str != NULL) ? to_str : "",
            (value_str != NULL) ? value_str : "");
}

void hal_adc_init(void)
{
    s_adc_ready = false;
    s_adc_counts = 0U;
}

bool hal_adc_read(uint16_t *out_counts)
{
    if (out_counts == NULL || !s_adc_ready) {
        return false;
    }

    *out_counts = s_adc_counts;
    s_adc_ready = false;
    return true;
}

void hal_uart_init(uint32_t baud)
{
    (void)baud;
}

bool hal_uart_rx(uint8_t *out_byte)
{
    if (out_byte == NULL || !s_req_active || s_rx_pos >= s_rx_len) {
        return false;
    }

    *out_byte = s_rx_buf[s_rx_pos];
    s_rx_pos++;
    return true;
}

uint16_t hal_uart_tx(const uint8_t *buf, uint16_t len)
{
    int32_t tx_t_s = s_req_active ? s_active_req_t_s : s_mock_time_s;

    if (s_resp_file != NULL) {
        if (len == 0U || buf == NULL) {
            fprintf(s_resp_file, "%ld,-\n", (long)tx_t_s);
        } else {
            uint16_t i;
            fprintf(s_resp_file, "%ld,", (long)tx_t_s);
            for (i = 0U; i < len; i++) {
                fprintf(s_resp_file, (i == 0U) ? "%02X" : " %02X", (unsigned)buf[i]);
            }
            fprintf(s_resp_file, "\n");
        }
    }

    if (s_req_active) {
        s_req_active = false;
        s_rx_len = 0U;
        s_rx_pos = 0U;
        peek_next_req();
    }

    if (buf == NULL && len > 0U) {
        return 0U;
    }
    return len;
}

uint32_t hal_time_sec(void)
{
    return (uint32_t)s_mock_time_s;
}

uint32_t hal_time_us(void)
{
    return (uint32_t)s_mock_time_s * 1000000U;
}

void hal_gpio_init(void)
{
    memset(s_gpio_pins, 0, sizeof(s_gpio_pins));
}

void hal_gpio_write(uint8_t pin_id, hal_gpio_state_t state)
{
    if (pin_id < MOCK_GPIO_MAX_PINS) {
        s_gpio_pins[pin_id] = state;
    }
}

void hal_gpio_toggle(uint8_t pin_id)
{
    if (pin_id < MOCK_GPIO_MAX_PINS) {
        s_gpio_pins[pin_id] = (s_gpio_pins[pin_id] == HAL_GPIO_LOW)
                                  ? HAL_GPIO_HIGH
                                  : HAL_GPIO_LOW;
    }
}
