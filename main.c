/* main.c */
#include <stdint.h>
#include <stdbool.h>
#include "hal_gpio.h"
#include "hal_adc.h"
#include "hal_uart.h"
#include "hal_time.h"
#include "hal_platform.h"
#include "app_rm_core.h"

static app_ctx_t g_app;

/* Hook called by MCU 1 Hz timer IRQ handler (or mock CSV replay step) */
void mcu_tim_1hz_irq_handler(void)
{
    uint16_t counts = 0U;
    int32_t now_s = (int32_t)hal_time_sec();

    if (hal_adc_read(&counts)) {
        (void)app_on_1hz_tick_isr(&g_app, now_s, counts);
    }
}

int main(int argc, char **argv)
{
    if (!hal_platform_init(argc, argv)) {
        return 1;
    }

    hal_gpio_init();
    hal_adc_init();
    hal_uart_init(19200U);
    app_init(&g_app);

    while (!hal_platform_is_done()) {
        hal_platform_step();

        while (app_step_one_sample(&g_app)) {
            /* Drain queued ADC samples */
        }

        app_poll_modbus(&g_app, (int32_t)hal_time_sec());
    }

    hal_platform_shutdown();
    return 0;
}
//sadjfalsdjf