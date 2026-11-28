/* hal_time.h */
#ifndef HAL_TIME_H
#define HAL_TIME_H

#include <stdint.h>

/* Monotonic timestamp in whole seconds (t_s) and microseconds (t_us) */
uint32_t hal_time_sec(void);
uint32_t hal_time_us(void);

#endif /* HAL_TIME_H */