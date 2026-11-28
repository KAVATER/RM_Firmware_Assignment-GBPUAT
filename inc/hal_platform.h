/* hal_platform.h */
#ifndef HAL_PLATFORM_H
#define HAL_PLATFORM_H

#include <stdint.h>
#include <stdbool.h>

bool hal_platform_init(int argc, char **argv);
void hal_platform_step(void);
bool hal_platform_is_done(void);
void hal_platform_shutdown(void);
void hal_log_event(int32_t t_s, const char *event, const char *from_str,
                   const char *to_str, const char *value_str);

#endif /* HAL_PLATFORM_H */
