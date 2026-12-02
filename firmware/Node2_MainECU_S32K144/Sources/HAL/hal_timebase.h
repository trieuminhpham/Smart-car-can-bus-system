#ifndef HAL_TIMEBASE_H
#define HAL_TIMEBASE_H
#include <stdint.h>
void hal_timebase_init(void);
uint32_t hal_timebase_now_ms(void);
void hal_timebase_delay_ms(uint32_t ms);
#endif
