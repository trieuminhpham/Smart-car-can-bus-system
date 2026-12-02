#include "hal_timebase.h"
#include "osif.h"
#include "interrupt_manager.h"
void hal_timebase_init(void) {
    INT_SYS_EnableIRQGlobal();
    OSIF_TimeDelay(1U);
}
uint32_t hal_timebase_now_ms(void) { return OSIF_GetMilliseconds(); }
void hal_timebase_delay_ms(uint32_t ms) { OSIF_TimeDelay(ms); }
