/**
 * @file    dwt_time.c
 */
#include "dwt_time.h"
#include "main.h"

void dwt_time_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t dwt_cycles(void)
{
    return DWT->CYCCNT;
}

float dwt_cycles_to_s(uint32_t cycles)
{
    return (float)cycles / (float)SystemCoreClock;
}

void dwt_delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000U);
    while ((uint32_t)(DWT->CYCCNT - start) < ticks)
    {
    }
}
