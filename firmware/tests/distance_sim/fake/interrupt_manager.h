#ifndef FAKE_INT_H
#define FAKE_INT_H
#include "S32K144.h"
typedef void (*isr_t)(void);
void INT_SYS_InstallHandler(IRQn_Type irq, isr_t h, isr_t *old);
void INT_SYS_EnableIRQ(IRQn_Type irq);
void INT_SYS_DisableIRQGlobal(void);
void INT_SYS_EnableIRQGlobal(void);
#endif
