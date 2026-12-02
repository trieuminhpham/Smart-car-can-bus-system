#ifndef SMARTCAR_BOARD_H
#define SMARTCAR_BOARD_H
#include <stdbool.h>
bool board_init(void);
bool board_motor(int left,int right);
bool board_watchdog_start(void);
void board_watchdog_kick(void);
#endif
