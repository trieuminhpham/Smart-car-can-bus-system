#ifndef SMARTCAR_ROUTE_H
#define SMARTCAR_ROUTE_H
#include "../Common/wire21.h"
typedef struct {
    uint8_t total, next, last[8], steps[99];
    bool ready, staging;
    uint32_t at;
} Route;
void route_expire(Route *r, uint32_t now);
Frame route_accept(Route routes[2], const Frame *f, bool armed, uint32_t now);
#endif
