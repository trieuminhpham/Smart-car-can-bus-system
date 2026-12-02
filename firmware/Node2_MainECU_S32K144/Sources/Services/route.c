#include "route.h"
void route_expire(Route *r, uint32_t now) {
    if (r->staging && now-r->at>500) *r=(Route){0};
}
Frame route_accept(Route routes[2], const Frame *f, bool armed, uint32_t now) {
    const uint8_t *d=f->data;
    Frame a={0x141,4,{d[0],d[1],2,0}};
    if (d[0]<1 || d[0]>2) return a;
    Route *r=&routes[d[0]-1];
    if (armed) { a.data[2]=3; return a; }
    route_expire(r,now);
    if (!valid_wire(f)) { *r=(Route){0}; return a; }
    bool duplicate=(r->ready || r->staging) && memcmp(r->last,d,8)==0;
    if (!duplicate) {
        if (!d[2]) { *r=(Route){0}; r->total=d[1]; r->staging=true; }
        if (!r->staging || d[1]!=r->total || d[2]!=r->next) {
            *r=(Route){0}; return a;
        }
        unsigned count=r->total-r->next;
        if (count>5) count=5;
        memcpy(r->steps+r->next,d+3,count);
        memcpy(r->last,d,8);
        r->next+=count;
        r->ready=r->next==r->total;
        r->staging=!r->ready;
    }
    r->at=now; a.data[2]=r->ready?1:0; a.data[3]=r->next;
    return a;
}
