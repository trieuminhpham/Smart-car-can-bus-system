#ifndef SMARTCAR_WIRE21_H
#define SMARTCAR_WIRE21_H
#include "can_messages.h"
#include <stdbool.h>
#include <string.h>

typedef struct { uint32_t at; bool seen; } SampleTime;
static inline bool fresh(SampleTime sample, uint32_t now, uint32_t limit) {
    return sample.seen && now - sample.at <= limit;
}
static inline void stamp(SampleTime *s, uint32_t now) { s->at = now; s->seen = true; }

typedef struct { uint16_t id; uint8_t len, data[8]; } Frame;
typedef struct { bool near; uint8_t clears; } Near;
static inline void update_near(Near *s, uint8_t cm) {
    if (cm < 15 || cm == 255) { s->near = true; s->clears = 0; }
    else if (cm <= 30) s->clears = 0;
    else if (s->clears < 3 && ++s->clears == 3) s->near = false;
}
static inline uint8_t wire_dlc(uint16_t id) {
    switch (id) {
    case 0x020: case 0x030: case 0x050: case 0x120: case 0x130: case 0x300: case 0x310: return 2;
    case 0x100: case 0x250: return 3;
    case 0x140: case 0x150: return 8;
    case 0x151: return 7;
    case 0x141: case 0x200: return 4;
    case 0x210: return 5;
    case 0x700: case 0x701: case 0x702: case 0x703: return 1;
    default: return 0;
    }
}
static inline bool valid_wire(const Frame *f) {
    const uint8_t *d = f->data;
    if (!f->len || f->len != wire_dlc(f->id)) return false;
    switch (f->id) {
    case 0x020: return d[0] == 0 || d[0] == 0xaa;
    case 0x030: return d[0] <= 1;
    case 0x050: return d[0] <= 1 && (d[0] || (d[1] >= 15 && d[1] != 255));
    case 0x100: return d[0]<=100 && can_get_i8(d[1])>=-100 && can_get_i8(d[1])<=100 && d[2]<=2;
    case 0x120: return d[0]<=2 && d[1]<=2 && (d[0]!=2 || d[1]>=1);
    case 0x130: return d[1]<=1;
    case 0x140:
        if (d[0]<1 || d[0]>2 || !d[1] || d[1]>99 || d[2]>=d[1] || d[2]%5) return false;
        for (int i=0; i<5; ++i)
            if ((i+d[2]<d[1]) ? d[3+i]>2 : d[3+i]!=255) return false;
        return true;
    case 0x141:
        if (d[0]<1 || d[0]>2 || !d[1] || d[1]>99) return false;
        if (d[2]==0) return d[3]>0 && d[3]<d[1] && d[3]%5==0;
        return d[2]==1 ? d[3]==d[1] : (d[2]<=3 && d[3]==0);
    case 0x150: {
        /* B0 seq, B1-2 mm (0 = hủy, 10..5000), B3 chiều 1 tiến/2 lùi/3 quay trái/4 quay phải,
         * B4 PWM max, B5 PWM min, B6 bù trớn mm */
        uint16_t mm = can_get_u16_le(d+1);
        if (!mm) return !d[3] && !d[4] && !d[5] && !d[6] && !d[7];
        return mm>=10 && mm<=5000 && d[3]>=1 && d[3]<=4 && d[4]>=1 && d[4]<=100 &&
               d[5]<=d[4] && d[6]<=100 && !d[7];
    }
    case 0x151: return d[1]<=4 && d[2]<=9;
    case 0x210: return d[0]<=2 && d[1]<=5 && d[2]<=11 && d[3]<16;
    case 0x300: case 0x310: {
        int a = can_get_i16_le(d);
        return a==-32768 || (f->id==0x300 ? (a>=-900 && a<=900) : (a>=-1800 && a<1800));
    }
    default: return true;
    }
}
#endif
