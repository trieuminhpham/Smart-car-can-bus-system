/**
 * @file    crash_detect.c
 */
#include "crash_detect.h"

void crash_detect_init(crash_detect_t *c, float threshold_g, uint8_t confirm_needed)
{
    c->threshold_g    = threshold_g;
    c->confirm_needed = (confirm_needed == 0U) ? 1U : confirm_needed;
    c->count          = 0U;
    c->latched        = false;
    c->peak_g         = 0.0f;
}

bool crash_detect_update(crash_detect_t *c, float a_fwd_g)
{
    if (c->latched)
    {
        /* Van tiep tuc ghi nhan dinh gia toc trong luc dang va cham */
        if (-a_fwd_g > c->peak_g) { c->peak_g = -a_fwd_g; }
        return false;
    }

    if (a_fwd_g < c->threshold_g)
    {
        if (-a_fwd_g > c->peak_g) { c->peak_g = -a_fwd_g; }
        c->count++;
        if (c->count >= c->confirm_needed)
        {
            c->latched = true;
            return true;
        }
    }
    else
    {
        c->count  = 0U;
        c->peak_g = 0.0f;
    }
    return false;
}

void crash_detect_clear(crash_detect_t *c)
{
    c->count   = 0U;
    c->latched = false;
    c->peak_g  = 0.0f;
}

uint8_t crash_detect_peak_0p1g(const crash_detect_t *c)
{
    float v = (c->peak_g * 10.0f) + 0.5f;
    if (v <= 0.0f)   { return 0U; }
    if (v >= 255.0f) { return 255U; }
    return (uint8_t)v;
}
