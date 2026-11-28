/**
 * @file    battery.c
 */
#include "battery.h"
#include "node4_config.h"

/* Duong cong xa Li-ion (dien ap 1 cell khi khong tai -> %). Khi motor chay ap se sut,
 * nen % chi mang tinh uoc luong. */
typedef struct { float v_cell; uint8_t pct; } batt_point_t;

static const batt_point_t k_curve[] = {
    { 3.30f,   0U },
    { 3.50f,   5U },
    { 3.60f,  10U },
    { 3.70f,  20U },
    { 3.75f,  30U },
    { 3.80f,  40U },
    { 3.85f,  50U },
    { 3.90f,  60U },
    { 3.95f,  70U },
    { 4.00f,  80U },
    { 4.10f,  90U },
    { 4.20f, 100U },
};
#define K_CURVE_N   (sizeof(k_curve) / sizeof(k_curve[0]))

void battery_init(battery_t *b)
{
    b->v_filt    = 0.0f;
    b->has_value = false;
    b->percent   = 0U;
    b->low       = false;
}

float battery_adc_to_volts(uint16_t adc_raw)
{
    float v_adc = ((float)adc_raw * CFG_BATT_VREF_V) / 4095.0f;
    float ratio = (CFG_BATT_R_TOP_OHM + CFG_BATT_R_BOT_OHM) / CFG_BATT_R_BOT_OHM;
    return v_adc * ratio * CFG_BATT_CAL_GAIN;
}

uint8_t battery_percent_from_voltage(float v_pack, uint8_t cells)
{
    if (cells == 0U) { return 0U; }
    float v = v_pack / (float)cells;

    if (v <= k_curve[0].v_cell)             { return 0U; }
    if (v >= k_curve[K_CURVE_N - 1U].v_cell) { return 100U; }

    for (uint32_t i = 1U; i < K_CURVE_N; i++)
    {
        if (v < k_curve[i].v_cell)
        {
            const batt_point_t *a = &k_curve[i - 1U];
            const batt_point_t *c = &k_curve[i];
            float t   = (v - a->v_cell) / (c->v_cell - a->v_cell);
            float pct = (float)a->pct + (t * (float)(c->pct - a->pct));
            return (uint8_t)(pct + 0.5f);
        }
    }
    return 100U;
}

uint8_t battery_voltage_x10(float v_pack)
{
    float x = (v_pack * 10.0f) + 0.5f;
    if (x <= 0.0f)   { return 0U; }
    if (x >= 255.0f) { return 255U; }
    return (uint8_t)x;
}

void battery_update(battery_t *b, float v_pack)
{
    if (!b->has_value)
    {
        b->v_filt    = v_pack;
        b->has_value = true;
    }
    else
    {
        b->v_filt += CFG_BATT_EMA_ALPHA * (v_pack - b->v_filt);
    }

    b->percent = battery_percent_from_voltage(b->v_filt, (uint8_t)CFG_BATT_CELLS);

    /* Tre (hysteresis) 0.2 V de co pin yeu khong nhay lien tuc */
    if (b->low)
    {
        if (b->v_filt > (CFG_BATT_LOW_V + 0.2f)) { b->low = false; }
    }
    else
    {
        if (b->v_filt < CFG_BATT_LOW_V) { b->low = true; }
    }
}
