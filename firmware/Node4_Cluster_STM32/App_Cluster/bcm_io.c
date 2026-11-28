/**
 * @file    bcm_io.c
 */
#include "bcm_io.h"

static void pin_write(GPIO_TypeDef *port, uint16_t pin, bool on)
{
    HAL_GPIO_WritePin(port, pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void bcm_io_write(const bcm_outputs_t *out)
{
    pin_write(LED_TURN_L_GPIO_Port, LED_TURN_L_Pin, out->turn_left);
    pin_write(LED_TURN_R_GPIO_Port, LED_TURN_R_Pin, out->turn_right);
    pin_write(LED_BRAKE_GPIO_Port,  LED_BRAKE_Pin,  out->brake);
    pin_write(BUZZER_GPIO_Port,     BUZZER_Pin,     out->buzzer);
}

void bcm_io_status_led(bool on)
{
    /* LED PC13 tren Blue Pill noi len VCC -> muc 0 la sang */
    pin_write(LED_STATUS_GPIO_Port, LED_STATUS_Pin, !on);
}

uint16_t bcm_io_read_batt_adc(ADC_HandleTypeDef *hadc, uint8_t samples)
{
    uint32_t sum = 0U;
    uint8_t  ok  = 0U;

    if (samples == 0U) { samples = 1U; }

    for (uint8_t i = 0U; i < samples; i++)
    {
        if (HAL_ADC_Start(hadc) != HAL_OK) { continue; }
        if (HAL_ADC_PollForConversion(hadc, 2U) == HAL_OK)
        {
            sum += HAL_ADC_GetValue(hadc);
            ok++;
        }
        (void)HAL_ADC_Stop(hadc);
    }

    if (ok == 0U) { return 0xFFFFU; }
    return (uint16_t)(sum / ok);
}
