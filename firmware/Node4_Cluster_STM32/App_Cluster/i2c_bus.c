/**
 * @file    i2c_bus.c
 */
#include "i2c_bus.h"
#include "dwt_time.h"

static I2C_HandleTypeDef *s_hi2c;
static i2c_reinit_fn_t    s_reinit;
static uint32_t           s_errors;

static bool handle_status(HAL_StatusTypeDef st)
{
    if (st == HAL_OK) { return true; }

    s_errors++;
    /* NACK (AF) = thiet bi khong tra loi, bus van binh thuong -> khong can giai phong.
     * Timeout / BUSY / loi bus / mat trong tai -> bus co the dang bi treo. */
    uint32_t err = HAL_I2C_GetError(s_hi2c);
    bool hung = (st == HAL_TIMEOUT) || (st == HAL_BUSY) ||
                ((err & (HAL_I2C_ERROR_BERR | HAL_I2C_ERROR_ARLO | HAL_I2C_ERROR_TIMEOUT)) != 0U);
    if (hung)
    {
        i2c_bus_recover();
    }
    return false;
}

void i2c_bus_init(I2C_HandleTypeDef *hi2c, i2c_reinit_fn_t reinit)
{
    s_hi2c   = hi2c;
    s_reinit = reinit;
    s_errors = 0U;

    /* Sau reset nong (nap code) slave co the dang giu SDA, hoac co BUSY bi ket */
    if ((__HAL_I2C_GET_FLAG(s_hi2c, I2C_FLAG_BUSY) != RESET) ||
        (HAL_GPIO_ReadPin(I2C2_SDA_GPIO_Port, I2C2_SDA_Pin) == GPIO_PIN_RESET))
    {
        i2c_bus_recover();
    }
}

bool i2c_bus_write(uint8_t addr7, const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
    /* HAL F1 nhan con tro khong const nhung khong ghi vao du lieu */
    return handle_status(HAL_I2C_Master_Transmit(s_hi2c, (uint16_t)(addr7 << 1),
                                                 (uint8_t *)(uintptr_t)data, len, timeout_ms));
}

bool i2c_bus_mem_read(uint8_t addr7, uint8_t reg, uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
    return handle_status(HAL_I2C_Mem_Read(s_hi2c, (uint16_t)(addr7 << 1), reg,
                                          I2C_MEMADD_SIZE_8BIT, data, len, timeout_ms));
}

bool i2c_bus_mem_write(uint8_t addr7, uint8_t reg, uint8_t value, uint32_t timeout_ms)
{
    return handle_status(HAL_I2C_Mem_Write(s_hi2c, (uint16_t)(addr7 << 1), reg,
                                           I2C_MEMADD_SIZE_8BIT, &value, 1U, timeout_ms));
}

bool i2c_bus_probe(uint8_t addr7)
{
    return HAL_I2C_IsDeviceReady(s_hi2c, (uint16_t)(addr7 << 1), 2U, 5U) == HAL_OK;
}

uint32_t i2c_bus_error_count(void)
{
    return s_errors;
}

void i2c_bus_recover(void)
{
    if (s_hi2c == NULL) { return; }

    (void)HAL_I2C_DeInit(s_hi2c);

    /* 1. Chuyen SCL/SDA thanh GPIO open-drain de tu tao xung */
    GPIO_InitTypeDef gpio = {0};
    HAL_GPIO_WritePin(I2C2_SCL_GPIO_Port, I2C2_SCL_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(I2C2_SDA_GPIO_Port, I2C2_SDA_Pin, GPIO_PIN_SET);
    gpio.Pin   = I2C2_SCL_Pin | I2C2_SDA_Pin;
    gpio.Mode  = GPIO_MODE_OUTPUT_OD;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(I2C2_SCL_GPIO_Port, &gpio);   /* PB10 va PB11 cung cong GPIOB */
    dwt_delay_us(10U);

    /* 2. Toi da 9 xung SCL cho slave nha SDA */
    for (uint8_t i = 0U; i < 9U; i++)
    {
        if (HAL_GPIO_ReadPin(I2C2_SDA_GPIO_Port, I2C2_SDA_Pin) == GPIO_PIN_SET) { break; }
        HAL_GPIO_WritePin(I2C2_SCL_GPIO_Port, I2C2_SCL_Pin, GPIO_PIN_RESET);
        dwt_delay_us(5U);
        HAL_GPIO_WritePin(I2C2_SCL_GPIO_Port, I2C2_SCL_Pin, GPIO_PIN_SET);
        dwt_delay_us(5U);
    }

    /* 3. Tao dieu kien STOP: SDA 0 -> 1 trong khi SCL = 1 */
    HAL_GPIO_WritePin(I2C2_SDA_GPIO_Port, I2C2_SDA_Pin, GPIO_PIN_RESET);
    dwt_delay_us(5U);
    HAL_GPIO_WritePin(I2C2_SCL_GPIO_Port, I2C2_SCL_Pin, GPIO_PIN_SET);
    dwt_delay_us(5U);
    HAL_GPIO_WritePin(I2C2_SDA_GPIO_Port, I2C2_SDA_Pin, GPIO_PIN_SET);
    dwt_delay_us(5U);

    /* 4. Reset mem khoi I2C (xoa co BUSY bi ket - errata STM32F1) */
    __HAL_RCC_I2C2_CLK_ENABLE();
    s_hi2c->Instance->CR1 |= I2C_CR1_SWRST;
    s_hi2c->Instance->CR1 &= ~I2C_CR1_SWRST;

    /* 5. Khoi tao lai (MX_I2C2_Init -> HAL_I2C_MspInit tra chan ve che do AF) */
    if (s_reinit != NULL)
    {
        s_reinit();
    }
}
