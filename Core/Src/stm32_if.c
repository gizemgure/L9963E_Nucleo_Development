
#include "stm32_if.h"
#include "main.h"
#include "spi.h"

// NUCLEO-F446RE GPIO mapping
// CS      PB6
// TXEN    PA8
// BNE     PB10
// DIS     PB5
// ISOFREQ PA10

L9963E_IF_PinState NUCLEO_GPIO_ReadPin(L9963E_IF_PINS pin)
{
    GPIO_TypeDef *port;
    uint16_t gpio_pin;

    switch (pin)
    {
        case L9963E_IF_CS:
            port = GPIOB;
            gpio_pin = GPIO_PIN_6;
            break;

        case L9963E_IF_TXEN:
            port = GPIOA;
            gpio_pin = GPIO_PIN_8;
            break;

        case L9963E_IF_BNE:
            port = GPIOB;
            gpio_pin = GPIO_PIN_10;
            break;

        case L9963E_IF_DIS:
            port = GPIOB;
            gpio_pin = GPIO_PIN_5;
            break;

        case L9963E_IF_ISOFREQ:
            port = GPIOA;
            gpio_pin = GPIO_PIN_10;
            break;

        default:
            return L9963E_IF_GPIO_PIN_RESET;
    }

    return (HAL_GPIO_ReadPin(port, gpio_pin) == GPIO_PIN_SET)
        ? L9963E_IF_GPIO_PIN_SET
        : L9963E_IF_GPIO_PIN_RESET;
}

L9963E_StatusTypeDef NUCLEO_GPIO_WritePin(
    L9963E_IF_PINS pin,
    L9963E_IF_PinState state)
{
    GPIO_TypeDef *port;
    uint16_t gpio_pin;

    switch (pin)
    {
        case L9963E_IF_CS:
            port = GPIOB;
            gpio_pin = GPIO_PIN_6;
            break;

        case L9963E_IF_TXEN:
            port = GPIOA;
            gpio_pin = GPIO_PIN_8;
            break;

        case L9963E_IF_DIS:
            port = GPIOB;
            gpio_pin = GPIO_PIN_5;
            break;

        case L9963E_IF_ISOFREQ:
            port = GPIOA;
            gpio_pin = GPIO_PIN_10;
            break;

        default:
            return L9963E_ERROR;
    }

    HAL_GPIO_WritePin(
        port,
        gpio_pin,
        state == L9963E_IF_GPIO_PIN_SET
            ? GPIO_PIN_SET
            : GPIO_PIN_RESET
    );

    return L9963E_OK;
}

static L9963E_StatusTypeDef SPI_Status(HAL_StatusTypeDef status)
{
    if (status == HAL_OK)
        return L9963E_OK;

    if (status == HAL_TIMEOUT)
        return L9963E_TIMEOUT;

    return L9963E_ERROR;
}

L9963E_StatusTypeDef NUCLEO_SPI_Transmit(
    uint8_t *data,
    uint8_t size,
    uint8_t timeout_ms)
{
    return SPI_Status(
        HAL_SPI_Transmit(&hspi1, data, size, timeout_ms)
    );
}

L9963E_StatusTypeDef NUCLEO_SPI_Receive(
    uint8_t *data,
    uint8_t size,
    uint8_t timeout_ms)
{
    return SPI_Status(
        HAL_SPI_Receive(&hspi1, data, size, timeout_ms)
    );
}

uint32_t GetTickMs(void)
{
    return HAL_GetTick();
}

void DelayMs(uint32_t delay)
{
    HAL_Delay(delay);
}
