/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "spi.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "L9963E.h"
#include "stm32_if.h"
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define NUCLEO_BALANCE_TEST_ENABLE 1 //test value change to 1 when hardware ready
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
L9963E_HandleTypeDef hl9963e;

volatile L9963E_StatusTypeDef debug_init_status;
volatile L9963E_StatusTypeDef debug_address_status;
volatile L9963E_StatusTypeDef debug_config_status;
volatile L9963E_StatusTypeDef debug_read_status;
volatile L9963E_StatusTypeDef debug_conversion_status;

volatile uint8_t debug_bne;
volatile uint8_t debug_chip_id;
volatile uint8_t debug_conversion_done;
volatile uint8_t debug_data_ready;

volatile uint16_t debug_cells[14];
volatile uint16_t debug_vbat_monitor;
volatile uint32_t debug_vbat_sum;
volatile uint32_t debug_successful_reads = 0;

#if NUCLEO_BALANCE_TEST_ENABLE  //cellbalancing testing purpose
volatile uint8_t debug_balance_attempted = 0;
volatile uint8_t debug_balance_on = 0;
volatile uint8_t debug_balance_eof = 0;
uint32_t balance_hold_start;

volatile L9963E_StatusTypeDef debug_balance_status;
volatile L9963E_StatusTypeDef debug_balance_stop_status;
volatile L9963E_StatusTypeDef debug_balance_start_status;
volatile L9963E_StatusTypeDef debug_balance_read_status;
volatile uint8_t debug_balance_read_attempted;
volatile L9963E_StatusTypeDef debug_balance_post_stop_read_status;
volatile uint8_t debug_balance_on_after_stop;
#endif

#define NTC_COUNT 5

volatile uint16_t debug_ntc_raw[NTC_COUNT] = {0};
volatile uint32_t debug_ntc_uV[5];
volatile uint8_t debug_ntc_ready[NTC_COUNT] = {0};

/* Internal die temperature debug variables */
volatile L9963E_StatusTypeDef debug_die_temperature_status;
volatile int8_t debug_die_temperature_raw;
volatile float debug_die_temperature_C;
volatile uint8_t debug_die_temperature_overtemperature;
volatile uint8_t debug_die_temperature_data_ready;

volatile L9963E_StatusTypeDef debug_ntc_status;
volatile uint8_t debug_ntc_data_ready = 0;

static const L9963E_GpiosTypeDef ntc_gpio_ids[NTC_COUNT] = {
    L9963E_GPIO3,
    L9963E_GPIO4,
    L9963E_GPIO5,
    L9963E_GPIO6,
    L9963E_GPIO9
};

static const L9963E_CellsTypeDef cell_ids[14] = {
    L9963E_CELL1,
    L9963E_CELL2,
    L9963E_CELL3,
    L9963E_CELL4,
    L9963E_CELL5,
    L9963E_CELL6,
    L9963E_CELL7,
    L9963E_CELL8,
    L9963E_CELL9,
    L9963E_CELL10,
    L9963E_CELL11,
    L9963E_CELL12,
    L9963E_CELL13,
    L9963E_CELL14
};

static const L9963E_SlaveConfigTypeDef nucleo_slave_config = {
    .gpio7_wup_en = 0,

    .gpio3_config = 0,
    .gpio4_config = 0,
    .gpio5_config = 0,
    .gpio6_config = 0,
    .gpio7_config = 0,
    .gpio8_config = 0,
    .gpio9_config = 0,

    .vcell_uv_threshold = 0x50,
    .vcell_ov_threshold = 0xFF,

    .vbatt_sum_uv_threshold = 0x00,
    .vbatt_sum_ov_threshold = 0xFF,

    .enable_vref = 1,
    .comm_timeout = _256MS,

    .enabled_cells = 0x3FFF
};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* static L9963E_StatusTypeDef Nucleo_ConfigureSlave(void)
{
    L9963E_StatusTypeDef e;
    L9963E_RegisterUnionTypeDef reg;

    // Same GPIO configuration as BMS LV
reg.generic = L9963E_GPIO9_3_CONF_DEFAULT;

reg.GPIO9_3_CONF.GPIO3_CONFIG = 0b00;
reg.GPIO9_3_CONF.GPIO4_CONFIG = 0b00;
reg.GPIO9_3_CONF.GPIO5_CONFIG = 0b00;
reg.GPIO9_3_CONF.GPIO6_CONFIG = 0b00;
reg.GPIO9_3_CONF.GPIO9_CONFIG = 0b00;

reg.GPIO9_3_CONF.GPIO7_CONFIG = 0b00;
reg.GPIO9_3_CONF.GPIO8_CONFIG = 0b00;

    e = L9963E_DRV_reg_write(
        &hl9963e.drv_handle, 0,
        L9963E_GPIO9_3_CONF_ADDR, &reg, 10);
    if (e != L9963E_OK) return e;

    // Same cell thresholds as BMS LV
    reg.generic = L9963E_VCELL_THRESH_UV_OV_DEFAULT;
    reg.VCELL_THRESH_UV_OV.threshVcellOV = 0xff;
    reg.VCELL_THRESH_UV_OV.threshVcellUV = 0x50;

    e = L9963E_DRV_reg_write(
        &hl9963e.drv_handle, 0,
        L9963E_VCELL_THRESH_UV_OV_ADDR, &reg, 10);
    if (e != L9963E_OK) return e;

    // Same battery voltage threshold
    reg.generic = L9963E_VBATT_SUM_TH_DEFAULT;
    reg.VBATT_SUM_TH.VBATT_SUM_OV_TH = 0xff;

    e = L9963E_DRV_reg_write(
        &hl9963e.drv_handle, 0,
        L9963E_VBATT_SUM_TH_ADDR, &reg, 10);
    if (e != L9963E_OK) return e;

    // Read back GPIO configuration from slave
reg.generic = 0;

e = L9963E_DRV_reg_read(
    &hl9963e.drv_handle,
    1,
    L9963E_GPIO9_3_CONF_ADDR,
    &reg,
    10
);

if (e != L9963E_OK) return e;

if (reg.GPIO9_3_CONF.GPIO3_CONFIG != 0 ||
    reg.GPIO9_3_CONF.GPIO4_CONFIG != 0 ||
    reg.GPIO9_3_CONF.GPIO5_CONFIG != 0 ||
    reg.GPIO9_3_CONF.GPIO6_CONFIG != 0 ||
    reg.GPIO9_3_CONF.GPIO9_CONFIG != 0) {
    return L9963E_ERROR;
}

    // Enable reference voltage
    e = L9963E_enable_vref(&hl9963e, 0, 0);
    if (e != L9963E_OK) return e;

    // 256 ms communication timeout
    e = L9963E_setCommTimeout(
        &hl9963e, _256MS, 0, 0);
    if (e != L9963E_OK) return e;

    // Enable all 14 cell channels
uint16_t enabled_cells = 0x3FFF;

return L9963E_set_enabled_cells(
    &hl9963e, 1, enabled_cells);
} */


static L9963E_StatusTypeDef Nucleo_ReadNTCs(void)
{
    L9963E_StatusTypeDef e;

    L9963E_NTCDataTypeDef ntc_data = {0};
    L9963E_DieTemperatureTypeDef die_temperature = {0};

    debug_ntc_data_ready = 0;

    for (uint8_t i = 0; i < NTC_COUNT; i++) {
        debug_ntc_raw[i] = 0;
        debug_ntc_uV[i] = 0;
        debug_ntc_ready[i] = 0;
    }

    /* Read external NTC channels through the library */
    e = L9963E_read_ntc_channels(
        &hl9963e,
        1,
        ntc_gpio_ids,
        NTC_COUNT,
        100,
        &ntc_data
    );

    debug_ntc_status = e;

    if (e == L9963E_OK) {

        for (uint8_t i = 0; i < NTC_COUNT; i++) {

            debug_ntc_raw[i] = ntc_data.raw[i];
            debug_ntc_uV[i] = ntc_data.voltage_uV[i];
            debug_ntc_ready[i] = ntc_data.ready[i];
        }

        debug_ntc_data_ready = ntc_data.data_ready;
    }

    /* Read internal die temperature */
    debug_die_temperature_data_ready = 0;

    debug_die_temperature_status =
        L9963E_read_die_temperature(
            &hl9963e,
            1,
            &die_temperature
        );

    if (debug_die_temperature_status == L9963E_OK) {

        debug_die_temperature_raw =
            die_temperature.raw_code;

        debug_die_temperature_C =
            die_temperature.temperature_C;

        debug_die_temperature_overtemperature =
            die_temperature.overtemperature;

        debug_die_temperature_data_ready =
            die_temperature.data_ready;
    }
    return e;
}

static void Nucleo_ReadCells(void)
{
    L9963E_StatusTypeDef e;
    uint32_t start;
    uint8_t done = 0;

    L9963E_CellVoltageDataTypeDef cell_data = {0};

    debug_conversion_done = 0;
    debug_data_ready = 0;

    // 1. Start ADC conversion
    debug_conversion_status =
        L9963E_start_conversion(
            &hl9963e, 1, 0b000, L9963E_GPIO_CONV);

    if (debug_conversion_status != L9963E_OK) {
        debug_read_status = debug_conversion_status;
        return;
    }

    // 2. Poll ADC with a bounded timeout
    start = HAL_GetTick();

    do {
        e = L9963E_poll_conversion(
            &hl9963e, 1, &done);

        if (e != L9963E_OK) {
            debug_read_status = e;
            return;
        }

        if ((HAL_GetTick() - start) >= 100) {
            debug_read_status = L9963E_TIMEOUT;
            return;
        }

        HAL_Delay(1);

    } while (!done);

    debug_conversion_done = 1;

    // 3. Read NTC channels after GPIO conversion is complete
    debug_ntc_status = Nucleo_ReadNTCs();

    // 4. Read all 14 cell channels through the library
    e = L9963E_read_cells(
        &hl9963e,
        1,
        cell_ids,
        14,
        100,
        &cell_data
    );

    if (e != L9963E_OK) {
        debug_read_status = e;
        return;
    }

    // 5. Copy cell measurements to debug variables
    for (uint8_t i = 0; i < 14; i++) {
        if (cell_data.ready[i]) {
            debug_cells[i] = cell_data.raw[i];
        }
    }

    debug_data_ready = cell_data.data_ready;

    // 6. Read battery voltage
    uint16_t monitor = 0;
    uint32_t sum = 0;

    e = L9963E_read_batt_voltage(
        &hl9963e, 1, &monitor, &sum);

    if (e != L9963E_OK) {
        debug_read_status = e;
        return;
    }

    debug_vbat_monitor = monitor;
    debug_vbat_sum = sum;

    // 7. Update read status
    debug_read_status = L9963E_OK;
    debug_successful_reads++;
}


static L9963E_StatusTypeDef Nucleo_TestBalanceAllCells(void)
{
    L9963E_StatusTypeDef e;
    L9963E_StatusTypeDef result = L9963E_OK;

    uint8_t bal_on = 0;
    uint8_t eof_bal = 0;

    debug_balance_on = 0;
    debug_balance_eof = 0;
    debug_balance_on_after_stop = 0;
    debug_balance_start_status = L9963E_ERROR;
    debug_balance_read_status = L9963E_ERROR;
    debug_balance_read_attempted = 0;

    // 1. Configure manual balancing for all 14 cells
    e = L9963E_configure_manual_balancing(
        &hl9963e, 1, 0x3FFF);

    if (e != L9963E_OK) {
        result = e;
        goto balance_stop;
    }

    // 2. Start balancing
    e = L9963E_start_balancing(&hl9963e, 1);

    debug_balance_start_status = e;

    if (e != L9963E_OK) {
        result = e;
        goto balance_stop;
    }

    // 3. Read initial balancing status
    HAL_Delay(10);

    debug_balance_read_attempted = 1;

    e = L9963E_get_balancing_status(
        &hl9963e, 1, &bal_on, &eof_bal);

    debug_balance_read_status = e;

    if (e != L9963E_OK) {
        result = e;
        goto balance_stop;
    }

    debug_balance_on = bal_on;
    debug_balance_eof = eof_bal;

    // 4. Keep balancing active for 60 seconds
    balance_hold_start = HAL_GetTick();

    while ((HAL_GetTick() - balance_hold_start) < 60000U)
    {
        e = L9963E_get_balancing_status(
            &hl9963e, 1, &bal_on, &eof_bal);

        debug_balance_read_status = e;

        if (e != L9963E_OK) {
            result = e;
            goto balance_stop;
        }

        debug_balance_on = bal_on;
        debug_balance_eof = eof_bal;

        if (!bal_on || eof_bal) {
            result = L9963E_ERROR;
            goto balance_stop;
        }

        HAL_Delay(100);
    }

balance_stop:

    // 5. Explicitly stop balancing
    debug_balance_stop_status =
        L9963E_stop_balancing(&hl9963e, 1);

    if (result == L9963E_OK) {
        result = debug_balance_stop_status;
    }

    // 6. Verify balancing has stopped
    HAL_Delay(5);

    bal_on = 0;
    eof_bal = 0;

    debug_balance_post_stop_read_status =
        L9963E_get_balancing_status(
            &hl9963e, 1, &bal_on, &eof_bal);

    if (debug_balance_post_stop_read_status == L9963E_OK) {
        debug_balance_on_after_stop = bal_on;
    }

    return result;
}


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_SPI1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

L9963E_IfTypeDef interface = {
    .L9963E_IF_GPIO_ReadPin = NUCLEO_GPIO_ReadPin,
    .L9963E_IF_GPIO_WritePin = NUCLEO_GPIO_WritePin,
    .L9963E_IF_SPI_Receive = NUCLEO_SPI_Receive,
    .L9963E_IF_SPI_Transmit = NUCLEO_SPI_Transmit,
    .L9963E_IF_GetTickMs = GetTickMs,
    .L9963E_IF_DelayMs = DelayMs
};

HAL_Delay(50);


/* Same initialization API as BMS LV */
debug_init_status = L9963E_init(
    &hl9963e, interface, 1);

HAL_Delay(3);

/* Single slave, same LV addressing parameters */
if (debug_init_status == L9963E_OK) {
    debug_address_status =
        L9963E_addressing_procedure(
            &hl9963e, 0b00, 0, 0, 1);
} else {
    debug_address_status = debug_init_status;
}

/* Only configure if addressing succeeds */
if (debug_address_status == L9963E_OK) {
    debug_config_status = L9963E_configure_slave(&hl9963e,hl9963e.slave_n,&nucleo_slave_config);
} else {
    debug_config_status = debug_address_status;
}

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    debug_bne = NUCLEO_GPIO_ReadPin(L9963E_IF_BNE);

    if (debug_address_status != L9963E_OK) {

        // Retry initialization if slave was not found
        debug_address_status =
            L9963E_addressing_procedure(
                &hl9963e, 0b00, 0, 0, 1);

        if (debug_address_status == L9963E_OK) {
            debug_config_status = L9963E_configure_slave(&hl9963e,hl9963e.slave_n,&nucleo_slave_config);
        }

        HAL_Delay(1000);

    } else if (debug_config_status == L9963E_OK) {

        Nucleo_ReadCells();

        #if NUCLEO_BALANCE_TEST_ENABLE //testing purposes cell balanceing
    if (!debug_balance_attempted &&
        debug_read_status == L9963E_OK) {

        debug_balance_attempted = 1;
        debug_balance_status = Nucleo_TestBalanceAllCells();
    }
#endif

if (debug_read_status != L9963E_OK) {
    debug_address_status = L9963E_ERROR;
}

HAL_Delay(100);

    } else {
        HAL_Delay(1000);
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
