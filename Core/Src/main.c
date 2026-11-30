/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    main.c
  * @brief   BMP280 temperature/pressure and active-low relay control
  ******************************************************************************
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"

/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <math.h>
/* USER CODE END Includes */

/* USER CODE BEGIN PD */
/* PA1: heating light; PA2: mist generator; PA3: exhaust fan; PA4: cooling fan. */
#define RELAY_PINS \
    (GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4)
#define MOTOR_RELAY_PINS (GPIO_PIN_0 | GPIO_PIN_1)
#define ADC_REFERENCE_MV 3300U /* Approximate VDDA; PA0 must not exceed VDDA. */
/* USER CODE END PD */

I2C_HandleTypeDef hi2c1;
UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

static char rx_command[32];
static uint8_t rx_length = 0;
static uint8_t rx_overflow = 0;

static uint16_t bmp_address = (0x76 << 1);

static uint16_t dig_T1, dig_P1;
static int16_t dig_T2, dig_T3;
static int16_t dig_P2, dig_P3, dig_P4, dig_P5;
static int16_t dig_P6, dig_P7, dig_P8, dig_P9;

static char uart_message[128];

/* USER CODE END PV */

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_I2C1_Init(void);

/* USER CODE BEGIN 0 */

/* Blue Pill owns heater regulation; networking is not part of the control loop. */
static uint8_t temperature_auto = 0; /* Manual on every Blue Pill boot. */
static uint8_t temperature_valid = 0;
static uint8_t heater_on = 0;
static uint8_t circulating_fan_on = 0;
static uint32_t fan_phase_started_at = 0;
static int32_t temperature_centi = 0;
static uint32_t temperature_updated_at = 0;
static uint8_t control_status_dirty = 1;
static uint8_t humidity_valid = 0;
static uint8_t mist_on = 0;
static uint16_t humidity_raw = 0;
static uint32_t humidity_updated_at = 0;

static void SetHeater(uint8_t on)
{
    if (heater_on != on) control_status_dirty = 1;
    heater_on = on;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

/* Relay 4 / PA4 is the cooling/circulating fan. Start with 30 s ON in auto. */
static void SetCirculatingFan(uint8_t on)
{
    if (circulating_fan_on != on) control_status_dirty = 1;
    circulating_fan_on = on;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void ServiceCirculatingFan(void)
{
    if (!temperature_auto) return;
    uint32_t elapsed = HAL_GetTick() - fan_phase_started_at;
    uint32_t phases = elapsed / 30000U;
    if (phases != 0)
    {
        fan_phase_started_at += phases * 30000U;
        if (phases & 1U) SetCirculatingFan(!circulating_fan_on);
    }
}

/* Requested estimate: raw / 4095 * 100. Calibration is still required. */
static void SetMist(uint8_t on)
{
    if (mist_on != on) control_status_dirty = 1;
    mist_on = on;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void ServiceHumidity(void)
{
    if (humidity_valid && HAL_GetTick() - humidity_updated_at >= 3000U)
    {
        humidity_valid = 0;
        control_status_dirty = 1;
    }
    if (!temperature_auto) return;
    /* Cross multiplication avoids integer truncation at the 58% threshold. */
    SetMist(humidity_valid && (uint32_t)humidity_raw * 100U < 58U * 4095U);
}

static void HumiditySample(uint16_t raw, uint8_t ok)
{
    humidity_valid = ok && raw <= 4095U;
    if (humidity_valid)
    {
        humidity_raw = raw;
        humidity_updated_at = HAL_GetTick();
    }
    control_status_dirty = 1;
    ServiceHumidity();
}

static void ServiceTemperature(void)
{
    ServiceCirculatingFan();
    ServiceHumidity();
    if (temperature_valid && HAL_GetTick() - temperature_updated_at >= 3000U)
    {
        temperature_valid = 0;
        control_status_dirty = 1;
    }
    if (!temperature_auto) return;
    if (!temperature_valid) SetHeater(0);
    else if (temperature_centi <= 3720) SetHeater(1);
    else if (temperature_centi >= 3780) SetHeater(0);
    /* Retain the current heater state between the thresholds. */
}

static void SetTemperatureMode(uint8_t autonomous)
{
    if (temperature_auto != autonomous)
    {
        SetHeater(0); /* No residual ON state when changing modes. */
        SetMist(0);
        temperature_auto = autonomous;
        fan_phase_started_at = HAL_GetTick();
        SetCirculatingFan(autonomous); /* ON on entry, OFF on return to manual. */
    }
    ServiceTemperature();
    control_status_dirty = 1;
}

static void TemperatureSample(double value, uint8_t ok)
{
    temperature_valid = ok && isfinite(value) && value >= -40.0 && value <= 85.0;
    if (temperature_valid)
    {
        temperature_centi = (int32_t)(value * 100.0 + (value >= 0 ? 0.5 : -0.5));
        temperature_updated_at = HAL_GetTick();
    }
    control_status_dirty = 1;
    ServiceTemperature();
}

/* Single-command motor jog, timed locally from actual relay activation. */
static uint8_t motor_requested = 0; /* 0=stop, 1=left, 2=right */
static uint8_t motor_active = 0;
static uint32_t motor_started_at = 0;
static uint32_t motor_stopped_at = 0;

static void MotorStop(void)
{
    HAL_GPIO_WritePin(GPIOB, MOTOR_RELAY_PINS, GPIO_PIN_SET);
    if (motor_active != 0)
        motor_stopped_at = HAL_GetTick();
    motor_active = 0;
}

static void MotorCommand(uint8_t direction)
{
    if (direction == 0)
    {
        motor_requested = 0;
        MotorStop();
        return;
    }
    /* Duplicate clicks must not extend an active/pending jog. */
    if (direction == motor_requested) return;
    MotorStop();
    motor_requested = direction;
}

static void ServiceMotor(void)
{
    uint32_t now = HAL_GetTick();
    if (motor_active && now - motor_started_at >= 1500U)
    {
        motor_requested = 0;
        MotorStop();
        return;
    }
    if (!motor_requested)
    {
        MotorStop();
        return;
    }
    /* Preserve the OFF interval before energizing the next direction. */
    if (!motor_active && now - motor_stopped_at >= 1000U)
    {
        HAL_GPIO_WritePin(GPIOB,
            motor_requested == 1 ? GPIO_PIN_0 : GPIO_PIN_1,
            GPIO_PIN_RESET);
        motor_active = motor_requested;
        motor_started_at = now;
    }
}

/*
 * Poll UART without interrupts.
 * Called repeatedly, including during sensor conversion waits.
 */
static void CheckRelayUART(void)
{
    ServiceMotor();
    ServiceTemperature();
    uint8_t byte;

    while (HAL_UART_Receive(&huart1, &byte, 1, 0) == HAL_OK)
    {
        if (byte == '\n')
        {
            rx_command[rx_length] = '\0';

            if (!rx_overflow)
            {
                uint16_t pin = 0;
                GPIO_PinState level = GPIO_PIN_SET;

                /*
                 * Active-low:
                 * ON  -> LOW
                 * OFF -> HIGH
                 */
                if (strcmp(rx_command, "MODE:AUTO") == 0)
                {
                    SetTemperatureMode(1);
                }
                else if (strcmp(rx_command, "MODE:MANUAL") == 0)
                {
                    SetTemperatureMode(0);
                }
                else if (strcmp(rx_command, "MOTOR:LEFT") == 0)
                {
                    MotorCommand(1);
                }
                else if (strcmp(rx_command, "MOTOR:RIGHT") == 0)
                {
                    MotorCommand(2);
                }
                else if (strcmp(rx_command, "MOTOR:STOP") == 0)
                {
                    MotorCommand(0);
                }
                else if (strcmp(rx_command, "RELAY:1:ON") == 0)
                {
                    pin = GPIO_PIN_1;
                    level = GPIO_PIN_RESET;
                }
                else if (strcmp(rx_command, "RELAY:1:OFF") == 0)
                {
                    pin = GPIO_PIN_1;
                }
                else if (strcmp(rx_command, "RELAY:2:ON") == 0)
                {
                    pin = GPIO_PIN_2;
                    level = GPIO_PIN_RESET;
                }
                else if (strcmp(rx_command, "RELAY:2:OFF") == 0)
                {
                    pin = GPIO_PIN_2;
                }
                else if (strcmp(rx_command, "RELAY:3:ON") == 0)
                {
                    pin = GPIO_PIN_3;
                    level = GPIO_PIN_RESET;
                }
                else if (strcmp(rx_command, "RELAY:3:OFF") == 0)
                {
                    pin = GPIO_PIN_3;
                }
                else if (strcmp(rx_command, "RELAY:4:ON") == 0)
                {
                    pin = GPIO_PIN_4;
                    level = GPIO_PIN_RESET;
                }
                else if (strcmp(rx_command, "RELAY:4:OFF") == 0)
                {
                    pin = GPIO_PIN_4;
                }

                if (pin != 0)
                {
                    if (pin == GPIO_PIN_1)
                    {
                        if (!temperature_auto) SetHeater(level == GPIO_PIN_RESET);
                    }
                    else if (pin == GPIO_PIN_2)
                    {
                        if (!temperature_auto) SetMist(level == GPIO_PIN_RESET);
                    }
                    else if (pin == GPIO_PIN_4)
                    {
                        if (!temperature_auto) SetCirculatingFan(level == GPIO_PIN_RESET);
                    }
                    else HAL_GPIO_WritePin(GPIOA, pin, level);
                    control_status_dirty = 1;
                }
            }

            rx_length = 0;
            rx_overflow = 0;
        }
        else if (byte != '\r' && !rx_overflow)
        {
            if (rx_length < sizeof(rx_command) - 1)
            {
                rx_command[rx_length++] = (char)byte;
            }
            else
            {
                rx_overflow = 1;
            }
        }
    }

    if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_ORE))
    {
        __HAL_UART_CLEAR_OREFLAG(&huart1);
        rx_length = 0;
        rx_overflow = 1;
    }
}

/* Wait while continuing to receive relay commands. */
static void WaitWithRelayUART(uint32_t milliseconds)
{
    uint32_t start = HAL_GetTick();

    while (HAL_GetTick() - start < milliseconds)
    {
        CheckRelayUART();
    }
}

/*
 * Transmit one byte at a time and poll RX between bytes.
 * This keeps relay reception active during sensor reporting.
 */
static void UART_Print(const char *text)
{
    while (*text != '\0')
    {
        CheckRelayUART();

        if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TXE))
        {
            huart1.Instance->DR = (uint8_t)*text++;
        }
    }
}

/* Confirm mode and actual commanded GPIO outputs to the dashboard. */
static void ReportControlStatus(void)
{
    static uint32_t last_report = 0;
    if (!control_status_dirty && HAL_GetTick() - last_report < 1000U) return;
    control_status_dirty = 0;
    last_report = HAL_GetTick();
    unsigned int relays = ((~GPIOA->ODR) >> 1U) & 0x0FU;
    char line[72];
    snprintf(line, sizeof(line), "CTRL:%s,HEAT:%u,VALID:%u,R:%u,HUM:%u\r\n",
             temperature_auto ? "AUTO" : "MANUAL",
             (unsigned int)heater_on, (unsigned int)temperature_valid, relays,
             (unsigned int)humidity_valid);
    UART_Print(line);
}

/* ADC1 channel 0, PA0. Register setup keeps ADC code in USER CODE sections.
 * Raw sampling with an uncalibrated ADC-percentage estimate for control.
 */
static int HumidityADC_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_0;
    gpio.Mode = GPIO_MODE_ANALOG;
    HAL_GPIO_Init(GPIOA, &gpio);
    MODIFY_REG(RCC->CFGR, RCC_CFGR_ADCPRE, RCC_CFGR_ADCPRE_DIV6);
    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_ADC1_FORCE_RESET();
    __HAL_RCC_ADC1_RELEASE_RESET();
    ADC1->CR1 = 0;
    ADC1->CR2 = ADC_CR2_EXTSEL | ADC_CR2_ADON;
    ADC1->SMPR2 = ADC_SMPR2_SMP0; /* 239.5 cycles for a resistive source. */
    ADC1->SQR1 = 0;
    ADC1->SQR2 = 0;
    ADC1->SQR3 = 0;
    WaitWithRelayUART(1);
    ADC1->CR2 |= ADC_CR2_RSTCAL;
    uint32_t start = HAL_GetTick();
    while (ADC1->CR2 & ADC_CR2_RSTCAL)
    {
        CheckRelayUART();
        if (HAL_GetTick() - start >= 10U) return 0;
    }
    ADC1->CR2 |= ADC_CR2_CAL;
    start = HAL_GetTick();
    while (ADC1->CR2 & ADC_CR2_CAL)
    {
        CheckRelayUART();
        if (HAL_GetTick() - start >= 10U) return 0;
    }
    return 1;
}

static void ReportHumidityADC(void)
{
    static uint8_t ready = 0;
    if (!ready) ready = (uint8_t)HumidityADC_Init();
    if (!ready)
    {
        HumiditySample(0, 0);
        UART_Print("ADC:ERR\r\n");
        return;
    }
    ADC1->SR = 0;
    ADC1->CR2 |= ADC_CR2_EXTTRIG | ADC_CR2_SWSTART;
    uint32_t start = HAL_GetTick();
    while (!(ADC1->SR & ADC_SR_EOC))
    {
        CheckRelayUART();
        if (HAL_GetTick() - start >= 10U)
        {
            ready = 0;
            HumiditySample(0, 0);
            UART_Print("ADC:ERR\r\n");
            return;
        }
    }
    uint32_t raw = ADC1->DR & 0xFFFU;
    HumiditySample((uint16_t)raw, 1);
    uint32_t mv = (raw * ADC_REFERENCE_MV + 2047U) / 4095U;
    char line[48];
    snprintf(line, sizeof(line), "ADC:%lu,MV:%lu\r\n",
             (unsigned long)raw, (unsigned long)mv);
    UART_Print(line);
}

static HAL_StatusTypeDef BMP_Read(uint8_t reg,
                                  uint8_t *data,
                                  uint16_t length)
{
    CheckRelayUART();

    HAL_StatusTypeDef result = HAL_I2C_Mem_Read(
        &hi2c1,
        bmp_address,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        length,
        100
    );

    CheckRelayUART();
    return result;
}

static HAL_StatusTypeDef BMP_Write(uint8_t reg, uint8_t value)
{
    CheckRelayUART();

    HAL_StatusTypeDef result = HAL_I2C_Mem_Write(
        &hi2c1,
        bmp_address,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        &value,
        1,
        100
    );

    CheckRelayUART();
    return result;
}

static uint16_t Read_U16(const uint8_t *data)
{
    return (uint16_t)(
        (uint16_t)data[0] |
        ((uint16_t)data[1] << 8)
    );
}

static int BMP_Init(void)
{
    uint8_t id;
    uint8_t calibration[24];
    uint8_t status;

    if (BMP_Read(0xD0, &id, 1) != HAL_OK)
        return 0;

    if (id != 0x58)
    {
        snprintf(
            uart_message,
            sizeof(uart_message),
            "Unexpected chip ID: 0x%02X\r\n",
            (unsigned int)id
        );

        UART_Print(uart_message);
        return 0;
    }

    if (BMP_Write(0xE0, 0xB6) != HAL_OK)
        return 0;

    WaitWithRelayUART(10);

    uint32_t start = HAL_GetTick();

    do
    {
        if (BMP_Read(0xF3, &status, 1) != HAL_OK)
            return 0;

        if (HAL_GetTick() - start > 100)
            return 0;

    } while (status & 0x01);

    if (BMP_Read(0x88, calibration, sizeof(calibration)) != HAL_OK)
        return 0;

    dig_T1 = Read_U16(&calibration[0]);
    dig_T2 = (int16_t)Read_U16(&calibration[2]);
    dig_T3 = (int16_t)Read_U16(&calibration[4]);

    dig_P1 = Read_U16(&calibration[6]);
    dig_P2 = (int16_t)Read_U16(&calibration[8]);
    dig_P3 = (int16_t)Read_U16(&calibration[10]);
    dig_P4 = (int16_t)Read_U16(&calibration[12]);
    dig_P5 = (int16_t)Read_U16(&calibration[14]);
    dig_P6 = (int16_t)Read_U16(&calibration[16]);
    dig_P7 = (int16_t)Read_U16(&calibration[18]);
    dig_P8 = (int16_t)Read_U16(&calibration[20]);
    dig_P9 = (int16_t)Read_U16(&calibration[22]);

    if (dig_P1 == 0)
        return 0;

    return BMP_Write(0xF5, 0x00) == HAL_OK;
}

static int BMP_GetReadings(double *temperature, double *pressure)
{
    uint8_t data[6];
    uint8_t status;

    /* Temperature x1, pressure x1, forced mode. */
    if (BMP_Write(0xF4, 0x25) != HAL_OK)
        return 0;

    WaitWithRelayUART(50);

    if (BMP_Read(0xF3, &status, 1) != HAL_OK ||
        (status & 0x08))
    {
        return 0;
    }

    if (BMP_Read(0xF7, data, sizeof(data)) != HAL_OK)
        return 0;

    int32_t raw_pressure =
        ((int32_t)data[0] << 12) |
        ((int32_t)data[1] << 4) |
        ((int32_t)data[2] >> 4);

    int32_t raw_temperature =
        ((int32_t)data[3] << 12) |
        ((int32_t)data[4] << 4) |
        ((int32_t)data[5] >> 4);

    if (raw_temperature == 0x80000 ||
        raw_pressure == 0x80000)
    {
        return 0;
    }

    double var1 =
        ((double)raw_temperature / 16384.0 -
         (double)dig_T1 / 1024.0) * (double)dig_T2;

    double delta =
        (double)raw_temperature / 131072.0 -
        (double)dig_T1 / 8192.0;

    double var2 = delta * delta * (double)dig_T3;
    double t_fine = var1 + var2;

    *temperature = t_fine / 5120.0;

    CheckRelayUART();

    var1 = t_fine / 2.0 - 64000.0;

    var2 = var1 * var1 * (double)dig_P6 / 32768.0;
    var2 += var1 * (double)dig_P5 * 2.0;
    var2 = var2 / 4.0 + (double)dig_P4 * 65536.0;

    CheckRelayUART();

    var1 =
        ((double)dig_P3 * var1 * var1 / 524288.0 +
         (double)dig_P2 * var1) / 524288.0;

    var1 = (1.0 + var1 / 32768.0) * (double)dig_P1;

    if (var1 == 0.0)
        return 0;

    CheckRelayUART();

    double p = 1048576.0 - (double)raw_pressure;
    p = (p - var2 / 4096.0) * 6250.0 / var1;

    CheckRelayUART();

    var1 = (double)dig_P9 * p * p / 2147483648.0;
    var2 = p * (double)dig_P8 / 32768.0;

    p += (var1 + var2 + (double)dig_P7) / 16.0;

    *pressure = p;

    return 1;
}

/* USER CODE END 0 */

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_USART1_UART_Init();
    MX_I2C1_Init();

    /* USER CODE BEGIN 2 */

    UART_Print("\r\nBlue Pill starting: polling UART, active-low relays\r\n");

    uint8_t bmp_ready = 0;
    uint32_t last_sensor_time = HAL_GetTick() - 1000U;

    /* USER CODE END 2 */

    /* USER CODE BEGIN WHILE */
    while (1)
    {
        /* USER CODE END WHILE */

        /* USER CODE BEGIN 3 */

        CheckRelayUART();
        ReportControlStatus();

        if (HAL_GetTick() - last_sensor_time >= 1000U)
        {
            last_sensor_time = HAL_GetTick();

            ReportHumidityADC();

            if (!bmp_ready)
            {
                bmp_ready = (uint8_t)BMP_Init();

                if (bmp_ready)
                    UART_Print("BMP280 ready\r\n");
                else
                {
                    TemperatureSample(0.0, 0);
                    UART_Print("BMP280 initialization failed\r\n");
                }
            }

            if (bmp_ready)
            {
                double temperature;
                double pressure;

                if (BMP_GetReadings(&temperature, &pressure) &&
                    isfinite(temperature) && temperature >= -40.0 && temperature <= 85.0 &&
                    isfinite(pressure) && pressure > 0.0 && pressure < 200000.0)
                {
                    TemperatureSample(temperature, 1);

                    int32_t t100 = (int32_t)(
                        temperature * 100.0 +
                        ((temperature >= 0.0) ? 0.5 : -0.5)
                    );

                    uint32_t absolute_t =
                        (t100 < 0)
                        ? (uint32_t)(-t100)
                        : (uint32_t)t100;

                    uint32_t p100 = (uint32_t)(pressure + 0.5);

                    CheckRelayUART();

                    snprintf(
                        uart_message,
                        sizeof(uart_message),
                        "T:%s%lu.%02lu C, P:%lu.%02lu hPa\r\n",
                        (t100 < 0) ? "-" : "",
                        (unsigned long)(absolute_t / 100U),
                        (unsigned long)(absolute_t % 100U),
                        (unsigned long)(p100 / 100U),
                        (unsigned long)(p100 % 100U)
                    );

                    UART_Print(uart_message);
                }
                else
                {
                    TemperatureSample(0.0, 0);
                    UART_Print("BMP280 read failed\r\n");
                    bmp_ready = 0;
                }
            }
        }
    }
    /* USER CODE END 3 */
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue =
        RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
        Error_Handler();

    RCC_ClkInitStruct.ClockType =
        RCC_CLOCKTYPE_HCLK |
        RCC_CLOCKTYPE_SYSCLK |
        RCC_CLOCKTYPE_PCLK1 |
        RCC_CLOCKTYPE_PCLK2;

    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(
            &RCC_ClkInitStruct,
            FLASH_LATENCY_0) != HAL_OK)
    {
        Error_Handler();
    }
}

static void MX_I2C1_Init(void)
{
    hi2c1.Instance = I2C1;
    hi2c1.Init.ClockSpeed = 100000;
    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
        Error_Handler();
}

static void MX_USART1_UART_Init(void)
{
    huart1.Instance = USART1;
    huart1.Init.BaudRate = 115200;
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.StopBits = UART_STOPBITS_1;
    huart1.Init.Parity = UART_PARITY_NONE;
    huart1.Init.Mode = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart1) != HAL_OK)
        Error_Handler();

    /* UART reception uses polling. */
    HAL_NVIC_DisableIRQ(USART1_IRQn);
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* Active-low relays start OFF. */
    HAL_GPIO_WritePin(GPIOA, RELAY_PINS, GPIO_PIN_SET);

    GPIO_InitStruct.Pin = RELAY_PINS;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* USER CODE BEGIN MX_GPIO_Init_2 */
    /* PB0/PB1: active-low motor relays; preload OFF before enabling outputs. */
    HAL_GPIO_WritePin(GPIOB, MOTOR_RELAY_PINS, GPIO_PIN_SET);
    GPIO_InitStruct.Pin = MOTOR_RELAY_PINS;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    /* USER CODE END MX_GPIO_Init_2 */
}

void Error_Handler(void)
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1 | GPIO_PIN_2, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, MOTOR_RELAY_PINS, GPIO_PIN_SET);
    __disable_irq();

    while (1)
    {
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
}
#endif
