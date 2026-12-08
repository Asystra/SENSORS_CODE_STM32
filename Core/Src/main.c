/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdbool.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LIS3DH_ADDR  0x18   // 7-bit address for LIS3DH (use (LIS3DH_ADDR << 1) in HAL functions)
#define LIS2MDL_ADDR 0x1E   // 7-bit address for LIS2MDL
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart2_rx;
DMA_HandleTypeDef hdma_usart2_tx;

/* USER CODE BEGIN PV */

// Variables for LIS3DH sensor
float x_accel = 0.0f, y_accel = 0.0f, z_accel = 0.0f;
float lis3dh_temp = 0.0f;

// Variables for LIS2MDL sensor
float x_mag = 0.0f, y_mag = 0.0f, z_mag = 0.0f;
float lis2mdl_temp = 0.0f;

// For debug messages
char msg[1000];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/**
  * @brief  Scan the I2C bus for connected devices
  * @retval None
  */
void scan_i2c_bus(void) {
    HAL_StatusTypeDef status;
    uint8_t address;

    snprintf(msg, sizeof(msg), "Scanning I2C bus...\r\n");
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);

    for(address = 1; address < 128; address++) {
        // Shift address by 1 bit as required by HAL functions
        status = HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(address << 1), 2, 100);
        if (status == HAL_OK) {
            snprintf(msg, sizeof(msg), "Device found at address: 0x%02X\r\n", address);
            HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
        }
    }

    snprintf(msg, sizeof(msg), "I2C scan complete\r\n");
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
}

/**
  * @brief  Simple check for LIS2MDL presence by reading WHO_AM_I register
  * @retval HAL_StatusTypeDef: Returns HAL_OK if successful, error code otherwise
  */
HAL_StatusTypeDef lis2mdl_basic_check(void) {
    HAL_StatusTypeDef status;
    uint8_t whoami;

    // Just try to read WHO_AM_I register to verify communication
    // Using longer timeout (1000ms instead of 100ms)
    status = HAL_I2C_Mem_Read(&hi2c1, (LIS2MDL_ADDR << 1), 0x4F, I2C_MEMADD_SIZE_8BIT, &whoami, 1, 1000);

    snprintf(msg, sizeof(msg), "LIS2MDL WHO_AM_I read status: %d, value: 0x%02X (expected: 0x40)\r\n",
             status, whoami);
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);

    return status;
}

/**
  * @brief  Initialize the LIS3DH sensor.
  * @retval HAL_StatusTypeDef: Returns HAL_OK if successful, error code otherwise
  */
HAL_StatusTypeDef lis3dh_init(void) {
    uint8_t buf[2];
    HAL_StatusTypeDef status;

    // Turn on normal mode and 1.344 kHz data rate
    buf[0] = 0x20;      // CTRL_REG_1 register
    buf[1] = 0x97;      // 0x97: enable normal mode, 1.344 kHz data rate
    status = HAL_I2C_Master_Transmit(&hi2c1, (LIS3DH_ADDR << 1), buf, 2, 1000);
    if (status != HAL_OK) return status;

    // Turn on block data update (for temperature sensing)
    buf[0] = 0x23;      // CTRL_REG_4 register
    buf[1] = 0x80;      // enable block data update
    status = HAL_I2C_Master_Transmit(&hi2c1, (LIS3DH_ADDR << 1), buf, 2, 1000);
    if (status != HAL_OK) return status;

    // Turn on auxiliary ADC (for temperature)
    buf[0] = 0x1F;      // TEMP_CFG_REG register
    buf[1] = 0xC0;
    status = HAL_I2C_Master_Transmit(&hi2c1, (LIS3DH_ADDR << 1), buf, 2, 1000);
    if (status != HAL_OK) return status;

    // Check device ID (WHO_AM_I register)
    uint8_t whoami;
    status = HAL_I2C_Mem_Read(&hi2c1, (LIS3DH_ADDR << 1), 0x0F, I2C_MEMADD_SIZE_8BIT, &whoami, 1, 1000);

    snprintf(msg, sizeof(msg), "LIS3DH WHO_AM_I read status: %d, value: 0x%02X (expected: 0x33)\r\n",
             status, whoami);
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);

    if (status != HAL_OK) return status;

    // LIS3DH WHO_AM_I should return 0x33
    if (whoami != 0x33) {
        return HAL_ERROR;
    }

    return HAL_OK;
}

/**
  * @brief  Convert the raw 16-bit sensor value to a float.
  * @param  raw_value: Raw data read from the sensor.
  * @param  final_value: Pointer to the float where the calculated value will be stored.
  * @param  isAccel: true if the value is an acceleration value, false if it is a temperature.
  */
void lis3dh_calc_value(uint16_t raw_value, float *final_value, bool isAccel) {
    float scaling;
    float sensitivity = 0.004f; // g per unit for acceleration

    if (isAccel) {
        scaling = 64 / sensitivity;
    } else {
        scaling = 64;
    }
    // raw_value is signed
    *final_value = ((int16_t)raw_value) / scaling;
}

/**
  * @brief  Read two consecutive bytes from the specified register of LIS3DH and convert to a float.
  * @param  reg: Register address (LSB of the pair).
  * @param  final_value: Pointer to the float where the result will be stored.
  * @param  IsAccel: true if reading acceleration, false for temperature.
  * @retval HAL_StatusTypeDef: Returns HAL_OK if successful, error code otherwise
  */
HAL_StatusTypeDef lis3dh_read_data(uint8_t reg, float *final_value, bool IsAccel) {
    uint8_t data[2];
    HAL_StatusTypeDef status;

    // Read low and high bytes separately
    status = HAL_I2C_Mem_Read(&hi2c1, (LIS3DH_ADDR << 1), reg, I2C_MEMADD_SIZE_8BIT, &data[0], 1, 1000);
    if (status != HAL_OK) return status;

    status = HAL_I2C_Mem_Read(&hi2c1, (LIS3DH_ADDR << 1), reg + 1, I2C_MEMADD_SIZE_8BIT, &data[1], 1, 1000);
    if (status != HAL_OK) return status;

    uint16_t raw = (data[1] << 8) | data[0];
    lis3dh_calc_value(raw, final_value, IsAccel);

    return HAL_OK;
}

/**
  * @brief  Read all accelerometer axes in one transaction.
  * @retval HAL_StatusTypeDef: Returns HAL_OK if successful, error code otherwise
  */
HAL_StatusTypeDef lis3dh_read_all_axes(void) {
    uint8_t data[6];
    HAL_StatusTypeDef status;

    // Read all 6 bytes at once (X, Y, Z) with auto-increment
    status = HAL_I2C_Mem_Read(&hi2c1, (LIS3DH_ADDR << 1), 0x28 | 0x80, I2C_MEMADD_SIZE_8BIT, data, 6, 1000);
    if (status != HAL_OK) return status;

    // Assemble the 16-bit values for each axis
    uint16_t raw_x = (data[1] << 8) | data[0];
    uint16_t raw_y = (data[3] << 8) | data[2];
    uint16_t raw_z = (data[5] << 8) | data[4];

    // Convert to g values
    lis3dh_calc_value(raw_x, &x_accel, true);
    lis3dh_calc_value(raw_y, &y_accel, true);
    lis3dh_calc_value(raw_z, &z_accel, true);

    return HAL_OK;
}

/* --- End of LIS3DH Functions --- */

/* --- LIS2MDL Functions (Simplified for Troubleshooting) --- */

/**
  * @brief  Initialize the LIS2MDL magnetometer with minimal configuration.
  * @retval HAL_StatusTypeDef: Returns HAL_OK if successful, error code otherwise
  */
HAL_StatusTypeDef lis2mdl_init(void) {
    uint8_t buf[2];
    HAL_StatusTypeDef status;

    // Verify WHO_AM_I first
    uint8_t whoami;
    status = HAL_I2C_Mem_Read(&hi2c1, (LIS2MDL_ADDR << 1), 0x4F, I2C_MEMADD_SIZE_8BIT, &whoami, 1, 1000);

    snprintf(msg, sizeof(msg), "LIS2MDL WHO_AM_I check: status=%d, value=0x%02X (expected: 0x40)\r\n",
             status, whoami);
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);

    if (status != HAL_OK) return status;

    if (whoami != 0x40) {
        snprintf(msg, sizeof(msg), "LIS2MDL returned incorrect WHO_AM_I value\r\n");
        HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
        return HAL_ERROR;
    }

    // Configure CFG_REG_A: COMP_TEMP_EN = 1, continuous mode (MD = 00), default ODR (10 Hz)
    buf[0] = 0x60;      // CFG_REG_A register address
    buf[1] = 0x80;      // 0x80: temperature compensation enabled, continuous mode
    status = HAL_I2C_Master_Transmit(&hi2c1, (LIS2MDL_ADDR << 1), buf, 2, 1000);

    snprintf(msg, sizeof(msg), "LIS2MDL CFG_REG_A write: status=%d\r\n", status);
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);

    if (status != HAL_OK) return status;

    // Configure CFG_REG_C: Enable DRDY on INT/DRDY pin (bit0 = 1)
    buf[0] = 0x62;      // CFG_REG_C register address
    buf[1] = 0x01;      // DRDY_on_PIN enabled
    status = HAL_I2C_Master_Transmit(&hi2c1, (LIS2MDL_ADDR << 1), buf, 2, 1000);

    snprintf(msg, sizeof(msg), "LIS2MDL CFG_REG_C write: status=%d\r\n", status);
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);

    if (status != HAL_OK) return status;

    // Read back CFG_REG_A to verify it was set correctly
    uint8_t reg_value;
    status = HAL_I2C_Mem_Read(&hi2c1, (LIS2MDL_ADDR << 1), 0x60, I2C_MEMADD_SIZE_8BIT, &reg_value, 1, 1000);

    snprintf(msg, sizeof(msg), "LIS2MDL CFG_REG_A readback: status=%d, value=0x%02X (expected: 0x80)\r\n",
             status, reg_value);
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);

    return status;
}

/**
  * @brief  Convert raw 16-bit sensor data from LIS2MDL to a physical value.
  * @param  raw: Raw 16-bit value read from the sensor.
  * @param  final_value: Pointer where the converted value will be stored.
  * @param  isMag: true if converting magnetometer data, false if converting temperature.
  */
void lis2mdl_calc_value(int16_t raw, float *final_value, bool isMag) {
    if (isMag) {
        *final_value = raw * 0.0015f;  // Convert to gauss (1.5 mgauss/LSB = 0.0015 gauss/LSB)
    } else {
        *final_value = raw * 0.125f;   // Convert to °C (8 LSB/°C = 0.125 °C/LSB)
    }
}

/**
  * @brief  Read all magnetometer axes one by one (not using auto-increment)
  * @retval HAL_StatusTypeDef: Returns HAL_OK if successful, error code otherwise
  */
HAL_StatusTypeDef lis2mdl_read_all_axes(void) {
    uint8_t data[2];
    HAL_StatusTypeDef status;

    // First check if data is ready
    uint8_t status_reg;
    status = HAL_I2C_Mem_Read(&hi2c1, (LIS2MDL_ADDR << 1), 0x67, I2C_MEMADD_SIZE_8BIT, &status_reg, 1, 1000);

    if (status != HAL_OK) {
        snprintf(msg, sizeof(msg), "LIS2MDL STATUS_REG read failed: status=%d\r\n", status);
        HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
        return status;
    }

    // Debug output
    snprintf(msg, sizeof(msg), "LIS2MDL STATUS_REG: 0x%02X (Zyxda bit is %s)\r\n",
             status_reg, (status_reg & 0x08) ? "SET" : "NOT SET");
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);

    // Read X-axis data (low byte then high byte)
    status = HAL_I2C_Mem_Read(&hi2c1, (LIS2MDL_ADDR << 1), 0x68, I2C_MEMADD_SIZE_8BIT, &data[0], 1, 1000);
    if (status != HAL_OK) return status;

    status = HAL_I2C_Mem_Read(&hi2c1, (LIS2MDL_ADDR << 1), 0x69, I2C_MEMADD_SIZE_8BIT, &data[1], 1, 1000);
    if (status != HAL_OK) return status;

    // Assemble X-axis value
    int16_t raw_x = (data[1] << 8) | data[0];
    lis2mdl_calc_value(raw_x, &x_mag, true);

    // Read Y-axis data
    status = HAL_I2C_Mem_Read(&hi2c1, (LIS2MDL_ADDR << 1), 0x6A, I2C_MEMADD_SIZE_8BIT, &data[0], 1, 1000);
    if (status != HAL_OK) return status;

    status = HAL_I2C_Mem_Read(&hi2c1, (LIS2MDL_ADDR << 1), 0x6B, I2C_MEMADD_SIZE_8BIT, &data[1], 1, 1000);
    if (status != HAL_OK) return status;

    // Assemble Y-axis value
    int16_t raw_y = (data[1] << 8) | data[0];
    lis2mdl_calc_value(raw_y, &y_mag, true);

    // Read Z-axis data
    status = HAL_I2C_Mem_Read(&hi2c1, (LIS2MDL_ADDR << 1), 0x6C, I2C_MEMADD_SIZE_8BIT, &data[0], 1, 1000);
    if (status != HAL_OK) return status;

    status = HAL_I2C_Mem_Read(&hi2c1, (LIS2MDL_ADDR << 1), 0x6D, I2C_MEMADD_SIZE_8BIT, &data[1], 1, 1000);
    if (status != HAL_OK) return status;

    // Assemble Z-axis value
    int16_t raw_z = (data[1] << 8) | data[0];
    lis2mdl_calc_value(raw_z, &z_mag, true);

    // Debug output
    snprintf(msg, sizeof(msg), "Raw mag values - X: %d, Y: %d, Z: %d\r\n", raw_x, raw_y, raw_z);
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);

    return HAL_OK;
}

/**
  * @brief  Read LIS2MDL temperature sensor.
  * @retval HAL_StatusTypeDef: Returns HAL_OK if successful, error code otherwise
  */
HAL_StatusTypeDef lis2mdl_read_temperature(void) {
    uint8_t data[2];
    HAL_StatusTypeDef status;

    // Read temperature registers (low byte then high byte)
    status = HAL_I2C_Mem_Read(&hi2c1, (LIS2MDL_ADDR << 1), 0x6E, I2C_MEMADD_SIZE_8BIT, &data[0], 1, 1000);
    if (status != HAL_OK) return status;

    status = HAL_I2C_Mem_Read(&hi2c1, (LIS2MDL_ADDR << 1), 0x6F, I2C_MEMADD_SIZE_8BIT, &data[1], 1, 1000);
    if (status != HAL_OK) return status;

    // Assemble 16-bit value and convert to temperature
    int16_t raw_temp = (data[1] << 8) | data[0];
    lis2mdl_calc_value(raw_temp, &lis2mdl_temp, false);

    return HAL_OK;
}

/* --- End of LIS2MDL Functions --- */
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  HAL_StatusTypeDef status;
  uint8_t init_attempt = 0;
  bool lis2mdl_initialized = false;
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
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_USART3_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  // Wait for peripherals to initialize
  HAL_Delay(500);

  // Welcome message
  snprintf(msg, sizeof(msg), "\r\n\r\nLIS3DH and LIS2MDL Sensor Demo - Troubleshooting Version\r\n");
  HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
  snprintf(msg, sizeof(msg), "----------------------------------------\r\n");
  HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);

  // Scan I2C bus to detect connected devices
  scan_i2c_bus();

  // Basic check for LIS2MDL presence
  snprintf(msg, sizeof(msg), "\r\nPerforming basic check for LIS2MDL...\r\n");
  HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
  status = lis2mdl_basic_check();

  // Initialize LIS3DH
  snprintf(msg, sizeof(msg), "\r\nInitializing LIS3DH accelerometer...\r\n");
  HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
  status = lis3dh_init();
  if (status != HAL_OK) {
    snprintf(msg, sizeof(msg), "LIS3DH initialization failed! Error code: %d\r\n", status);
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
  } else {
    snprintf(msg, sizeof(msg), "LIS3DH initialized successfully\r\n");
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
  }

  // Try to initialize LIS2MDL
  while (!lis2mdl_initialized && init_attempt < 3) {
    snprintf(msg, sizeof(msg), "\r\nInitializing LIS2MDL magnetometer (attempt %d/3)...\r\n", init_attempt + 1);
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);

    status = lis2mdl_init();

    if (status == HAL_OK) {
      lis2mdl_initialized = true;
      snprintf(msg, sizeof(msg), "LIS2MDL initialized successfully\r\n");
      HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
    } else {
      snprintf(msg, sizeof(msg), "LIS2MDL initialization failed! Error code: %d\r\n", status);
      HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);

      // Wait a bit before next attempt
      HAL_Delay(500);
      init_attempt++;
    }
  }

  if (!lis2mdl_initialized) {
    snprintf(msg, sizeof(msg), "\r\nFailed to initialize LIS2MDL after multiple attempts.\r\n");
    snprintf(msg, sizeof(msg), "Check wiring and connections!\r\n");
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
  }

  snprintf(msg, sizeof(msg), "\r\nStarting main loop...\r\n\r\n");
  HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t last_scan_time = 0;

  while (1)
  {
    /* USER CODE END WHILE */
    // --- Read LIS3DH (Accelerometer & Temperature) ---
    status = lis3dh_read_all_axes();
    if (status == HAL_OK) {
      status = lis3dh_read_data(0x0C, &lis3dh_temp, false);
    }

    if (status != HAL_OK) {
      snprintf(msg, sizeof(msg), "LIS3DH communication error: %d\r\n", status);
      HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
    }

    // --- Read LIS2MDL (Magnetometer & Temperature) if initialized ---
    if (lis2mdl_initialized) {
      status = lis2mdl_read_all_axes();
      if (status == HAL_OK) {
        status = lis2mdl_read_temperature();
      }

      if (status != HAL_OK) {
        snprintf(msg, sizeof(msg), "LIS2MDL communication error: %d\r\n", status);
        HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);

        // If we've lost communication, try to re-initialize once every 5 seconds
        if ((HAL_GetTick() - last_scan_time) > 5000) {
          snprintf(msg, sizeof(msg), "Attempting to recover LIS2MDL...\r\n");
          HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);

          // Rescan I2C bus to check if device is still present
          scan_i2c_bus();
          last_scan_time = HAL_GetTick();

          // Try to re-initialize
          status = lis2mdl_init();
          if (status == HAL_OK) {
            snprintf(msg, sizeof(msg), "LIS2MDL re-initialized successfully\r\n");
            HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
            lis2mdl_initialized = true;
          } else {
            snprintf(msg, sizeof(msg), "LIS2MDL re-initialization failed\r\n");
            HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
            lis2mdl_initialized = false;
          }
        }
      }
    }

    // Transmit data over UART
    // Print LIS3DH data
    snprintf(msg, sizeof(msg), "\r\n--- LIS3DH Sensor ---\r\n");
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
    snprintf(msg, sizeof(msg), "Acceleration: X: %.3fg, Y: %.3fg, Z: %.3fg\r\n", x_accel, y_accel, z_accel);
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
    snprintf(msg, sizeof(msg), "LIS3DH Temperature: %.3f%cC\r\n", lis3dh_temp, 0xB0);
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);

    // Print LIS2MDL data if initialized
    if (lis2mdl_initialized) {
      snprintf(msg, sizeof(msg), "\r\n--- LIS2MDL Sensor ---\r\n");
      HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
      snprintf(msg, sizeof(msg), "Magnetic Field: X: %.3f G, Y: %.3f G, Z: %.3f G\r\n", x_mag, y_mag, z_mag);
      HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
      snprintf(msg, sizeof(msg), "LIS2MDL Temperature: %.3f%cC\r\n", lis2mdl_temp, 0xB0);
      HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
    } else {
      snprintf(msg, sizeof(msg), "\r\n--- LIS2MDL Sensor not initialized ---\r\n");
      HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
    }

    HAL_Delay(1000); // Longer delay for troubleshooting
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00503D58;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  /* DMA1_Channel2_3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel2_3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_3_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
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

#ifdef  USE_FULL_ASSERT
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
