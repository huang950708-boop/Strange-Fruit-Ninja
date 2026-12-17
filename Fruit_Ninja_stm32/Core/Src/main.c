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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include "motion_fx.h"
#include "wifi.h"
#include "es_wifi_io.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define IMU_STANDALONE 0

/* TCP receiver settings. Use the computer's LAN IPv4 address. */
#define GAME_WIFI_SSID       "Eason iPhone"
#define GAME_WIFI_PASSWORD   "0935288227"

#define GAME_TCP_PORT        8002U
#define GAME_WIFI_SOCKET     0U
#define GAME_EVENT_QUEUE_LEN 8U
#define GAME_EVENT_MAX_AGE_MS  750U

/* Swing tuning. Linear acceleration is in g, with gravity removed by MotionFX. */
#define SWING_GYRO_START_DPS       200.0f
#define SWING_GYRO_STOP_DPS         60.0f
#define SWING_LINEAR_START_G         0.85f
#define SWING_LINEAR_STOP_G          0.25f
#define SWING_START_SAMPLES          4U
#define SWING_STOP_SAMPLES           5U
#define SWING_MIN_ACTIVE_MS         100U
#define SWING_TIMEOUT_MS           700U
#define SWING_COOLDOWN_MS          300U
#define SWING_MAX_SAMPLE_GAP_MS     40U
#define SWING_LINEAR_FILTER_MS      20.0f
#define SWING_LINEAR_LAUNCH_MS      80U
#define SWING_MIN_LAUNCH_G_S         0.040f
#define SWING_MIN_TIP_SWEEP          0.30f

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CRC_HandleTypeDef hcrc;

DFSDM_Channel_HandleTypeDef hdfsdm1_channel1;

I2C_HandleTypeDef hi2c2;

QSPI_HandleTypeDef hqspi;

SPI_HandleTypeDef hspi3;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart3;

PCD_HandleTypeDef hpcd_USB_OTG_FS;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for InertialMeasure */
osThreadId_t InertialMeasureHandle;
const osThreadAttr_t InertialMeasure_attributes = {
  .name = "InertialMeasure",
  .stack_size = 1536 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for WiFiTask */
osThreadId_t WiFiTaskHandle;
const osThreadAttr_t WiFiTask_attributes = {
  .name = "WiFiTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for GestureTask */
osThreadId_t GestureTaskHandle;
const osThreadAttr_t GestureTask_attributes = {
  .name = "GestureTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* USER CODE BEGIN PV */
// use command `ipconfig getifaddr en0` to find your ip
static const uint8_t game_server_ip[4] = {172, 20, 10, 7};

typedef struct {
    uint32_t time_ms;
    const char *direction;  /* Points to a string literal returned by UpdateSwing. */
} GameSwingEvent;



typedef struct {
    uint32_t time_ms;
    float dt;

    // Quaternion: x, y, z, w
    float qx;
    float qy;
    float qz;
    float qw;

    // Gyroscope: degree/second
    float gyro_dps[3];

    // MotionFX linear acceleration
    float linear_acceleration[3];

} IMUSample;

osMessageQueueId_t imu_sample_queue;


typedef struct {
    uint32_t time_ms;
    float x;
    float y;
    float z;
    float w;
    uint8_t is_slashing;
} GameAttitude;

typedef enum {
    GAME_WIFI_UNCONFIGURED,
    GAME_WIFI_QUEUE_ERROR,
    GAME_WIFI_INIT,
    GAME_WIFI_JOIN,
    GAME_WIFI_TCP_CONNECT,
    GAME_WIFI_ONLINE,
    GAME_WIFI_SEND_ERROR
} GameWifiStage;

static osMessageQueueId_t game_events;
static osMessageQueueId_t game_attitude;
volatile GameWifiStage game_wifi_stage;
volatile uint32_t game_wifi_dropped_events;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DFSDM1_Init(void);
static void MX_I2C2_Init(void);
static void MX_QUADSPI_Init(void);
static void MX_SPI3_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USB_OTG_FS_PCD_Init(void);
static void MX_CRC_Init(void);
void StartDefaultTask(void *argument);
void StartTaskIMU(void *argument);
void StartTaskWiFi(void *argument);
void StartTaskGesture(void *argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_DFSDM1_Init();
  MX_I2C2_Init();
  MX_QUADSPI_Init();
  MX_SPI3_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  MX_USB_OTG_FS_PCD_Init();
  MX_CRC_Init();
  /* USER CODE BEGIN 2 */
  if (IMU_STANDALONE) {
    StartTaskIMU(NULL);
    Error_Handler();  /* Sensor initialization failed; message already sent. */
  }

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  game_events = osMessageQueueNew(GAME_EVENT_QUEUE_LEN, sizeof(GameSwingEvent), NULL);
  game_attitude = osMessageQueueNew(1U,sizeof(GameAttitude),NULL);
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of InertialMeasure */
  imu_sample_queue = osMessageQueueNew(
      8U,
      sizeof(IMUSample),
      NULL
  );

  if (imu_sample_queue == NULL) {
      Error_Handler();
  }
  InertialMeasureHandle = osThreadNew(StartTaskIMU, NULL, &InertialMeasure_attributes);

  /* creation of WiFiTask */
  WiFiTaskHandle = osThreadNew(StartTaskWiFi, NULL, &WiFiTask_attributes);

  /* creation of GestureTask */
  GestureTaskHandle = osThreadNew(StartTaskGesture, NULL, &GestureTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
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
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSE|RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable MSI Auto calibration
  */
  HAL_RCCEx_EnableMSIPLLMode();
}

/**
  * @brief CRC Initialization Function
  * @param None
  * @retval None
  */
static void MX_CRC_Init(void)
{

  /* USER CODE BEGIN CRC_Init 0 */

  /* USER CODE END CRC_Init 0 */

  /* USER CODE BEGIN CRC_Init 1 */

  /* USER CODE END CRC_Init 1 */
  hcrc.Instance = CRC;
  hcrc.Init.DefaultPolynomialUse = DEFAULT_POLYNOMIAL_ENABLE;
  hcrc.Init.DefaultInitValueUse = DEFAULT_INIT_VALUE_ENABLE;
  hcrc.Init.InputDataInversionMode = CRC_INPUTDATA_INVERSION_NONE;
  hcrc.Init.OutputDataInversionMode = CRC_OUTPUTDATA_INVERSION_DISABLE;
  hcrc.InputDataFormat = CRC_INPUTDATA_FORMAT_BYTES;
  if (HAL_CRC_Init(&hcrc) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CRC_Init 2 */

  /* USER CODE END CRC_Init 2 */

}

/**
  * @brief DFSDM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DFSDM1_Init(void)
{

  /* USER CODE BEGIN DFSDM1_Init 0 */

  /* USER CODE END DFSDM1_Init 0 */

  /* USER CODE BEGIN DFSDM1_Init 1 */

  /* USER CODE END DFSDM1_Init 1 */
  hdfsdm1_channel1.Instance = DFSDM1_Channel1;
  hdfsdm1_channel1.Init.OutputClock.Activation = ENABLE;
  hdfsdm1_channel1.Init.OutputClock.Selection = DFSDM_CHANNEL_OUTPUT_CLOCK_SYSTEM;
  hdfsdm1_channel1.Init.OutputClock.Divider = 2;
  hdfsdm1_channel1.Init.Input.Multiplexer = DFSDM_CHANNEL_EXTERNAL_INPUTS;
  hdfsdm1_channel1.Init.Input.DataPacking = DFSDM_CHANNEL_STANDARD_MODE;
  hdfsdm1_channel1.Init.Input.Pins = DFSDM_CHANNEL_FOLLOWING_CHANNEL_PINS;
  hdfsdm1_channel1.Init.SerialInterface.Type = DFSDM_CHANNEL_SPI_RISING;
  hdfsdm1_channel1.Init.SerialInterface.SpiClock = DFSDM_CHANNEL_SPI_CLOCK_INTERNAL;
  hdfsdm1_channel1.Init.Awd.FilterOrder = DFSDM_CHANNEL_FASTSINC_ORDER;
  hdfsdm1_channel1.Init.Awd.Oversampling = 1;
  hdfsdm1_channel1.Init.Offset = 0;
  hdfsdm1_channel1.Init.RightBitShift = 0x00;
  if (HAL_DFSDM_ChannelInit(&hdfsdm1_channel1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DFSDM1_Init 2 */

  /* USER CODE END DFSDM1_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.Timing = 0x10D19CE4;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief QUADSPI Initialization Function
  * @param None
  * @retval None
  */
static void MX_QUADSPI_Init(void)
{

  /* USER CODE BEGIN QUADSPI_Init 0 */

  /* USER CODE END QUADSPI_Init 0 */

  /* USER CODE BEGIN QUADSPI_Init 1 */

  /* USER CODE END QUADSPI_Init 1 */
  /* QUADSPI parameter configuration*/
  hqspi.Instance = QUADSPI;
  hqspi.Init.ClockPrescaler = 2;
  hqspi.Init.FifoThreshold = 4;
  hqspi.Init.SampleShifting = QSPI_SAMPLE_SHIFTING_HALFCYCLE;
  hqspi.Init.FlashSize = 23;
  hqspi.Init.ChipSelectHighTime = QSPI_CS_HIGH_TIME_1_CYCLE;
  hqspi.Init.ClockMode = QSPI_CLOCK_MODE_0;
  if (HAL_QSPI_Init(&hqspi) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN QUADSPI_Init 2 */

  /* USER CODE END QUADSPI_Init 2 */

}

/**
  * @brief SPI3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI3_Init(void)
{

  /* USER CODE BEGIN SPI3_Init 0 */

  /* USER CODE END SPI3_Init 0 */

  /* USER CODE BEGIN SPI3_Init 1 */

  /* USER CODE END SPI3_Init 1 */
  /* SPI3 parameter configuration*/
  hspi3.Instance = SPI3;
  hspi3.Init.Mode = SPI_MODE_MASTER;
  hspi3.Init.Direction = SPI_DIRECTION_2LINES;
  hspi3.Init.DataSize = SPI_DATASIZE_4BIT;
  hspi3.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi3.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi3.Init.NSS = SPI_NSS_SOFT;
  hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi3.Init.CRCPolynomial = 7;
  hspi3.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi3.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI3_Init 2 */

  /* USER CODE END SPI3_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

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
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief USB_OTG_FS Initialization Function
  * @param None
  * @retval None
  */
static void MX_USB_OTG_FS_PCD_Init(void)
{

  /* USER CODE BEGIN USB_OTG_FS_Init 0 */

  /* USER CODE END USB_OTG_FS_Init 0 */

  /* USER CODE BEGIN USB_OTG_FS_Init 1 */

  /* USER CODE END USB_OTG_FS_Init 1 */
  hpcd_USB_OTG_FS.Instance = USB_OTG_FS;
  hpcd_USB_OTG_FS.Init.dev_endpoints = 6;
  hpcd_USB_OTG_FS.Init.speed = PCD_SPEED_FULL;
  hpcd_USB_OTG_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd_USB_OTG_FS.Init.Sof_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.low_power_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.lpm_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.battery_charging_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.use_dedicated_ep1 = DISABLE;
  hpcd_USB_OTG_FS.Init.vbus_sensing_enable = DISABLE;
  if (HAL_PCD_Init(&hpcd_USB_OTG_FS) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USB_OTG_FS_Init 2 */

  /* USER CODE END USB_OTG_FS_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, M24SR64_Y_RF_DISABLE_Pin|M24SR64_Y_GPO_Pin|ISM43362_RST_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, ARD_D10_Pin|SPBTLE_RF_RST_Pin|ARD_D9_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, ARD_D8_Pin|ISM43362_BOOT0_Pin|ISM43362_WAKEUP_Pin|LED2_Pin
                          |SPSGRF_915_SDN_Pin|ARD_D5_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, USB_OTG_FS_PWR_EN_Pin|PMOD_RESET_Pin|STSAFE_A100_RESET_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SPBTLE_RF_SPI3_CSN_GPIO_Port, SPBTLE_RF_SPI3_CSN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, VL53L0X_XSHUT_Pin|LED3_WIFI__LED4_BLE_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SPSGRF_915_SPI3_CSN_GPIO_Port, SPSGRF_915_SPI3_CSN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(ISM43362_SPI3_CSN_GPIO_Port, ISM43362_SPI3_CSN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : M24SR64_Y_RF_DISABLE_Pin M24SR64_Y_GPO_Pin ISM43362_RST_Pin ISM43362_SPI3_CSN_Pin */
  GPIO_InitStruct.Pin = M24SR64_Y_RF_DISABLE_Pin|M24SR64_Y_GPO_Pin|ISM43362_RST_Pin|ISM43362_SPI3_CSN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : USB_OTG_FS_OVRCR_EXTI3_Pin SPSGRF_915_GPIO3_EXTI5_Pin SPBTLE_RF_IRQ_EXTI6_Pin ISM43362_DRDY_EXTI1_Pin */
  GPIO_InitStruct.Pin = USB_OTG_FS_OVRCR_EXTI3_Pin|SPSGRF_915_GPIO3_EXTI5_Pin|SPBTLE_RF_IRQ_EXTI6_Pin|ISM43362_DRDY_EXTI1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : BUTTON_EXTI13_Pin */
  GPIO_InitStruct.Pin = BUTTON_EXTI13_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BUTTON_EXTI13_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_A5_Pin ARD_A4_Pin ARD_A3_Pin ARD_A2_Pin
                           ARD_A1_Pin ARD_A0_Pin */
  GPIO_InitStruct.Pin = ARD_A5_Pin|ARD_A4_Pin|ARD_A3_Pin|ARD_A2_Pin
                          |ARD_A1_Pin|ARD_A0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG_ADC_CONTROL;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_D1_Pin ARD_D0_Pin */
  GPIO_InitStruct.Pin = ARD_D1_Pin|ARD_D0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF8_UART4;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_D10_Pin SPBTLE_RF_RST_Pin ARD_D9_Pin */
  GPIO_InitStruct.Pin = ARD_D10_Pin|SPBTLE_RF_RST_Pin|ARD_D9_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : ARD_D4_Pin */
  GPIO_InitStruct.Pin = ARD_D4_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF1_TIM2;
  HAL_GPIO_Init(ARD_D4_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : ARD_D7_Pin */
  GPIO_InitStruct.Pin = ARD_D7_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG_ADC_CONTROL;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(ARD_D7_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_D13_Pin ARD_D12_Pin ARD_D11_Pin */
  GPIO_InitStruct.Pin = ARD_D13_Pin|ARD_D12_Pin|ARD_D11_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI1;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : ARD_D3_Pin */
  GPIO_InitStruct.Pin = ARD_D3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(ARD_D3_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : ARD_D6_Pin */
  GPIO_InitStruct.Pin = ARD_D6_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG_ADC_CONTROL;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(ARD_D6_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_D8_Pin ISM43362_BOOT0_Pin ISM43362_WAKEUP_Pin LED2_Pin
                           SPSGRF_915_SDN_Pin ARD_D5_Pin SPSGRF_915_SPI3_CSN_Pin */
  GPIO_InitStruct.Pin = ARD_D8_Pin|ISM43362_BOOT0_Pin|ISM43362_WAKEUP_Pin|LED2_Pin
                          |SPSGRF_915_SDN_Pin|ARD_D5_Pin|SPSGRF_915_SPI3_CSN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : LPS22HB_INT_DRDY_EXTI0_Pin LSM6DSL_INT1_EXTI11_Pin ARD_D2_Pin HTS221_DRDY_EXTI15_Pin
                           PMOD_IRQ_EXTI12_Pin */
  GPIO_InitStruct.Pin = LPS22HB_INT_DRDY_EXTI0_Pin|LSM6DSL_INT1_EXTI11_Pin|ARD_D2_Pin|HTS221_DRDY_EXTI15_Pin
                          |PMOD_IRQ_EXTI12_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : USB_OTG_FS_PWR_EN_Pin SPBTLE_RF_SPI3_CSN_Pin PMOD_RESET_Pin STSAFE_A100_RESET_Pin */
  GPIO_InitStruct.Pin = USB_OTG_FS_PWR_EN_Pin|SPBTLE_RF_SPI3_CSN_Pin|PMOD_RESET_Pin|STSAFE_A100_RESET_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : VL53L0X_XSHUT_Pin LED3_WIFI__LED4_BLE_Pin */
  GPIO_InitStruct.Pin = VL53L0X_XSHUT_Pin|LED3_WIFI__LED4_BLE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : VL53L0X_GPIO1_EXTI7_Pin LSM3MDL_DRDY_EXTI8_Pin */
  GPIO_InitStruct.Pin = VL53L0X_GPIO1_EXTI7_Pin|LSM3MDL_DRDY_EXTI8_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PMOD_SPI2_SCK_Pin */
  GPIO_InitStruct.Pin = PMOD_SPI2_SCK_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI2;
  HAL_GPIO_Init(PMOD_SPI2_SCK_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PMOD_UART2_CTS_Pin PMOD_UART2_RTS_Pin PMOD_UART2_TX_Pin PMOD_UART2_RX_Pin */
  GPIO_InitStruct.Pin = PMOD_UART2_CTS_Pin|PMOD_UART2_RTS_Pin|PMOD_UART2_TX_Pin|PMOD_UART2_RX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_D15_Pin ARD_D14_Pin */
  GPIO_InitStruct.Pin = ARD_D15_Pin|ARD_D14_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* The ES_WIFI driver enables these IRQs and owns its own SPI handle. */

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_1)
    {
        SPI_WIFI_ISR();
    }
}
/* 板上兩顆感測器的 7-bit 位址，左移一位後傳給 STM32 HAL。 */
#define LSM6DSL_ADDR (0x6AU << 1)
#define LIS3MDL_ADDR (0x1EU << 1)
#define SENSOR_I2C_TIMEOUT_MS 10U

static unsigned int RawSensors_Init(void)
{
    uint8_t id = 0;
    uint8_t ctrl3 = 0x44;  /* BDU + register address auto-increment */
    uint8_t accel_config = 0x4C;  /* 104 Hz, +/-8 g */
    uint8_t gyro_config = 0x4C;   /* 104 Hz, +/-2000 dps */

    if (HAL_I2C_Mem_Read(&hi2c2, LSM6DSL_ADDR, 0x0F,
                         I2C_MEMADD_SIZE_8BIT, &id, 1,
                         SENSOR_I2C_TIMEOUT_MS) != HAL_OK) {
        return 1;
    }
    if (id != 0x6A) {
        return 2;
    }

    if (HAL_I2C_Mem_Write(&hi2c2, LSM6DSL_ADDR, 0x12,
                          I2C_MEMADD_SIZE_8BIT, &ctrl3, 1,
                          SENSOR_I2C_TIMEOUT_MS) != HAL_OK) {
        return 3;
    }
    if (HAL_I2C_Mem_Write(&hi2c2, LSM6DSL_ADDR, 0x10,
                          I2C_MEMADD_SIZE_8BIT, &accel_config, 1,
                          SENSOR_I2C_TIMEOUT_MS) != HAL_OK) {
        return 4;
    }
    if (HAL_I2C_Mem_Write(&hi2c2, LSM6DSL_ADDR, 0x11,
                          I2C_MEMADD_SIZE_8BIT, &gyro_config, 1,
                          SENSOR_I2C_TIMEOUT_MS) != HAL_OK) {
        return 5;
    }

    return 0;
}

static int16_t ReadSigned16LE(const uint8_t bytes[2])
{
    return (int16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8));
}
typedef struct {
    float x, y, z, w;
} OrientationQuaternion;

static OrientationQuaternion RelativeOrientation(OrientationQuaternion reference,
                                                 OrientationQuaternion current)
{
    /* Conjugate(reference) * current, for unit quaternions. */
    return (OrientationQuaternion){
        .x = reference.w * current.x - reference.x * current.w
             - reference.y * current.z + reference.z * current.y,
        .y = reference.w * current.y + reference.x * current.z
             - reference.y * current.w - reference.z * current.x,
        .z = reference.w * current.z - reference.x * current.y
             + reference.y * current.x - reference.z * current.w,
        .w = reference.w * current.w + reference.x * current.x
             + reference.y * current.y + reference.z * current.z
    };
}

typedef enum {
    SWING_WAITING,
    SWING_ACTIVE,
    SWING_COOLDOWN
} SwingPhase;

typedef struct {
    SwingPhase phase;
    unsigned int fast_samples, quiet_samples;
    uint32_t start_ms, last_active_ms, cooldown_ms;
    float start_left, start_up;
    float peak_left, peak_up, peak_distance_squared;
    float launch_left, launch_up;
} SwingDetector;

static const char *UpdateSwing(SwingDetector *swing, OrientationQuaternion q,
                               float speed_squared, float linear_left,
                               float linear_up, uint32_t sample_ms, uint32_t now_ms)
{
    float linear_squared = linear_left * linear_left + linear_up * linear_up;
    bool fast = speed_squared >= SWING_GYRO_START_DPS * SWING_GYRO_START_DPS ||
                linear_squared >= SWING_LINEAR_START_G * SWING_LINEAR_START_G;
    bool quiet = speed_squared < SWING_GYRO_STOP_DPS * SWING_GYRO_STOP_DPS &&
                 linear_squared < SWING_LINEAR_STOP_G * SWING_LINEAR_STOP_G;

    if (swing->phase == SWING_COOLDOWN) {
        if (now_ms - swing->cooldown_ms >= SWING_COOLDOWN_MS && quiet) {
            *swing = (SwingDetector){0};
        }
        return NULL;
    }

    /* The blade follows board +X. In the calibrated frame +Y is left and +Z is up. */
    float left = 2.0f * (q.x * q.y + q.w * q.z);
    float up = 2.0f * (q.x * q.z - q.w * q.y);

    if (swing->phase == SWING_WAITING) {
        if (!fast) {
            swing->fast_samples = 0U;
            return NULL;
        }
        if (swing->fast_samples++ == 0U) {
            swing->start_ms = now_ms;
            swing->start_left = left;
            swing->start_up = up;
            swing->peak_distance_squared = 0.0f;
            swing->launch_left = 0.0f;
            swing->launch_up = 0.0f;
        }
        if (swing->fast_samples == SWING_START_SAMPLES) {
            swing->phase = SWING_ACTIVE;
        }
    }

    float delta_left = left - swing->start_left;
    float delta_up = up - swing->start_up;
    float distance_squared = delta_left * delta_left + delta_up * delta_up;
    if (distance_squared > swing->peak_distance_squared) {
        swing->peak_distance_squared = distance_squared;
        swing->peak_left = delta_left;
        swing->peak_up = delta_up;
    }

    /* Integrate the launch only, so braking late in the swing cannot cancel it. */
    if (now_ms - swing->start_ms < SWING_LINEAR_LAUNCH_MS) {
        float sample_seconds = 0.001f * sample_ms;
        swing->launch_left += linear_left * sample_seconds;
        swing->launch_up += linear_up * sample_seconds;
    }

    if (!quiet) {
        swing->last_active_ms = now_ms;
        swing->quiet_samples = 0U;
    } else {
        ++swing->quiet_samples;
    }

    if (swing->phase != SWING_ACTIVE) {
        return NULL;
    }

    bool timed_out = now_ms - swing->start_ms >= SWING_TIMEOUT_MS;
    if (!timed_out && swing->quiet_samples < SWING_STOP_SAMPLES) {
        return NULL;
    }
    swing->phase = SWING_COOLDOWN;
    swing->cooldown_ms = now_ms;

    if (timed_out || swing->last_active_ms - swing->start_ms < SWING_MIN_ACTIVE_MS) {
        return NULL;
    }

    float direction_left = swing->peak_left;
    float direction_up = swing->peak_up;
    if (swing->peak_distance_squared < SWING_MIN_TIP_SWEEP * SWING_MIN_TIP_SWEEP) {
        direction_left = swing->launch_left;
        direction_up = swing->launch_up;
        float launch_squared = direction_left * direction_left + direction_up * direction_up;
        if (launch_squared < SWING_MIN_LAUNCH_G_S * SWING_MIN_LAUNCH_G_S) {
            return NULL;
        }
    }

    if (fabsf(direction_left) > fabsf(direction_up)) {
        return direction_left > 0.0f ? "LEFT" : "RIGHT";
    }
    return direction_up > 0.0f ? "UP" : "DOWN";
}

_Alignas(8) static uint8_t motionfx_state[4096];

static void Orientation_Init(void)
{
    __HAL_RCC_CRC_CLK_ENABLE();

    if (MotionFX_GetStateSize() > sizeof motionfx_state) {
        Error_Handler();
    }

    MotionFX_initialize(motionfx_state);

    MFX_knobs_t knobs;
    MotionFX_getKnobs(motionfx_state, &knobs);

    /* Treat the native LSM6DSL axes as X=north, Y=west, Z=up at setup. */
    knobs.acc_orientation[0] = 'n';
    knobs.acc_orientation[1] = 'w';
    knobs.acc_orientation[2] = 'u';
    knobs.acc_orientation[3] = '\0';

    knobs.gyro_orientation[0] = 'n';
    knobs.gyro_orientation[1] = 'w';
    knobs.gyro_orientation[2] = 'u';
    knobs.gyro_orientation[3] = '\0';

    knobs.output_type = MFX_ENGINE_OUTPUT_ENU;
    knobs.modx = 1;
    MotionFX_setKnobs(motionfx_state, &knobs);

    MotionFX_enable_9X(motionfx_state, MFX_ENGINE_DISABLE);
    MotionFX_enable_6X(motionfx_state, MFX_ENGINE_ENABLE);
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartTaskIMU */
/**
* @brief Function implementing the InertialMeasure thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTaskIMU */
void StartTaskIMU(void *argument)
{
  /* USER CODE BEGIN StartTaskIMU */
  (void)argument;
  const unsigned int init_error = RawSensors_Init();

      if (init_error != 0U) {
          char message[] = "LSM6DSL init failed: step 0\r\n";
          message[sizeof message - 4U] = (char)('0' + init_error);

          HAL_UART_Transmit(
              &huart1,
              (uint8_t *)message,
              sizeof message - 1U,
              20U
          );

          if (IMU_STANDALONE) {return;}

          osThreadExit();
      }

      Orientation_Init();

      if (!IMU_STANDALONE && imu_sample_queue == NULL) {
          osThreadExit();
      }

      /* 2. Sampling configuration: 100 Hz */
      const uint32_t tick_hz =
          IMU_STANDALONE ? 1000U : osKernelGetTickFreq();

      const uint32_t period_ticks = tick_hz / 100U;

      uint8_t imu[12];

      MFX_input_t input = {0};
      MFX_output_t output = {0};

      const uint32_t startup_delay = tick_hz / 10U;

      if (IMU_STANDALONE) {
          HAL_Delay(100U);
      } else {
          osDelay(startup_delay);
      }

      uint32_t next = IMU_STANDALONE
          ? HAL_GetTick()
          : osKernelGetTickCount();

      uint32_t previous_ms = HAL_GetTick();



      for (;;) {

          /* 3. Maintain 100 Hz sampling rate */
          next += period_ticks;

          if (IMU_STANDALONE) {

              while ((int32_t)(HAL_GetTick() - next) < 0) {
                  __WFI();
              }

              uint32_t late_ms = HAL_GetTick() - next;
              next += (late_ms / period_ticks) * period_ticks;

          }
          else if (osDelayUntil(next) != osOK) {
              next = osKernelGetTickCount();
              continue;
          }

          /* 4. Read raw IMU data */
          if (HAL_I2C_Mem_Read(
                  &hi2c2,
                  LSM6DSL_ADDR,
                  0x22,
                  I2C_MEMADD_SIZE_8BIT,
                  imu,
                  sizeof imu,
                  SENSOR_I2C_TIMEOUT_MS
              ) != HAL_OK) {
              continue;
          }

          const uint32_t now_ms = HAL_GetTick();

          float dt = (now_ms - previous_ms) * 0.001f;
          previous_ms = now_ms;

          /* 5. Convert raw data into physical units */
          for (unsigned int axis = 0; axis < 3U; ++axis) {
              input.gyro[axis] = ReadSigned16LE(&imu[2U * axis]) * 0.070f;
              input.acc[axis] = ReadSigned16LE(&imu[6U + 2U * axis]) * 0.000244f;
          }

          /* 6. MotionFX Sensor Fusion */
          MotionFX_propagate(
              motionfx_state,
              &output,
              &input,
              &dt
          );

          MotionFX_update(
              motionfx_state,
              &output,
              &input,
              &dt,
              NULL
          );

          /* 7. Extract quaternion */
          OrientationQuaternion current = {
              output.quaternion[0],
              output.quaternion[1],
              output.quaternion[2],
              output.quaternion[3]
          };

          /* 8. Normalize quaternion */
          float norm2 =
              current.x * current.x +
              current.y * current.y +
              current.z * current.z +
              current.w * current.w;

          if (!(norm2 > 0.5f && norm2 < 1.5f)) {
              continue;
          }

          float scale = 1.0f / sqrtf(norm2);
          current.x *= scale;
          current.y *= scale;
          current.z *= scale;
          current.w *= scale;

          /* 9. Send processed data to GestureTask */
          if (!IMU_STANDALONE) {
        	  IMUSample sample = {
        	      .time_ms = now_ms,
        	      .dt = dt,

        	      .qx = current.x,
        	      .qy = current.y,
        	      .qz = current.z,
        	      .qw = current.w
        	  };

              for (unsigned int axis = 0; axis < 3U; ++axis) {
                  sample.gyro_dps[axis] = input.gyro[axis];
                  sample.linear_acceleration[axis] = output.linear_acceleration[axis];
              }

              if (osMessageQueuePut(
                      imu_sample_queue,
                      &sample,
                      0U,
                      0U
                  ) != osOK) {

                  /* Queue full: drop this sample */
              }
          }
        /* 印出每個時間、偵測到的資訊
        if (length > 0 && (size_t)length < sizeof line) {
            HAL_UART_Transmit(&huart1, (uint8_t *)line, (uint16_t)length, 6U);
        }*/
    }
  /* USER CODE END StartTaskIMU */
}

/* USER CODE BEGIN Header_StartTaskWiFi */
/**
* @brief Function implementing the WiFiTask thread.
* @param argument: Not used
* @retval None
*/
static void HandleHapticCommand(uint8_t cmd)
{
    /* '1' = Fruit, '2' = Combo, '3' = Bomb */
    if (cmd == '1' || cmd == '2' || cmd == '3') {
        HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
        /* TODO: Trigger your non-blocking PWM haptic state machine here */
    }
}

/* USER CODE END Header_StartTaskWiFi */
void StartTaskWiFi(void *argument)
{
  /* USER CODE BEGIN StartTaskWiFi */

  #define WIFI_LOG(msg) HAL_UART_Transmit(&huart1, (uint8_t *)(msg), sizeof(msg) - 1U, 100U)

  (void)argument;
  const uint32_t retry_ticks = 2U * osKernelGetTickFreq();

  if (game_events == NULL || GAME_WIFI_SSID[0] == '\0') {
    game_wifi_stage = game_events == NULL ? GAME_WIFI_QUEUE_ERROR : GAME_WIFI_UNCONFIGURED;
    osThreadExit();
    return;
  }

  game_wifi_stage = GAME_WIFI_INIT;
  while (WIFI_Init() != WIFI_STATUS_OK) {
    osDelay(retry_ticks);
  }
  WIFI_LOG("[WiFi] Init success\r\n");

  for (;;) {
    game_wifi_stage = GAME_WIFI_JOIN;
    WIFI_LOG("[WiFi] Connecting to AP...\r\n");

    if (WIFI_Connect(GAME_WIFI_SSID, GAME_WIFI_PASSWORD, WIFI_ECN_WPA2_PSK)
        != WIFI_STATUS_OK) {

      WIFI_LOG("[WiFi] Connection failed\r\n");
      osDelay(retry_ticks);
      continue;
    }

    WIFI_LOG("[WiFi] Connected to AP\r\n");

    game_wifi_stage = GAME_WIFI_TCP_CONNECT;
    WIFI_LOG("[TCP] Connecting to server...\r\n");

    if (WIFI_OpenClientConnection(GAME_WIFI_SOCKET, WIFI_TCP_PROTOCOL, "game",
                                  game_server_ip, GAME_TCP_PORT, 0U) != WIFI_STATUS_OK) {
      WIFI_Disconnect();
      osDelay(retry_ticks);
      continue;
    }

    /* Pending input from an old connection should not trigger a new game swing. */
    osMessageQueueReset(game_events);
    game_wifi_stage = GAME_WIFI_ONLINE;

    WIFI_LOG("[TCP] Connected to server\r\n");
    WIFI_LOG("[Game] Online\r\n");
    for (;;)
        {
            GameSwingEvent event;
            GameAttitude attitude;
            char message[128];
            uint16_t sent;
            int length;
            bool did_work = false;

            /* 1. Send Swing Event (non-blocking wait so attitude isn't delayed) */
            if (osMessageQueueGet(game_events, &event, NULL, 0U) == osOK) {
                did_work = true;
                if (HAL_GetTick() - event.time_ms <= GAME_EVENT_MAX_AGE_MS) {
                    length = snprintf(message, sizeof(message),
                                      "# SWING,%lu,%s\n",
                                      (unsigned long)event.time_ms, event.direction);
                    if (length > 0 && length < (int)sizeof(message)) {
                        sent = 0U;
                        if (WIFI_SendData(GAME_WIFI_SOCKET, (uint8_t *)message,
                                          (uint16_t)length, &sent, 500U) != WIFI_STATUS_OK ||
                            sent != (uint16_t)length) {
                            game_wifi_stage = GAME_WIFI_SEND_ERROR;
                            break;
                        }
                    }
                }
            }

            /* 2. Send Latest Attitude (now includes is_slashing as 7th field) */
            if (osMessageQueueGet(game_attitude, &attitude, NULL, 0U) == osOK) {
                did_work = true;
                length = snprintf(message, sizeof(message),
                                  "# ATT,%lu,%.4f,%.4f,%.4f,%.4f,%u\n",
                                  (unsigned long)attitude.time_ms,
                                  attitude.x, attitude.y, attitude.z, attitude.w,
                                  (unsigned int)attitude.is_slashing);
                if (length > 0 && length < (int)sizeof(message)) {
                    sent = 0U;
                    if (WIFI_SendData(GAME_WIFI_SOCKET, (uint8_t *)message,
                                      (uint16_t)length, &sent, 500U) != WIFI_STATUS_OK ||
                        sent != (uint16_t)length) {
                        game_wifi_stage = GAME_WIFI_SEND_ERROR;
                        break;
                    }
                }
            }

            /* 3. Poll for 1-byte haptic command from game.py (short timeout) */
            uint8_t rx_buf[8];
            uint16_t recvd = 0U;
            if (WIFI_ReceiveData(GAME_WIFI_SOCKET, rx_buf, sizeof(rx_buf),
                                 &recvd, 5U) == WIFI_STATUS_OK && recvd > 0U) {
                for (uint16_t i = 0; i < recvd; ++i) {
                    HandleHapticCommand(rx_buf[i]);
                }
            }

            if (!did_work) {
                osDelay(2U);
            }
        }


    WIFI_CloseClientConnection(GAME_WIFI_SOCKET);
    WIFI_Disconnect();
    osDelay(retry_ticks);
  }
  /* USER CODE END StartTaskWiFi */
}

/* USER CODE BEGIN Header_StartTaskGesture */
/**
* @brief Function implementing the GestureTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTaskGesture */
void StartTaskGesture(void *argument)
{
  /* USER CODE BEGIN StartTaskGesture */
    (void)argument;

    if (imu_sample_queue == NULL) {
        osThreadExit();
    }

    /* 1. Gesture state initialization */

    OrientationQuaternion reference = {0};
    bool reference_valid = false;

    SwingDetector swing = {0};

    uint32_t last_swing_sample_ms = 0U;

    float filtered_linear_left = 0.0f;
    float filtered_linear_up = 0.0f;

    bool button_candidate = false;
    bool button_pressed = false;

    uint32_t button_changed_ms = HAL_GetTick();

    uint32_t att_divider = 0U;

    char line[64];

  /* Infinite loop */
  for(;;)
  {
	  /* 2. Wait for IMU data */
       IMUSample sample;

       if (osMessageQueueGet(
               imu_sample_queue,
               &sample,
               NULL,
               osWaitForever
           ) != osOK) {
           continue;
       }

       const uint32_t now_ms = sample.time_ms;
       OrientationQuaternion current = {
           .x = sample.qx,
           .y = sample.qy,
           .z = sample.qz,
           .w = sample.qw
       };
       /* 3. Button debouncing and reference calibration */

       bool button_sample =
           HAL_GPIO_ReadPin(
               BUTTON_EXTI13_GPIO_Port,
               BUTTON_EXTI13_Pin
           ) == GPIO_PIN_RESET;

       bool capture_reference = !reference_valid;

       if (button_sample != button_candidate) {
           button_candidate = button_sample;
           button_changed_ms = now_ms;
       }

       if (button_candidate != button_pressed &&
           now_ms - button_changed_ms >= 30U) {
           button_pressed = button_candidate;
           capture_reference |= button_pressed;
       }

       if (capture_reference) {
           reference = current;
           reference_valid = true;
       }

       /* 4. Calculate relative orientation */

       OrientationQuaternion q = RelativeOrientation(reference, current);

       uint32_t swing_sample_ms = now_ms - last_swing_sample_ms;

       if (capture_reference ||
           swing_sample_ms > SWING_MAX_SAMPLE_GAP_MS) {
           swing = (SwingDetector){
               .phase = SWING_COOLDOWN,
               .cooldown_ms = now_ms
           };

           filtered_linear_left = 0.0f;
           filtered_linear_up = 0.0f;
           swing_sample_ms = 0U;
       }

       last_swing_sample_ms = now_ms;

       /* 5. Transform linear acceleration */

       const float *acc = sample.linear_acceleration;
       float left =
           2.0f * (q.x * q.y + q.w * q.z) * acc[0]
           + (1.0f - 2.0f * (q.x * q.x + q.z * q.z)) * acc[1]
           + 2.0f * (q.y * q.z - q.w * q.x) * acc[2];

       float up =
           2.0f * (q.x * q.z - q.w * q.y) * acc[0]
           + 2.0f * (q.y * q.z + q.w * q.x) * acc[1]
           + (1.0f - 2.0f * (q.x * q.x + q.y * q.y)) * acc[2];

       /* 6. Low-pass filtering */
       if (isfinite(left) && isfinite(up)) {

           float alpha =
               (float)swing_sample_ms /
               (SWING_LINEAR_FILTER_MS + swing_sample_ms);

           filtered_linear_left +=
               alpha * (left - filtered_linear_left);

           filtered_linear_up +=
               alpha * (up - filtered_linear_up);

       } else {

           filtered_linear_left = 0.0f;
           filtered_linear_up = 0.0f;
       }

       /* 7. Calculate angular velocity magnitude */

       float speed_squared =
           sample.gyro_dps[0] * sample.gyro_dps[0] +
           sample.gyro_dps[1] * sample.gyro_dps[1] +
           sample.gyro_dps[2] * sample.gyro_dps[2];

       /* 8. Swing detection */

       const char *direction = UpdateSwing(
           &swing,
           q,
           speed_squared,
           filtered_linear_left,
           filtered_linear_up,
           swing_sample_ms,
           now_ms
       );

       /* 9. Send completed swing event */

       if (direction != NULL) {
           if (game_wifi_stage == GAME_WIFI_ONLINE) {
               GameSwingEvent event = {
                   .time_ms = now_ms,
                   .direction = direction
               };

               if (osMessageQueuePut(
                       game_events,
                       &event,
                       0U,
                       0U
                   ) != osOK) {
                   ++game_wifi_dropped_events;
               }
           }

           /* UART debug output */
           int event_length = snprintf(
               line,
               sizeof line,
               "# SWING,%lu,%s\r\n",
               (unsigned long)now_ms,
               direction
           );

           if (event_length > 0 &&
               (size_t)event_length < sizeof line) {
               HAL_UART_Transmit(
                   &huart1,
                   (uint8_t *)line,
                   (uint16_t)event_length,
                   6U
               );
           }
       }

       /* 10. Send continuous attitude to WiFiTask */

       if (++att_divider >= 2U) {

           att_divider = 0U;
           if (game_attitude != NULL &&
               game_wifi_stage == GAME_WIFI_ONLINE) {

               uint8_t slashing_now =
                   (swing.phase == SWING_ACTIVE ||
                    speed_squared >=
                    (SWING_GYRO_START_DPS *
                     SWING_GYRO_START_DPS)) ? 1U : 0U;

               GameAttitude attitude = {
                   .time_ms = now_ms,
                   .x = q.x,
                   .y = q.y,
                   .z = q.z,
                   .w = q.w,
                   .is_slashing = slashing_now
               };

               GameAttitude old_attitude;

               /* Keep only the latest attitude */
               (void)osMessageQueueGet(
                   game_attitude,
                   &old_attitude,
                   NULL,
                   0U
               );

               (void)osMessageQueuePut(
                   game_attitude,
                   &attitude,
                   0U,
                   0U
               );
           }
      }
  /* USER CODE END StartTaskGesture */
  }
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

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
