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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "lcd.h"
#include "drive.h"
#include "steering.h"
#include "pwm.h"
#include "canbus.h"
#include "pid_tuner.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#ifndef RAD_TO_DEG
#define RAD_TO_DEG 57.29577951308232f
#endif

#ifndef DEG_TO_RAD
#define DEG_TO_RAD 0.017453292519943295f
#endif

#define CMD_CAN_ID 0x001
#define CAN_ID_STEERING_FB 0x011
#define CAN_ID_WHEELSPEED 0x012
#define CMD_TIMEOUT_MS 500
#define MAX_RX_PER_LOOP 8
#define DIAG_INTERVAL_MS 20
#define CONTROL_INTERVAL_MS 20
#define SEND_INTERVAL_MS 20

#define MAX_LINEAR_RPM 300.0f
#define MAX_YAW_RAD 1.2f
#define MAX_STEER_RAD (30.0f * DEG_TO_RAD)
#define WHEELBASE_M 0.50f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan1;

I2S_HandleTypeDef hi2s3;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim5;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
volatile float wheel_speed = 0;
volatile float steer_angle_deg = 0;
volatile float steer_angle_rad = 0;

static uint32_t last_control_time = 0;
static uint32_t last_cmd_time = 0;
static uint32_t last_diag_time = 0;
static uint32_t last_send_time = 0;

static float cmd_linear = 0.0f;
static float cmd_angular = 0.0f;

static uint32_t rx_cmd_count = 0;
static uint32_t invalid_cmd_count = 0;

uint8_t can_error_number = 0;
bool log_steering_data = false;
bool log_drive_data = true;   /* huart2 dipakai pid_tuner */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2S3_Init(void);
static void MX_SPI1_Init(void);
static void MX_CAN1_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM5_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void serial_log(char *message){
    HAL_UART_Transmit(&huart2, (uint8_t*)message, strlen(message), 100);
}

static float clampFloat(float v, float lo, float hi){
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void can_error_callback(void)
{
    char *msg = "CAN: NORMAL";
    uint32_t status_error = HAL_CAN_GetError(&hcan1);

    if (status_error == HAL_CAN_ERROR_NONE){
        can_error_number = 0;
        return;
    }
    else if (status_error & HAL_CAN_ERROR_BOF){
        can_error_number = 3;
        msg = "Bus Off";
    }
    else if (status_error & HAL_CAN_ERROR_EPV){
        can_error_number = 2;
        msg = "Error Passive";
    }
    else if (status_error & HAL_CAN_ERROR_EWG){
        can_error_number = 1;
        msg = "Error Warning";
    }
    else if (status_error & HAL_CAN_ERROR_STF){
        can_error_number = 4;
        msg = "Stuff Error";
    }
    else if (status_error & HAL_CAN_ERROR_FOR){
        can_error_number = 5;
        msg = "Form Error";
    }
    else if (status_error & HAL_CAN_ERROR_ACK){
        can_error_number = 6;
        msg = "ACK Error";
    }
    else if (status_error & HAL_CAN_ERROR_BR){
        can_error_number = 7;
        msg = "Bit Recessive Error";
    }
    else if (status_error & HAL_CAN_ERROR_BD){
        can_error_number = 8;
        msg = "Bit Dominant Error";
    }
    else if (status_error & HAL_CAN_ERROR_CRC){
        can_error_number = 9;
        msg = "CRC Error";
    }
    else{
        can_error_number = 10;
        msg = "Unknown Error";
    }

    drive_emergency_stop();
    clearLCD();
    setCursor(0,0);
    writeLCD("CAN ERROR");
    setCursor(0,1);
    writeLCD(msg);

    while(true){
    	// Halt till reset
    }
}

static void steer_error_callback(void){
	drive_emergency_stop();
	clearLCD();
	setCursor(0,0);
	writeLCD("STEER ERROR");

	while(true){
		// Halt till reset
	}
}
static void pid_tuner_setup(void){
    static const PidTuneEntry_t drive_entry = {
        .name             = "drive",
        .kp               = &drive_kp,
        .ki               = &drive_ki,
        .kd               = &drive_kd,
        .setpoint         = &drive_sp,
        .measured         = &drive_pv,
        .output           = &drive_out,
        .on_change        = drive_pid_reset_integrator,
        .relay_mode       = &drive_relay_mode,
        .relay_bias       = &drive_relay_bias,
        .relay_d          = &drive_relay_d,
        .relay_hyst       = &drive_relay_hyst,
        .relay_d_max      = (DRIVE_MAX_PWM - DRIVE_MIN_PWM) / 2.0f,
        .set_setpoint     = drive_set_tune_sp,
        .release_setpoint = drive_release_tune_sp,
    };

    if (!pid_tuner_init(&huart2) || !pid_tuner_register(&drive_entry)) {
        Error_Handler();
    }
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
  MX_I2S3_Init();
  MX_SPI1_Init();
  MX_CAN1_Init();
  MX_TIM3_Init();
  MX_TIM5_Init();
  MX_TIM1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  initLCD();
  drive_init();
  steering_init();
  pid_tuner_setup();
  bool can_status = can_start();
  if(!can_status){
	  can_error_callback();
  }

  drive_set_target_rpm(0);
  steering_set_degree(0.0f);

  last_cmd_time = HAL_GetTick();
  last_control_time = HAL_GetTick();
  last_diag_time = HAL_GetTick();
  last_send_time = HAL_GetTick();

  setCursor(0,0);
  writeLCD("NORMAL");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
	  const uint32_t now = HAL_GetTick();
	  can_error_callback();
	  can_check_and_recover();
	  if(watch_steer_status() == 0){
		  steer_error_callback();
	  }

	  pid_tuner_process();
	  steering_update();
	  drive_update();
	  pid_tuner_telemetry(HAL_GetTick());

	  const float current_steer_rad = steering_read_angle();
	  const float current_wheel_rpm = drive_get_speed_rpm();

	  steer_angle_rad = current_steer_rad;
	  steer_angle_deg = current_steer_rad * RAD_TO_DEG;
	  wheel_speed = current_wheel_rpm;

	  // CAN Bus Receive
	  CanRcv_t msg;
	  uint8_t  received = 0;
	  while (received < MAX_RX_PER_LOOP && can_receive(&msg)) {
		  received++;

		  if (msg.id != CMD_CAN_ID) continue;

		  if (msg.len != 8) {
			  invalid_cmd_count++;
			  continue;
		  }

		  float linear, angular;
		  memcpy(&linear,  &msg.data[0], sizeof(float));
		  memcpy(&angular, &msg.data[4], sizeof(float));

		  if (!isfinite(linear) || !isfinite(angular)) {
			  invalid_cmd_count++;
			  continue;
		  }

		  cmd_linear = clampFloat(linear,  -MAX_LINEAR_RPM, MAX_LINEAR_RPM);
		  cmd_angular = clampFloat(angular, -MAX_YAW_RAD,  MAX_YAW_RAD);

		  last_cmd_time = now;
		  rx_cmd_count++;
	  }

	  // Timeout pengaman jika perintah CAN terhenti
	  if ((now - last_cmd_time) >= CMD_TIMEOUT_MS) {
		  cmd_linear = 0.0f;
		  cmd_angular = 0.0f;
	  }

	  // Control update
	  if ((now - last_control_time) >= CONTROL_INTERVAL_MS) {
//		  last_control_time = now;
//		  drive_set_target_rpm(cmd_linear);
//		  steering_set_degree(cmd_angular);
		  pwm_write(&DRIVE_PWM_HTIM, TIM_CHANNEL_2, 50);
	  }

	  // CAN Bus Transmit
	  if ((now - last_send_time) >= SEND_INTERVAL_MS) {
		  last_send_time = now;

		  CanMsg_Flt dat_steering = {0};
		  CanMsg_Flt dat_wheelspeed = {0};

		  dat_steering.value   = current_steer_rad;
		  dat_wheelspeed.value = current_wheel_rpm;

		  can_send(CAN_ID_STEERING_FB, 4, dat_steering.bytes);
		  can_send(CAN_ID_WHEELSPEED,  4, dat_wheelspeed.bytes);
	  }

	  if (now - last_diag_time >= DIAG_INTERVAL_MS) {
		  last_diag_time = now;
		  if(log_steering_data){
			  steer_serial_debug();
		  }

		  if(log_drive_data){
			  drive_serial_debug();
		  }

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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 12;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_11TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief I2S3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2S3_Init(void)
{

  /* USER CODE BEGIN I2S3_Init 0 */

  /* USER CODE END I2S3_Init 0 */

  /* USER CODE BEGIN I2S3_Init 1 */

  /* USER CODE END I2S3_Init 1 */
  hi2s3.Instance = SPI3;
  hi2s3.Init.Mode = I2S_MODE_MASTER_TX;
  hi2s3.Init.Standard = I2S_STANDARD_PHILIPS;
  hi2s3.Init.DataFormat = I2S_DATAFORMAT_16B;
  hi2s3.Init.MCLKOutput = I2S_MCLKOUTPUT_ENABLE;
  hi2s3.Init.AudioFreq = I2S_AUDIOFREQ_8K;
  hi2s3.Init.CPOL = I2S_CPOL_LOW;
  hi2s3.Init.ClockSource = I2S_CLOCK_PLL;
  hi2s3.Init.FullDuplexMode = I2S_FULLDUPLEXMODE_DISABLE;
  if (HAL_I2S_Init(&hi2s3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2S3_Init 2 */

  /* USER CODE END I2S3_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 6;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 6;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 0;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 8399;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */
  HAL_TIM_MspPostInit(&htim5);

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
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, CS_I2C_SPI_Pin|S3_MULTIPLEXER_Pin|S2_MULTIPLEXER_Pin|S1_MULTIPLEXER_Pin
                          |LCD_RS_Pin|LCD_ENABLE_Pin|LCD_D4_Pin|LCD_D5_Pin
                          |LCD_D6_Pin|LCD_D7_Pin|IO_OUT9_Pin|IO_OUT10_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(S0_MULTIPLEXER_GPIO_Port, S0_MULTIPLEXER_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, DRIVE_DIR_Pin|DRIVE_START_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, IO_OUT5_Pin|IO_OUT6_Pin|IO_OUT7_Pin|IO_OUT8_Pin
                          |STEER_DIR_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, IO_OUT1_Pin|IO_OUT2_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, IO_OUT3_Pin|IO_OUT4_Pin|LD4_Pin|LD3_Pin
                          |LD5_Pin|LD6_Pin|STEER_START_Pin|STEER_RUN_Pin
                          |STEER_ALMRST_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : SIG_MULTIPLEXER_Pin */
  GPIO_InitStruct.Pin = SIG_MULTIPLEXER_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(SIG_MULTIPLEXER_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : CS_I2C_SPI_Pin S3_MULTIPLEXER_Pin S2_MULTIPLEXER_Pin S1_MULTIPLEXER_Pin
                           LCD_RS_Pin LCD_ENABLE_Pin LCD_D4_Pin LCD_D5_Pin
                           LCD_D6_Pin LCD_D7_Pin IO_OUT9_Pin IO_OUT10_Pin */
  GPIO_InitStruct.Pin = CS_I2C_SPI_Pin|S3_MULTIPLEXER_Pin|S2_MULTIPLEXER_Pin|S1_MULTIPLEXER_Pin
                          |LCD_RS_Pin|LCD_ENABLE_Pin|LCD_D4_Pin|LCD_D5_Pin
                          |LCD_D6_Pin|LCD_D7_Pin|IO_OUT9_Pin|IO_OUT10_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : IO_IN4_Pin IO_IN5_Pin IO_IN6_Pin IO_IN7_Pin
                           IO_IN8_Pin IO_IN9_Pin IO_IN10_Pin */
  GPIO_InitStruct.Pin = IO_IN4_Pin|IO_IN5_Pin|IO_IN6_Pin|IO_IN7_Pin
                          |IO_IN8_Pin|IO_IN9_Pin|IO_IN10_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : S0_MULTIPLEXER_Pin */
  GPIO_InitStruct.Pin = S0_MULTIPLEXER_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(S0_MULTIPLEXER_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : IO_IN1_Pin IO_IN2_Pin IO_IN3_Pin */
  GPIO_InitStruct.Pin = IO_IN1_Pin|IO_IN2_Pin|IO_IN3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : DRIVE_DIR_Pin IO_OUT5_Pin IO_OUT6_Pin IO_OUT7_Pin
                           IO_OUT8_Pin DRIVE_START_Pin STEER_DIR_Pin */
  GPIO_InitStruct.Pin = DRIVE_DIR_Pin|IO_OUT5_Pin|IO_OUT6_Pin|IO_OUT7_Pin
                          |IO_OUT8_Pin|DRIVE_START_Pin|STEER_DIR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : IO_OUT1_Pin IO_OUT2_Pin IO_OUT3_Pin IO_OUT4_Pin
                           LD4_Pin LD3_Pin LD5_Pin LD6_Pin
                           STEER_START_Pin STEER_RUN_Pin STEER_ALMRST_Pin */
  GPIO_InitStruct.Pin = IO_OUT1_Pin|IO_OUT2_Pin|IO_OUT3_Pin|IO_OUT4_Pin
                          |LD4_Pin|LD3_Pin|LD5_Pin|LD6_Pin
                          |STEER_START_Pin|STEER_RUN_Pin|STEER_ALMRST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : STEER_ALM_Pin */
  GPIO_InitStruct.Pin = STEER_ALM_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(STEER_ALM_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : MEMS_INT2_Pin */
  GPIO_InitStruct.Pin = MEMS_INT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(MEMS_INT2_GPIO_Port, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart){
    pid_tuner_rx_callback(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart){
    pid_tuner_error_callback(huart);
}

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
