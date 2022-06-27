/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2019 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "encoder_driver.h"
#include "Control.h"
#include "bno055_support.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
	LeftSide,
	RightSide
} side;

typedef enum {
	StaleData,
	GoodData
} datastate;

typedef enum {
	BackwardAction,
	ForwardAction,
	LeftAction,
	RightAction,
	StopAction,
	FeedBackAction
} DriveEnum;

typedef enum {
	SysStart,
	TestPrint,
	ForwardPrint,
	BackwardPrint,
	LeftPrint,
	RightPrint,
	StopPrint,
	PWMstats,
	PrintCounters,
	SendPacket,
	PrintDiffs,
	PrintIMU,
	LeftCarryInt,
	RightCarryInt,
	LeftBorrowInt,
	RightBorrowInt,
	LeftStatus,
	RightStatus,
	PrintRxBuff
} PrintEnum;


typedef enum {
	RXcomplete
} ReceiveEnum;

typedef enum {
    THREAD_CLEAR    = 0x00000000,
    THREAD_ARM      = 0x00000001,
    THREAD_KILL     = 0x00000002
} ThreadSignal;

struct Motor {
	side Location;
	uint8_t currPWM;
	DriveEnum Dir;
	uint8_t EncIntStatus;
	datastate VelState; // Velocity stale when new encoder value entered
	uint32_t currCounter;
//	uint32_t currTime;
	uint32_t prevCounter;
	int32_t CountDiff;
//	uint32_t prevTime;
	int32_t currVel;
	datastate UState; // U control output stale when new encoder/velocity entered
	float prevError;
	float prevIntegral;
	uint8_t currU;
};

float CurrHeading;
float RefHeading;
float integral;
float prevHeadingError = 0;
float prevIntegral = 0;
uint8_t integration_clear = 1;
uint8_t imu_correction_enabled = 0;
uint32_t dummy_variable = 0;


/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
//#define ENABLE_LOG
//#define TXUART_BIT
//#define RXUART_BIT
//#define RXUART_BIT2
//#define CHECK_CALC_TIME


#define RXBUFFERSIZE 5 //was 1 JMS
#define RAMPSTEPDELAY 50     // number of msec per step of discrete ramp fcn.
#define RAMPSTEPSIZE 1      // pwm value increase per step of discrete ramp fcn.
#define RAMPMAX 100

#define ENABLE_IMU

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CRC_HandleTypeDef hcrc;

I2C_HandleTypeDef hi2c3;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim1;

UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_rx;
DMA_HandleTypeDef hdma_usart2_tx;

osThreadId defaultTaskHandle;
/* USER CODE BEGIN PV */
/* UART handler declaration */
__IO ITStatus TX_UartBusy = RESET;
__IO ITStatus RX_UartReady = RESET;

osThreadId PrintTaskHandle;
osThreadId ReceiveTaskHandle;
osThreadId DriveTaskHandle;
osThreadId ReadSensorsTaskHandle;
osThreadId RampPilotTaskHandle;
osThreadId SinPilotTaskHandle;

osMessageQId ReceiveMsgBox;
osMessageQId PrintMsgBox;
osMessageQId DriveMsgBox;
osMessageQId ReadSensorsMsgBox;

struct Motor LeftMotor;
struct Motor RightMotor;

struct CounterStruct counter_left, counter_right;
uint8_t sinCtl[4]; //amplitude, offset, frequency, number of periods
ControllerFloat leftFloatController;
ControllerFloat rightFloatController;
float leftTarget;
float rightTarget;
float leftCurr;
float rightCurr;
float leftTemp;
float rightTemp;

struct bno055_t myBNO;
struct bno055_euler_float_t eulerData;
struct bno055_linear_accel_float_t accelData;
struct bno055_linear_accel_float_t velData;

uint8_t RX_DMA_Started = 0;

//need a variable to tell us to use the controller?
//Also... the controller won't stop automatically atm.. due to the maxChange limit. I believe it's fixed.

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C3_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM1_Init(void);
static void MX_CRC_Init(void);
void StartDefaultTask(void const * argument);

/* USER CODE BEGIN PFP */
void accelerate(struct Motor *MotorVals, uint8_t steps);
void decelerate(struct Motor *MotorVals, uint8_t steps);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *UartHandle);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *UartHandle);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *UartHandle);
void LOG_MSG(char *msg);
void BIN_MSG(uint8_t *msg, uint16_t length);
void SetMotor(struct Motor *MotorVals);
uint8_t Vel2PWM(float vel_in);
void PID(uint32_t input, struct Motor *MotorVals);
void CalcVelocity(struct Motor *MotorVals);
void CalcEncDiff(struct Motor *MotorVals);

void PrintTask(const void * unused);
void ReceiveTask(const void * unused);
void DriveTask(const void * unused);
void ReadSensorsTask(const void * unused);
void RampPilotTask(const void * unused);
void SinPilotTask(const void * unused);
float FormatAngle(float angle360);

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
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_I2C3_Init();
  MX_SPI1_Init();
  MX_TIM1_Init();
  MX_CRC_Init();
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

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
  /* add queues, ... */

  osMessageQDef(PrintMsgBoxDef, 10, PrintEnum);
  PrintMsgBox = osMessageCreate(osMessageQ(PrintMsgBoxDef), NULL);

  osMessageQDef(ReceiveMsgBoxDef, 10, ReceiveEnum);
  ReceiveMsgBox = osMessageCreate(osMessageQ(ReceiveMsgBoxDef), NULL);

  osMessageQDef(DriveMsgBoxDef, 10, DriveEnum);
  DriveMsgBox = osMessageCreate(osMessageQ(DriveMsgBoxDef), NULL);

  osMessageQDef( ReadSensorsMsgBoxDef, 10, DriveEnum);
  ReadSensorsMsgBox = osMessageCreate(osMessageQ( ReadSensorsMsgBoxDef), NULL);

  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 128);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */

  osThreadDef(ReceiveTaskDef, ReceiveTask, osPriorityNormal, 0, 256);
  ReceiveTaskHandle = osThreadCreate(osThread(ReceiveTaskDef), NULL);

  osThreadDef(PrintTaskDef, PrintTask, osPriorityLow, 0, 512);
  PrintTaskHandle = osThreadCreate(osThread(PrintTaskDef), NULL);

  osThreadDef(DriveTaskDef, DriveTask, osPriorityLow, 0, 300);
  DriveTaskHandle = osThreadCreate(osThread(DriveTaskDef), NULL);

  osThreadDef(ReadSensorsTaskDef,  ReadSensorsTask, osPriorityBelowNormal, 0, 310);
  ReadSensorsTaskHandle = osThreadCreate(osThread(ReadSensorsTaskDef), NULL);

#ifdef DISABLE_tasks
  osThreadDef(RampPilotTaskDef,  RampPilotTask, osPriorityBelowNormal, 1, 280);
  RampPilotTaskHandle = osThreadCreate(osThread(RampPilotTaskDef), NULL);

  osThreadDef(SinPilotTaskDef,  SinPilotTask, osPriorityBelowNormal, 1, 290);
  SinPilotTaskHandle = osThreadCreate(osThread(SinPilotTaskDef), NULL);
#endif

  /* USER CODE END RTOS_THREADS */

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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Configure LSE Drive Capability 
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);
  /** Initializes the CPU, AHB and APB busses clocks 
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSE|RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 16;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB busses clocks 
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART2|RCC_PERIPHCLK_I2C3;
  PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
  PeriphClkInit.I2c3ClockSelection = RCC_I2C3CLKSOURCE_PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure the main internal regulator output voltage 
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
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
  * @brief I2C3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C3_Init(void)
{

  /* USER CODE BEGIN I2C3_Init 0 */

  /* USER CODE END I2C3_Init 0 */

  /* USER CODE BEGIN I2C3_Init 1 */

  /* USER CODE END I2C3_Init 1 */
  hi2c3.Instance = I2C3;
  hi2c3.Init.Timing = 0x00707CBB;
  hi2c3.Init.OwnAddress1 = 0;
  hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c3.Init.OwnAddress2 = 0;
  hi2c3.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c3) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure Analogue filter 
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c3, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure Digital filter 
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c3, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C3_Init 2 */

  /* USER CODE END I2C3_Init 2 */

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
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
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
  htim1.Init.Prescaler = 2-1;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 160-1;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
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
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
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
  huart2.Init.BaudRate = 460800;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/** 
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void) 
{
  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel6_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel6_IRQn);
  /* DMA1_Channel7_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel7_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel7_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, DEBUG_BIT0_Pin|DEBUG_BIT1_Pin|RIGHT_CNT_CS_N_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, MOTOR_CTRL_DIR_RIGHT_Pin|MOTOR_CTRL_DIR_LEFT_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LEFT_CNT_CS_N_GPIO_Port, LEFT_CNT_CS_N_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : DEBUG_BIT0_Pin DEBUG_BIT1_Pin RIGHT_CNT_CS_N_Pin */
  GPIO_InitStruct.Pin = DEBUG_BIT0_Pin|DEBUG_BIT1_Pin|RIGHT_CNT_CS_N_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : IMU_INT_Pin */
  GPIO_InitStruct.Pin = IMU_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(IMU_INT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : MOTOR_CTRL_DIR_RIGHT_Pin LEFT_CNT_CS_N_Pin MOTOR_CTRL_DIR_LEFT_Pin */
  GPIO_InitStruct.Pin = MOTOR_CTRL_DIR_RIGHT_Pin|LEFT_CNT_CS_N_Pin|MOTOR_CTRL_DIR_LEFT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : RIGHT_CNT_INT_N_Pin LEFT_CNT_INT_N_Pin */
  GPIO_InitStruct.Pin = RIGHT_CNT_INT_N_Pin|LEFT_CNT_INT_N_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

}

/* USER CODE BEGIN 4 */

// These will be functions I use
void ReceiveTask(const void * unused)
{
	osEvent os_event;
	uint8_t RxBuffer[RXBUFFERSIZE];
	HAL_StatusTypeDef HALstatus;
	//  char msg2[10];


	for(;;)
	{
 //   osDelay(1);  // removed this and no more receive dma errors.  now getting tx errors i think
#ifdef RXUART_BIT
		HAL_GPIO_WritePin(DEBUG_BIT0_GPIO_Port, DEBUG_BIT0_Pin, GPIO_PIN_RESET);
#endif

#ifdef RXUART_BIT2
		HAL_GPIO_WritePin(DEBUG_BIT1_GPIO_Port, DEBUG_BIT1_Pin, GPIO_PIN_RESET);
#endif

    //  	RX_UartReady = RESET; // don't think I need this now we have mailboxes
		if (!RX_DMA_Started)
		{
			RX_DMA_Started = 1;
			HALstatus=HAL_UART_Receive_DMA(&huart2, (uint8_t *)RxBuffer, RXBUFFERSIZE);
		}

//		itoa(HALstatus,msg2,10);
//		LOG_MSG("\r\n Error: ");
//		LOG_MSG(msg2);
//		LOG_MSG("\r\n");

  	switch (HALstatus)
  	{
  	case HAL_BUSY:
  		// error here at receive dma.. ?? HAL_BUSY but then it gets unbusy
#ifdef RXUART_BIT2
			osDelay(2);
			HAL_GPIO_WritePin(DEBUG_BIT1_GPIO_Port, DEBUG_BIT1_Pin, GPIO_PIN_SET);
			osDelay(2);
			HAL_GPIO_WritePin(DEBUG_BIT1_GPIO_Port, DEBUG_BIT1_Pin, GPIO_PIN_RESET);
			osDelay(2);
			HAL_GPIO_WritePin(DEBUG_BIT1_GPIO_Port, DEBUG_BIT1_Pin, GPIO_PIN_SET);
#endif

  		break;
  	case HAL_OK:
#ifdef RXUART_BIT2
			osDelay(1);
			HAL_GPIO_WritePin(DEBUG_BIT1_GPIO_Port, DEBUG_BIT1_Pin, GPIO_PIN_SET);
			osDelay(1);
			HAL_GPIO_WritePin(DEBUG_BIT1_GPIO_Port, DEBUG_BIT1_Pin, GPIO_PIN_RESET);
			osDelay(1);
			HAL_GPIO_WritePin(DEBUG_BIT1_GPIO_Port, DEBUG_BIT1_Pin, GPIO_PIN_SET);
			osDelay(1);
			HAL_GPIO_WritePin(DEBUG_BIT1_GPIO_Port, DEBUG_BIT1_Pin, GPIO_PIN_RESET);
#endif


  		//os_event = osMessageGet(ReceiveMsgBox, osWaitForever); // wait for message
  		os_event = osMessageGet(ReceiveMsgBox, 500); // wait 500ms for message

#ifdef RXUART_BIT2
			osDelay(2);
			HAL_GPIO_WritePin(DEBUG_BIT1_GPIO_Port, DEBUG_BIT1_Pin, GPIO_PIN_SET);
			osDelay(2);
			HAL_GPIO_WritePin(DEBUG_BIT1_GPIO_Port, DEBUG_BIT1_Pin, GPIO_PIN_RESET);
#endif

			if (os_event.status == osEventTimeout)
			{
				leftTarget = 0;
				rightTarget = 0;
			}

  		if (os_event.status == osEventMessage) // receive buffer got something
  		{
  			RX_DMA_Started = 0;
            // TODO(Jake):
            // * add case statement for RampPilotTask
            // * ensure kill flag (0x2) is cleared before setting arm flag (0x1)

#define IGNORE_SWITCH
#ifdef IGNORE_SWITCH
  			switch(*RxBuffer)
  			{
  			case 'a': // left
            case 0x01:  // jk
  				osMessagePut(DriveMsgBox, LeftAction, 0);
  				LeftMotor.currPWM = RxBuffer[1];
  				RightMotor.currPWM = RxBuffer[2];
//  				osMessagePut(PrintMsgBox, LeftPrint, 0);
  				break;
  			case 'd': // right
            case 0x02:  // jk
  				osMessagePut(DriveMsgBox, RightAction, 0);
  				LeftMotor.currPWM = RxBuffer[1];
  				RightMotor.currPWM = RxBuffer[2];
//  				osMessagePut(PrintMsgBox, RightPrint, 0);
  				break;
  			case 'w': // Forward
            case 0x03:  // jk
  				LeftMotor.currPWM = RxBuffer[1];
  				RightMotor.currPWM = RxBuffer[2];
  				osMessagePut(DriveMsgBox, ForwardAction, 0);
//  				osMessagePut(PrintMsgBox, ForwardPrint, 0);
  				break;
  			case 's': // Backwards
            case 0x00:  // jk
  				LeftMotor.currPWM = RxBuffer[1];
  				RightMotor.currPWM = RxBuffer[2];
  				osMessagePut(DriveMsgBox, BackwardAction, 0);
//  		  	osMessagePut(PrintMsgBox, BackwardPrint, 0);
  		  	break;
            case 'z':   // auto run
                // Set arm flag and clear kill flag for RampPilotTask
                // setting THREAD_CLEAR may do nothing #debug
                osSignalSet(RampPilotTaskHandle, THREAD_CLEAR);
                osSignalSet(RampPilotTaskHandle, THREAD_ARM);
            break;
            case 'y': // auto run
            	sinCtl[0] = RxBuffer[1];
            	sinCtl[1] = RxBuffer[2];
            	sinCtl[2] = RxBuffer[3];
            	sinCtl[3] = RxBuffer[4];
                break;
            case 'c': //controller control|direction|leftvelocity (cm/s) | rightvelocity (cm/s) . . .
            	leftTarget = (RxBuffer[1] & 2) ? RxBuffer[2] : -RxBuffer[2];
            	rightTarget = (RxBuffer[1] & 1) ? RxBuffer[3] : -RxBuffer[3];
      			if ((leftTarget == 0) && (rightTarget == 0))
      				integration_clear = 1;
      			else
      				//integration_clear = 0;
      				integration_clear = 1;

//				osMessagePut(PrintMsgBox, PrintRxBuff, 0);
				break;
            case 'e': //enable IMU
            	imu_correction_enabled = 1;
            	RefHeading = FormatAngle(eulerData.h);
				break;
            case 'f': //disable IMU
            	imu_correction_enabled = 0;
				break;

  			/*case 'q': // stop
  	            //osSignalSet(RampPilotTaskHandle, THREAD_CLEAR);
  	            osSignalSet(RampPilotTaskHandle, THREAD_KILL);
  	            //osSignalSet(SinPilotTaskHandle, THREAD_CLEAR);
  	            osSignalSet(SinPilotTaskHandle, THREAD_KILL);
            	break;
  			case 'q': // stop
  				osMessagePut(DriveMsgBox, StopAction, 0);
//  				osMessagePut(PrintMsgBox, StopPrint, 0);
  				break;  */
  			case 'r': // print stats
  				osMessagePut(PrintMsgBox, PWMstats, 0);
  				break;
  			case ' ': // reboot
				NVIC_SystemReset();  // This is failsafe.
				break;
  			case 't':
				osMessagePut(PrintMsgBox, TestPrint, 0);
				break;
  			default:
//  				BIN_MSG(RxBuffer,RXBUFFERSIZE);
//  			  	HALstatus=HAL_UART_Receive_DMA(&huart2, (uint8_t *)RxBuffer, RXBUFFERSIZE);

  				break;
  			} // end switch
#else
				switch(*RxBuffer)
				{
					case 'c': //controller control|direction|leftvelocity (cm/s) | rightvelocity (cm/s) . . .
						leftTarget = (RxBuffer[1] & 2) ? RxBuffer[2] : -RxBuffer[2];
						rightTarget = (RxBuffer[1] & 1) ? RxBuffer[3] : -RxBuffer[3];
						if ((leftTarget == 0) && (rightTarget == 0))
							integration_clear = 1;
						else
							integration_clear = 1;
						break;
					default:
						break;
				}
#endif

 		} //end if
  		break;
  	default: // remaining errors:
//  		HAL_GPIO_WritePin(DEBUG_BIT0_GPIO_Port, DEBUG_BIT0_Pin, GPIO_PIN_SET);
  		Error_Handler();
#ifdef RXUART_BIT2
			osDelay(4);
			HAL_GPIO_WritePin(DEBUG_BIT1_GPIO_Port, DEBUG_BIT1_Pin, GPIO_PIN_SET);
			osDelay(4);
			HAL_GPIO_WritePin(DEBUG_BIT1_GPIO_Port, DEBUG_BIT1_Pin, GPIO_PIN_RESET);
			osDelay(4);
			HAL_GPIO_WritePin(DEBUG_BIT1_GPIO_Port, DEBUG_BIT1_Pin, GPIO_PIN_SET);
#endif

  		break;
  	} // end switch for HALstatus


	} // end for
} //end Task

void PrintTask(const void * unused)
{
	osEvent os_event;
	uint32_t print_event;
	char message[50];
	char msg2[10];
	uint8_t packet[16];
	uint8_t packetnum = 0;

  for(;;)
  {
    os_event = osMessageGet(PrintMsgBox, osWaitForever); // wait for message
		if (os_event.status == osEventMessage)
		{
			// Wait till UART available
			while (TX_UartBusy == SET)
			{
			}

			print_event = os_event.value.v;

			switch(print_event)
			{
			case SysStart:
				LOG_MSG("\r\nSYSTEM START\r\n");
				break;
			case TestPrint:
#ifdef ticktest
	 			itoa(HAL_GetTick(),msg2,10);
				LOG_MSG(msg2);
				LOG_MSG("\r\n");
				osDelay(1);
	 			itoa(HAL_GetTick(),msg2,10);
				LOG_MSG(msg2);
				LOG_MSG("\r\n");
#endif
				LOG_MSG("here");
				break;
			case ForwardPrint:
				LOG_MSG("Forward\r\n");
				break;
			case BackwardPrint:
				LOG_MSG("Backward\r\n");
				break;
			case LeftPrint:
				LOG_MSG("Left\r\n");
				break;
			case RightPrint:
				LOG_MSG("Right\r\n");
				break;
			case StopPrint:
				LOG_MSG("Stop\r\n");
				break;
	 		case PWMstats: // print
	 			strncpy(message,"\r\nLeft: ",10);
	 			if (LeftMotor.Dir == BackwardAction)
	 				strncat(message,"-",5);
	 			itoa(LeftMotor.currPWM,msg2,10);
	 			strncat(message,msg2,10);
	 			strncat(message,"  Right: ",10);
	 			if (RightMotor.Dir == BackwardAction)
	 				strncat(message,"-",5);
	 			itoa(RightMotor.currPWM,msg2,10);
	 			strncat(message,msg2,10);
	 			strncat(message,"\r\n",5);
	 			LOG_MSG(message);
	 			break;
	 		case PrintCounters:
	 			if ((RightMotor.currCounter != RightMotor.prevCounter) || (LeftMotor.currCounter != LeftMotor.prevCounter))
	 			{
	 				strcpy(message, "R: ");
	 				itoa(RightMotor.currCounter, msg2, 10);
	 				strcat(message, msg2);
	 				strcat(message, "\tV: ");
	 				itoa(RightMotor.currVel, msg2, 10);
	 				strcat(message, msg2);
	 				strcat(message, "\tL: ");
	 				itoa(LeftMotor.currCounter, msg2, 10);
	 				strcat(message, msg2);
	 				strcat(message, "\tV: ");
	 				itoa(LeftMotor.currVel, msg2, 10);
	 				strcat(message, msg2);
	 				strcat(message, "\n\r");
	 				LOG_MSG(message);
	 			}
	 			break;
	 		case PrintDiffs:
//	 			if ((RightMotor.currCounter != RightMotor.prevCounter) || (LeftMotor.currCounter != LeftMotor.prevCounter))
//	 			{
		 			CalcEncDiff(&RightMotor);
		 			CalcEncDiff(&LeftMotor);

	 				strcpy(message, "RD: ");
	 				itoa(RightMotor.CountDiff, msg2, 10);
	 				strcat(message, msg2);
	 				strcat(message, "\tLD: ");
	 				itoa(LeftMotor.CountDiff, msg2, 10);
	 				strcat(message, msg2);
//	 				strcat(message, "\n\r");

	 				strcat(message, "\tRPWM: ");
	 				itoa(RightMotor.currPWM, msg2, 10);
					if(LeftMotor.Dir == BackwardAction)
		 				strcat(message, "-");
	 				strcat(message, msg2);
	 				strcat(message, "\tLPWM: ");
	 				itoa(LeftMotor.currPWM, msg2, 10);
					if(RightMotor.Dir == BackwardAction)
		 				strcat(message, "-");
	 				strcat(message, msg2);
	 				strcat(message, "\n\r");

	 				LOG_MSG(message);
//	 			}
	 			break;
	 		case PrintIMU:
		 		sprintf((char *)&message,"h %d p %d r %d \r\n",(int)(eulerData.h), (int)(eulerData.p), (int)(eulerData.r));
	 		    //LOG_MSG(message);
		 		//sprintf((char *)&message,"x %d \ty %d \tz %d \r\n",(int)((accelData.x)*100), (int)((accelData.y)*100), (int)((accelData.z)*100));
		 		//sprintf((char *)&message,"x %d \ty %d \tz %d \r\n",(int)((accelData.x)*10), (int)((accelData.y)*10), (int)((accelData.z)*10));
	 		    LOG_MSG(message);
	 			//velData.x = (accelData.x)*.1+velData.x;
	 			//velData.y = (accelData.y)*.1+velData.y;
	 			//velData.z = (accelData.z)*.1+velData.z;
//		 		sprintf((char *)&message,"x %d \ty %d \tz %d \r\n",(int)((velData.x)*100), (int)((velData.y)*100), (int)((velData.z)*100));
//	 		    LOG_MSG(message);

	 		//	memcpy(packet,&accelData.x,4);
	 		//	memcpy(packet+4,&accelData.y,4);
	 		//	memcpy(packet+8,&accelData.z,4);
	 		 //   BIN_MSG(packet,12);
	 		    break;
	 		case SendPacket: //JMS
	 			packetnum++;
	 			CalcEncDiff(&RightMotor);
	 			CalcEncDiff(&LeftMotor);
	 			packet[0] = packetnum;
	 			memcpy(packet+1,&dummy_variable,4);
	 			//packet[1] = 0;
	 			//packet[2] = 0;
	 			//packet[3] = 0;
	 			//packet[4] = 0;
//	 			memcpy(packet+8,(uint32_t *)&RightMotor.Dir,1);
//	 			memcpy(packet+12,(uint32_t *)&LeftMotor.Dir,1);
	 			packet[5] = RightMotor.currPWM;
	 			packet[6] = LeftMotor.currPWM;
	 			memcpy(packet+7,&RightMotor.CountDiff,4);
	 			memcpy(packet+11,&LeftMotor.CountDiff,4);
	 		    memcpy(packet+15,&eulerData.h,4);
//	 			BIN_MSG(packet,15);
	 			BIN_MSG(packet,19);
				break;
	 		case LeftCarryInt:
 				LOG_MSG("Left Carry Int\r\n");
 				break;
	 		case RightCarryInt:
 				LOG_MSG("Right Carry Int\r\n");
 				break;
	 		case LeftBorrowInt:
 				LOG_MSG("Left Borrow Int\r\n");
 				break;
	 		case RightBorrowInt:
 				LOG_MSG("Right Borrow Int\r\n");
 				break;
	 		case RightStatus:
 				strcat(message, "Right Status: ");
 				itoa(RightMotor.EncIntStatus, msg2, 10);
 				strcat(message, msg2);
 				LOG_MSG(message);
 				break;
	 		case LeftStatus:
 				strcat(message, "Left Status: ");
 				itoa(LeftMotor.EncIntStatus, msg2, 10);
 				strcat(message, msg2);
 				LOG_MSG(message);
 				break;
	 		case PrintRxBuff:
				strcpy(message, "Left Target: ");
				itoa(leftTarget, msg2, 10);
				strcat(message, msg2);
				strcat(message, "\tRight Target: ");
				itoa(rightTarget, msg2, 10);
				strcat(message, msg2);
 				strcat(message, "\n\r");
				LOG_MSG(message);
				break;
			default:
				break;
			} // end switch
		} //end if
	} // end while
} //end PrintTask

#define ACCELERATION 1 //was 1 JMS
void DriveTask(const void * unused)
{
	osEvent os_event;
	uint32_t drive_event;
	float HeadingError;
	float HeadingAdjust;
	uint32_t PrevWakeTime;
	uint32_t CurrWakeTime;
	uint32_t WakeDiff;

	uint32_t TimeTooFarApartLeft = 0;
	uint32_t TargetNcurrOppLeft = 0;
	uint8_t TargetNcurrOppLeftState = 0;
	uint32_t TimeTooFarApartRight = 0;
	uint32_t TargetNcurrOppRight = 0;
	uint8_t TargetNcurrOppRightState = 0;

	uint8_t FirstTime = 1;
	uint8_t i;




	//Setup
  LeftMotor.Location = LeftSide;
  RightMotor.Location = RightSide;

	CurrWakeTime = osKernelSysTick();
	PrevWakeTime = osKernelSysTick();

  for(;;)
   {
		os_event = osMessageGet(DriveMsgBox, osWaitForever); // wait for message
		if (os_event.status == osEventMessage)
		{
            // Set kill flag and clear arm flag for RampPilotTask
            // setting THREAD_CLEAR may do nothing #debug
			drive_event = os_event.value.v;

			CurrWakeTime = osKernelSysTick();

			switch(drive_event) //JMS
			{
			case ForwardAction:
				LeftMotor.Dir = ForwardAction;
				RightMotor.Dir = ForwardAction;
			//	accelerate(&LeftMotor, 0);
			//	accelerate(&RightMotor, 0);
				break;
			case BackwardAction:
				LeftMotor.Dir = BackwardAction;
				RightMotor.Dir = BackwardAction;
    	//	decelerate(&LeftMotor, 0);
    	//	decelerate(&RightMotor, 0);
				break;
			case LeftAction:
				LeftMotor.Dir = BackwardAction;
				RightMotor.Dir =  ForwardAction;
				//accelerate(&RightMotor, ACCELERATION);
				//decelerate(&LeftMotor, ACCELERATION);
				break;
			case RightAction:
				LeftMotor.Dir = ForwardAction;
				RightMotor.Dir = BackwardAction;
    		//accelerate(&LeftMotor, ACCELERATION);
    		//decelerate(&RightMotor, ACCELERATION);
				break;
			case StopAction:
				LeftMotor.currPWM = 0;
    			RightMotor.currPWM = 0;
    			LeftMotor.Dir = ForwardAction;
    			RightMotor.Dir = ForwardAction;
				break;
			case FeedBackAction:

#ifdef CHECK_CALC_TIME
				 HAL_GPIO_WritePin(GPIOA, DEBUG_BIT0_Pin, GPIO_PIN_SET);
#endif

				 CalcEncDiff(&LeftMotor);
				 CalcEncDiff(&RightMotor);
				 // Changed the time delta from 10ms (.01) to 100ms (.1) for normal operation
//				 leftCurr = ((LeftMotor.CountDiff*((3.14159*0.24892)/(600*18)))/0.01)*100;
//				 rightCurr = ((RightMotor.CountDiff*((3.14159*0.24892)/(600*18)))/0.01)*100;
				 leftCurr = ((LeftMotor.CountDiff*(7.4382e-05))/0.01)*100;
				 rightCurr = ((RightMotor.CountDiff*(7.4286e-05))/0.01)*100;
				 // holds PWM for controller

				 leftTemp = CalcOutputFloat(&leftFloatController, leftTarget - leftCurr*.95);
				rightTemp = CalcOutputFloat(&rightFloatController, rightTarget - rightCurr*.95);

//				leftTemp = CalcOutputFloat(&leftFloatController, leftTarget - leftCurr);
//				rightTemp = CalcOutputFloat(&rightFloatController, rightTarget - rightCurr);

#define ENABLE_ENCODER_CHECK
#ifdef ENABLE_ENCODER_CHECK
				 if (FirstTime)
				 {
					 WakeDiff = 0;
					 FirstTime = 0;
				 }
				 else
				 {
					 WakeDiff = CurrWakeTime - PrevWakeTime;
				 }

				 if (abs(leftTarget-leftCurr) > 5)
				 {
					 TimeTooFarApartLeft = WakeDiff + TimeTooFarApartLeft;
				 }
				 else if ((leftCurr == 0) && (leftTarget !=0))
				 {
					 TimeTooFarApartLeft = WakeDiff + TimeTooFarApartLeft;
				 }
				 else
				 {
					 // These are for cases where the encoder sometimes is good
					 if (TimeTooFarApartLeft > WakeDiff*10)
						 TimeTooFarApartLeft = TimeTooFarApartLeft - WakeDiff*10;
					 else
						 TimeTooFarApartLeft = 0;
				 }

				 if ((abs(rightTarget-rightCurr) > 5))
				 {
					 TimeTooFarApartRight = WakeDiff + TimeTooFarApartRight;
				 }
				 else if ((rightCurr == 0) && (rightTarget !=0))
				 {
					 TimeTooFarApartRight = WakeDiff + TimeTooFarApartRight;
				 }
				 else
				 {
					 // These are for cases where the encoder sometimes is good
					 if (TimeTooFarApartRight > WakeDiff*10)
						 TimeTooFarApartRight = TimeTooFarApartRight - WakeDiff*10;
					 else
						 TimeTooFarApartRight = 0;
				 }


				 // don't go beyond a max value
				 if (TimeTooFarApartLeft > 1500)
					 TimeTooFarApartLeft = 1500;
				 if (TimeTooFarApartRight > 1500)
					 TimeTooFarApartRight = 1500;

				 // values can be opposite for 2s max, then start adding again
				 if ( abs(leftTarget-leftCurr) > abs(leftTarget) )
				 { // target dir and current dir different
					 TargetNcurrOppLeft = WakeDiff + TargetNcurrOppLeft;
					 TargetNcurrOppLeftState = 1;
				 }
				 else
				 { // target dir and current dir same
					 TargetNcurrOppLeft = 0;
					 TargetNcurrOppLeftState = 0;
				 }

				 // values can be opposite for 2s max, then start adding again
				 if ( abs(rightTarget-rightCurr) > abs(rightTarget) )
				 { // target dir and current dir different
					 TargetNcurrOppRight = WakeDiff + TargetNcurrOppRight;
					 TargetNcurrOppRightState = 1;
				 }
				 else
				 { // target dir and current dir same
					 TargetNcurrOppRight = 0;
					 TargetNcurrOppRightState = 0;
				 }

				 // set TimeTooFarApart to zero if within the 2s when
				 if ( TargetNcurrOppLeftState && (TargetNcurrOppLeft < 2000))
					 TimeTooFarApartLeft = 0;
				 if ( TargetNcurrOppRightState && (TargetNcurrOppRight < 2000))
					 TimeTooFarApartRight = 0;

				 if (TimeTooFarApartLeft > TimeTooFarApartRight)
				 	dummy_variable = TimeTooFarApartLeft;
				 else
				 	dummy_variable = TimeTooFarApartRight;

				 	//dummy_variable = round(rightTarget-rightCurr);

				 if ( (TimeTooFarApartLeft > 500) || (TimeTooFarApartRight > 500) )
				 { // so this won't clear until cmd vel goes to zero
					 leftTemp = 0;
					 rightTemp = 0;
					 for (i=0; i < 7; i++) {
						 leftFloatController.inputMem[i] = 0;
						 leftFloatController.outputMem[i] = 0;
						 rightFloatController.inputMem[i] = 0;
						 rightFloatController.outputMem[i] = 0;
					 }
				 }
				 else
				 {
						leftTemp = CalcOutputFloat(&leftFloatController, leftTarget - leftCurr*.95);
						rightTemp = CalcOutputFloat(&rightFloatController, rightTarget - rightCurr*.95);
				 }
#endif


#define ENABLE_IMU_ADJUST
#ifdef ENABLE_IMU_ADJUST

  				if (imu_correction_enabled)
  				{
  					HeadingError = RefHeading-FormatAngle(eulerData.h);
					integral = ((HeadingError + prevHeadingError)/2)*.01+prevIntegral;

	//				HeadingAdjust = .3*HeadingError*leftTemp;
					HeadingAdjust = 10*HeadingError + 5*integral;
//					if (LeftMotor.Dir == BackwardAction)
//						HeadingAdjust = -1*HeadingAdjust;
					if (leftTarget < 0)
						HeadingAdjust = -1*HeadingAdjust;

//					if fabs(HeadingAdjust) > 100

					leftTemp = leftTemp + HeadingAdjust;
					prevHeadingError = HeadingError;
					prevIntegral = integral;
  				}

  				if (integration_clear)
  				{
  					integral = 0;
					prevHeadingError = 0;
					prevIntegral = 0;
  				}
#endif

				LeftMotor.Dir = (leftTemp >= 0)? ForwardAction: BackwardAction;
		//		if(abs(leftTemp) > 160) leftTemp = 160; // Put this in control.c.  I think better??

				RightMotor.Dir = (rightTemp >= 0)? ForwardAction: BackwardAction;
		//		if(abs(rightTemp) > 160) rightTemp = 160; // Put this in control.c.  I think better??

				LeftMotor.currPWM = (uint8_t) abs(leftTemp);
				RightMotor.currPWM = (uint8_t) abs(rightTemp);


#ifdef CHECK_CALC_TIME
				 HAL_GPIO_WritePin(GPIOA, DEBUG_BIT0_Pin, GPIO_PIN_RESET);
#endif

				// Temporarily sending ASCII packet diffs - moved here since calculations needed for PWM
				//osMessagePut(PrintMsgBox, PrintDiffs, 0);
				osMessagePut(PrintMsgBox, SendPacket, 0);

				break;

			default:
				break;
			} // end switch
//			osMessagePut(PrintMsgBox, PWMstats, 0);

			SetMotor(&RightMotor);
			SetMotor(&LeftMotor);

		PrevWakeTime = CurrWakeTime;

		} //end if
	} // end for
} //end DriveTask

// Here we read the encoders and IMU every 10ms


void ReadSensorsTask(const void * unused)
{
	uint32_t PrevWakeTime;
	// Changed to 100ms for normal operation
	const uint32_t DelayTime = 10; //JMS
	char message[50];

	uint32_t enc_value = 0;


	// encoder init
	hspix = &hspi1;

	//left counter configuration
	counter_left.count_mode = QUADRX1;
	counter_left.running_mode = FREE_RUN;
	counter_left.index_mode = DISABLE_INDX;
	counter_left.clock_filter_mode = FILTER_1;
	counter_left.flag_mode = (CY_FLAG | BW_FLAG);
	counter_left.data_width = BYTE_4;
	counter_left.enable_counter = EN_CNTR;
	counter_left.pin = LEFT_CNT_CS_N_Pin;
	counter_left.port = LEFT_CNT_CS_N_GPIO_Port;
	counter_left.dtr_value = 0;
	counter_left.counter_value = 0;
	encoder_init(&counter_left);

	//right counter configuration
	counter_right.count_mode = QUADRX1;
	counter_right.running_mode = FREE_RUN;
	counter_right.index_mode = DISABLE_INDX;
	counter_right.clock_filter_mode = FILTER_1;
	counter_right.flag_mode = (CY_FLAG | BW_FLAG);
	counter_right.data_width = BYTE_4;
	counter_right.enable_counter = EN_CNTR;
	counter_right.pin = RIGHT_CNT_CS_N_Pin;
	counter_right.port = RIGHT_CNT_CS_N_GPIO_Port;
	counter_right.dtr_value = 0;
	counter_right.counter_value = 0;
	encoder_init(&counter_right);
	u8 accel_range_u8;

	// Configure IMU
	i2c_imu = &hi2c3;
	myBNO.bus_read = BNO055_I2C_bus_read;
	myBNO.bus_write = BNO055_I2C_bus_write;
	myBNO.delay_msec = osDelay;
	myBNO.dev_addr = BNO055_I2C_ADDR1;
	osDelay(1000);

	bno055_init(&myBNO);
	//bno055_set_operation_mode(BNO055_OPERATION_MODE_CONFIG);

	//bno055_get_accel_range(&accel_range_u8);
	//sprintf((char *)&message,"\r\naccel value: %d\r\n",accel_range_u8);
	//LOG_MSG(message);

	// Note, can't set this when in NDOF mode.
	//bno055_set_accel_range((u8)0x0);
	//bno055_get_accel_range(&accel_range_u8);
	//sprintf((char *)&message,"new accel value: %d\r\n",accel_range_u8);
	//LOG_MSG(message);
	//osDelay(5000);

#ifdef junk
	bno055_get_accel_range(&accel_range_u8);
	sprintf((char *)&message,"accel value: %d\r\n",accel_range_u8);
	LOG_MSG(message);

	bno055_get_accel_range(&accel_range_u8);
	sprintf((char *)&message,"accel value: %d\r\n",accel_range_u8);
	LOG_MSG(message);
	bno055_set_operation_mode(BNO055_OPERATION_MODE_CONFIG);
	bno055_set_accel_range(0);
	bno055_get_accel_range(&accel_range_u8);
	sprintf((char *)&message,"accel value: %d\r\n",accel_range_u8);
	LOG_MSG(message);
	osDelay(5000);
#endif

	bno055_set_operation_mode(BNO055_OPERATION_MODE_NDOF);
//	bno055_set_operation_mode(BNO055_OPERATION_MODE_AMG);

	bno055_convert_float_euler_hpr_deg(&eulerData);
	RefHeading = FormatAngle(eulerData.h);

	PrevWakeTime = osKernelSysTick();

	for (;;)
	{
		osDelayUntil(&PrevWakeTime, DelayTime);

		read_counter(&counter_right);
		read_counter(&counter_left);

//		enc_value=enc_value+100;
//		counter_right.counter_value = enc_value;
//		counter_left.counter_value = enc_value;

		RightMotor.prevCounter = RightMotor.currCounter;
		RightMotor.currCounter = counter_right.counter_value;
//		RightMotor.VelState = StaleData;
//		CalcVelocity(&RightMotor);

		LeftMotor.prevCounter = LeftMotor.currCounter;
		LeftMotor.currCounter = counter_left.counter_value;
//		LeftMotor.VelState = StaleData;
//		CalcVelocity(&LeftMotor);

//		osMessagePut(PrintMsgBox, PrintPID, 0);


//		osMessagePut(PrintMsgBox, PrintRightCounter, 0);
//		osMessagePut(PrintMsgBox, PrintLeftCounter, 0);
//		osMessagePut(PrintMsgBox, PrintCounters, 0);

#ifdef ENABLE_IMU
		bno055_convert_float_euler_hpr_deg(&eulerData);
		bno055_convert_float_linear_accel_xyz_msq(&accelData);
//		osMessagePut(PrintMsgBox, PrintIMU, 0);
#endif
//		osMessagePut(PrintMsgBox, PrintDiffs, 0);
//		osMessagePut(PrintMsgBox, SendPacket, 0);

		osMessagePut(DriveMsgBox, FeedBackAction, 0);

	}
}


// RampPilotTask: Automatically pilot the chair w/ a sine wave throttle input
// author: Jake Keller
//
// TODO(all): test run on wheelchair
//
void RampPilotTask(const void * unused)
{
//    osEvent os_event;
 
    while(1){
        osSignalWait(THREAD_ARM, osWaitForever);   // wait for trigger flag
        // stop motors
        LeftMotor.currPWM = 0;
        RightMotor.currPWM = 0;
        LeftMotor.Dir = ForwardAction;
        RightMotor.Dir = ForwardAction;
        SetMotor(&RightMotor);
        SetMotor(&LeftMotor);
        // check for a kill signal at the beginning of each step
        // .currPWM could be incremented directly (instead of using i),
        // but that risks runaway PWM if other tasks modify it during the loop
        // .Dir could be a problem as well, but that can be addressed later
        for(int i = 0;
        		(osSignalWait(THREAD_KILL, 0).status == osOK) && (i < RAMPMAX);
                i += RAMPSTEPSIZE){
            osDelay(RAMPSTEPDELAY);
            LeftMotor.currPWM = RightMotor.currPWM = i;
            SetMotor(&RightMotor);
            SetMotor(&LeftMotor);
        }
        for(int i = RAMPMAX;
        		(osSignalWait(THREAD_KILL, 0).status == osOK) && (i > 0);
                i -= RAMPSTEPSIZE){
            osDelay(RAMPSTEPDELAY);
            LeftMotor.currPWM = RightMotor.currPWM = i;
            SetMotor(&RightMotor);
            SetMotor(&LeftMotor);
        }
        // stop motors
        LeftMotor.currPWM = 0;
        RightMotor.currPWM = 0;
        SetMotor(&RightMotor);
        SetMotor(&LeftMotor);
    }

}

// RampPilotTask: Automatically pilot the chair w/ a sine wave throttle input
// author: Jonathan Service
//
// CURRENTLY UNTESTED!
// TODO(all): test run on wheelchair
//

void SinPilotTask(const void * unused)
{
	char message[50];
	char msg2[10];
	uint8_t delay = 10;
	int samples;

	//    osEvent os_event;
	int pwmVal = 0;

	    while(1){
	        osSignalWait(THREAD_ARM, osWaitForever);   // wait for trigger flag
	        //delay = 1;//(sinCtl[2] >= 33) ? 1 : 1.0/(sinCtl[2]/31.0);
	        samples = 10 /(sinCtl[2]*.01) + 1;
//	        strcpy(message, " Samples: ");
//			itoa(samples, msg2, 10);
//			strcat(message, msg2);
			//strcat(message, "\n\r");
//			LOG_MSG(message);
	        // stop motors
	        //LeftMotor.currPWM = 0;
	        //RightMotor.currPWM = 0;
	        //LeftMotor.Dir = ForwardAction;
	        //RightMotor.Dir = ForwardAction;
	        //SetMotor(&RightMotor);
	        //SetMotor(&LeftMotor);
	        // check for a kill signal at the beginning of each step
	        // .currPWM could be incremented directly (instead of using i),
	        // but that risks runaway PWM if other tasks modify it during the loop
	        // .Dir could be a problem as well, but that can be addressed later
	        for(int j = 0; j < sinCtl[3]; ++j){
	        	for(int i = 0;
					(osSignalWait(THREAD_KILL, 0).status == osOK) && (i < samples);
					++i){
					osDelay(delay);
					pwmVal =  sinCtl[0]*sin(2*3.14592*.01*i*sinCtl[2]/10) + sinCtl[1];
					if(pwmVal > 0)
					{
						LeftMotor.currPWM = RightMotor.currPWM = pwmVal;
						if(LeftMotor.Dir == BackwardAction)
						{
							LeftMotor.Dir = ForwardAction;
							RightMotor.Dir = ForwardAction;
						}
					} else
					{
						LeftMotor.currPWM = RightMotor.currPWM = -pwmVal;
						if(LeftMotor.Dir == ForwardAction)
						{
						   LeftMotor.Dir = BackwardAction;
						   RightMotor.Dir = BackwardAction;
						}
					}

					SetMotor(&RightMotor);
					SetMotor(&LeftMotor);
//					strcpy(message, " ");
//					itoa(pwmVal, msg2, 10);
//					strcat(message, msg2);
					//strcat(message, "\n\r");
//					LOG_MSG(message);

				}
//	        	LOG_MSG("\n\r");
				/*for(int i = 15;
					(osSignalWait(THREAD_KILL, 0).status == osOK) && (i > -1);
					--i){
					osDelay(delay);
					pwmVal = -sinCtl[0]*sinVals[i] + sinCtl[1];
					if(pwmVal > 0)
					{
						LeftMotor.currPWM = RightMotor.currPWM = pwmVal;
						if(LeftMotor.Dir == BackwardAction)
						{
							LeftMotor.Dir = ForwardAction;
							RightMotor.Dir = ForwardAction;
						}
					} else
					{
						LeftMotor.currPWM = RightMotor.currPWM = -pwmVal;
						if(LeftMotor.Dir == ForwardAction)
						{
						   LeftMotor.Dir = BackwardAction;
						   RightMotor.Dir = BackwardAction;
						}
					}
					SetMotor(&RightMotor);
					SetMotor(&LeftMotor);
					strcpy(message, " PWM: ");
					itoa(LeftMotor.currPWM, msg2, 10);
					strcat(message, msg2);
					//strcat(message, "\n\r");
					LOG_MSG(message);
				}
	        */}
//	        LOG_MSG("\n\r");
	        // stop motors
	        LeftMotor.currPWM = 0;
	        RightMotor.currPWM = 0;
	        SetMotor(&RightMotor);
	        SetMotor(&LeftMotor);
	    }
}
/**
  * @brief  Tx Transfer completed callback
  * @param  UartHandle: UART handle.
  * @note   This example shows a simple way to report end of DMA Tx transfer, and
  *         you can add your own implementation.
  * @retval None
  */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *UartHandle)
{
  /* Set transmission flag: trasfer complete*/

  TX_UartBusy = RESET;
#ifdef TXUART_BIT_CALLBACK
  HAL_GPIO_WritePin(DEBUG_BIT1_GPIO_Port, DEBUG_BIT1_Pin, GPIO_PIN_RESET);
#endif
}

/**
  * @brief  Rx Transfer completed callback
  * @param  UartHandle: UART handle
  * @note   This example shows a simple way to report end of DMA Rx transfer, and
  *         you can add your own implementation.
  * @retval None
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *UartHandle)
{
	/* Data ready in receive buffer */
	if (UartHandle->Instance == USART2)
	{

#ifdef RXUART_BIT
		HAL_GPIO_WritePin(DEBUG_BIT0_GPIO_Port, DEBUG_BIT0_Pin, GPIO_PIN_SET);
#endif

		osMessagePut(ReceiveMsgBox, RXcomplete, 0);
	}
//	RX_UartReady = SET;  // I don't think I need this now that we have mailboxes
}

/**
  * @brief  UART error callbacks
  * @param  UartHandle: UART handle
  * @note   This example shows a simple way to report transfer error, and you can
  *         add your own implementation.
  * @retval None
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *UartHandle)
{
    Error_Handler(); // error not callback
}


/**
 * @brief EXTI line detection callbacks
 * @param GPIO_Pin: Specifies the pins connected EXTI line
 * @retval None
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{

  //***********************************************
  // Find out which GPIO (button) generated the
  // interrupt and service it.
  //***********************************************
  switch (GPIO_Pin)
  {
  case RIGHT_CNT_INT_N_Pin:
  	read_str(&counter_right, &RightMotor.EncIntStatus);
  	clear(&counter_right, CLR_STR);

  	#ifdef EXTRA_DEBUG
  	if (RightMotor.EncIntStatus & CY_FLAG) // overflow
  		osMessagePut(PrintMsgBox, RightCarryInt, 0);
  	if (RightMotor.EncIntStatus & BW_FLAG) // underflow
  		osMessagePut(PrintMsgBox, RightBorrowInt, 0);
		osMessagePut(PrintMsgBox, RightStatus, 0);
#endif

  	break;
  case LEFT_CNT_INT_N_Pin:
  	read_str(&counter_left, &LeftMotor.EncIntStatus);
  	clear(&counter_left, CLR_STR);

  	#ifdef EXTRA_DEBUG
  	if (LeftMotor.EncIntStatus & CY_FLAG) // overflow
  		osMessagePut(PrintMsgBox, LeftCarryInt, 0);
  	if (LeftMotor.EncIntStatus & BW_FLAG) // underblow
  		osMessagePut(PrintMsgBox, LeftBorrowInt, 0);
		osMessagePut(PrintMsgBox, LeftStatus, 0);
#endif

		break;
  default:
	  break;
  }
}


void LOG_MSG(char *msg)
{
  HAL_StatusTypeDef HALstatus;

	// Make sure TX isn't already sending something
	while (TX_UartBusy == SET)
	{
	}

	TX_UartBusy = SET;

#ifdef TXUART_BIT_LOG
	HAL_GPIO_WritePin(DEBUG_BIT1_GPIO_Port, DEBUG_BIT1_Pin, GPIO_PIN_SET);
#endif

	while ((HALstatus=HAL_UART_Transmit_DMA(&huart2, (uint8_t *)msg, (uint16_t)(strlen(msg)))) == HAL_BUSY)
	{
//		HAL_GPIO_WritePin(DEBUG_BIT0_GPIO_Port, DEBUG_BIT0_Pin, GPIO_PIN_SET);
		osDelay(1);
	}

	if (HALstatus != HAL_OK)
	{
			Error_Handler();
	}
//	else
//		HAL_GPIO_WritePin(DEBUG_BIT0_GPIO_Port, DEBUG_BIT0_Pin, GPIO_PIN_RESET);
}

void BIN_MSG(uint8_t *msg, uint16_t length)
{
  HAL_StatusTypeDef HALstatus;

#ifdef TXUART_BIT
	HAL_GPIO_WritePin(DEBUG_BIT1_GPIO_Port, DEBUG_BIT1_Pin, GPIO_PIN_SET);
#endif

	// Make sure TX isn't already sending something
	while (TX_UartBusy == SET)
	{
	}
	TX_UartBusy = SET;

	// Disable RX IRQ so it doesn't get serviced until the transmit is finished
  HAL_NVIC_DisableIRQ(DMA1_Channel6_IRQn);

#ifdef TXUART_BIT_Disable_RX_IRQ
	HAL_GPIO_WritePin(DEBUG_BIT1_GPIO_Port, DEBUG_BIT1_Pin, GPIO_PIN_SET);
#endif

	while ((HALstatus=HAL_UART_Transmit_DMA(&huart2, msg, length)) == HAL_BUSY)
	{
		osDelay(1);
	}

#ifdef TXUART_BIT_Disable_RX_IRQ
	HAL_GPIO_WritePin(DEBUG_BIT1_GPIO_Port, DEBUG_BIT1_Pin, GPIO_PIN_RESET);
#endif

	HAL_NVIC_EnableIRQ(DMA1_Channel6_IRQn);

	if (HALstatus != HAL_OK)
	{
			Error_Handler();
	}

#ifdef TXUART_BIT
	HAL_GPIO_WritePin(DEBUG_BIT1_GPIO_Port, DEBUG_BIT1_Pin, GPIO_PIN_RESET);
#endif

}


//#define Motor_BIT
// Range of count is 0 to 160
//void SetMotor(side WheelSide, uint8_t PWM_value, direction Dir)
void SetMotor(struct Motor *MotorVals)
{
  TIM_OC_InitTypeDef sConfigOC;
  uint32_t TIM_CHANNEL_NUMBER = 0;

#ifdef Motor_BIT
	HAL_GPIO_WritePin(DEBUG_BIT0_GPIO_Port, DEBUG_BIT0_Pin, GPIO_PIN_SET);
#endif

	sConfigOC.OCMode = TIM_OCMODE_PWM1;
	sConfigOC.Pulse = MotorVals->currPWM;
	sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
	sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;

	if (MotorVals->Location == LeftSide)
		TIM_CHANNEL_NUMBER = TIM_CHANNEL_2;
	else   // Right side
		TIM_CHANNEL_NUMBER = TIM_CHANNEL_3;

	if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_NUMBER) != HAL_OK)
	{
	  Error_Handler();
	}

	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_NUMBER);

	if (MotorVals->Location == LeftSide)
	{
		// Forward is 1
		if (MotorVals->Dir == ForwardAction)
			HAL_GPIO_WritePin(MOTOR_CTRL_DIR_LEFT_GPIO_Port, MOTOR_CTRL_DIR_LEFT_Pin, GPIO_PIN_SET);
		else
			HAL_GPIO_WritePin(MOTOR_CTRL_DIR_LEFT_GPIO_Port, MOTOR_CTRL_DIR_LEFT_Pin, GPIO_PIN_RESET);
	}
	else // MotorVals->Location Right
	{
		// Forward is 1
		if (MotorVals->Dir == ForwardAction)
			HAL_GPIO_WritePin(MOTOR_CTRL_DIR_RIGHT_GPIO_Port, MOTOR_CTRL_DIR_RIGHT_Pin, GPIO_PIN_SET);
		else
			HAL_GPIO_WritePin(MOTOR_CTRL_DIR_RIGHT_GPIO_Port, MOTOR_CTRL_DIR_RIGHT_Pin, GPIO_PIN_RESET);
	}

#ifdef Motor_BIT
	HAL_GPIO_WritePin(DEBUG_BIT0_GPIO_Port, DEBUG_BIT0_Pin, GPIO_PIN_RESET);
#endif

}

void accelerate(struct Motor *MotorVals, uint8_t steps)
{
	if (MotorVals->Dir == ForwardAction)
	{
		MotorVals->currPWM = MotorVals->currPWM + steps;
		if (MotorVals->currPWM > 160)
			MotorVals->currPWM = 160;
	}
	else // backward
	{
		if (steps > MotorVals->currPWM)
		{
			MotorVals->currPWM = (steps - MotorVals->currPWM);
			MotorVals->Dir = ForwardAction;
		}
		else
			MotorVals->currPWM = MotorVals->currPWM - steps;
	}
}

void decelerate(struct Motor *MotorVals, uint8_t steps)
{
	if (MotorVals->Dir == BackwardAction)
	{
		MotorVals->currPWM = MotorVals->currPWM + steps;
		if (MotorVals->currPWM > 160)
			MotorVals->currPWM = 160;
	}
	else // Forward
	{
		if (steps > MotorVals->currPWM)
		{
			MotorVals->currPWM = (steps - MotorVals->currPWM);
			MotorVals->Dir = BackwardAction;
		}
		else
			MotorVals->currPWM = MotorVals->currPWM - steps;
	}
}



#define MAX_SPEED 1.78816 // 1.78816 meters per second is 4mph which needs to be checked
#define COUNTS_PER_PERIOD 160
// Simple open loop
// Velocity to PWM value
// velocity must be in meters per second
uint8_t Vel2PWM(float vel_in)
{
	float PWM_value;

	PWM_value = vel_in*(COUNTS_PER_PERIOD/MAX_SPEED);
	return((uint8_t)round(PWM_value));

}

float FormatAngle(float angle360)
{
	float angle180;

	if (angle360 > 180)
	{
		angle180 = angle360-360;
	}
	else
	{
		angle180 = angle360;
	}
	return(angle180);
}

#define TICKS_PER_ENCODER_REV 600
#define GEAR_RATIO 18
#define WHEEL_RADIUS 0.12446
void CalcVelocity(struct Motor *MotorVals)
{
	uint32_t EncodeDelta;
	const float deltaT = 0.100;
	const float METERS_PER_TICK = (2*M_PI*WHEEL_RADIUS)/(TICKS_PER_ENCODER_REV*GEAR_RATIO);  // 7.240789E-5

	if (MotorVals->VelState != GoodData)
	{
		EncodeDelta = MotorVals->currCounter - MotorVals->prevCounter;
		MotorVals->currVel = (((float)EncodeDelta/deltaT)*METERS_PER_TICK)*1000000; // sprintf doesn't work.  So this is micrometers/s
		MotorVals->VelState = GoodData;
	}
}

#define UINT32_MAX_VALUE 0xFFFFFFFF
void CalcEncDiff(struct Motor *MotorVals)
{
	if (MotorVals->EncIntStatus & CY_FLAG) // overflow
	{
		// This will be a positive value in CountDiff
		MotorVals->CountDiff = MotorVals->currCounter + (UINT32_MAX_VALUE - MotorVals->prevCounter) + 1;
		MotorVals->EncIntStatus = 0;
	}
	else if (MotorVals->EncIntStatus & BW_FLAG) // underflow
	{
		// Neg value in countdiff
		MotorVals->CountDiff = -((UINT32_MAX_VALUE - MotorVals->currCounter) + MotorVals->prevCounter + 1);
		MotorVals->EncIntStatus = 0;
	}
	else
	{
		MotorVals->CountDiff = MotorVals->currCounter - MotorVals->prevCounter;
	}
}

/* get encoder value
 *
 */
//currTime = HAL_GetTick();

#define hih
#ifdef hih
//Closed Loop PID controller for each wheel
//Let max u control be 160 for now.  Can adjust this later based on battery voltage
// Assume max speed is 4mph which is
#define Kp .5
#define Ki 0
#define Kd 0
#define MAX_DIFF 2469
#define MAX_PWM_COUNTS 160
void PID(uint32_t input, struct Motor *MotorVals)
{
	// Let's start with the desired encoder difference as the input
	// Assuming 4mph (1.788), This is a delta of 2469 ticks in 100ms
	// So 100% duty cycle PWM is 2469 input.
	// So scale error by 15.43 to get range from 0 to 160
	float curr_input, curr_error, integral, derivative;
	float deltaT = 0.100; // temporary.  Should get actual sysclock diff

	// Make sure we don't exceed max velocity.  Will need to test this.
	curr_input = input;
	if (curr_input > MAX_DIFF)
		curr_input = MAX_DIFF;

	// This is velocity error adjusted so that control output is value of count for PWM
	curr_error = (MAX_DIFF/MAX_PWM_COUNTS)*(curr_input - MotorVals->CountDiff);

	integral = ((curr_error + MotorVals->prevError)/2)*deltaT+MotorVals->prevIntegral;
	derivative = (curr_error - MotorVals->prevError)/deltaT;

	MotorVals->currU = (uint8_t)(Kp*curr_error + Ki*integral + Kd*derivative);

	if (MotorVals->currU > MAX_PWM_COUNTS)
		MotorVals->currU = MAX_PWM_COUNTS;
	else
		MotorVals->prevIntegral = integral; // Only do this if not saturated

	MotorVals->prevError = curr_error;

}
#endif

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used 
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{

  /* USER CODE BEGIN 5 */

//  char message[100];

	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);

#define JAKE1 // This is what was used for final
//#define JAKE2

//#define PID_CONSERVATIVE
//#define LETSOU1
//#define JAKE3
//#define JAKE4

#ifdef PID_CONSERVATIVE
	// Conservative controller
 	float num[2] = {0.0255, -.0074};
	float denom[2] = {1, -1};
	DefineControllerFloat(&leftFloatController, num, denom , 2, 2, 20, 90);
	DefineControllerFloat(&rightFloatController, num, denom, 2, 2, 20, 90);
#endif

#ifdef LETSOU1 // controller shaky
	float num[3] = {0.89947, -0.92519, 0.31164};
	float denom[3] = {1, -1.4584, 0.48222639};
	DefineControllerFloat(&leftFloatController, num, denom , 3, 3, 20, 90);
	DefineControllerFloat(&rightFloatController, num, denom, 3, 3, 20, 90);
#endif

#ifdef JAKE1
	float num[3] = {1, -0.4726, 0.1905};
	float denom[2] = {1, -0.9548};
	DefineControllerFloat(&leftFloatController, num, denom , 3, 2, 1, 90);
	DefineControllerFloat(&rightFloatController, num, denom, 3, 2, 1, 90);
#endif

#ifdef JAKE2
	float num[2] = {0.0101, -0.0098};
	float denom[3] = {1, -1.995,0.995};
	DefineControllerFloat(&leftFloatController, num, denom , 2, 3, 20, 90);
	DefineControllerFloat(&rightFloatController, num, denom, 2, 3, 20, 90);
#endif

#ifdef JAKE3
	float num[3] = {0.0060, -0.0001, -0.0052};
	float denom[4] = {1, -2.7214, 2.4622, -0.7408};
	DefineControllerFloat(&leftFloatController, num, denom , 3, 4, 20, 90);
	DefineControllerFloat(&rightFloatController, num, denom, 3, 4, 20, 90);
#endif

#ifdef JAKE4
	float num[3] = {0.0069, -0.0002, -0.006};
	float denom[4] = {1, -2.7214, 2.4622, -0.7408};
	DefineControllerFloat(&leftFloatController, num, denom , 3, 4, 20, 90);
	DefineControllerFloat(&rightFloatController, num, denom, 3, 4, 20, 90);
#endif

	/*leftFloatController.num[0] = -.0074; ; // numerator coefficient.  lower index is for further back in time
	leftFloatController.num[1] = 0.0255;   // This set is for the 10ms sampling time
//	leftFloatController.num[0] = 0.1551; ; // numerator coefficient.  lower index is for further back in time
//	leftFloatController.num[1] = 0.02548;  // This set is for the 100ms sampling time
	leftFloatController.denom[0] = -1;
	leftFloatController.denom[1] = 1;
	leftFloatController.numSize = 2;
	leftFloatController.denomSize = 2;
	leftFloatController.numOfLoops = 2;
	leftFloatController.maxChange = 20;

	rightFloatController.num[0] = -.0074; ;
	rightFloatController.num[1] = 0.0255;
//	rightFloatController.num[0] = 0.1551; ;
//	rightFloatController.num[1] = 0.02548;
	rightFloatController.denom[0] = -1;
	rightFloatController.denom[1] = 1;
	rightFloatController.numSize = 2;
	rightFloatController.denomSize = 2;
	rightFloatController.numOfLoops = 2;
	rightFloatController.maxChange = 20; */


//	osMessagePut(PrintMsgBox, SysStart, 0);

	osDelay(200);

  /* Infinite loop */
  for(;;)
  {
  	osDelay(1);

#ifdef TEST_ENC_COUNTER
    osDelay(10);

		read_counter(&counter_right);

		//get the total clicks from start
		//uint32_t right_total = counter_right.counter_value;

		//sprintf(message,"counter value %d\n\r",(int)left_total);
		strcpy(message, "Counter Value: ");
		itoa(counter_right.counter_value, msg2, 10);
		strcat(message, msg2);
		strcat(message, "\n\r");
		LOG_MSG(message);
#endif



//#define TEST_PWM
#ifdef TEST_PWM
  	uint8_t loopy = 0;

  	for (loopy=0;loopy<160;loopy++)
    {
//    	loopy++;
//    	if (loopy == 161)
//    		loopy = 0;

    	RightMotor.currPWM = 160-loopy;
    	RightMotor.Dir = ForwardAction;
    	LeftMotor.currPWM = loopy;
    	LeftMotor.Dir = ForwardAction;
    	SetMotor(&RightMotor);
    	SetMotor(&LeftMotor);
    	osDelay(100);
    }
#endif

//#define TEST_FLOAT_FUNCTION
#ifdef TEST_FLOAT_FUNCTION
  	strncpy(message,"Float: ",30);
  	strncat(message,_float_to_char(-9.1234568),10);
  	strncat(message,"\r\n",5);
  	LOG_MSG(message);
#endif

  }

  /* USER CODE END 5 */ 
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM2 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM2) {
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

#ifdef error_stuff
uint8_t bit_level = 1;

	osThreadTerminate(ReceiveTaskHandle);
	//osThreadTerminate(PrintTaskHandle); // Needs to stay enabled for this to work.  Why???
	osThreadTerminate(DriveTaskHandle);
	osThreadTerminate(ReadSensorsTaskHandle);
	osThreadTerminate(defaultTaskHandle);

  HAL_NVIC_DisableIRQ(DMA1_Channel6_IRQn);
  HAL_NVIC_DisableIRQ(DMA1_Channel7_IRQn);
  HAL_NVIC_DisableIRQ(EXTI9_5_IRQn);

	HAL_GPIO_WritePin(DEBUG_BIT0_GPIO_Port, DEBUG_BIT0_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(DEBUG_BIT1_GPIO_Port, DEBUG_BIT1_Pin, GPIO_PIN_SET);
#endif

#ifdef TOGGLE_ERROR
	while(1)
	{
		osDelay(1);

		if (bit_level)
		{
			HAL_GPIO_WritePin(DEBUG_BIT1_GPIO_Port, DEBUG_BIT1_Pin, GPIO_PIN_RESET);
			HAL_GPIO_WritePin(DEBUG_BIT0_GPIO_Port, DEBUG_BIT0_Pin, GPIO_PIN_RESET);
			bit_level = 0;
		}
		else
		{
			HAL_GPIO_WritePin(DEBUG_BIT1_GPIO_Port, DEBUG_BIT1_Pin, GPIO_PIN_SET);
			HAL_GPIO_WritePin(DEBUG_BIT0_GPIO_Port, DEBUG_BIT0_Pin, GPIO_PIN_SET);
			bit_level = 1;
		}
	}
#endif

//	HAL_GPIO_WritePin(DEBUG_BIT0_GPIO_Port, DEBUG_BIT0_Pin, GPIO_PIN_SET);
//	LOG_MSG("error\r\n");
	NVIC_SystemReset();  // This is failsafe in case system errors out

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
void assert_failed(char *file, uint32_t line)
{ 
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     tex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
