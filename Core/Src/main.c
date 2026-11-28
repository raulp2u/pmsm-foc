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
#include "arm_math.h"
#include <math.h>
#include <stdatomic.h>
#include <stdbool.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define CPU_HZ 150000000u
#define PWM_HZ 20000u
#define PWM_PERIOD_S (1.0f / PWM_HZ)
#define PWM_ARR (CPU_HZ / (2u * PWM_HZ))
#define PWM_ADC_CCR (PWM_ARR * 95u / 100u)
#define PWM_DUTY_MAX (PWM_ARR * 90u / 100u)
#define PWM_DUTY_MIN (PWM_ARR - PWM_DUTY_MAX)
#define PWM_POINTS 10u
#define CURRENT_SAMPLES 5u
#define SPEED_DIVIDER 10u
#define CURRENT_PERIOD_S (PWM_POINTS * PWM_PERIOD_S)
#define SPEED_PERIOD_S (SPEED_DIVIDER * CURRENT_PERIOD_S)
/* Current ADC channels are rank 1 on both converters. Sampling time is
 * 2.5 ADCCLK cycles at HCLK/4, plus the timer time from ARR to CCR4. */
#define ADC_APERTURE_S ((PWM_ARR - PWM_ADC_CCR + 10.0f) / CPU_HZ)
#define OFFSET_CAL_SAMPLES 8192u
#define ALIGN_CYCLES (2u * PWM_HZ / PWM_POINTS)
#define MIN_BUS_V 12.0f
#define CURRENT_SCALE (-(3.3f / 4095.0f) / 0.02f)
#define BUS_SCALE ((3.3f / 4095.0f) * 21.6f)
#define PI_RAD 3.14159265f
#define TWO_PI (2.0f * PI_RAD)
#define SQRT3_DIV_3 0.57735027f
#define SQRT3_DIV_2 0.86602540f
#define MOTOR_R 0.138f
#define MOTOR_L 0.0001f
#define MOTOR_SPEED_MAX 789.2083f  /* Electrical rad/s at the 50 V design point. */
#define IF_ACCEL 5.0f
#define FOC_ACCEL 20.0f
#define ALIGN_CURRENT_A 2.0f
#define ALIGN_SLEW_A_S 10.0f
#define ID_SLEW_A_S 2.0f
#define IQ_SLEW_A_S 20.0f
#define IQ_REF_LIMIT_A 3.0f
#define BEMF_CAPTURE_V 1.0f
#define BEMF_FILTER_TAU_S 0.00530516f /* 30 Hz nominal. */
#define CAPTURE_CYCLES (PWM_HZ / PWM_POINTS / 10u)
#define MEASUREMENT_LEAD_S ((PWM_POINTS - CURRENT_SAMPLES + 1u) * PWM_PERIOD_S - ADC_APERTURE_S)
#define PLL_KP 220.0f
#define PLL_KI 24700.0f
#define PLL_SPEED_MAX 2000.0f
#define SPEED_FILTER_HZ 80.0f

_Static_assert(CPU_HZ % (2u * PWM_HZ) == 0, "TIM1 requires an integer period");
_Static_assert(ATOMIC_BOOL_LOCK_FREE == 2, "PWM flags must be lock-free");

enum { ADC1_DONE = 1u, ADC2_DONE = 2u, ADC_DONE = ADC1_DONE | ADC2_DONE };

typedef struct {
    uint16_t a, b, c;
    float theta_adc;
} PwmPoint;

typedef struct {
    PwmPoint point[PWM_POINTS];
    bool enable;
} PwmBlock;

typedef struct {
    uint16_t iv, iw, bus;
    float theta;
    uint32_t period;
    uint32_t duty_total_a, duty_total_b, duty_total_c;
} CurrentSample;

typedef struct {
    float kp, ki, integral;
} PIController;

typedef enum { DRIVE_OFF, DRIVE_ALIGN, DRIVE_RAMP, DRIVE_FOC } DriveMode;
typedef enum { FAULT_NONE, FAULT_PWM_TIMING, FAULT_ADC, FAULT_CONTROL_LATE } DriveFault;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;
DMA_HandleTypeDef hdma_adc1;
DMA_HandleTypeDef hdma_adc2;

DAC_HandleTypeDef hdac1;

UART_HandleTypeDef hlpuart1;

OPAMP_HandleTypeDef hopamp1;
OPAMP_HandleTypeDef hopamp2;

TIM_HandleTypeDef htim1;

/* USER CODE BEGIN PV */
static _Alignas(uint32_t) volatile uint16_t adc1_buffer[1];
static _Alignas(uint32_t) volatile uint16_t adc2_buffer[2];
static volatile uint8_t adc_done;
static uint32_t offset_sum_v, offset_sum_w, offset_count;
static float offset_v, offset_w;

static PwmBlock pwm_blocks[2];
static uint8_t pwm_bank;
static atomic_bool pwm_ready;
static PwmPoint active_point, staged_point;
static bool staged_enable;
static uint32_t pwm_period, last_update_cycles;
static volatile bool timer_started;
static uint32_t duty_total_a, duty_total_b, duty_total_c;
static volatile uint8_t pwm_slot = PWM_POINTS - 1u;

static CurrentSample current_blocks[2][CURRENT_SAMPLES];
static uint8_t current_write_bank, current_read_bank;
static atomic_bool current_ready;
static volatile bool offset_ready, pwm_started;
static volatile DriveFault drive_fault;
static uint32_t control_deadline_cycles;
static uint32_t current_deadlines[2];

static DriveMode drive_mode;
static uint16_t align_cycles, capture_cycles;
static uint8_t speed_divider;
static float open_theta, open_omega, speed_cmd;
static float id_ref, iq_ref, iq_target;
static float pll_theta, pll_omega, pll_integral;
static float bemf_magnitude;
static float speed_filter_alpha;
static volatile float speed_feedback;
static float est_alpha, est_beta, derivative_alpha, derivative_beta;
static bool previous_valid;
static CurrentSample previous_sample;
static PIController pi_d = {0.0237f, 45.8f, 0.0f};
static PIController pi_q = {0.0328f, 45.8f, 0.0f};
static PIController pi_speed = {0.1f, 0.05f, 0.0f};

/* Debugger setpoint in electrical rad/s. The original hardware has no
 * documented steering-wheel control protocol. LPUART stays available. */
volatile float wref = MOTOR_SPEED_MAX;
volatile float id, iq, vbus;
volatile uint32_t control_max_cycles, control_speed_max_cycles;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM1_Init(void);
static void MX_ADC2_Init(void);
static void MX_OPAMP1_Init(void);
static void MX_OPAMP2_Init(void);
static void MX_ADC1_Init(void);
static void MX_LPUART1_UART_Init(void);
static void MX_DAC1_Init(void);
/* USER CODE BEGIN PFP */
static void start_pipeline(void);
static void run_control(void);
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
  MX_TIM1_Init();
  MX_ADC2_Init();
  MX_OPAMP1_Init();
  MX_OPAMP2_Init();
  MX_ADC1_Init();
  MX_LPUART1_UART_Init();
  MX_DAC1_Init();
  /* USER CODE BEGIN 2 */
  start_pipeline();
/* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    run_control();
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 75;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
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
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T1_TRGO;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_VOPAMP1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief ADC2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */

  /* USER CODE END ADC2_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC2_Init 1 */

  /* USER CODE END ADC2_Init 1 */

  /** Common config
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.GainCompensation = 0;
  hadc2.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SEQ_CONV;
  hadc2.Init.LowPowerAutoWait = DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.NbrOfConversion = 2;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T1_TRGO;
  hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc2.Init.DMAContinuousRequests = ENABLE;
  hadc2.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc2.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_VOPAMP2;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_15;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

}

/**
  * @brief DAC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC1_Init(void)
{

  /* USER CODE BEGIN DAC1_Init 0 */

  /* USER CODE END DAC1_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC1_Init 1 */

  /* USER CODE END DAC1_Init 1 */

  /** DAC Initialization
  */
  hdac1.Instance = DAC1;
  if (HAL_DAC_Init(&hdac1) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT1 config
  */
  sConfig.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_AUTOMATIC;
  sConfig.DAC_DMADoubleDataMode = DISABLE;
  sConfig.DAC_SignedFormat = DISABLE;
  sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfig.DAC_Trigger = DAC_TRIGGER_NONE;
  sConfig.DAC_Trigger2 = DAC_TRIGGER_NONE;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_EXTERNAL;
  sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT2 config
  */
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC1_Init 2 */

  /* USER CODE END DAC1_Init 2 */

}

/**
  * @brief LPUART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_LPUART1_UART_Init(void)
{

  /* USER CODE BEGIN LPUART1_Init 0 */

  /* USER CODE END LPUART1_Init 0 */

  /* USER CODE BEGIN LPUART1_Init 1 */

  /* USER CODE END LPUART1_Init 1 */
  hlpuart1.Instance = LPUART1;
  hlpuart1.Init.BaudRate = 209700;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_8B;
  hlpuart1.Init.StopBits = UART_STOPBITS_1;
  hlpuart1.Init.Parity = UART_PARITY_NONE;
  hlpuart1.Init.Mode = UART_MODE_TX_RX;
  hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hlpuart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  hlpuart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  hlpuart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&hlpuart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&hlpuart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LPUART1_Init 2 */

  /* USER CODE END LPUART1_Init 2 */

}

/**
  * @brief OPAMP1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_OPAMP1_Init(void)
{

  /* USER CODE BEGIN OPAMP1_Init 0 */

  /* USER CODE END OPAMP1_Init 0 */

  /* USER CODE BEGIN OPAMP1_Init 1 */

  /* USER CODE END OPAMP1_Init 1 */
  hopamp1.Instance = OPAMP1;
  hopamp1.Init.PowerMode = OPAMP_POWERMODE_NORMALSPEED;
  hopamp1.Init.Mode = OPAMP_PGA_MODE;
  hopamp1.Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_IO0;
  hopamp1.Init.InternalOutput = ENABLE;
  hopamp1.Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
  hopamp1.Init.PgaConnect = OPAMP_PGA_CONNECT_INVERTINGINPUT_NO;
  hopamp1.Init.PgaGain = OPAMP_PGA_GAIN_2_OR_MINUS_1;
  hopamp1.Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
  if (HAL_OPAMP_Init(&hopamp1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN OPAMP1_Init 2 */

  /* USER CODE END OPAMP1_Init 2 */

}

/**
  * @brief OPAMP2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_OPAMP2_Init(void)
{

  /* USER CODE BEGIN OPAMP2_Init 0 */

  /* USER CODE END OPAMP2_Init 0 */

  /* USER CODE BEGIN OPAMP2_Init 1 */

  /* USER CODE END OPAMP2_Init 1 */
  hopamp2.Instance = OPAMP2;
  hopamp2.Init.PowerMode = OPAMP_POWERMODE_NORMALSPEED;
  hopamp2.Init.Mode = OPAMP_PGA_MODE;
  hopamp2.Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_IO1;
  hopamp2.Init.InternalOutput = ENABLE;
  hopamp2.Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
  hopamp2.Init.PgaConnect = OPAMP_PGA_CONNECT_INVERTINGINPUT_NO;
  hopamp2.Init.PgaGain = OPAMP_PGA_GAIN_2_OR_MINUS_1;
  hopamp2.Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
  if (HAL_OPAMP_Init(&hopamp2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN OPAMP2_Init 2 */

  /* USER CODE END OPAMP2_Init 2 */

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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
  htim1.Init.Period = PWM_ARR;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_OC4REF;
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
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_ENABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 20;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.BreakAFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.Break2AFMode = TIM_BREAK_AFMODE_INPUT;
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
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  /* DMA1_Channel2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);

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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);

  /*Configure GPIO pins : PB10 PB3 PB4 PB5
                           PB6 */
  GPIO_InitStruct.Pin = GPIO_PIN_10|GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5
                          |GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PB12 */
  GPIO_InitStruct.Pin = GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PA15 */
  GPIO_InitStruct.Pin = GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
static float clamp(float value, float minimum, float maximum)
{
    return fminf(fmaxf(value, minimum), maximum);
}

static float wrap_angle(float angle)
{
    if (angle >= TWO_PI) return angle - TWO_PI;
    if (angle < 0.0f) return angle + TWO_PI;
    return angle;
}

static void latch_fault(DriveFault fault)
{
    if (drive_fault == FAULT_NONE) drive_fault = fault;
    CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
}

static void start_pipeline(void)
{
    if (HAL_OPAMP_Start(&hopamp1) != HAL_OK || HAL_OPAMP_Start(&hopamp2) != HAL_OK)
        Error_Handler();
    HAL_Delay(1u);
    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK ||
        HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK)
        Error_Handler();

    if (HAL_DAC_Start(&hdac1, DAC_CHANNEL_1) != HAL_OK ||
        HAL_DAC_Start(&hdac1, DAC_CHANNEL_2) != HAL_OK ||
        HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc1_buffer, 1u) != HAL_OK ||
        HAL_ADC_Start_DMA(&hadc2, (uint32_t *)adc2_buffer, 2u) != HAL_OK)
        Error_Handler();
    __HAL_DMA_DISABLE_IT(&hdma_adc1, DMA_IT_HT);
    __HAL_DMA_DISABLE_IT(&hdma_adc2, DMA_IT_HT);

    for (uint8_t bank = 0u; bank < 2u; ++bank)
        for (uint8_t k = 0u; k < PWM_POINTS; ++k)
            pwm_blocks[bank].point[k] = (PwmPoint){PWM_ARR/2u, PWM_ARR/2u, PWM_ARR/2u, 0.0f};
    staged_point = pwm_blocks[0].point[0];

    TIM1->CCR1 = staged_point.a;
    TIM1->CCR2 = staged_point.b;
    TIM1->CCR3 = staged_point.c;
    SET_BIT(TIM1->CCMR2, TIM_CCMR2_OC4PE);
    TIM1->CCR4 = PWM_ADC_CCR;
    TIM1->RCR = 0u;
    TIM1->EGR = TIM_EGR_UG; /* Load preloads while CEN and MOE are clear. */
    TIM1->CNT = 0u;
    TIM1->CCER |= TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E |
                  TIM_CCER_CC2NE | TIM_CCER_CC3E | TIM_CCER_CC3NE;

    speed_filter_alpha = 1.0f - expf(-TWO_PI * SPEED_FILTER_HZ * CURRENT_PERIOD_S);

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    HAL_NVIC_SetPriority(TIM1_UP_TIM16_IRQn, 0u, 0u);
    HAL_NVIC_EnableIRQ(TIM1_UP_TIM16_IRQn);
    HAL_NVIC_SetPriority(ADC1_2_IRQn, 1u, 0u);
    HAL_NVIC_EnableIRQ(ADC1_2_IRQn);

    /* RM0440: write odd RCR after CEN for update on overflow (CNT=ARR).
     * Start with RCR=0 in the internal counter so the first top updates. */
    __disable_irq();
    TIM1->SR = 0u;
    TIM1->DIER = TIM_DIER_UIE;
    SET_BIT(TIM1->CR1, TIM_CR1_CEN);
    TIM1->RCR = 1u;
    __enable_irq();
}

/* Called just after the hardware transfers CCR1-3 at CNT=ARR. */
void Drive_TimerUpdate(void)
{
    const uint32_t now = DWT->CYCCNT;
    if (drive_fault != FAULT_NONE) return;
    if ((TIM1->CR1 & TIM_CR1_DIR) == 0u ||
        (timer_started && now - last_update_cycles > CPU_HZ / PWM_HZ * 3u / 2u))
    {
        latch_fault(FAULT_PWM_TIMING);
        return;
    }
    const bool adc_expected = !pwm_started || pwm_slot < CURRENT_SAMPLES;
    if (timer_started && adc_done != (adc_expected ? ADC_DONE : 0u))
    {
        latch_fault(FAULT_ADC);
        return;
    }

    timer_started = true;
    last_update_cycles = now;
    ++pwm_period;
    adc_done = 0u;
    pwm_slot = (uint8_t)((pwm_slot + 1u) % PWM_POINTS);
    duty_total_a += active_point.a;
    duty_total_b += active_point.b;
    duty_total_c += active_point.c;
    active_point = staged_point;

    if (pwm_slot == 0u)
    {
        if (atomic_load_explicit(&current_ready, memory_order_acquire))
        {
            latch_fault(FAULT_CONTROL_LATE);
            return;
        }
        pwm_started = offset_ready;
        control_deadline_cycles = now + (PWM_POINTS - 1u) * (CPU_HZ / PWM_HZ);
        if (pwm_started && staged_enable)
            SET_BIT(TIM1->BDTR, TIM_BDTR_MOE);
        else
            CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
    }
    if (!pwm_started) return;

    const bool swap = pwm_slot == PWM_POINTS - 1u;
    if (swap)
    {
        if (!atomic_load_explicit(&pwm_ready, memory_order_acquire))
        {
            latch_fault(FAULT_CONTROL_LATE);
            return;
        }
        pwm_bank ^= 1u;
    }
    const uint8_t next_slot = swap ? 0u : pwm_slot + 1u;
    const PwmPoint *next = &pwm_blocks[pwm_bank].point[next_slot];
    staged_point = *next;
    staged_enable = pwm_blocks[pwm_bank].enable;
    TIM1->CCR1 = next->a;
    TIM1->CCR2 = next->b;
    TIM1->CCR3 = next->c;
    /* PWM1 OC4REF rises on the down-count at CCR4. A zero-width
     * compare keeps OC4REF inactive for the unsampled half of the block. */
    TIM1->CCR4 = next_slot < CURRENT_SAMPLES ? PWM_ADC_CCR : 0u;
    if (swap) atomic_store_explicit(&pwm_ready, false, memory_order_release);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *adc)
{
    if (drive_fault != FAULT_NONE || !timer_started) return;
    if (pwm_started && pwm_slot >= CURRENT_SAMPLES)
    {
        latch_fault(FAULT_ADC);
        return;
    }
    const uint8_t done = adc->Instance == ADC1 ? ADC1_DONE : ADC2_DONE;
    if ((adc_done & done) != 0u)
    {
        latch_fault(FAULT_ADC);
        return;
    }
    /* Both DMA IRQs have the same priority. Only the second one consumes
     * the two staging buffers for this PWM period. Keep the mask incomplete
     * until all copies are done so TIM1 detects a late ADC callback. */
    const uint8_t completed = adc_done | done;
    if (completed != ADC_DONE)
    {
        adc_done = completed;
        return;
    }

    if (!offset_ready)
    {
        offset_sum_v += adc2_buffer[0];
        offset_sum_w += adc1_buffer[0];
        if (++offset_count == OFFSET_CAL_SAMPLES)
        {
            offset_v = (float)offset_sum_v / OFFSET_CAL_SAMPLES;
            offset_w = (float)offset_sum_w / OFFSET_CAL_SAMPLES;
            offset_ready = true;
        }
    }
    else if (pwm_started && pwm_slot < CURRENT_SAMPLES)
    {
        CurrentSample *sample = &current_blocks[current_write_bank][pwm_slot];
        *sample = (CurrentSample){
            .iv = adc2_buffer[0], .iw = adc1_buffer[0], .bus = adc2_buffer[1],
            .theta = active_point.theta_adc, .period = pwm_period,
            .duty_total_a = duty_total_a, .duty_total_b = duty_total_b, .duty_total_c = duty_total_c
        };
        if (pwm_slot == CURRENT_SAMPLES - 1u)
        {
            current_deadlines[current_write_bank] = control_deadline_cycles;
            current_write_bank ^= 1u;
            atomic_store_explicit(&current_ready, true, memory_order_release);
        }
    }
    adc_done = completed;
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *adc)
{
    (void)adc;
    latch_fault(FAULT_ADC);
}

static float run_pi(PIController *pi, float error, float interval, float limit)
{
    const float prop = pi->kp * error;
    const float integral = clamp(pi->integral + pi->ki * interval * error, -limit, limit);
    const float output = prop + integral;
    if ((output <= limit || error < 0.0f) && (output >= -limit || error > 0.0f))
        pi->integral = integral;
    return clamp(prop + pi->integral, -limit, limit);
}

/* The observer runs on the batch, using the actual interval between samples.
 * Duty sums include the unsampled half of the cycle. The voltage model uses
 * the measured bus and ideal PWM duties, with no dead-time correction. */
static bool update_observer(const CurrentSample *sample, float alpha, float beta, float bus)
{
    if (!previous_valid)
    {
        est_alpha = alpha;
        est_beta = beta;
        previous_sample = *sample;
        previous_valid = true;
        return false;
    }

    const uint32_t periods = sample->period - previous_sample.period;
    const float dt = periods * PWM_PERIOD_S;
    /* Both sample instants are in the 000 window just after the top.
     * The omitted/added fractions of a PWM period contribute zero voltage. */
    const float count_scale = 1.0f / ((float)periods * PWM_ARR);
    const float a = (float)(sample->duty_total_a - previous_sample.duty_total_a) * count_scale;
    const float b = (float)(sample->duty_total_b - previous_sample.duty_total_b) * count_scale;
    const float c = (float)(sample->duty_total_c - previous_sample.duty_total_c) * count_scale;
    const float alpha_gain = 0.01f * (dt / 0.0001f);
    const float beta_gain = alpha_gain * alpha_gain;
    const float alpha_pred = est_alpha + derivative_alpha * dt;
    const float beta_pred = est_beta + derivative_beta * dt;
    est_alpha = alpha_pred + alpha_gain * (alpha - alpha_pred);
    est_beta = beta_pred + alpha_gain * (beta - beta_pred);
    derivative_alpha += (beta_gain / dt) * (alpha - alpha_pred);
    derivative_beta += (beta_gain / dt) * (beta - beta_pred);

    const float emf_alpha = bus * (2.0f*a - b - c) / 3.0f -
                            MOTOR_R * est_alpha - MOTOR_L * derivative_alpha;
    const float emf_beta = bus * SQRT3_DIV_3 * (b - c) -
                           MOTOR_R * est_beta - MOTOR_L * derivative_beta;
    const float theta_mid = wrap_angle(pll_theta + 0.5f * pll_omega * dt);
    const float sin_theta = arm_sin_f32(theta_mid);
    const float cos_theta = arm_cos_f32(theta_mid);
    const float emf_d = emf_alpha * cos_theta + emf_beta * sin_theta;
    const float emf_q = emf_beta * cos_theta - emf_alpha * sin_theta;
    /* Existing startup is forward-only. A positive q-axis BEMF indicates
     * the forward lock branch. For this convention the PLL error is -emf_d. */
    const float magnitude = sqrtf(emf_alpha * emf_alpha + emf_beta * emf_beta);
    bemf_magnitude += (dt / (BEMF_FILTER_TAU_S + dt)) * (magnitude - bemf_magnitude);
    const float error = -emf_d / fmaxf(magnitude, 0.75f);
    pll_integral = clamp(pll_integral + PLL_KI * error * dt, 0.0f, PLL_SPEED_MAX);
    pll_omega = clamp(PLL_KP * error + pll_integral, 0.0f, PLL_SPEED_MAX);
    pll_theta = wrap_angle(pll_theta + pll_omega * dt);
    previous_sample = *sample;
    return emf_q > 0.5f && fabsf(emf_d) < 0.3f * emf_q;
}

static void current_alpha_beta(const CurrentSample *sample, float *alpha, float *beta)
{
    const float iv = (sample->iv - offset_v) * CURRENT_SCALE;
    const float iw = (sample->iw - offset_w) * CURRENT_SCALE;
    *alpha = -iv - iw;
    *beta = SQRT3_DIV_3 * (iv - iw);
}

static PwmPoint modulate(float alpha, float beta, float counts_per_volt, float theta_adc)
{
    const float a = alpha;
    const float b = -0.5f * alpha + SQRT3_DIV_2 * beta;
    const float c = -0.5f * alpha - SQRT3_DIV_2 * beta;
    const float common = -0.5f * (fmaxf(a, fmaxf(b, c)) + fminf(a, fminf(b, c)));
    const float center = 0.5f * PWM_ARR + 0.5f;
    return (PwmPoint){
        (uint16_t)clamp(center + (a + common) * counts_per_volt, PWM_DUTY_MIN, PWM_DUTY_MAX),
        (uint16_t)clamp(center + (b + common) * counts_per_volt, PWM_DUTY_MIN, PWM_DUTY_MAX),
        (uint16_t)clamp(center + (c + common) * counts_per_volt, PWM_DUTY_MIN, PWM_DUTY_MAX),
        theta_adc
    };
}

static void reset_controller(void)
{
    open_theta = open_omega = pll_theta = pll_omega = pll_integral = 0.0f;
    derivative_alpha = derivative_beta = speed_feedback = bemf_magnitude = 0.0f;
    previous_valid = false;
    align_cycles = speed_divider = capture_cycles = 0u;
    id_ref = iq_ref = iq_target = speed_cmd = 0.0f;
    pi_d.integral = pi_q.integral = pi_speed.integral = 0.0f;
}

static void seed_foc(const CurrentSample *samples, float pll_next, float slip, float bus,
                     float *vd_cmd, float *vq_cmd)
{
    float sum_d = 0.0f, sum_q = 0.0f;
    for (uint8_t k = 0u; k < CURRENT_SAMPLES; ++k)
    {
        float alpha, beta;
        current_alpha_beta(&samples[k], &alpha, &beta);
        const float theta = pll_theta - (CURRENT_SAMPLES - 1u - k) * PWM_PERIOD_S * speed_feedback;
        const float sine = arm_sin_f32(theta);
        const float cosine = arm_cos_f32(theta);
        sum_d += alpha * cosine + beta * sine;
        sum_q += beta * cosine - alpha * sine;
    }
    id = sum_d / CURRENT_SAMPLES;
    iq = sum_q / CURRENT_SAMPLES;

    id_ref = ALIGN_CURRENT_A * arm_cos_f32(slip);
    iq_target = iq_ref = ALIGN_CURRENT_A * arm_sin_f32(slip);
    speed_divider = 0u;
    speed_cmd = open_omega;
    pi_speed.integral = clamp(iq_ref - pi_speed.kp * (speed_cmd - speed_feedback),
                              -IQ_REF_LIMIT_A, IQ_REF_LIMIT_A);

    /* The last point in the active block will be applied before the handoff.
     * Express its voltage in the new frame and preload both PI integrators. */
    const PwmPoint last = pwm_blocks[pwm_bank].point[PWM_POINTS - 1u];
    const float volts_per_count = bus / PWM_ARR;
    const float alpha = (2.0f * last.a - last.b - last.c) * (volts_per_count / 3.0f);
    const float beta = ((float)last.b - last.c) * (volts_per_count * SQRT3_DIV_3);
    const float sine = arm_sin_f32(pll_next);
    const float cosine = arm_cos_f32(pll_next);
    *vd_cmd = alpha * cosine + beta * sine;
    *vq_cmd = beta * cosine - alpha * sine;
    pi_d.integral = *vd_cmd - pi_d.kp * (id_ref - id);
    pi_q.integral = *vq_cmd - pi_q.kp * (iq_ref - iq);
}

static void generate_pwm_block(PwmBlock *next, float vd_cmd, float vq_cmd, float bus)
{
    next->enable = drive_mode != DRIVE_OFF;
    if (!next->enable)
    {
        for (uint8_t k = 0u; k < PWM_POINTS; ++k)
            next->point[k] = (PwmPoint){PWM_ARR/2u, PWM_ARR/2u, PWM_ARR/2u, 0.0f};
        return;
    }

    const bool closed_loop = drive_mode == DRIVE_FOC;
    const float omega = closed_loop ? speed_feedback : open_omega;
    const float theta = closed_loop ? wrap_angle(pll_theta + omega * MEASUREMENT_LEAD_S) : open_theta;
    const float angle_step = omega * PWM_PERIOD_S;
    const float sample_offset = omega * ADC_APERTURE_S;
    const float counts_per_volt = PWM_ARR / bus;

    float alpha, beta;
    arm_inv_park_f32(vd_cmd, vq_cmd, &alpha, &beta, arm_sin_f32(theta), arm_cos_f32(theta));
    const float step_sine = arm_sin_f32(angle_step);
    const float step_cosine = arm_cos_f32(angle_step);
    float theta_adc = wrap_angle(theta + sample_offset);
    for (uint8_t k = 0u; k < PWM_POINTS; ++k)
    {
        next->point[k] = modulate(alpha, beta, counts_per_volt, theta_adc);
        const float next_alpha = alpha * step_cosine - beta * step_sine;
        beta = alpha * step_sine + beta * step_cosine;
        alpha = next_alpha;
        theta_adc = wrap_angle(theta_adc + angle_step);
    }
    if (!closed_loop)
        open_theta = wrap_angle(theta + PWM_POINTS * angle_step);
}

static void run_control(void)
{
    if (drive_fault != FAULT_NONE || !atomic_load_explicit(&current_ready, memory_order_acquire))
        return;
    const uint32_t started = DWT->CYCCNT;
    const uint32_t deadline = current_deadlines[current_read_bank];
    const CurrentSample *samples = current_blocks[current_read_bank];
    float sum_d = 0.0f, sum_q = 0.0f, sum_bus = 0.0f;
    float vd_cmd = 0.0f, vq_cmd = 0.0f;
    bool speed_step = false, pll_locked = false, handoff = false;

    for (uint8_t k = 0u; k < CURRENT_SAMPLES; ++k)
    {
        const CurrentSample *sample = &samples[k];
        float alpha, beta;
        current_alpha_beta(sample, &alpha, &beta);
        const float bus = sample->bus * BUS_SCALE;
        const float sine = arm_sin_f32(sample->theta);
        const float cosine = arm_cos_f32(sample->theta);
        sum_d += alpha * cosine + beta * sine;
        sum_q += beta * cosine - alpha * sine;
        sum_bus += bus;
        if (drive_mode == DRIVE_RAMP || drive_mode == DRIVE_FOC)
            pll_locked = update_observer(sample, alpha, beta, bus);
    }
    id = sum_d / CURRENT_SAMPLES;
    iq = sum_q / CURRENT_SAMPLES;
    const float bus = sum_bus / CURRENT_SAMPLES;
    vbus = bus;
    speed_feedback += speed_filter_alpha * (pll_integral - speed_feedback);
    const float speed_target = clamp(wref, 0.0f, MOTOR_SPEED_MAX);

    if (bus < MIN_BUS_V)
    {
        if (drive_mode != DRIVE_OFF)
        {
            CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
            drive_mode = DRIVE_OFF;
            reset_controller();
        }
    }
    else if (drive_mode == DRIVE_OFF)
    {
        reset_controller();
        drive_mode = DRIVE_ALIGN;
    }
    else if (drive_mode == DRIVE_ALIGN && ++align_cycles >= ALIGN_CYCLES)
    {
        drive_mode = DRIVE_RAMP;
    }

    if (drive_mode == DRIVE_ALIGN || drive_mode == DRIVE_RAMP)
    {
        id_ref = fminf(ALIGN_CURRENT_A, id_ref + ALIGN_SLEW_A_S * CURRENT_PERIOD_S);
        if (drive_mode == DRIVE_RAMP)
        {
            open_omega = fminf(open_omega + IF_ACCEL * CURRENT_PERIOD_S, speed_target);
            const float pll_next = wrap_angle(pll_theta + speed_feedback * MEASUREMENT_LEAD_S);
            const float slip = wrap_angle(open_theta - pll_next + PI_RAD) - PI_RAD;
            const bool captured = bemf_magnitude >= BEMF_CAPTURE_V && pll_locked &&
                                  fabsf(speed_feedback - open_omega) < fmaxf(6.0f, 0.1f * open_omega) &&
                                  fabsf(slip) < 1.45f;
            capture_cycles = captured ? capture_cycles + 1u : 0u;
            if (capture_cycles >= CAPTURE_CYCLES)
            {
                seed_foc(samples, pll_next, slip, bus, &vd_cmd, &vq_cmd);
                drive_mode = DRIVE_FOC;
                handoff = true;
            }
        }
    }

    if (drive_mode == DRIVE_FOC && !handoff)
    {
        if (++speed_divider == SPEED_DIVIDER)
        {
            speed_divider = 0u;
            speed_step = true;
            speed_cmd += clamp(speed_target - speed_cmd, -FOC_ACCEL * SPEED_PERIOD_S,
                               FOC_ACCEL * SPEED_PERIOD_S);
            iq_target = run_pi(&pi_speed, speed_cmd - speed_feedback, SPEED_PERIOD_S, IQ_REF_LIMIT_A);
        }
        const float d_step = ID_SLEW_A_S * CURRENT_PERIOD_S;
        const float q_step = IQ_SLEW_A_S * CURRENT_PERIOD_S;
        id_ref += clamp(-id_ref, -d_step, d_step);
        iq_ref += clamp(iq_target - iq_ref, -q_step, q_step);
    }

    if (drive_mode != DRIVE_OFF && !handoff)
    {
        const float limit = (float)(PWM_DUTY_MAX - PWM_DUTY_MIN) / PWM_ARR * bus * SQRT3_DIV_3;
        vd_cmd = run_pi(&pi_d, id_ref - id, CURRENT_PERIOD_S, limit);
        const float limit_q = sqrtf(fmaxf(0.0f, limit * limit - vd_cmd * vd_cmd));
        vq_cmd = run_pi(&pi_q, iq_ref - iq, CURRENT_PERIOD_S, limit_q);
    }

    current_read_bank ^= 1u;
    atomic_store_explicit(&current_ready, false, memory_order_release);

    if (atomic_load_explicit(&pwm_ready, memory_order_acquire))
    {
        latch_fault(FAULT_CONTROL_LATE);
        return;
    }

    generate_pwm_block(&pwm_blocks[pwm_bank ^ 1u], vd_cmd, vq_cmd, bus);

    const uint32_t elapsed = DWT->CYCCNT - started;
    if (elapsed > control_max_cycles) control_max_cycles = elapsed;
    if (speed_step && elapsed > control_speed_max_cycles) control_speed_max_cycles = elapsed;
    if ((int32_t)(DWT->CYCCNT - deadline) >= 0)
    {
        latch_fault(FAULT_CONTROL_LATE);
        return;
    }
    if (drive_fault == FAULT_NONE)
        atomic_store_explicit(&pwm_ready, true, memory_order_release);

    HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R,
                     (uint32_t)((drive_mode == DRIVE_FOC ? pll_theta : open_theta) * (4095.0f / TWO_PI)));
    HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_2, DAC_ALIGN_12B_R,
                     (uint32_t)clamp(2048.0f + 200.0f * id, 0.0f, 4095.0f));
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
  CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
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
