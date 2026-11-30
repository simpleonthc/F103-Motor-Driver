/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  * @programmer     : lmaoPkk
  ******************************************************************************
  * Skyscrapers are built from rock bottom
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdbool.h>
#include <math.h>
#include "Debug.h"
#include "DRV8848.h"
#include "MOTOR_Link.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum main_states {
	MAIN_STANDBY = 0u,
	MAIN_INITIALIZATION,
	MAIN_ERROR
} Program_State;
/*
 * ENCODER STRUCT
 * */
typedef struct {
	TIM_HandleTypeDef *TIM_CH;
	float pulses_per_rev;
	uint16_t count;
    uint16_t prev_count;
    int32_t position;
    bool initialized;
} EncoderState;

uint8_t isSent = 1;
/*
 * PID CONTROLLER STRUCT
 * */
typedef struct{
	float error;
	float prev_error;

	bool PF;
	float alphaf;
	float betaf;
	float PF_setpoint;
	float prev_PF_setpoint;
	int16_t prev_setpoint;

	bool LPF;
	float alpha;
	float LPF_error;

	float Kp;
	float Ki;
	float Kd;
	float dt;

	float integral;
	float integral_lim;

	float output;
}PID_Controller;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define encoder_pulses 44.0f // Quadrature mode
#define gear_box_ratio 9.677419f
#define velocity_dt    10.0f //unit: ms
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#ifdef __GNUC__
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
#define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart2_tx;
DMA_HandleTypeDef hdma_usart2_rx;
DMA_HandleTypeDef hdma_usart3_tx;

/* USER CODE BEGIN PV */
// GLOBAL PROGRAM STATE
Program_State MAIN_State = MAIN_INITIALIZATION;
// DRV8848 H-BRIDGE VARIABLES
DRV8848 MTR_left = {EN1_GPIO_Port,
				EN1_Pin,
				&htim1,
				TIM_CHANNEL_3,
				TIM_CHANNEL_4,
				FAULT1_GPIO_Port,
				FAULT1_Pin,
				DRV8848_BRAKE};
DRV8848 MTR_right = {EN2_GPIO_Port,
				EN2_Pin,
				&htim1,
				TIM_CHANNEL_1,
				TIM_CHANNEL_2,
				FAULT2_GPIO_Port,
				FAULT2_Pin,
				DRV8848_BRAKE};
DRV8848_Status MTR_left_status = DRV8848_OK;
DRV8848_Status MTR_right_status = DRV8848_OK;

// ENCODER VARIABLES
EncoderState ENC_left = {.TIM_CH = &htim2,
						.pulses_per_rev = encoder_pulses * gear_box_ratio,
						.count = 0,
						.prev_count = 0,
						.initialized = true};
EncoderState ENC_right = {.TIM_CH = &htim3,
						.pulses_per_rev = encoder_pulses * gear_box_ratio,
						.count = 0,
						.prev_count = 0,
						.initialized = true};

// PID VARIABLES
PID_Controller PID_left = {
		.LPF = true,       // Low pass filter
		.alpha = 0.85,

		.PF = false,        // Pre-filter
		.alphaf = 0.98,
		.betaf = 0.05,

		.Kp = 0.0098,        // Gains
		.Ki = 0.0638,
		.Kd = 0.0,
		.dt = velocity_dt/1000.0f,

		// Initialized to 0
		.integral = 0,
		.integral_lim = 10.0,

		.prev_error = 0,
		.prev_setpoint = 0,
		.PF_setpoint = 0,
		.prev_PF_setpoint = 0
};
PID_Controller PID_right = {
		.LPF = true,       // Low pass filter
		.alpha = 0.85,

		.PF = false,        // Pre-filter
		.alphaf = 0.98,
		.betaf = 0.05,

		.Kp = 0.0098,        // Gains
		.Ki = 0.0638,
		.Kd = 0.0,
		.dt = velocity_dt/1000.0f,

		// Initialized to 0
		.integral = 0,
		.integral_lim = 10.0,

		.prev_error = 0,
		.prev_setpoint = 0,
		.PF_setpoint = 0,
		.prev_PF_setpoint = 0
};
// COMMUNICATION LINK VARIABLES
ML_UARTInterface ML_DriverUART = {.huart = &huart2, .tx_flag = 1};
ML_ProcessRX rxInstance = {0};
ML_Driver ML_DriverInstance = {0};

int16_t velocity_tempSet_left = 0;
int16_t velocity_tempSet_right = 0;
// OTHERS
float dutyCycle = 0.5f;
float dutyCycle_prev = 0.0f;
uint32_t tempTick = 0;

// Battery monitor
float VBAT_divider = 188.1f / 4096.0f;// Conversion ratio, w/10x real voltage
uint8_t VBAT = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM4_Init(void);
/* USER CODE BEGIN PFP */

void debug_HB(void);

/*
 * Get distance in mm
 * */
int32_t getDistance(EncoderState *left, EncoderState *right) {
	volatile float distance_left = left->position  * 3.1415f * 65.0f /
									(encoder_pulses * gear_box_ratio * 2.0f)  ;
	volatile float distance_right = right->position  * 3.1415f * 65.0f /
									(encoder_pulses * gear_box_ratio * 2.0f);
	volatile float average = (distance_left + distance_right)/2.0f;
	volatile int32_t distance = (int32_t)average;
	return distance;
}
/*
 * Function to poll battery voltage
 * */

uint8_t getVBAT() {
	uint16_t value_adc;
	HAL_ADC_Start(&hadc1);
	if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK) {
	    value_adc = HAL_ADC_GetValue(&hadc1);
	}
	return (uint8_t)(value_adc * VBAT_divider);
}
/*
 * PID controller
 * */
void controller_PID(PID_Controller *pid, int16_t setPoint_velocity,
						int16_t current_velocity) {
	// Pre-filter
	if (pid->PF) {
		float PI0 = -pid->Kp + (pid->Ki * pid->dt) / 2;
		float PI1 =  pid->Kp + (pid->Ki * pid->dt) / 2;
		pid->alphaf = PI0 / PI1;
		pid->betaf = (pid->Ki * pid->dt ) / (2 * PI1);
		pid->PF_setpoint = -pid->alphaf * pid->prev_PF_setpoint
				+ pid->betaf *(setPoint_velocity + pid->prev_setpoint);

		pid->prev_setpoint = setPoint_velocity;
		pid->prev_PF_setpoint = pid->PF_setpoint;
	}
	else {
		pid->PF_setpoint = setPoint_velocity;
		pid->prev_PF_setpoint = pid->PF_setpoint;
	}

	// Error calculation
	pid->error = pid->PF_setpoint - current_velocity;

	// Low-pass filter
	if (pid->LPF) {
		pid->LPF_error = pid->prev_error * pid->alpha + pid->error * (1- pid->alpha);
	}
	else {
		pid->LPF_error = pid->error;
	}
	// PID
	if (pid->output < 1.0 && pid->output > -1.0) { //Only accumulate if output is not saturated
		pid->integral += pid->LPF_error * pid->dt;
	}
	if (pid->integral > pid->integral_lim)
	    pid->integral = pid->integral_lim;

	if (pid->integral < -pid->integral_lim)
	    pid->integral = -pid->integral_lim;
	pid->output = pid->Kp * pid->LPF_error +
			pid->Ki * pid->integral +
			pid->Kd * (pid->LPF_error - pid->prev_error) / pid->dt;

	pid->prev_error = pid->LPF_error;

	// Saturating output
	if (pid->output > 1.0f) {
		pid->output = 1.0;
	}
	else if (pid->output < -1.0f) {
		pid->output = -1.0;
	}
}
/*
 * Function to calculate velocity from encoder readings, used for both motors
 * */
int16_t getVelocity(EncoderState *self, float dt_ms);
/*
 * Velocity ramping.
 * */
void velocityRamp(int16_t *current_setpoint, DRV8848 *MTR,
		int16_t target, uint16_t rate, float dt_ms);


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
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART3_UART_Init();
  MX_USART2_UART_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */
  dbg_printf("Hello World!\r\n");
  dbg_printf("Firmware by lmaoPkk\r\n");
  dbg_printf("\"hehe\" dual H-bridge driver initializing...\r\n");
  DRV8848_Init(&MTR_left);
  DRV8848_Init(&MTR_right);
  HAL_Delay(100);
  //DRV8848_setDrive(&MTR_left, dutyCycle, DRV8848_FWD);

  // Start counter for encoder
  HAL_TIM_Encoder_Start(ENC_left.TIM_CH, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(ENC_right.TIM_CH, TIM_CHANNEL_ALL);

  // Start ADC for VBAT measurement
  HAL_ADCEx_Calibration_Start(&hadc1);

  ML_DriverInstance.setPoints.ML_Left_Velocity = 0;
  ML_DriverInstance.setPoints.ML_Right_Velocity = 0;
  ML_DriverInstance.setPoints.ML_Left_Acceleration = 500;
  ML_DriverInstance.setPoints.ML_Right_Acceleration = 500;
  ML_DriverInstance.setPoints.ML_Left_DriveMode = DRV8848_BRAKE;
  ML_DriverInstance.setPoints.ML_Right_DriveMode = DRV8848_BRAKE;

  DRV8848_setDriveMode(&MTR_left, DRV8848_BRAKE);
  DRV8848_setDriveMode(&MTR_right, DRV8848_BRAKE);
  DRV8848_Enable(&MTR_left);
  DRV8848_Enable(&MTR_right);
  ML_DriverInstance.telemetry.FAULT = 10;
  ML_DriverInstance.telemetry.STATUS = 100;

  ML_UARTStartReceive();
  // Calculate ARR from sample time. Ts < 65.535 ms
    htim4.Init.Period = (uint32_t)(1000.0f * velocity_dt) - 1;
	if (HAL_TIM_Base_Init(&htim4) != HAL_OK) {Error_Handler();}

	// Start TIM4 for control loop timing
	HAL_TIM_Base_Start_IT(&htim4);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  debug_HB();
//	  printf("haha\n hehe\n lmao \n");
	  if (DRV8848_IsFaultActive(&MTR_left) == DRV8848_FAULT) {
		  MTR_left_status = DRV8848_FAULT;
	  }
	  if (DRV8848_IsFaultActive(&MTR_right) == DRV8848_FAULT) {
	  		  MTR_right_status = DRV8848_FAULT;
	  	  }

//	  if (ML_DriverInstance.connection.state == ML_CONNECTED) {
//		  DRV8848_Enable(&MTR_left);
//		  DRV8848_Enable(&MTR_right);
//	  }
//	  else {
//		  DRV8848_Disable(&MTR_left);
//		  DRV8848_Disable(&MTR_right);
//	  }
	  ML_DriverInstance.telemetry.DISTANCE =
			  	  	  getDistance(&ENC_left, &ENC_right);
	  // Non-critikal task
	  ML_DriverInstance.telemetry.VBAT = getVBAT();
	  ML_DriversendTelemetry(&ML_DriverInstance);
//	  HAL_Delay(10);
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL6;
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV8;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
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

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_9;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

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
  htim1.Init.Prescaler = 14;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 199;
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
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_LOW;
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
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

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
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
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
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 72-1;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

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
  /* DMA1_Channel2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);
  /* DMA1_Channel6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel6_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel6_IRQn);
  /* DMA1_Channel7_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel7_IRQn, 0, 0);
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
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, HB_Pin|EN2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, EN1_Pin|ACT1_Pin|ACT2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : HB_Pin EN2_Pin */
  GPIO_InitStruct.Pin = HB_Pin|EN2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : USER_Pin FAULT2_Pin */
  GPIO_InitStruct.Pin = USER_Pin|FAULT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : VBAT_Pin */
  GPIO_InitStruct.Pin = VBAT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  HAL_GPIO_Init(VBAT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : FAULT1_Pin */
  GPIO_InitStruct.Pin = FAULT1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(FAULT1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : EN1_Pin ACT1_Pin ACT2_Pin */
  GPIO_InitStruct.Pin = EN1_Pin|ACT1_Pin|ACT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
PUTCHAR_PROTOTYPE {
	HAL_UART_Transmit(&huart3, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
	return ch;
}

void debug_HB() {
	static uint32_t lastTick = 0;
	if (HAL_GetTick() - lastTick >= 1000) {
		lastTick = HAL_GetTick();
		HAL_GPIO_TogglePin(HB_GPIO_Port, HB_Pin);
	}
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
  if(GPIO_Pin == FAULT1_Pin) {
	  MTR_left_status = DRV8848_FAULT;
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
	if (huart->Instance == USART2) {
		ML_DriverUART.tx_flag = 1;
		HAL_GPIO_TogglePin(ACT1_GPIO_Port, ACT1_Pin);
	}
	if (huart->Instance == USART3) {
		isSent = 1;
	}
}
/*
 * Function to calculate velocity from encoder readings, used for both motors
 * */
int16_t getVelocity(EncoderState *self, float dt_ms) {
	if (!self->initialized) {
		//Init
		self->prev_count = 0;
		self->initialized = true;
	}

	self->count = __HAL_TIM_GET_COUNTER(self->TIM_CH);

	int16_t delta_pulse = (int16_t)(self->count - self->prev_count);
	self->position += delta_pulse;
	int16_t retVelocity = (60000.0 * delta_pulse) /
							(self->pulses_per_rev * dt_ms);
	self->prev_count = self->count;
	return retVelocity;
}

/*
 * Velocity ramping.
 * */
void velocityRamp(int16_t *current_setpoint, DRV8848 *MTR,
		int16_t target, uint16_t rate, float dt_ms) {
	if (DRV8848_IsEnabled(MTR) != DRV8848_OK) {
		return;
	}
	int16_t step = (int16_t)(rate * dt_ms / 1000.0f);
	if ((*current_setpoint + step) < target)          { *current_setpoint += step; }
	else if ((*current_setpoint - step) > target)     { *current_setpoint -= step; }
	else                                              { *current_setpoint = target; }
}

void HAL_TIM_PeriodElapsedCallback (TIM_HandleTypeDef *TIM) {
	if (TIM->Instance == TIM4) {
//		ML_DriverConnectionUpdate(&ML_DriverInstance, HAL_GetTick());
		ML_DriverInstance.telemetry.ML_Left_Velocity = getVelocity(&ENC_left, velocity_dt);
		ML_DriverInstance.telemetry.ML_Right_Velocity = getVelocity(&ENC_right, velocity_dt);

		// Beginning of motion generation
		velocityRamp(&velocity_tempSet_left, &MTR_left,
					 ML_DriverInstance.setPoints.ML_Left_Velocity,
					 ML_DriverInstance.setPoints.ML_Left_Acceleration,
					 velocity_dt);
		velocityRamp(&velocity_tempSet_right, &MTR_right,
							 ML_DriverInstance.setPoints.ML_Right_Velocity,
							 ML_DriverInstance.setPoints.ML_Right_Acceleration,
							 velocity_dt);

		controller_PID(&PID_left, velocity_tempSet_left,
							ML_DriverInstance.telemetry.ML_Left_Velocity);
		controller_PID(&PID_right, velocity_tempSet_right,
							ML_DriverInstance.telemetry.ML_Right_Velocity);

		if (PID_left.output > 1.0f) {
			PID_left.output = 1.0;
		}
		else if (PID_left.output < -1.0f) {
			PID_left.output = -1.0;
		}

		if (PID_right.output > 1.0f) {
			PID_right.output = 1.0;
		}
		else if (PID_right.output < -1.0f) {
			PID_right.output = -1.0;
		}

		if (PID_left.output > 0) {
			DRV8848_setDrive(&MTR_left, PID_left.output, DRV8848_FWD);
		}
		else {
			DRV8848_setDrive(&MTR_left, PID_left.output * -1.0, DRV8848_REV);
		}
		if (PID_right.output > 0) {
			DRV8848_setDrive(&MTR_right, PID_right.output, DRV8848_FWD);
		}
		else {
			DRV8848_setDrive(&MTR_right, PID_right.output * -1.0, DRV8848_REV);
		}


		// End of motion generation
		ML_DriversendTelemetry(&ML_DriverInstance);
		// Data logging
		static char line[80];
		int len = snprintf(line, sizeof(line),
			  "%lu,%d,%d,%d\r\n",
			  HAL_GetTick(),
			  ML_DriverInstance.telemetry.ML_Left_Velocity,
			  velocity_tempSet_left,
			  (int16_t)(PID_left.output) * 100);

		  if (isSent == 1) {
			  isSent = 0;
			  HAL_UART_Transmit_DMA(&huart3, (uint8_t*)line, len);
		  }

	}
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
//  driverDisable(&MTR_left);
  DRV8848_ErrHandler(&MTR_left);
  while (1)
  {
	  HAL_GPIO_TogglePin(HB_GPIO_Port, HB_Pin);
	  HAL_Delay(100);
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
