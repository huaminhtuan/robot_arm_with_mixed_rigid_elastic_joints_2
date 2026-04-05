/******************************************************************************
 * ROBOT WITH MIXED RIGID-ELASTIC JOINTS
 *****************************************************************************/
/******************************************************************************
 * Brief description:
 * Module		:
 * Description	:
 * Tool			:
 * Chip			:
 * Version		:
 * Author		: Hua Minh Tuan
 * History		:
 *
 * Notes		:
 *****************************************************************************/

/******************************************************************************
 * INCLUDE
 *****************************************************************************/
#include "system.h"
#include "main.h"
#include "log.h"
#include "limit_switches.h"
#include "motor_controller.h"

#include <string.h>
#include <stdbool.h>

/******************************************************************************
 * LOCAL DEFINITION
 *****************************************************************************/
typedef enum
{
	SYSTEM_STATE_INIT,
	SYSTEM_STATE_HOMING,
	SYSTEM_STATE_RUN,
	SYSTEM_STATE_DEBUG,
}SYSTEM_STATE_t;

#define TIMER_COUNTER_SCALE 100

/******************************************************************************
 * LOCAL VARIABLE DEFINITION
 *****************************************************************************/
#ifdef DEBUG_SYS
SYSTEM_STATE_t systemState = SYSTEM_STATE_DEBUG;
#else
SYSTEM_STATE_t systemState = SYSTEM_STATE_INIT;
#endif

TIM_HandleTypeDef htim7;
uint16_t timerCounter = 0;
uint8_t timerDelayTick = 0;
uint32_t timeStamp = 0;

uint8_t RxBuffer[25];

static float dutyCycleLog[6] = {0,0,0,0,0,0};
static double enc1joint = 0;
static double enc2joint = 0;
static double enc3joint = 0;
static double enc4joint = 0;
static double enc5joint = 0;
static double enc6joint = 0;
static double enc4motor = 0;
static double enc5motor = 0;
static double enc6motor = 0;

static bool enc2jointFilterCounterRun = false;

static int enc2jointFilterCounter = 0;

/******************************************************************************
 * LOCAL FUNCTION PROTOTYPE
 *****************************************************************************/
static bool SystemHoming(void);

static inline void MPU_Config(void);
static inline void SystemClock_Config(void);
static inline void MX_GPIO_Init(void);
static inline void MX_DMA_Init(void);
static inline void MX_TIM7_Init(void);

/******************************************************************************
 * PUBLIC VARIABLE DEFINITION
 *****************************************************************************/

/******************************************************************************
 * PUBLIC FUNCTION DEFINITION
 *****************************************************************************/
/**
 * @brief: Initialising system
 * @param:
 * @return:
 */
void InitSystem()
{
	HAL_Init(); // Reset of all peripherals, Initializes the Flash interface and the Systick
	SystemClock_Config(); // Configure the system clock

	// Initialize all configured peripherals */
	MX_GPIO_Init();
	MX_DMA_Init();
	MX_TIM7_Init();
	HAL_TIM_Base_Start_IT(&htim7);

	InitLog();
	InitSwitches();
	InitMotor();

//	LogPrint(LOG_INFO, "Configuring!\n");
//	LogPrint(LOG_INFO, "PROJECT: ROBOT WITH MIXED RIGID-ELASTIC JOINTS\n");
//	LogPrint(LOG_INFO, "Author: Minh Tuan Hua\n");
//	LogPrint(LOG_INFO, "Algorithm testing: TBD\n");

#ifdef DEBUG_SYS
	systemState = SYSTEM_STATE_DEBUG;
#else
	systemState = SYSTEM_STATE_INIT;
#endif
}

/**
 * @brief: Process system states
 * @param:
 * @return:
 */
void SystemStateMachineProcessing()
{
	LOG_RECEIVE_PROGRESS_t log;
	switch(systemState)
	{
		case SYSTEM_STATE_DEBUG:
			if(timerCounter>=40*TIMER_COUNTER_SCALE)
			{
//				timerCounter = 0;
//				timeStamp++;
//				enc1joint = EncRead(ENCODER_1_JOINT);
//				enc2joint = EncRead(ENCODER_2_JOINT);
//				enc3joint = EncRead(ENCODER_3_JOINT);
//				enc4joint = EncRead(ENCODER_4_JOINT);
//				enc5joint = EncRead(ENCODER_5_JOINT);
//				enc6joint = EncRead(ENCODER_6_JOINT);
//				enc4motor = EncRead(ENCODER_4_MOTOR);
//				enc5motor = EncRead(ENCODER_5_MOTOR);
//				enc6motor = EncRead(ENCODER_6_MOTOR);
//				LogPrint(LOG_DEBUG, "%d\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\n", timeStamp,
//						enc1joint, enc2joint, enc3joint, enc4joint, enc5joint, enc6joint,
//						enc4motor, enc5motor, enc6motor);

//				bool isAtHomePosition = SystemHoming();
//				LogPrint(LOG_DEBUG, "%d\n", isAtHomePosition);

				double enc5 = EncRead(ENCODER_5_JOINT);
				double enc6 = EncRead(ENCODER_6_JOINT);
				LogPrint(LOG_DEBUG, "%f\t%f\n", enc5, enc6);

//				static bool read_prev = GPIO_PIN_RESET;
//				bool read = HAL_GPIO_ReadPin(ENC_EE_GPIO_Port, ENC_EE_Pin);
//				if ((read == GPIO_PIN_SET) && (read_prev != GPIO_PIN_SET))
//					LogPrint(LOG_DEBUG, "Pressed\n");
//				read_prev = read;
			}

//			while(true)
//			{
//				LOG_RECEIVE_PROGRESS_t logDebug = LogCheckReceiveDone();
//				if (logDebug == LOG_RECEIVE_PROGRESS_DONE)
//				{
//					char LogRxBuffer[4];
//					LogGetReceivedData(LogRxBuffer);
//					if(LogRxBuffer[0] == 'f')
//					{
//						LogPrint(LOG_INFO, "forward\n");
//						MotorSetDutyCycle(MOTOR_6, 0.3, MOTOR_DIR_POSITIVE);
//					}
//					else if(LogRxBuffer[0] == 'b')
//					{
//						LogPrint(LOG_INFO, "backward\n");
//						MotorSetDutyCycle(MOTOR_6, 0.3, MOTOR_DIR_NEGATIVE);
//					}
//					else if(LogRxBuffer[0] == 's')
//					{
//						LogPrint(LOG_INFO, "stop\n");
//						MotorSetDutyCycle(MOTOR_6, 0, MOTOR_DIR_NEGATIVE);
//					}
//				}

//				static float prevEnc = 0;
//				double enc = EncRead(ENCODER_1_JOINT);
//				if (prevEnc != enc)
//				{
//					LogPrint(LOG_DEBUG, "enc: %f\n", enc);
//					prevEnc = enc;
//					HAL_Delay(100);
//				}

//				static bool prevStatus_UB;
//				static bool prevStatus_LB;
//				bool curStatus = LimitSwCheckStatus(LMSW_3_UB);
//				if(curStatus && !prevStatus_UB)
//				{
//					LogPrint(LOG_DEBUG, "LMSW_3_UB Clicked\n");
//				}
//				else if (!curStatus && prevStatus_UB)
//				{
//					LogPrint(LOG_DEBUG, "LMSW_3_UB Released\n");
//				}
//				prevStatus_UB = curStatus;
//
//				curStatus = LimitSwCheckStatus(LMSW_3_LB);
//				if(curStatus && !prevStatus_LB)
//				{
//					LogPrint(LOG_DEBUG, "LMSW_3_LB Clicked\n");
//				}
//				else if (!curStatus && prevStatus_LB)
//				{
//					LogPrint(LOG_DEBUG, "LMSW_3_LB Released\n");
//				}
//				prevStatus_LB = curStatus;
//
//				static bool prevStatus_UB_2;
//				static bool prevStatus_LB_2;
//				curStatus = LimitSwCheckStatus(LMSW_2_UB);
//				if(curStatus && !prevStatus_UB_2)
//				{
//					LogPrint(LOG_DEBUG, "LMSW_2_UB Clicked\n");
//				}
//				else if (!curStatus && prevStatus_UB_2)
//				{
//					LogPrint(LOG_DEBUG, "LMSW_2_UB Released\n");
//				}
//				prevStatus_UB_2 = curStatus;
//
//				curStatus = LimitSwCheckStatus(LMSW_2_LB);
//				if(curStatus && !prevStatus_LB_2)
//				{
//					LogPrint(LOG_DEBUG, "LMSW_2_LB Clicked\n");
//				}
//				else if (!curStatus && prevStatus_LB_2)
//				{
//					LogPrint(LOG_DEBUG, "LMSW_2_LB Released\n");
//				}
//				prevStatus_LB_2 = curStatus;
//			}
			break;
		case SYSTEM_STATE_INIT:
			// Waiting for starting signal
			log = LogCheckReceiveDone();
			if (log == LOG_RECEIVE_PROGRESS_DONE)
			{
				LogGetReceivedData(RxBuffer);
				if(RxBuffer[0] == 0x68) // Letter 'h'
				{
//					LogPrint(LOG_INFO, "Moving to initial position\n");
					systemState = SYSTEM_STATE_HOMING;
				}
				else if(RxBuffer[0] == 0x73) // Letter 's'
				{
//					LogPrint(LOG_INFO, "Starting...\n");
					systemState = SYSTEM_STATE_RUN;
				}
			}

			break;
		case SYSTEM_STATE_HOMING:
			bool is_at_home;
			if(timerCounter>=10*TIMER_COUNTER_SCALE)
			{
				timerCounter = 0;
				is_at_home = SystemHoming();
			}
			if(is_at_home)
			{
				log = LogCheckReceiveDone();
				if (log == LOG_RECEIVE_PROGRESS_DONE)
				{
					LogGetReceivedData(RxBuffer);
					if(RxBuffer[0] == 0x73) // Letter 's'
					{
//						LogPrint(LOG_INFO, "Starting...\n");
						systemState = SYSTEM_STATE_RUN;
					}
				}
			}
			break;
		case SYSTEM_STATE_RUN:
			static bool receiveCmd = false;
			log = LogCheckReceiveDone();
			if (log == LOG_RECEIVE_PROGRESS_DONE)
			{
				LogGetReceivedData(RxBuffer);
				receiveCmd = true;
			}
			if(timerCounter>=20*TIMER_COUNTER_SCALE)
			{
				timerCounter = 0;
				timeStamp++;
				enc1joint = EncRead(ENCODER_1_JOINT);
				enc2joint = EncRead(ENCODER_2_JOINT);
				enc3joint = EncRead(ENCODER_3_JOINT);
				enc4joint = EncRead(ENCODER_4_JOINT);
				enc5joint = EncRead(ENCODER_5_JOINT);
				enc6joint = EncRead(ENCODER_6_JOINT);
				enc4motor = EncRead(ENCODER_4_MOTOR);
				enc5motor = EncRead(ENCODER_5_MOTOR);
				enc6motor = EncRead(ENCODER_6_MOTOR);

				GPIO_PinState ee_read = HAL_GPIO_ReadPin(ENC_EE_GPIO_Port, ENC_EE_Pin);

				LogPrint(LOG_DEBUG, "%d\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f END\n", timeStamp,
						enc1joint, enc2joint, enc3joint, enc4joint, enc5joint, enc6joint,
						enc4motor, enc5motor, enc6motor,
						dutyCycleLog[0], dutyCycleLog[1], dutyCycleLog[2],
						dutyCycleLog[3], dutyCycleLog[4], dutyCycleLog[5],
						(float)(ee_read));

//				LOG_RECEIVE_PROGRESS_t log = LogCheckReceiveDone();
				if (receiveCmd)
				{
//					LogGetReceivedData(RxBuffer);
					receiveCmd = false;
					for(int i=0;i<6;i++)
					{
						float dutyCycle = (float)(RxBuffer[i*4+2])
								+ ((float)(RxBuffer[i*4+3])/10)
								+ ((float)(RxBuffer[i*4+4])/100);

						if (i==0) // joint 1
						{
							if(dutyCycle>0.1)
								dutyCycle = 0.1;
						}
						else if (i==1) // joint 2
						{
							if(dutyCycle>0.35)
								dutyCycle = 0.35;
						}
						else if (i==2) // joint 3
						{
							if(dutyCycle>0.25)
								dutyCycle = 0.25;
						}
						else if (i==3) // joint 4
						{
							if(dutyCycle>0.25)
								dutyCycle = 0.25;
						}
						else if (i==4) // joint 5
						{
							if(dutyCycle>0.25)
								dutyCycle = 0.25;
						}
						else if (i==5) // joint 6
						{
							if(dutyCycle>0.25)
								dutyCycle = 0.25;
						}

						if((RxBuffer[i*4+1]) == 0) // 0 if negative
						{
							MotorSetDutyCycle(i, dutyCycle, MOTOR_DIR_NEGATIVE);
							dutyCycleLog[i] = -dutyCycle;
						}
						else if((RxBuffer[i*4+1]) == 1) // 1 if positive
						{
							MotorSetDutyCycle(i, dutyCycle, MOTOR_DIR_POSITIVE);
							dutyCycleLog[i] = dutyCycle;
						}
					}
				}
			}
			break;
		default:
			break;
	}
}

void SystemDelay(uint8_t delay)
{
	timerDelayTick = 0;

	while(timerDelayTick < delay);
}

void SystemStartFilterCounter(FILTER_COUNTER fltCnt)
{
	switch (fltCnt) {
		case FILTER_COUNTER_1:
			break;
		case FILTER_COUNTER_2:
			if(!enc2jointFilterCounterRun)
			{
				enc2jointFilterCounterRun = true;
				enc2jointFilterCounter = 1;
			}
			break;
		case FILTER_COUNTER_3:
			break;
		default:
			break;
	}
}

int SystemGetFilterCounter(FILTER_COUNTER fltCnt)
{
	switch (fltCnt) {
		case FILTER_COUNTER_1:
			return 0;
			break;
		case FILTER_COUNTER_2:
			return enc2jointFilterCounter;
			break;
		case FILTER_COUNTER_3:
			return 0;
			break;
		default:
			return 0;
			break;
	}
}

/******************************************************************************
 * LOCAL FUNCTION DEFINITION
 *****************************************************************************/
/**
 * @brief: Moving the robot to the initial position
 * @param:
 * @return:
 */
static bool SystemHoming(void)
{
	static bool isStartedHoming = false;
	static bool isJoint1ReachLimit = false;
	static bool isJoint1Home = false;
	static bool isJoint2Home = false;
	static bool isJoint3Home = false;
	static bool isJoint4ReachLimit = false;
	static bool isJoint4Home = false;
	static bool isJoint5Home = false;
	static bool isJoint6Home = false;
	if(!isStartedHoming)
	{
		MotorSetDutyCycle(MOTOR_1, 0.1, MOTOR_DIR_POSITIVE);
		MotorSetDutyCycle(MOTOR_2, 0.15, MOTOR_DIR_NEGATIVE);
		MotorSetDutyCycle(MOTOR_3, 0.15, MOTOR_DIR_POSITIVE);
		MotorSetDutyCycle(MOTOR_4, 0.25, MOTOR_DIR_POSITIVE);

		isStartedHoming = true;
	}
	else
	{
		if(!isJoint1ReachLimit)
		{
			if(LimitSwCheckStatus(LMSW_1_UB))
			{
				EncSet(ENCODER_1_JOINT, JOINT_1_UB);
				isJoint1ReachLimit = true;
			}
		}
		else
		{
			if(!isJoint1Home)
			{
				double enc = EncRead(ENCODER_1_JOINT);
				float error = JOINT_1_INITIAL_POS - enc;
				if((error > 0.0017453) || (error < -0.0017453))
				{
					if(error>0)
						MotorSetDutyCycle(MOTOR_1, 0.1, MOTOR_DIR_POSITIVE);
					else
						MotorSetDutyCycle(MOTOR_1, 0.1, MOTOR_DIR_NEGATIVE);
				}
				else
				{
					MotorSetDutyCycle(MOTOR_1, 0, MOTOR_DIR_POSITIVE);
					isJoint1Home = true;
				}
			}
		}

		if(!isJoint2Home)
		{
			if(LimitSwCheckStatus(LMSW_2_LB))
			{
				MotorSetDutyCycle(MOTOR_2, 0, MOTOR_DIR_POSITIVE);
				EncSet(ENCODER_2_JOINT, JOINT_2_LB);
				isJoint2Home = true;
			}
			else
			{
				MotorSetDutyCycle(MOTOR_2, 0.15, MOTOR_DIR_NEGATIVE);
			}
		}

		if(!isJoint3Home)
		{
			if(LimitSwCheckStatus(LMSW_3_UB))
			{
				MotorSetDutyCycle(MOTOR_3, 0, MOTOR_DIR_POSITIVE);
				EncSet(ENCODER_3_JOINT, JOINT_3_UB);
				isJoint3Home = true;
			}
			else
				MotorSetDutyCycle(MOTOR_3, 0.15, MOTOR_DIR_POSITIVE);
		}


		if(!isJoint4ReachLimit)
		{
			if(LimitSwCheckStatus(LMSW_4_UB))
			{
				EncSet(ENCODER_4_MOTOR, JOINT_4_UB);
				isJoint4ReachLimit = true;
			}
		}
		else
		{
			if(!isJoint4Home)
			{
				double enc = EncRead(ENCODER_4_MOTOR);
				float error = JOINT_4_INITIAL_POS - enc;
				if((error > 0.0017453) || (error < -0.0017453))
				{
					if(error>0)
						MotorSetDutyCycle(MOTOR_4, 0.25, MOTOR_DIR_POSITIVE);
					else
						MotorSetDutyCycle(MOTOR_4, 0.25, MOTOR_DIR_NEGATIVE);
				}
				else
				{
					MotorSetDutyCycle(MOTOR_4, 0, MOTOR_DIR_POSITIVE);
					isJoint4Home = true;
				}
			}
		}

//		if(!isJoint5Home)
//		{
//			float error = JOINT_5_INITIAL_POS - EncRead(ENCODER_5_JOINT);
//			if((error > 0.0017453) || (error < -0.0017453))
//			{
//				if(error>0)
//					MotorSetDutyCycle(MOTOR_5, 0.25, MOTOR_DIR_POSITIVE);
//				else
//					MotorSetDutyCycle(MOTOR_5, 0.25, MOTOR_DIR_NEGATIVE);
//			}
//			else
//			{
//				MotorSetDutyCycle(MOTOR_5, 0, MOTOR_DIR_POSITIVE);
//				isJoint5Home = true;
//			}
//		}
//
//		if(!isJoint6Home)
//		{
//			float error = JOINT_6_INITIAL_POS - EncRead(ENCODER_6_JOINT);
//			if((error > 0.0017453) || (error < -0.0017453))
//			{
//				if(error>0)
//					MotorSetDutyCycle(MOTOR_6, 0.25, MOTOR_DIR_POSITIVE);
//				else
//					MotorSetDutyCycle(MOTOR_6, 0.25, MOTOR_DIR_NEGATIVE);
//			}
//			else
//			{
//				MotorSetDutyCycle(MOTOR_6, 0, MOTOR_DIR_POSITIVE);
//				isJoint5Home = true;
//			}
//		}
	}

	if(isJoint1Home && isJoint2Home && isJoint3Home && isJoint4Home)
		return true;
	else
		return false;
}

/**
 * @brief: System Clock Configuration
 * @param:
 * @return:
 */
static inline void SystemClock_Config(void)
{
	  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
	  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

	  /** Configure LSE Drive Capability
	  */
	  HAL_PWR_EnableBkUpAccess();

	  /** Configure the main internal regulator output voltage
	  */
	  __HAL_RCC_PWR_CLK_ENABLE();
	  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

	  /** Initializes the RCC Oscillators according to the specified parameters
	  * in the RCC_OscInitTypeDef structure.
	  */
	  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
	  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
	  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
	  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
	  RCC_OscInitStruct.PLL.PLLM = 4;
	  RCC_OscInitStruct.PLL.PLLN = 216;
	  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
	  RCC_OscInitStruct.PLL.PLLQ = 4;
	  RCC_OscInitStruct.PLL.PLLR = 2;
	  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
	  {
		  Error_Handler();
	  }

	  /** Activate the Over-Drive mode
	  */
	  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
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

	  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_7) != HAL_OK)
	  {
		  Error_Handler();
	  }
}

static inline void MPU_Config(void)
{

  /* Disables the MPU */
  HAL_MPU_Disable();

  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
 * @brief: Enable DMA controller clock
 * @param:
 * @return:
 */
static inline void MX_DMA_Init(void)
{
	/* DMA controller clock enable */
	__HAL_RCC_DMA1_CLK_ENABLE();

	/* DMA interrupt init */
	/* DMA1_Stream1_IRQn interrupt configuration */
	HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 0, 0);
	HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
	/* DMA1_Stream3_IRQn interrupt configuration */
	HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 0, 0);
	HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);
}

/**
 * @brief: GPIO Initialization Function
 * @param:
 * @return:
 */
static inline void MX_GPIO_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};

	/* GPIO Ports Clock Enable */
	__HAL_RCC_GPIOC_CLK_ENABLE();
	__HAL_RCC_GPIOH_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_GPIOB_CLK_ENABLE();
	__HAL_RCC_GPIOD_CLK_ENABLE();
	__HAL_RCC_GPIOG_CLK_ENABLE();
	__HAL_RCC_GPIOE_CLK_ENABLE();

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(USB_PowerSwitchOn_GPIO_Port, USB_PowerSwitchOn_Pin, GPIO_PIN_RESET);

	/*Configure GPIO pin : USB_PowerSwitchOn_Pin */
	GPIO_InitStruct.Pin = USB_PowerSwitchOn_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(USB_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

	/*Configure GPIO pin : USB_OverCurrent_Pin */
	GPIO_InitStruct.Pin = USB_OverCurrent_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(USB_OverCurrent_GPIO_Port, &GPIO_InitStruct);

	/*Configure GPIO pins : USB_SOF_Pin USB_ID_Pin USB_DM_Pin USB_DP_Pin */
	GPIO_InitStruct.Pin = USB_SOF_Pin|USB_ID_Pin|USB_DM_Pin|USB_DP_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
	GPIO_InitStruct.Alternate = GPIO_AF10_OTG_FS;
	HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

	/*Configure GPIO pin : USB_VBUS_Pin */
	GPIO_InitStruct.Pin = USB_VBUS_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(USB_VBUS_GPIO_Port, &GPIO_InitStruct);

	/***********************************************************
	 * Configure Dir pins
	 ***********************************************************/
	HAL_GPIO_WritePin(DIR_M1_GPIO_Port, DIR_M1_Pin, GPIO_PIN_RESET);

	GPIO_InitStruct.Pin = DIR_M1_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(DIR_M1_GPIO_Port, &GPIO_InitStruct);

	HAL_GPIO_WritePin(DIR_M2_GPIO_Port, DIR_M2_Pin, GPIO_PIN_RESET);

	GPIO_InitStruct.Pin = DIR_M2_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(DIR_M2_GPIO_Port, &GPIO_InitStruct);

	HAL_GPIO_WritePin(DIR_M3_GPIO_Port, DIR_M3_Pin, GPIO_PIN_RESET);

	GPIO_InitStruct.Pin = DIR_M3_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(DIR_M3_GPIO_Port, &GPIO_InitStruct);

	HAL_GPIO_WritePin(DIR_M4_GPIO_Port, DIR_M4_Pin, GPIO_PIN_RESET);

	GPIO_InitStruct.Pin = DIR_M4_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(DIR_M4_GPIO_Port, &GPIO_InitStruct);

	HAL_GPIO_WritePin(DIR_M5_GPIO_Port, DIR_M5_Pin, GPIO_PIN_RESET);

	GPIO_InitStruct.Pin = DIR_M5_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(DIR_M5_GPIO_Port, &GPIO_InitStruct);

	HAL_GPIO_WritePin(DIR_M6_GPIO_Port, DIR_M6_Pin, GPIO_PIN_RESET);

	GPIO_InitStruct.Pin = DIR_M6_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(DIR_M6_GPIO_Port, &GPIO_InitStruct);
	/***********************************************************/

	/***********************************************************
	 * Configure encoder pins
	 ***********************************************************/
	GPIO_InitStruct.Pin = ENCODER_J1_Channel1_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(ENCODER_J1_Channel1_GPIO_Port, &GPIO_InitStruct);

	GPIO_InitStruct.Pin = ENCODER_J1_Channel2_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(ENCODER_J1_Channel2_GPIO_Port, &GPIO_InitStruct);

	GPIO_InitStruct.Pin = ENCODER_J2_Channel1_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(ENCODER_J2_Channel1_GPIO_Port, &GPIO_InitStruct);

	GPIO_InitStruct.Pin = ENCODER_J2_Channel2_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(ENCODER_J2_Channel2_GPIO_Port, &GPIO_InitStruct);

	GPIO_InitStruct.Pin = ENCODER_J3_Channel1_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(ENCODER_J3_Channel1_GPIO_Port, &GPIO_InitStruct);

	GPIO_InitStruct.Pin = ENCODER_J3_Channel2_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(ENCODER_J3_Channel2_GPIO_Port, &GPIO_InitStruct);
	/***********************************************************/

	/***********************************************************
	 * Configure limit switch pins
	 ***********************************************************/
	GPIO_InitStruct.Pin = LMSW_1_UB_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(LMSW_1_UB_GPIO_Port, &GPIO_InitStruct);

	GPIO_InitStruct.Pin = LMSW_1_LB_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(LMSW_1_LB_GPIO_Port, &GPIO_InitStruct);

	GPIO_InitStruct.Pin = LMSW_2_UB_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(LMSW_2_UB_GPIO_Port, &GPIO_InitStruct);

	GPIO_InitStruct.Pin = LMSW_2_LB_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(LMSW_2_LB_GPIO_Port, &GPIO_InitStruct);

	GPIO_InitStruct.Pin = LMSW_3_UB_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(LMSW_3_UB_GPIO_Port, &GPIO_InitStruct);

	GPIO_InitStruct.Pin = LMSW_3_LB_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(LMSW_3_LB_GPIO_Port, &GPIO_InitStruct);

	GPIO_InitStruct.Pin = LMSW_4_UB_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(LMSW_4_UB_GPIO_Port, &GPIO_InitStruct);

	GPIO_InitStruct.Pin = LMSW_4_LB_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(LMSW_4_LB_GPIO_Port, &GPIO_InitStruct);
	/***********************************************************/

	/***********************************************************
	 * Configure RS485 pins
	 ***********************************************************/
	HAL_GPIO_WritePin(ENC_RS485_REDE_GPIO_Port, ENC_RS485_REDE_Pin, GPIO_PIN_RESET);

	GPIO_InitStruct.Pin = ENC_RS485_REDE_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(ENC_RS485_REDE_GPIO_Port, &GPIO_InitStruct);

	/***********************************************************
	 * Configure SPI chip select pins
	 ***********************************************************/
	HAL_GPIO_WritePin(ENC_SPI_CSS_GPIO_Port, ENC_SPI_CSS_1_Pin|ENC_SPI_CSS_2_Pin, GPIO_PIN_SET);

	GPIO_InitStruct.Pin = ENC_SPI_CSS_1_Pin|ENC_SPI_CSS_2_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_PULLUP;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(ENC_SPI_CSS_GPIO_Port, &GPIO_InitStruct);

	/***********************************************************
	 * Configure end-effector pin
	 ***********************************************************/
	GPIO_InitStruct.Pin = GPIO_PIN_0;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

	/***********************************************************
	 * EXTI interrupt init
	 ***********************************************************/
	HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 0);
	HAL_NVIC_EnableIRQ(EXTI0_IRQn);

	HAL_NVIC_SetPriority(EXTI1_IRQn, 0, 0);
	HAL_NVIC_EnableIRQ(EXTI1_IRQn);

	HAL_NVIC_SetPriority(EXTI2_IRQn, 0, 0);
	HAL_NVIC_EnableIRQ(EXTI2_IRQn);

	HAL_NVIC_SetPriority(EXTI3_IRQn, 0, 0);
	HAL_NVIC_EnableIRQ(EXTI3_IRQn);

	HAL_NVIC_SetPriority(EXTI4_IRQn, 0, 0);
	HAL_NVIC_EnableIRQ(EXTI4_IRQn);

	HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
	HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

	HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
	HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
	/***********************************************************/
}

static inline void MX_TIM7_Init(void)
{
	TIM_MasterConfigTypeDef sMasterConfig = {0};

	htim7.Instance = TIM7;
	htim7.Init.Prescaler = 108-1; // 1 MHz
	htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim7.Init.Period = 10-1; // 10 us
	htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	if (HAL_TIM_Base_Init(&htim7) != HAL_OK)
	{
		Error_Handler();
	}
	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim7, &sMasterConfig) != HAL_OK)
	{
		Error_Handler();
	}
}

/**
 * @brief GPIO interrupt callback function
 * @param None
 * @retval None
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	LimitSwGPIOIntCallback(GPIO_Pin);

	EncGPIOIntCallback(GPIO_Pin);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if(htim==&htim7)
	{
		timerCounter++;
		timerDelayTick++;

		if(enc2jointFilterCounterRun)
		{
			enc2jointFilterCounter--;
			if(enc2jointFilterCounter == 0)
				enc2jointFilterCounterRun = false;
		}
	}
}

/**
 * @brief: This function is executed in case of error occurrence
 * @param:
 * @return:
 */
void Error_Handler(void)
{
	__disable_irq();
	while(1){}
}

/******************************************************************************
 * END OF FILE
 *****************************************************************************/
