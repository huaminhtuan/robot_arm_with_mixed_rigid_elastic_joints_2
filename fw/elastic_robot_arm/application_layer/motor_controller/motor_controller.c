/******************************************************************************
 * ROBOT WITH MIXED RIGID-ELASTIC JOINTS
 *****************************************************************************/
/******************************************************************************
 * Brief description:
 * Module		: motor_controller.c
 * Description	:
 * Tool			:
 * Chip			:
 * Version		:
 * History		:
 *
 * Author		: Hua Minh Tuan
 * Notes		:
 *****************************************************************************/

/******************************************************************************
 * INCLUDE
 *****************************************************************************/
#include "main.h"
#include "motor_controller.h"
#include "limit_switches.h"

#include <stdbool.h>
#include <math.h>

/******************************************************************************
 * LOCAL DEFINITION
 *****************************************************************************/
#define MOTOR_1_TIMER TIM4
#define MOTOR_1_CHANNEL TIM_CHANNEL_1
#define MOTOR_1_CCR (TIM4->CCR1)
#define MOTOR_1_TIMER_HANDLER htim4
#define MOTOR_1_ARR (100-1)

#define MOTOR_2_TIMER TIM4
#define MOTOR_2_CHANNEL TIM_CHANNEL_2
#define MOTOR_2_CCR (TIM4->CCR2)
#define MOTOR_2_TIMER_HANDLER htim4
#define MOTOR_2_ARR (100-1)

#define MOTOR_3_TIMER TIM4
#define MOTOR_3_CHANNEL TIM_CHANNEL_3
#define MOTOR_3_CCR (TIM4->CCR3)
#define MOTOR_3_TIMER_HANDLER htim4
#define MOTOR_3_ARR (100-1)

#define MOTOR_4_TIMER TIM4
#define MOTOR_4_CHANNEL TIM_CHANNEL_4
#define MOTOR_4_CCR (TIM4->CCR4)
#define MOTOR_4_TIMER_HANDLER htim4
#define MOTOR_4_ARR (100-1)

#define MOTOR_5_TIMER TIM5
#define MOTOR_5_CHANNEL TIM_CHANNEL_4
#define MOTOR_5_CCR (TIM5->CCR4)
#define MOTOR_5_TIMER_HANDLER htim5
#define MOTOR_5_ARR (100-1)

#define MOTOR_6_TIMER TIM5
#define MOTOR_6_CHANNEL TIM_CHANNEL_3
#define MOTOR_6_CCR (TIM5->CCR3)
#define MOTOR_6_TIMER_HANDLER htim5
#define MOTOR_6_ARR (100-1)

#define ENCODER_1_JOINT_CHANNEL_1_STAT_POS 0x00000001
#define ENCODER_1_JOINT_CHANNEL_1_ON 0x00000001
#define ENCODER_1_JOINT_CHANNEL_1_OFF 0x00000000
#define ENCODER_1_JOINT_CHANNEL_2_STAT_POS 0x00000002
#define ENCODER_1_JOINT_CHANNEL_2_ON 0x00000002
#define ENCODER_1_JOINT_CHANNEL_2_OFF 0x00000000
#define ENCODER_1_JOINT_RESOLUTION (2*M_PI/(150*448*4)) // 448PPR, x4 mode, ratio 1:150

#define ENCODER_2_JOINT_CHANNEL_1_STAT_POS 0x00000004
#define ENCODER_2_JOINT_CHANNEL_1_ON 0x00000004
#define ENCODER_2_JOINT_CHANNEL_1_OFF 0x00000000
#define ENCODER_2_JOINT_CHANNEL_2_STAT_POS 0x00000008
#define ENCODER_2_JOINT_CHANNEL_2_ON 0x00000008
#define ENCODER_2_JOINT_CHANNEL_2_OFF 0x00000000
#define ENCODER_2_JOINT_RESOLUTION (2*M_PI/(90*448*4)) // 448PPR, x4 mode, ratio 1:90

#define ENCODER_3_JOINT_CHANNEL_1_STAT_POS 0x00000010
#define ENCODER_3_JOINT_CHANNEL_1_ON 0x00000010
#define ENCODER_3_JOINT_CHANNEL_1_OFF 0x00000000
#define ENCODER_3_JOINT_CHANNEL_2_STAT_POS 0x00000020
#define ENCODER_3_JOINT_CHANNEL_2_ON 0x00000020
#define ENCODER_3_JOINT_CHANNEL_2_OFF 0x00000000
#define ENCODER_3_JOINT_RESOLUTION (2*M_PI/(90*448*4)) // 448PPR, x4 mode, ratio 1:90

#define ENCODER_4_MOTOR_TIMER TIM1
#define ENCODER_4_MOTOR_prevPulse (uint16_t)32767
#define ENCODER_4_MOTOR_RESOLUTION (2*M_PI/(99*360*4)) // 360PPR, x4 mode, ratio 1:99

#define ENCODER_5_MOTOR_TIMER TIM2
#define ENCODER_5_MOTOR_prevPulse (uint16_t)32767
#define ENCODER_5_MOTOR_RESOLUTION (2*M_PI/(625*7*4)) // 7PPR, x4 mode, ratio 1:210

#define ENCODER_6_MOTOR_TIMER TIM3
#define ENCODER_6_MOTOR_prevPulse 32767
#define ENCODER_6_MOTOR_RESOLUTION (2*M_PI/(625*7*4)) // 7PPR, x4 mode, ratio 1:210

#define ENCODER_RS485_SEND_COMMAND GPIO_PIN_SET
#define ENCODER_RS485_RECEIVE_DATA GPIO_PIN_RESET

#define ENCODER_4_JOINT_ADDRESS 0x54
#define ENCODER_4_JOINT_RESOLUTION (2*M_PI/(16384)) // 14 bits
#define ENCODER_4_JOINT_OFFSET 1636 // Pulse

#define ENCODER_5_JOINT_RESOLUTION (2*M_PI/(16384)) // 14 bits
#define ENCODER_5_JOINT_OFFSET 4.131777 // Radian

#define ENCODER_6_JOINT_RESOLUTION (2*M_PI/(16384)) // 14 bits
#define ENCODER_6_JOINT_OFFSET 4.467336 // Radian

/******************************************************************************
 * LOCAL VARIABLE DECLARATION
 *****************************************************************************/
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;

UART_HandleTypeDef huart5;

uint8_t spiAS5048ReadCommand[2] = {0xFF, 0xFF};
uint8_t spiAS5048NOP[2] = {0x00, 0x00};
SPI_HandleTypeDef hspi1;

static long encPinStatus = 0x00000000;
static signed long enc1JointCnt = 0;
static signed long enc2JointCnt = 0;
static signed long enc3JointCnt = 0;

static float enc1JointPos = 0;
static float enc2JointPos = 0;
static float enc3JointPos = 0;
static float enc4JointPos = 0;
static float enc4MotorPos = 0;
static float enc5JointPos = 0;
static float enc5MotorPos = 0;
static float enc6JointPos = 0;
static float enc6MotorPos = 0;

static float dutycycleMotor[6] = {0, 0, 0, 0, 0, 0};

/******************************************************************************
 * LOCAL FUNCTION PROTOTYPE
 *****************************************************************************/
static inline void MX_TIM1_Init(void);
static inline void MX_TIM2_Init(void);
static inline void MX_TIM3_Init(void);
static inline void MX_TIM4_Init(void);
static inline void MX_TIM5_Init(void);
static inline void MX_UART5_Init(void);
static inline void MX_SPI1_Init(void);


/******************************************************************************
 * PUBLIC FUNCTION DEFINITION
 *****************************************************************************/
/**
 * @brief : Initialise PWM modules
 * @param :
 * @return:
 */
void InitMotor()
{
	// Configure PWM for controlling H-bridges
	MX_TIM4_Init();
	HAL_TIM_PWM_Start(&MOTOR_1_TIMER_HANDLER, MOTOR_1_CHANNEL);
	HAL_TIM_PWM_Start(&MOTOR_2_TIMER_HANDLER, MOTOR_2_CHANNEL);
	HAL_TIM_PWM_Start(&MOTOR_3_TIMER_HANDLER, MOTOR_3_CHANNEL);
	HAL_TIM_PWM_Start(&MOTOR_4_TIMER_HANDLER, MOTOR_4_CHANNEL);

	MX_TIM5_Init();
	HAL_TIM_PWM_Start(&MOTOR_5_TIMER_HANDLER, MOTOR_5_CHANNEL);
	HAL_TIM_PWM_Start(&MOTOR_6_TIMER_HANDLER, MOTOR_6_CHANNEL);

	// Configure timer for encoder
	MX_TIM1_Init();
	MX_TIM2_Init();
	MX_TIM3_Init();
	HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);

	// Reset counters
	ENCODER_4_MOTOR_TIMER->CNT = ENCODER_4_MOTOR_prevPulse;
	ENCODER_5_MOTOR_TIMER->CNT = ENCODER_5_MOTOR_prevPulse;
	ENCODER_6_MOTOR_TIMER->CNT = ENCODER_6_MOTOR_prevPulse;

	// Configure RS485 to read from the AMT21 encoder
	MX_UART5_Init();

	// Configure SPI to read from the AS5048a encoder
	MX_SPI1_Init();
}

/**
 * @brief : Set duty cycle
 * @param :
 * @return:
 */
void MotorSetDutyCycle(MOTOR motor, float dutyCycle, MOTOR_DIR dir)
{
	if(dutyCycle > 1)
		dutyCycle = 1;
	else if (dutyCycle < 0)
		dutyCycle = 0;

	uint16_t counterValue = 0;
	switch (motor) {
		case MOTOR_1:
			if((!((dir==MOTOR_DIR_POSITIVE && LimitSwCheckStatus(LMSW_1_UB)) ||
					(dir==MOTOR_DIR_NEGATIVE && LimitSwCheckStatus(LMSW_1_LB)))) || dutyCycle==0)
			{
				counterValue = (uint16_t)(dutyCycle*MOTOR_1_ARR);
				MOTOR_1_CCR = counterValue;
				HAL_GPIO_WritePin(DIR_M1_GPIO_Port, DIR_M1_Pin, dir);
				if(dir==MOTOR_DIR_POSITIVE)
					dutycycleMotor[MOTOR_1] = dutyCycle;
				else
					dutycycleMotor[MOTOR_1] = -dutyCycle;
			}
			break;
		case MOTOR_2:
			if((!((dir==MOTOR_DIR_POSITIVE && (LimitSwCheckStatus(LMSW_2_UB))) ||
					(dir==MOTOR_DIR_NEGATIVE && (LimitSwCheckStatus(LMSW_2_LB))))) || dutyCycle==0)
			{
				counterValue = (uint16_t)(dutyCycle*MOTOR_2_ARR);
				MOTOR_2_CCR = counterValue;
				HAL_GPIO_WritePin(DIR_M2_GPIO_Port, DIR_M2_Pin, dir);
				if(dir==MOTOR_DIR_POSITIVE)
					dutycycleMotor[MOTOR_2] = dutyCycle;
				else
					dutycycleMotor[MOTOR_2] = -dutyCycle;
			}
			break;
		case MOTOR_3:
			if((!((dir==MOTOR_DIR_POSITIVE && LimitSwCheckStatus(LMSW_3_UB)) ||
					(dir==MOTOR_DIR_NEGATIVE && LimitSwCheckStatus(LMSW_3_LB)))) || dutyCycle==0)
			{
				counterValue = (uint16_t)(dutyCycle*MOTOR_3_ARR);
				MOTOR_3_CCR = counterValue;
				HAL_GPIO_WritePin(DIR_M3_GPIO_Port, DIR_M3_Pin, dir);
				if(dir==MOTOR_DIR_POSITIVE)
					dutycycleMotor[MOTOR_3] = dutyCycle;
				else
					dutycycleMotor[MOTOR_3] = -dutyCycle;
			}
			break;
		case MOTOR_4:
			if((!((dir==MOTOR_DIR_POSITIVE && LimitSwCheckStatus(LMSW_4_UB)) ||
					(dir==MOTOR_DIR_NEGATIVE && LimitSwCheckStatus(LMSW_4_LB)))) || dutyCycle==0)
			{
				counterValue = (uint16_t)(dutyCycle*MOTOR_4_ARR);
				MOTOR_4_CCR = counterValue;
				HAL_GPIO_WritePin(DIR_M4_GPIO_Port, DIR_M4_Pin, dir);
				if(dir==MOTOR_DIR_POSITIVE)
					dutycycleMotor[MOTOR_4] = dutyCycle;
				else
					dutycycleMotor[MOTOR_4] = -dutyCycle;
			}
			break;
		case MOTOR_5:
			if((!((dir==MOTOR_DIR_POSITIVE && enc5JointPos>0.2) ||
					(dir==MOTOR_DIR_NEGATIVE && enc5JointPos<-0.2))) || dutyCycle==0)
			{
				counterValue = (uint16_t)(dutyCycle*MOTOR_5_ARR);
				MOTOR_5_CCR = counterValue;
				HAL_GPIO_WritePin(DIR_M5_GPIO_Port, DIR_M5_Pin, dir);
				if(dir==MOTOR_DIR_POSITIVE)
					dutycycleMotor[MOTOR_5] = dutyCycle;
				else
					dutycycleMotor[MOTOR_5] = -dutyCycle;
			}
			break;
		case MOTOR_6:
			if((!((dir==MOTOR_DIR_POSITIVE && enc6JointPos>0.2) ||
					(dir==MOTOR_DIR_NEGATIVE && enc6JointPos<-0.2))) || dutyCycle==0)
			{
				counterValue = (uint16_t)(dutyCycle*MOTOR_6_ARR);
				MOTOR_6_CCR = counterValue;
				HAL_GPIO_WritePin(DIR_M6_GPIO_Port, DIR_M6_Pin, dir);
				if(dir==MOTOR_DIR_POSITIVE)
					dutycycleMotor[MOTOR_6] = dutyCycle;
				else
					dutycycleMotor[MOTOR_6] = -dutyCycle;
			}
			break;
		default:
			break;
	}
}

float MotorGetDutyCycle(MOTOR motor)
{
	switch (motor)
	{
		case MOTOR_1:
			return dutycycleMotor[MOTOR_1];
			break;
		case MOTOR_2:
			return dutycycleMotor[MOTOR_2];
			break;
		case MOTOR_3:
			return dutycycleMotor[MOTOR_3];
			break;
		case MOTOR_4:
			return dutycycleMotor[MOTOR_4];
			break;
		case MOTOR_5:
			return dutycycleMotor[MOTOR_5];
			break;
		case MOTOR_6:
			return dutycycleMotor[MOTOR_6];
			break;
		default:
			return 0;
			break;
	}
}

double EncRead(ENCODER enc)
{
	uint16_t currPulse;
	uint8_t address;
	uint16_t absPosition;

	uint8_t spiRxData[2] ={0, 0};
	switch (enc)
	{
		case ENCODER_1_JOINT:
			enc1JointPos = enc1JointPos + enc1JointCnt*ENCODER_1_JOINT_RESOLUTION;
			enc1JointCnt = 0;
			return enc1JointPos;
			break;
		case ENCODER_2_JOINT:
			enc2JointPos = enc2JointPos + enc2JointCnt*ENCODER_2_JOINT_RESOLUTION;
			enc2JointCnt = 0;
			return enc2JointPos;
			break;
		case ENCODER_3_JOINT:
			enc3JointPos = enc3JointPos + enc3JointCnt*ENCODER_3_JOINT_RESOLUTION;
			enc3JointCnt = 0;
			return enc3JointPos;
			break;
		case ENCODER_4_JOINT:
			HAL_GPIO_WritePin(ENC_RS485_REDE_GPIO_Port, ENC_RS485_REDE_Pin, ENCODER_RS485_SEND_COMMAND);
			address = ENCODER_4_JOINT_ADDRESS;
			HAL_UART_Transmit(&huart5, &address, 1, 1);

			HAL_GPIO_WritePin(ENC_RS485_REDE_GPIO_Port, ENC_RS485_REDE_Pin, ENCODER_RS485_RECEIVE_DATA);

			uint8_t encData[2];
			if(HAL_UART_Receive(&huart5, (uint8_t *)(encData), 2, 1)==HAL_OK) //if transfer is successful
			{
				absPosition = (((uint16_t)encData[1])<<8) + encData[0] - ENCODER_4_JOINT_OFFSET;
				absPosition &= 0x3FFF;
				float enc4JointPosPrev = enc4JointPos;
				enc4JointPos = enc4MotorPos + ((float)absPosition)*ENCODER_4_JOINT_RESOLUTION;

				if((enc4JointPos-enc4JointPosPrev >= 0.01) ||
				   (enc4JointPos-enc4JointPosPrev <= -0.01))
					enc4JointPos = enc4JointPosPrev;
			}
			else
			{}

			return enc4JointPos;
			break;
		case ENCODER_4_MOTOR:
			currPulse = ENCODER_4_MOTOR_TIMER->CNT;
			enc4MotorPos = enc4MotorPos +
					(currPulse - ENCODER_4_MOTOR_prevPulse)*(ENCODER_4_MOTOR_RESOLUTION);
			ENCODER_4_MOTOR_TIMER->CNT = ENCODER_4_MOTOR_prevPulse;
			return enc4MotorPos;
			break;
		case ENCODER_5_JOINT:
			HAL_GPIO_WritePin(ENC_SPI_CSS_GPIO_Port, ENC_SPI_CSS_1_Pin, GPIO_PIN_RESET);
			HAL_SPI_TransmitReceive(&hspi1, spiAS5048ReadCommand, spiRxData, 2, 100);
			HAL_GPIO_WritePin(ENC_SPI_CSS_GPIO_Port, ENC_SPI_CSS_1_Pin, GPIO_PIN_SET);
			SystemDelay(40);

			HAL_GPIO_WritePin(ENC_SPI_CSS_GPIO_Port, ENC_SPI_CSS_1_Pin, GPIO_PIN_RESET);
			HAL_SPI_TransmitReceive(&hspi1, spiAS5048ReadCommand, spiRxData, 2, 100);
			HAL_GPIO_WritePin(ENC_SPI_CSS_GPIO_Port, ENC_SPI_CSS_1_Pin, GPIO_PIN_SET);
			SystemDelay(40);
			spiRxData[0] &= 0x3F;
			float enc5JointPosPrev = enc5JointPos;
			enc5JointPos =
				((uint16_t)((spiRxData[0])<<8) + (uint16_t)(spiRxData[1]))*ENCODER_5_JOINT_RESOLUTION
				- ENCODER_5_JOINT_OFFSET;

			if((enc5JointPos-enc5JointPosPrev >= 0.01) ||
			   (enc5JointPos-enc5JointPosPrev <= -0.01))
				enc5JointPos = enc5JointPosPrev;

			return enc5JointPos;

			break;
		case ENCODER_5_MOTOR:
			currPulse = ENCODER_5_MOTOR_TIMER->CNT;
			enc5MotorPos = enc5MotorPos -
					(currPulse - ENCODER_5_MOTOR_prevPulse)*(ENCODER_5_MOTOR_RESOLUTION);
			ENCODER_5_MOTOR_TIMER->CNT = ENCODER_5_MOTOR_prevPulse;
			return enc5MotorPos;
			break;
		case ENCODER_6_JOINT:
			HAL_GPIO_WritePin(ENC_SPI_CSS_GPIO_Port, ENC_SPI_CSS_2_Pin, GPIO_PIN_RESET);
			HAL_SPI_TransmitReceive(&hspi1, spiAS5048ReadCommand, spiRxData, 2, 100);
			HAL_GPIO_WritePin(ENC_SPI_CSS_GPIO_Port, ENC_SPI_CSS_2_Pin, GPIO_PIN_SET);
			SystemDelay(40);

			HAL_GPIO_WritePin(ENC_SPI_CSS_GPIO_Port, ENC_SPI_CSS_2_Pin, GPIO_PIN_RESET);
			HAL_SPI_TransmitReceive(&hspi1, spiAS5048ReadCommand, spiRxData, 2, 100);
			HAL_GPIO_WritePin(ENC_SPI_CSS_GPIO_Port, ENC_SPI_CSS_2_Pin, GPIO_PIN_SET);
			SystemDelay(40);
			spiRxData[0] &= 0x3F;
			float enc6JointPosPrev = enc6JointPos;
			enc6JointPos =
				((uint16_t)((spiRxData[0])<<8) + (uint16_t)(spiRxData[1]))*ENCODER_6_JOINT_RESOLUTION
				- ENCODER_6_JOINT_OFFSET;
			enc6JointPos = -enc6JointPos;

			if((enc6JointPos-enc6JointPosPrev >= 0.01) ||
			   (enc6JointPos-enc6JointPosPrev <= -0.01))
				enc6JointPos = enc6JointPosPrev;

			return enc6JointPos;

			break;
		case ENCODER_6_MOTOR:
			currPulse = ENCODER_6_MOTOR_TIMER->CNT;
			enc6MotorPos = enc6MotorPos -
					(currPulse - ENCODER_6_MOTOR_prevPulse)*ENCODER_6_MOTOR_RESOLUTION;
			ENCODER_6_MOTOR_TIMER->CNT = ENCODER_6_MOTOR_prevPulse;
			return -enc6MotorPos;
			break;
		default:
			break;
	}

	return 0;
}

void EncSet(ENCODER enc, float pos)
{
	switch (enc)
	{
		case ENCODER_1_JOINT:
			enc1JointPos = pos;
			enc1JointCnt = 0;
			break;
		case ENCODER_2_JOINT:
			enc2JointPos = pos;
			enc2JointCnt = 0;
			break;
		case ENCODER_3_JOINT:
			enc3JointPos = pos;
			enc3JointCnt = 0;
			break;
		case ENCODER_4_JOINT:
			enc4JointPos = pos;
			break;
		case ENCODER_4_MOTOR:
			enc4MotorPos = pos;
			ENCODER_4_MOTOR_TIMER->CNT = ENCODER_4_MOTOR_prevPulse;
			break;
		case ENCODER_5_JOINT:
			enc5JointPos = pos;
			break;
		case ENCODER_5_MOTOR:
			enc5MotorPos = pos;
			ENCODER_5_MOTOR_TIMER->CNT = ENCODER_5_MOTOR_prevPulse;
			break;
		case ENCODER_6_JOINT:
			enc6JointPos = pos;
			break;
		case ENCODER_6_MOTOR:
			enc6MotorPos = pos;
			ENCODER_6_MOTOR_TIMER->CNT = ENCODER_6_MOTOR_prevPulse;
			break;
		default:
			break;
	}
}

void EncGPIOIntCallback(uint16_t GPIO_Pin)
{
	bool pinCurrentStatus;
	bool pinPreviousStatus;
	switch (GPIO_Pin)
	{
		case ENCODER_J1_Channel1_Pin:
			pinCurrentStatus = HAL_GPIO_ReadPin(ENCODER_J1_Channel1_GPIO_Port, ENCODER_J1_Channel1_Pin);
			pinPreviousStatus = ((encPinStatus & ENCODER_1_JOINT_CHANNEL_1_STAT_POS) == ENCODER_1_JOINT_CHANNEL_1_ON);
			if((pinCurrentStatus==1) && (pinPreviousStatus==0)) // Rising edge
			{
				if ((encPinStatus & ENCODER_1_JOINT_CHANNEL_2_STAT_POS) == ENCODER_1_JOINT_CHANNEL_2_OFF)
				{
					enc1JointCnt--;
				}
				else
				{
					enc1JointCnt++;
				}
				encPinStatus = encPinStatus | (ENCODER_1_JOINT_CHANNEL_1_STAT_POS);
			}
			else if ((pinCurrentStatus==0) && (pinPreviousStatus==1)) // Falling edge
			{
				if ((encPinStatus & ENCODER_1_JOINT_CHANNEL_2_STAT_POS) == ENCODER_1_JOINT_CHANNEL_2_ON)
				{
					enc1JointCnt--;
				}
				else
				{
					enc1JointCnt++;
				}
				encPinStatus = encPinStatus & (~(ENCODER_1_JOINT_CHANNEL_1_STAT_POS));
			} // @suppress("No break at end of case")
		case ENCODER_J1_Channel2_Pin:
			pinCurrentStatus = HAL_GPIO_ReadPin(ENCODER_J1_Channel2_GPIO_Port, ENCODER_J1_Channel2_Pin);
			pinPreviousStatus = ((encPinStatus & ENCODER_1_JOINT_CHANNEL_2_STAT_POS) == ENCODER_1_JOINT_CHANNEL_2_ON);
			if((pinCurrentStatus==1) && (pinPreviousStatus==0)) // Rising edge
			{
				if ((encPinStatus & ENCODER_1_JOINT_CHANNEL_1_STAT_POS) == ENCODER_1_JOINT_CHANNEL_1_ON)
				{
					enc1JointCnt--;
				}
				else
				{
					enc1JointCnt++;
				}
				encPinStatus = encPinStatus | (ENCODER_1_JOINT_CHANNEL_2_STAT_POS);
			}
			else if ((pinCurrentStatus==0) && (pinPreviousStatus==1)) // Falling edge
			{
				if ((encPinStatus & ENCODER_1_JOINT_CHANNEL_1_STAT_POS) == ENCODER_1_JOINT_CHANNEL_1_OFF)
				{
					enc1JointCnt--;
				}
				else
				{
					enc1JointCnt++;
				}
				encPinStatus = encPinStatus & (~(ENCODER_1_JOINT_CHANNEL_2_STAT_POS));
			} // @suppress("No break at end of case")
		case ENCODER_J2_Channel1_Pin:
//			if(SystemGetFilterCounter(FILTER_COUNTER_2) == 0)
			{
				pinCurrentStatus = HAL_GPIO_ReadPin(ENCODER_J2_Channel1_GPIO_Port, ENCODER_J2_Channel1_Pin);
				pinPreviousStatus = ((encPinStatus & ENCODER_2_JOINT_CHANNEL_1_STAT_POS) == ENCODER_2_JOINT_CHANNEL_1_ON);
				if((pinCurrentStatus==1) && (pinPreviousStatus==0)) // Rising edge
				{
					if ((encPinStatus & ENCODER_2_JOINT_CHANNEL_2_STAT_POS) == ENCODER_2_JOINT_CHANNEL_2_OFF)
					{
						enc2JointCnt--;
					}
					else
					{
						enc2JointCnt++;
					}
					encPinStatus = encPinStatus | (ENCODER_2_JOINT_CHANNEL_1_STAT_POS);
				}
				else if ((pinCurrentStatus==0) && (pinPreviousStatus==1)) // Falling edge
				{
					if ((encPinStatus & ENCODER_2_JOINT_CHANNEL_2_STAT_POS) == ENCODER_2_JOINT_CHANNEL_2_ON)
					{
						enc2JointCnt--;
					}
					else
					{
						enc2JointCnt++;
					}
					encPinStatus = encPinStatus & (~(ENCODER_2_JOINT_CHANNEL_1_STAT_POS));
				}
//				SystemStartFilterCounter(FILTER_COUNTER_2);
			} // @suppress("No break at end of case")
		case ENCODER_J2_Channel2_Pin:
//			if(SystemGetFilterCounter(FILTER_COUNTER_2) == 0)
			{
				pinCurrentStatus = HAL_GPIO_ReadPin(ENCODER_J2_Channel2_GPIO_Port, ENCODER_J2_Channel2_Pin);
				pinPreviousStatus = ((encPinStatus & ENCODER_2_JOINT_CHANNEL_2_STAT_POS) == ENCODER_2_JOINT_CHANNEL_2_ON);
				if((pinCurrentStatus==1) && (pinPreviousStatus==0)) // Rising edge
				{
					if ((encPinStatus & ENCODER_2_JOINT_CHANNEL_1_STAT_POS) == ENCODER_2_JOINT_CHANNEL_1_ON)
					{
						enc2JointCnt--;
					}
					else
					{
						enc2JointCnt++;
					}
					encPinStatus = encPinStatus | (ENCODER_2_JOINT_CHANNEL_2_STAT_POS);
				}
				else if ((pinCurrentStatus==0) && (pinPreviousStatus==1)) // Falling edge
				{
					if ((encPinStatus & ENCODER_2_JOINT_CHANNEL_1_STAT_POS) == ENCODER_2_JOINT_CHANNEL_1_OFF)
					{
						enc2JointCnt--;
					}
					else
					{
						enc2JointCnt++;
					}
					encPinStatus = encPinStatus & (~(ENCODER_2_JOINT_CHANNEL_2_STAT_POS));
				}
//				SystemStartFilterCounter(FILTER_COUNTER_2);
			} // @suppress("No break at end of case")
		case ENCODER_J3_Channel1_Pin:
			pinCurrentStatus = HAL_GPIO_ReadPin(ENCODER_J3_Channel1_GPIO_Port, ENCODER_J3_Channel1_Pin);
			pinPreviousStatus = ((encPinStatus & ENCODER_3_JOINT_CHANNEL_1_STAT_POS) == ENCODER_3_JOINT_CHANNEL_1_ON);
			if((pinCurrentStatus==1) && (pinPreviousStatus==0)) // Rising edge
			{
				if ((encPinStatus & ENCODER_3_JOINT_CHANNEL_2_STAT_POS) == ENCODER_3_JOINT_CHANNEL_2_OFF)
				{
					enc3JointCnt++;
				}
				else
				{
					enc3JointCnt--;
				}
				encPinStatus = encPinStatus | (ENCODER_3_JOINT_CHANNEL_1_STAT_POS);
			}
			else if ((pinCurrentStatus==0) && (pinPreviousStatus==1)) // Falling edge
			{
				if ((encPinStatus & ENCODER_3_JOINT_CHANNEL_2_STAT_POS) == ENCODER_3_JOINT_CHANNEL_2_ON)
				{
					enc3JointCnt++;
				}
				else
				{
					enc3JointCnt--;
				}
				encPinStatus = encPinStatus & (~(ENCODER_3_JOINT_CHANNEL_1_STAT_POS));
			} // @suppress("No break at end of case")
		case ENCODER_J3_Channel2_Pin:
			pinCurrentStatus = HAL_GPIO_ReadPin(ENCODER_J3_Channel2_GPIO_Port, ENCODER_J3_Channel2_Pin);
			pinPreviousStatus = ((encPinStatus & ENCODER_3_JOINT_CHANNEL_2_STAT_POS) == ENCODER_3_JOINT_CHANNEL_2_ON);
			if((pinCurrentStatus==1) && (pinPreviousStatus==0)) // Rising edge
			{
				if ((encPinStatus & ENCODER_3_JOINT_CHANNEL_1_STAT_POS) == ENCODER_3_JOINT_CHANNEL_1_ON)
				{
					enc3JointCnt++;
				}
				else
				{
					enc3JointCnt--;
				}
				encPinStatus = encPinStatus | (ENCODER_3_JOINT_CHANNEL_2_STAT_POS);
			}
			else if ((pinCurrentStatus==0) && (pinPreviousStatus==1)) // Falling edge
			{
				if ((encPinStatus & ENCODER_3_JOINT_CHANNEL_1_STAT_POS) == ENCODER_3_JOINT_CHANNEL_1_OFF)
				{
					enc3JointCnt++;
				}
				else
				{
					enc3JointCnt--;
				}
				encPinStatus = encPinStatus & (~(ENCODER_3_JOINT_CHANNEL_2_STAT_POS));
			} // @suppress("No break at end of case")
		default:
			break;
		}
}

/******************************************************************************
 * LOCAL FUNCTION DEFINITION
 *****************************************************************************/
static inline void MX_TIM1_Init(void)
{
	TIM_Encoder_InitTypeDef sConfig = {0};
	TIM_MasterConfigTypeDef sMasterConfig = {0};

	htim1.Instance = TIM1;
	htim1.Init.Prescaler = 0;
	htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim1.Init.Period = 65535;
	htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim1.Init.RepetitionCounter = 0;
	htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
	sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
	sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
	sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
	sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
	sConfig.IC1Filter = 10;
	sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
	sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
	sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
	sConfig.IC2Filter = 10;
	if (HAL_TIM_Encoder_Init(&htim1, &sConfig) != HAL_OK)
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
}

static inline void MX_TIM2_Init(void)
{
	TIM_Encoder_InitTypeDef sConfig = {0};
	TIM_MasterConfigTypeDef sMasterConfig = {0};

	htim2.Instance = TIM2;
	htim2.Init.Prescaler = 0;
	htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim2.Init.Period = 4294967295;
	htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
	sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
	sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
	sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
	sConfig.IC1Filter = 10;
	sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
	sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
	sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
	sConfig.IC2Filter = 10;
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
}

static inline void MX_TIM3_Init(void)
{
	TIM_Encoder_InitTypeDef sConfig = {0};
	TIM_MasterConfigTypeDef sMasterConfig = {0};

	htim3.Instance = TIM3;
	htim3.Init.Prescaler = 0;
	htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim3.Init.Period = 65535;
	htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
	sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
	sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
	sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
	sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
	sConfig.IC1Filter = 5;
	sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
	sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
	sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
	sConfig.IC2Filter = 5;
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
}

static inline void MX_TIM4_Init(void)
{
	TIM_ClockConfigTypeDef sClockSourceConfig = {0};
	TIM_MasterConfigTypeDef sMasterConfig = {0};
	TIM_OC_InitTypeDef sConfigOC = {0};

	htim4.Instance = TIM4;
	htim4.Init.Prescaler = 108-1;
	htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim4.Init.Period = 100-1;
	htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
	{
		Error_Handler();
	}
	sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
	if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
	{
		Error_Handler();
	}
	if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
	{
		Error_Handler();
	}
	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
	{
		Error_Handler();
	}
	sConfigOC.OCMode = TIM_OCMODE_PWM1;
	sConfigOC.Pulse = 0;
	sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
	sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
	if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
	{
		Error_Handler();
	}
	if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
	{
	    Error_Handler();
	}
	if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
	{
		Error_Handler();
	}
	if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
	{
	    Error_Handler();
	}

	HAL_TIM_MspPostInit(&htim4);
}

static inline void MX_TIM5_Init(void)
{
	TIM_ClockConfigTypeDef sClockSourceConfig = {0};
	TIM_MasterConfigTypeDef sMasterConfig = {0};
	TIM_OC_InitTypeDef sConfigOC = {0};

	htim5.Instance = TIM5;
	htim5.Init.Prescaler = 108-1;
	htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim5.Init.Period = 100-1;
	htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	if (HAL_TIM_Base_Init(&htim5) != HAL_OK)
	{
		Error_Handler();
	}
	sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
	if (HAL_TIM_ConfigClockSource(&htim5, &sClockSourceConfig) != HAL_OK)
	{
		Error_Handler();
	}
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
	if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
	{
		Error_Handler();
	}
	if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
	{
		Error_Handler();
	}

	HAL_TIM_MspPostInit(&htim5);
}

static inline void MX_UART5_Init(void)
{
	huart5.Instance = UART5;
	huart5.Init.BaudRate = 2000000;
	huart5.Init.WordLength = UART_WORDLENGTH_8B;
	huart5.Init.StopBits = UART_STOPBITS_1;
	huart5.Init.Parity = UART_PARITY_NONE;
	huart5.Init.Mode = UART_MODE_TX_RX;
	huart5.Init.HwFlowCtl = UART_HWCONTROL_NONE;
	huart5.Init.OverSampling = UART_OVERSAMPLING_16;
	huart5.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
	huart5.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
	if (HAL_UART_Init(&huart5) != HAL_OK)
	{
		Error_Handler();
	}
}

static inline void MX_SPI1_Init(void)
{
	hspi1.Instance = SPI1;
	hspi1.Init.Mode = SPI_MODE_MASTER;
	hspi1.Init.Direction = SPI_DIRECTION_2LINES;
	hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
	hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
	hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
	hspi1.Init.NSS = SPI_NSS_SOFT;
	hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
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
}


/******************************************************************************
 * END OF FILE
 *****************************************************************************/
