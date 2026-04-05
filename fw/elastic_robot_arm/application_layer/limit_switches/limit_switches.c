/******************************************************************************
 * ROBOT WITH MIXED RIGID-ELASTIC JOINTS
 *****************************************************************************/
/******************************************************************************
 * Brief description:
 * Module		: limit_switches.c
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
#include "limit_switches.h"
#include "log.h"
#include "motor_controller.h"

/******************************************************************************
 * LOCAL DEFINITION
 *****************************************************************************/
#define LMSW_1_UB_STAT_POS 0x0001
#define LMSW_1_UB_ON 0x0001
#define LMSW_1_UB_OFF 0x0000

#define LMSW_1_LB_STAT_POS 0x0002
#define LMSW_1_LB_ON 0x0002
#define LMSW_1_LB_OFF 0x0000

#define LMSW_2_UB_STAT_POS 0x0004
#define LMSW_2_UB_ON 0x0004
#define LMSW_2_UB_OFF 0x0000

#define LMSW_2_LB_STAT_POS 0x0008
#define LMSW_2_LB_ON 0x0008
#define LMSW_2_LB_OFF 0x0000

#define LMSW_3_UB_STAT_POS 0x0010
#define LMSW_3_UB_ON 0x0010
#define LMSW_3_UB_OFF 0x0000

#define LMSW_3_LB_STAT_POS 0x0020
#define LMSW_3_LB_ON 0x0020
#define LMSW_3_LB_OFF 0x0000

#define LMSW_4_UB_STAT_POS 0x0040
#define LMSW_4_UB_ON 0x0040
#define LMSW_4_UB_OFF 0x0000

#define LMSW_4_LB_STAT_POS 0x0080
#define LMSW_4_LB_ON 0x0080
#define LMSW_4_LB_OFF 0x0000

/******************************************************************************
 * LOCAL VARIABLE DECLARATION
 *****************************************************************************/
static short lmswStatus = 0x0000; // Current status of the limit switches

/******************************************************************************
 * LOCAL FUNCTION PROTOTYPE
 *****************************************************************************/

/******************************************************************************
 * PUBLIC FUNCTION DEFINITION
 *****************************************************************************/
/**
 * @brief : Initialise GPIO pins for limit switches
 * @param :
 * @return:
 */
void InitSwitches()
{
}

/**
 * @brief : Check status of the switches
 * @param :
 * @return:
 */
bool LimitSwCheckStatus(LMSW lmsw)
{
	switch (lmsw)
	{
		case LMSW_1_LB:
			if((lmswStatus & LMSW_1_LB_STAT_POS) == LMSW_1_LB_ON)
				return 1;
			else
				return 0;
			break;
		case LMSW_1_UB:
			if((lmswStatus & LMSW_1_UB_STAT_POS) == LMSW_1_UB_ON)
				return 1;
			else
				return 0;
			break;
		case LMSW_2_LB:
			if((lmswStatus & LMSW_2_LB_STAT_POS) == LMSW_2_LB_ON)
				return 1;
			else
				return 0;
			break;
		case LMSW_2_UB:
			if((lmswStatus & LMSW_2_UB_STAT_POS) == LMSW_2_UB_ON)
				return 1;
			else
				return 0;
			break;
		case LMSW_3_LB:
			if((lmswStatus & LMSW_3_LB_STAT_POS) == LMSW_3_LB_ON)
				return 1;
			else
				return 0;
			break;
		case LMSW_3_UB:
			if((lmswStatus & LMSW_3_UB_STAT_POS) == LMSW_3_UB_ON)
				return 1;
			else
				return 0;
			break;
		case LMSW_4_LB:
			if((lmswStatus & LMSW_4_LB_STAT_POS) == LMSW_4_LB_ON)
				return 1;
			else
				return 0;
			break;
		case LMSW_4_UB:
			if((lmswStatus & LMSW_4_UB_STAT_POS) == LMSW_4_UB_ON)
				return 1;
			else
				return 0;
			break;
		default:
			break;
	}
	return 0;
}

/**
 * @brief GPIO interrupt callback function
 * @param None
 * @retval None
 */
void LimitSwGPIOIntCallback(uint16_t GPIO_Pin)
{
	bool pinCurrentStatus;
	bool pinPreviousStatus;
	switch (GPIO_Pin)
	{
		case LMSW_1_UB_Pin:
			pinCurrentStatus = HAL_GPIO_ReadPin(LMSW_1_UB_GPIO_Port, LMSW_1_UB_Pin);
			pinPreviousStatus = ((lmswStatus & LMSW_1_UB_STAT_POS) == LMSW_1_UB_ON);
			if((pinCurrentStatus==1) && (pinPreviousStatus==0)) // Rising edge
			{
				lmswStatus = lmswStatus | (LMSW_1_UB_STAT_POS);
				if(MotorGetDutyCycle(MOTOR_1)>0)
					MotorSetDutyCycle(MOTOR_1, 0, MOTOR_DIR_NEGATIVE);
			}
			else if((pinCurrentStatus==0) && (pinPreviousStatus==1)) // Falling edge
				lmswStatus = lmswStatus & (~(LMSW_1_UB_STAT_POS)); // @suppress("No break at end of case")
		case LMSW_1_LB_Pin:
			pinCurrentStatus = HAL_GPIO_ReadPin(LMSW_1_LB_GPIO_Port, LMSW_1_LB_Pin);
			pinPreviousStatus = ((lmswStatus & LMSW_1_LB_STAT_POS) == LMSW_1_LB_ON);
			if((pinCurrentStatus==1) && (pinPreviousStatus==0)) // Rising edge
			{
				lmswStatus = lmswStatus | (LMSW_1_LB_STAT_POS);
				if(MotorGetDutyCycle(MOTOR_1)<0)
					MotorSetDutyCycle(MOTOR_1, 0, MOTOR_DIR_NEGATIVE);
			}
			else if((pinCurrentStatus==0) && (pinPreviousStatus==1)) // Falling edge
				lmswStatus = lmswStatus & (~(LMSW_1_LB_STAT_POS)); // @suppress("No break at end of case")
		case LMSW_2_UB_Pin:
			pinCurrentStatus = HAL_GPIO_ReadPin(LMSW_2_UB_GPIO_Port, LMSW_2_UB_Pin);
			pinPreviousStatus = ((lmswStatus & LMSW_2_UB_STAT_POS) == LMSW_2_UB_ON);
			if((pinCurrentStatus==1) && (pinPreviousStatus==0)) // Rising edge
			{
				lmswStatus = lmswStatus | (LMSW_2_UB_STAT_POS);
				if(MotorGetDutyCycle(MOTOR_2)>0)
					MotorSetDutyCycle(MOTOR_2, 0, MOTOR_DIR_NEGATIVE);
			}
			else if((pinCurrentStatus==0) && (pinPreviousStatus==1)) // Falling edge
				lmswStatus = lmswStatus & (~(LMSW_2_UB_STAT_POS)); // @suppress("No break at end of case")
		case LMSW_2_LB_Pin:
			pinCurrentStatus = HAL_GPIO_ReadPin(LMSW_2_LB_GPIO_Port, LMSW_2_LB_Pin);
			pinPreviousStatus = ((lmswStatus & LMSW_2_LB_STAT_POS) == LMSW_2_LB_ON);
			if((pinCurrentStatus==1) && (pinPreviousStatus==0)) // Rising edge
			{
				lmswStatus = lmswStatus | (LMSW_2_LB_STAT_POS);
				if(MotorGetDutyCycle(MOTOR_2)<0)
					MotorSetDutyCycle(MOTOR_2, 0, MOTOR_DIR_NEGATIVE);
			}
			else if((pinCurrentStatus==0) && (pinPreviousStatus==1)) // Falling edge
				lmswStatus = lmswStatus & (~(LMSW_2_LB_STAT_POS)); // @suppress("No break at end of case")
		case LMSW_3_UB_Pin:
			pinCurrentStatus = HAL_GPIO_ReadPin(LMSW_3_UB_GPIO_Port, LMSW_3_UB_Pin);
			pinPreviousStatus = ((lmswStatus & LMSW_3_UB_STAT_POS) == LMSW_3_UB_ON);
			if((pinCurrentStatus==1) && (pinPreviousStatus==0)) // Rising edge
			{
				lmswStatus = lmswStatus | (LMSW_3_UB_STAT_POS);
				if(MotorGetDutyCycle(MOTOR_3)>0)
				{
					MotorSetDutyCycle(MOTOR_3, 0, MOTOR_DIR_NEGATIVE);
					MotorSetDutyCycle(MOTOR_2, 0, MOTOR_DIR_NEGATIVE);
				}
			}
			else if((pinCurrentStatus==0) && (pinPreviousStatus==1)) // Falling edge
				lmswStatus = lmswStatus & (~(LMSW_3_UB_STAT_POS)); // @suppress("No break at end of case")
		case LMSW_3_LB_Pin:
			pinCurrentStatus = HAL_GPIO_ReadPin(LMSW_3_LB_GPIO_Port, LMSW_3_LB_Pin);
			pinPreviousStatus = ((lmswStatus & LMSW_3_LB_STAT_POS) == LMSW_3_LB_ON);
			if((pinCurrentStatus==1) && (pinPreviousStatus==0)) // Rising edge
			{
				lmswStatus = lmswStatus | (LMSW_3_LB_STAT_POS);
				if(MotorGetDutyCycle(MOTOR_3)<0)
				{
					MotorSetDutyCycle(MOTOR_3, 0, MOTOR_DIR_NEGATIVE);
					MotorSetDutyCycle(MOTOR_2, 0, MOTOR_DIR_NEGATIVE);
				}
			}
			else if((pinCurrentStatus==0) && (pinPreviousStatus==1)) // Falling edge
				lmswStatus = lmswStatus & (~(LMSW_3_LB_STAT_POS)); // @suppress("No break at end of case")
		case LMSW_4_UB_Pin:
			pinCurrentStatus = HAL_GPIO_ReadPin(LMSW_4_UB_GPIO_Port, LMSW_4_UB_Pin);
			pinPreviousStatus = ((lmswStatus & LMSW_4_UB_STAT_POS) == LMSW_4_UB_ON);
			if((pinCurrentStatus==1) && (pinPreviousStatus==0)) // Rising edge
			{
				lmswStatus = lmswStatus | (LMSW_4_UB_STAT_POS);
				if(MotorGetDutyCycle(MOTOR_4)>0)
					MotorSetDutyCycle(MOTOR_4, 0, MOTOR_DIR_NEGATIVE);
			}
			else if((pinCurrentStatus==0) && (pinPreviousStatus==1)) // Falling edge
				lmswStatus = lmswStatus & (~(LMSW_4_UB_STAT_POS)); // @suppress("No break at end of case")
		case LMSW_4_LB_Pin:
			pinCurrentStatus = HAL_GPIO_ReadPin(LMSW_4_LB_GPIO_Port, LMSW_4_LB_Pin);
			pinPreviousStatus = ((lmswStatus & LMSW_4_LB_STAT_POS) == LMSW_4_LB_ON);
			if((pinCurrentStatus==1) && (pinPreviousStatus==0)) // Rising edge
			{
				lmswStatus = lmswStatus | (LMSW_4_LB_STAT_POS);
				if(MotorGetDutyCycle(MOTOR_4)<0)
					MotorSetDutyCycle(MOTOR_4, 0, MOTOR_DIR_NEGATIVE);
			}
			else if((pinCurrentStatus==0) && (pinPreviousStatus==1)) // Falling edge
				lmswStatus = lmswStatus & (~(LMSW_4_LB_STAT_POS)); // @suppress("No break at end of case")
		default:
			break;
	}
}


/******************************************************************************
 * LOCAL FUNCTION DEFINITION
 *****************************************************************************/

/******************************************************************************
 * END OF FILE
 *****************************************************************************/
