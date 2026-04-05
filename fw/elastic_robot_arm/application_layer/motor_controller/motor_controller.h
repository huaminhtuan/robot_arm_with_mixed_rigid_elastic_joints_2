/******************************************************************************
 * ROBOT WITH MIXED RIGID-ELASTIC JOINTS
 *****************************************************************************/
/******************************************************************************
 * Brief description:
 * Module		: motor_controller.h
 * Description	:
 * Tool			:
 * Chip			:
 * Version		:
 * History		:
 *
 * Author		: Hua Minh Tuan
 * Notes		:
 *****************************************************************************/

#ifndef _MOTOR_CONTROLLER_H
#define _MOTOR_CONTROLLER_H

/******************************************************************************
 * INCLUDE
 *****************************************************************************/

/******************************************************************************
 * PUBLIC DEFINITION
 *****************************************************************************/
#define JOINT_1_UB 2.879793 // 165 degree
#define JOINT_1_LB -2.879793 // -165 degree
#define JOINT_1_INITIAL_POS 0 // 0 degree

#define JOINT_2_UB 3.490659 // 200 degree
#define JOINT_2_LB 0 // 0 degree
#define JOINT_2_INITIAL_POS 0 // 0 degree

#define JOINT_3_UB -0.436332 // -25 degree
#define JOINT_3_LB -2.792527 // -160 degree
#define JOINT_3_INITIAL_POS -0.436332 // -25 degree

#define JOINT_4_UB 2.617994 // 150 degree
#define JOINT_4_LB -2.617994 // -150 degree
#define JOINT_4_INITIAL_POS 0 // 0 degree

#define JOINT_5_UB 0.523599 // 30 degree
#define JOINT_5_LB -0.523599 // -30 degree
#define JOINT_5_INITIAL_POS 0 // 0 degree

#define JOINT_6_UB 0.523599 // 30 degree
#define JOINT_6_LB -0.523599 // -30 degree
#define JOINT_6_INITIAL_POS 0 // 0 degree

typedef enum
{
	MOTOR_1,
	MOTOR_2,
	MOTOR_3,
	MOTOR_4,
	MOTOR_5,
	MOTOR_6,
} MOTOR;

typedef enum
{
	ENCODER_1_JOINT,
	ENCODER_2_JOINT,
	ENCODER_3_JOINT,
	ENCODER_4_JOINT,
	ENCODER_4_MOTOR,
	ENCODER_5_JOINT,
	ENCODER_5_MOTOR,
	ENCODER_6_JOINT,
	ENCODER_6_MOTOR
} ENCODER;

typedef enum
{
	MOTOR_DIR_NEGATIVE = GPIO_PIN_SET,
	MOTOR_DIR_POSITIVE = GPIO_PIN_RESET
}MOTOR_DIR;

/******************************************************************************
 * PUBLIC VARIABLE
 *****************************************************************************/

/******************************************************************************
 * PUBLIC FUNCTION PROTOTYPE
 *****************************************************************************/
void InitMotor();
void MotorSetDutyCycle(MOTOR motor, float dutyCycle, MOTOR_DIR dir);
float MotorGetDutyCycle(MOTOR motor);

double EncRead(ENCODER enc);
void EncSet(ENCODER enc, float pos);

void EncGPIOIntCallback(uint16_t GPIO_Pin);

#endif
/******************************************************************************
 * END OF FILE
 *****************************************************************************/
