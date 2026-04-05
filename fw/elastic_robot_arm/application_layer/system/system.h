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

#ifndef _SYSTEM_H
#define _SYSTEM_H

/******************************************************************************
 * INCLUDE
 *****************************************************************************/
#include "stm32f7xx_hal.h"

/******************************************************************************
 * PUBLIC DEFINITION
 *****************************************************************************/
#define MCO_Pin GPIO_PIN_0
#define MCO_GPIO_Port GPIOH
#define UART3_TX_Pin GPIO_PIN_8
#define UART3_TX_GPIO_Port GPIOD
#define UART3_RX_Pin GPIO_PIN_9
#define UART3_RX_GPIO_Port GPIOD
#define USB_PowerSwitchOn_Pin GPIO_PIN_6
#define USB_PowerSwitchOn_GPIO_Port GPIOG
#define USB_OverCurrent_Pin GPIO_PIN_7
#define USB_OverCurrent_GPIO_Port GPIOG
#define USB_SOF_Pin GPIO_PIN_8
#define USB_SOF_GPIO_Port GPIOA
#define USB_VBUS_Pin GPIO_PIN_9
#define USB_VBUS_GPIO_Port GPIOA
#define USB_ID_Pin GPIO_PIN_10
#define USB_ID_GPIO_Port GPIOA
#define USB_DM_Pin GPIO_PIN_11
#define USB_DM_GPIO_Port GPIOA
#define USB_DP_Pin GPIO_PIN_12
#define USB_DP_GPIO_Port GPIOA
#define TMS_Pin GPIO_PIN_13
#define TMS_GPIO_Port GPIOA
#define TCK_Pin GPIO_PIN_14
#define TCK_GPIO_Port GPIOA
#define SWO_Pin GPIO_PIN_3
#define SWO_GPIO_Port GPIOB

/***********************************************************
 * Dir pins
 ***********************************************************/
#define DIR_M1_Pin GPIO_PIN_0
#define DIR_M1_GPIO_Port GPIOE

#define DIR_M2_Pin GPIO_PIN_1
#define DIR_M2_GPIO_Port GPIOE

#define DIR_M3_Pin GPIO_PIN_2
#define DIR_M3_GPIO_Port GPIOE

#define DIR_M4_Pin GPIO_PIN_3
#define DIR_M4_GPIO_Port GPIOE

#define DIR_M5_Pin GPIO_PIN_4
#define DIR_M5_GPIO_Port GPIOE

#define DIR_M6_Pin GPIO_PIN_5
#define DIR_M6_GPIO_Port GPIOE
/***********************************************************/

/***********************************************************
 * Encoder pins
 ***********************************************************/
#define ENCODER_J1_Channel1_Pin GPIO_PIN_0
#define ENCODER_J1_Channel1_GPIO_Port GPIOD
#define ENCODER_J1_Channel2_Pin GPIO_PIN_1
#define ENCODER_J1_Channel2_GPIO_Port GPIOD

#define ENCODER_J2_Channel1_Pin GPIO_PIN_2
#define ENCODER_J2_Channel1_GPIO_Port GPIOD
#define ENCODER_J2_Channel2_Pin GPIO_PIN_3
#define ENCODER_J2_Channel2_GPIO_Port GPIOD

#define ENCODER_J3_Channel1_Pin GPIO_PIN_4
#define ENCODER_J3_Channel1_GPIO_Port GPIOD
#define ENCODER_J3_Channel2_Pin GPIO_PIN_5
#define ENCODER_J3_Channel2_GPIO_Port GPIOD
/***********************************************************/

/***********************************************************
 * Limit switch pins
 ***********************************************************/
#define LMSW_1_UB_Pin GPIO_PIN_6
#define LMSW_1_UB_GPIO_Port GPIOC
#define LMSW_1_LB_Pin GPIO_PIN_7
#define LMSW_1_LB_GPIO_Port GPIOC

#define LMSW_2_UB_Pin GPIO_PIN_8
#define LMSW_2_UB_GPIO_Port GPIOC
#define LMSW_2_LB_Pin GPIO_PIN_9
#define LMSW_2_LB_GPIO_Port GPIOC

#define LMSW_3_UB_Pin GPIO_PIN_15
#define LMSW_3_UB_GPIO_Port GPIOA
#define LMSW_3_LB_Pin GPIO_PIN_10
#define LMSW_3_LB_GPIO_Port GPIOC

#define LMSW_4_UB_Pin GPIO_PIN_11
#define LMSW_4_UB_GPIO_Port GPIOC
#define LMSW_4_LB_Pin GPIO_PIN_12
#define LMSW_4_LB_GPIO_Port GPIOC
/***********************************************************/

/***********************************************************
 * RE/DE pin
 ***********************************************************/
#define ENC_RS485_REDE_Pin GPIO_PIN_11
#define ENC_RS485_REDE_GPIO_Port GPIOB
/***********************************************************/

/***********************************************************
 * SPI CSS pin
 ***********************************************************/
#define ENC_SPI_CSS_1_Pin GPIO_PIN_4
#define ENC_SPI_CSS_2_Pin GPIO_PIN_5
#define ENC_SPI_CSS_GPIO_Port GPIOC

/***********************************************************
 * End-effector pin
 ***********************************************************/
#define ENC_EE_Pin GPIO_PIN_0
#define ENC_EE_GPIO_Port GPIOC

/***********************************************************/

typedef enum
{
	 FILTER_COUNTER_1,
	 FILTER_COUNTER_2,
	 FILTER_COUNTER_3
} FILTER_COUNTER;


/******************************************************************************
 * PUBLIC VARIABLE DECLARATION
 *****************************************************************************/

/******************************************************************************
 * PUBLIC FUNCTION PROTOTYPE
 *****************************************************************************/
void InitSystem();
void SystemStateMachineProcessing();

void SystemDelay(uint8_t delay);

void SystemStartFilterCounter(FILTER_COUNTER fltCnt);
int SystemGetFilterCounter(FILTER_COUNTER fltCnt);

void Error_Handler(void);

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

#endif
/******************************************************************************
 * END OF FILE
 *****************************************************************************/
