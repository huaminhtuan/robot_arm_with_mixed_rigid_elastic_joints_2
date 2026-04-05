/******************************************************************************
 * ROBOT WITH MIXED RIGID-ELASTIC JOINTS
 *****************************************************************************/
/******************************************************************************
 * Brief description:
 * Module		: log.c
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
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <stdbool.h>
#include "main.h"
#include "log.h"
#include "motor_controller.h"

/******************************************************************************
 * LOCAL DEFINITION
 *****************************************************************************/
#define LOG_TX_BUFFER_SIZE		100
#define LOG_RX_BUFFER_SIZE		100

#ifdef DEBUG_SYS
#define LOG_RECEIVED_FRAME_LEN	1
#else
#define LOG_RECEIVED_FRAME_LEN	25
#endif


/******************************************************************************
 * LOCAL VARIABLE DECLARATION
 *****************************************************************************/
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart3_tx;
DMA_HandleTypeDef hdma_usart3_rx;
static bool transmitInProgress = false;
static bool receiveDone = false;

static char LogTxBuffer[LOG_TX_BUFFER_SIZE];
static char LogRxBuffer[LOG_RX_BUFFER_SIZE];

/******************************************************************************
 * LOCAL FUNCTION PROTOTYPE
 *****************************************************************************/
static inline void MX_USART3_UART_Init(void);

/******************************************************************************
 * PUBLIC FUNCTION DEFINITION
 *****************************************************************************/
/**
 * @brief :
 * @param :
 * @return:
 */
void InitLog()
{
	MX_USART3_UART_Init();
	HAL_UART_Receive_DMA(&huart3, (uint8_t *)(LogRxBuffer), LOG_RECEIVED_FRAME_LEN);
}

/**
 * @brief :
 * @param :
 * @return:
 */
void LogPrint(LOG_MESSAGE_TYPE_t messageType, const char *string,...)
{
	while(transmitInProgress);

	uint8_t userStringStartPosition = 0;
	memset((void *) LogTxBuffer, 0, sizeof(LogTxBuffer));

	switch (messageType)
	{
	case LOG_INFO:
		strncpy(LogTxBuffer, "INFO: ", 6);
		userStringStartPosition = 6;
		break;
	case LOG_DEBUG:
		strncpy(LogTxBuffer, "DEBUG: ", 7);
		userStringStartPosition = 7;
		break;
	case LOG_WARNING:
		strncpy(LogTxBuffer, "WARNING: ", 9);
		userStringStartPosition = 9;
		break;
	case LOG_ERROR:
		strncpy(LogTxBuffer, "ERROR: ", 7);
		userStringStartPosition = 7;
		break;
	default:
		break;
	}

	va_list arg;

	va_start(arg, string);
	vsprintf((char *) (LogTxBuffer+userStringStartPosition), string, arg);
	va_end(arg);

	uint16_t len = strlen(LogTxBuffer);
	HAL_UART_Transmit_DMA(&huart3, (uint8_t*)(LogTxBuffer), len);

	transmitInProgress = true;
}

LOG_RECEIVE_PROGRESS_t LogCheckReceiveDone()
{
	if(receiveDone)
	{
		receiveDone = false;
		HAL_UART_Receive_DMA(&huart3, (uint8_t *)(LogRxBuffer), LOG_RECEIVED_FRAME_LEN);
		return LOG_RECEIVE_PROGRESS_DONE;
	}
	else
	{
		return LOG_RECEIVE_PROGRESS_WAITING;
	}
}

void LogGetReceivedData(char *data)
{
	int i = 0;
	for(i=0; i<LOG_RECEIVED_FRAME_LEN; i++)
	{
		*data = LogRxBuffer[i];
		data++;
	}
}

/******************************************************************************
 * LOCAL FUNCTION DEFINITION
 *****************************************************************************/
/**
 * @brief USART3 Initialization Function
 * @param None
 * @retval None
 */
static inline void MX_USART3_UART_Init(void)
{
	huart3.Instance = USART3;
	huart3.Init.BaudRate = 921600;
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
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
//	UNUSED(huart);
	if(huart->Instance == USART3)
		transmitInProgress = false;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if(huart->Instance == USART3)
		receiveDone = true;
}

/******************************************************************************
 * END OF FILE
 *****************************************************************************/
