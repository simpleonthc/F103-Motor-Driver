/*
 * motor_link_uart.c
 *
 *  Created on: Oct 26, 2026
 *      Author: pk
 */

#include "motor_link_uart.h"
extern ML_UARTInterface ML_DriverUART;
//extern ML_Main ML_MasterInstance;

ML_Status ML_UARTWrite(uint8_t *pData, size_t data_len)
{
    if (ML_DriverUART.tx_flag == 0)
        return ML_TX_BUSY;

    ML_DriverUART.tx_flag = 0;

    HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(ML_DriverUART.huart, pData, data_len);

    if (status != HAL_OK) {
    	ML_DriverUART.tx_flag = 1;
        return ML_TX_ERROR;
    }

    return ML_OK;
}

ML_Status ML_UARTRead(uint8_t *pData, size_t data_len) {
	HAL_UART_Receive_DMA(ML_DriverUART.huart, pData, data_len);
	return ML_OK;
}

ML_Status ML_UARTStartReceive(void)
{
    HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(
    		ML_DriverUART.huart,
			ML_DriverUART.rx_dma_buffer,
        sizeof(ML_DriverUART.rx_dma_buffer)
    );

    if (status != HAL_OK)
        return ML_ERROR;

    // Avoid half-transfer callbacks
    __HAL_DMA_DISABLE_IT(
    		ML_DriverUART.huart->hdmarx,
        DMA_IT_HT
    );

    return ML_OK;
}

//void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart,
//                                uint16_t Size)
//{
//    if (huart == ML_MainUART.huart)
//    {
//    	//ML_ProcessRx(rx, byte);
//        ML_UARTStartReceive();
//    }
//}
//
//void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
//	if (huart->Instance == USART2) {
//		ML_DriverUART.tx_flag = 1;
////		HAL_GPIO_TogglePin(ACT1_GPIO_Port, ACT1_Pin);
//	}
//}
