/*
 * motor_link_uart.c
 *
 *  Created on: Oct 26, 2026
 *      Author: pk
 */

#include "motor_link_uart.h"
extern ML_UARTInterface ML_DriverUART;
extern ML_Driver ML_DriverInstance;
extern ML_ProcessRX rxInstance;

ML_Status ML_UARTWrite(uint8_t *pData, size_t data_len)
{
    if (ML_DriverUART.tx_flag == 0)
        return ML_TX_BUSY;

    ML_DriverUART.tx_flag = 0;
    memcpy(ML_DriverUART.tx_buffer, pData, data_len);

    HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(ML_DriverUART.huart,
													ML_DriverUART.tx_buffer,
													data_len);

    if (status != HAL_OK) {
    	ML_DriverUART.tx_flag = 1;
        return ML_TX_ERROR;
    }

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

    __HAL_DMA_DISABLE_IT(ML_DriverUART.huart->hdmarx, DMA_IT_HT);

    return ML_OK;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == ML_DriverUART.huart)
    {
        if (huart->RxState == HAL_UART_STATE_READY)
        {
            ML_UARTStartReceive();
        }
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart,
                                uint16_t Size)
{
    if (huart->Instance == ML_DriverUART.huart->Instance)
    {
        for (uint16_t i = 0; i < Size; i++)
        {
            size_t len = ML_ProcessRx(
                &rxInstance,
                ML_DriverUART.rx_dma_buffer[i]
            );

            if (len > 0)
            {
				ML_DriverHandlePacket(
					&ML_DriverInstance,
					rxInstance.buffer,
					len,
					HAL_GetTick()
				);
            }
        }
        ML_UARTStartReceive();
    }
}
