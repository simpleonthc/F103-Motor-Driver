/*
 * MOTOR_Link.h
 *
 *  Created on: Oct 26, 2026
 *      Author: pk
 */

#ifndef MOTOR_LINK_CORE_INC_MOTOR_LINK_H_
#define MOTOR_LINK_CORE_INC_MOTOR_LINK_H_

#include <stdint.h>
#include <stdio.h>
#include <stdbool.h>
#include "MOTOR_Link_Types.h"
#include "motor_link_uart.h"
#include "cobs.h"

void ML_MainHandlePacket(ML_Main *main, uint8_t *packet);
ML_Status ML_MainDecodeTelemetry(ML_Main *self, uint8_t *buffer, size_t length);
ML_Status ML_sendTelemetry(ML_Driver *self);

void ML_DriverHandlePacket(ML_Driver *driver, const uint8_t *packet);
ML_Status ML_DriversendTelemetry(ML_Driver *driver);

size_t ML_ProcessRx(ML_ProcessRX *rx, uint8_t byte);

/*
 * @brief:
 * @Param:
 * @retval:
 * */

#endif /* MOTOR_LINK_CORE_INC_MOTOR_LINK_H_ */
