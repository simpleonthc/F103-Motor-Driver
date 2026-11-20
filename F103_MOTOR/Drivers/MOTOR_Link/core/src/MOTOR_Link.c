/*
 * Motor_Link.c
 *
 *  Created on: Oct 26, 2026
 *      Author: pk
 */
#include "MOTOR_Link.h"

/**************************************************************
 ************ Functions for Main controller side **************
 **************************************************************/
#define databuf_len 16
#define databuf_overhead 2
uint8_t databuf[databuf_len];
uint8_t encodedbuf[databuf_len + databuf_overhead];
#define DECODED_TELEMETRY_SIZE 8

void ML_MainHandlePacket(ML_Main *main, uint8_t *packet) {
	switch(packet[0]) {
	case (ML_ID_TELEMETRY):
			ML_MainDecodeTelemetry(main, packet, DECODED_TELEMETRY_SIZE);
			break;
	default:
		break;
	}
}
ML_Status ML_MainDecodeTelemetry(ML_Main *main,
                             uint8_t *telemetryData,
                             size_t length)
{
//    size_t decoded_size = decodeCOBS_inplace(telemetryData, length);

    if (length != DECODED_TELEMETRY_SIZE)
        return ML_ERROR;

    main->telemetry.ML_Left_Velocity =
        (int16_t)((uint16_t)telemetryData[1] |
                 ((uint16_t)telemetryData[2] << 8));

    main->telemetry.ML_Right_Velocity =
        (int16_t)((uint16_t)telemetryData[3] |
                 ((uint16_t)telemetryData[4] << 8));

    main->telemetry.VBAT   = telemetryData[5];
    main->telemetry.FAULT  = telemetryData[6];
    main->telemetry.STATUS = telemetryData[7];

    return ML_OK;
}

/**************************************************************
 ************ Functions for Driver controller side ************
 **************************************************************/
void ML_DriverHandlePacket(ML_Driver *driver,
                           const uint8_t *packet)
{

}
ML_Status ML_DriversendTelemetry(ML_Driver *driver) {
	databuf[0] = ML_ID_TELEMETRY;
	databuf[1] = (uint8_t)(driver->telemetry.ML_Left_Velocity & 0xFF);
	databuf[2] = (uint8_t)(driver->telemetry.ML_Left_Velocity >> 8); ;
	databuf[3] = (uint8_t)(driver->telemetry.ML_Right_Velocity & 0xFF);
	databuf[4] = (uint8_t)(driver->telemetry.ML_Right_Velocity >> 8);
	databuf[5] = driver->telemetry.VBAT;
	databuf[6] = driver->telemetry.FAULT;
	databuf[7] = driver->telemetry.STATUS;

	size_t encodedSize = encodeCOBS(databuf, 8, encodedbuf, 10, true);
	ML_UARTWrite(encodedbuf, encodedSize);

	return ML_OK;
}

/**************************************************************
 ******************** GENERIC FUNCTIONS ***********************
 **************************************************************/
size_t ML_ProcessRx(ML_ProcessRX *rx, uint8_t byte) {
    if (byte == 0x00) {
        // First delimiter
        if (!rx->receiving) {
            rx->receiving = true;
            rx->index = 0;
		    rx->overflow = false;
            return 0;
        }

        // Second delimiter: decode packet
        size_t len = 0;

        if (!rx->overflow && rx->index > 0) {
        	len = decodeCOBS_inplace(rx->buffer, rx->index);
        	rx->index = 0;
			rx->overflow = false;
			return len;
        }


    }

    // Ignore bytes before first delimiter
    if (!rx->receiving || rx->overflow)
        return 0;

    if (rx->index < sizeof(rx->buffer))
        rx->buffer[rx->index++] = byte;
    else
        rx->overflow = true;

    return 0;
}

