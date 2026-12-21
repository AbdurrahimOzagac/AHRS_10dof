#ifndef TELEMETRY_H
#define TELEMETRY_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

/*
 * Roll, pitch, yaw (derece) ve altitude (metre) degerlerini periyodik olarak
 * UART'tan gonderir (non-blocking, interrupt ile).
 * Format: "roll,pitch,yaw,altitude\r\n"
 */

void Telemetry_Init(UART_HandleTypeDef *huart, uint32_t period_ms);
void Telemetry_Update(float roll_deg, float pitch_deg, float yaw_deg, float altitude_m);

#endif /* TELEMETRY_H */
