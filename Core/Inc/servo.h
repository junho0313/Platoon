#ifndef INC_SERVO_H_
#define INC_SERVO_H_

#include "stm32f4xx_hal.h"
#include <stdint.h>

#define SERVO_MIN_DEG   -50
#define SERVO_MAX_DEG    50

void   Servo_Init(void);
void   Servo_Apply(int8_t deg);
int8_t Servo_GetAngle(void);
void   Servo_Test_Loop(uint32_t interval_ms);

#endif /* INC_SERVO_H_ */
