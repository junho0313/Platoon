#ifndef __ENCODER_H
#define __ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/* 물리 파라미터 (라파에서 오도메트리 계산 시에도 사용) */
#define ENC_COUNTS_PER_REV   1560.0f
#define WHEEL_DIAMETER_MM    65.0f

void    Encoder_Init(void);
void    Motor_SetDutyPercent(uint8_t duty_percent); // 0 ~ 100% 연속 듀티 입력
void    Encoder_Update(void);
int16_t Encoder_GetLeftDelta(void);
int16_t Encoder_GetRightDelta(void);

#ifdef __cplusplus
}
#endif

#endif /* __ENCODER_H */
