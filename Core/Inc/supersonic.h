#ifndef __SUPERSONIC_H
#define __SUPERSONIC_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/* 안전 정지 기준 거리 (cm) */
#define ULTRASONIC_STOP_CM  15

/* 함수 인터페이스 */
void     Supersonic_Init(void);
void     Supersonic_Trigger(void);
uint16_t Supersonic_GetDistanceCm(void);
uint8_t  Supersonic_HasObstacle(void);

#ifdef __cplusplus
}
#endif

#endif /* __SUPERSONIC_H */
