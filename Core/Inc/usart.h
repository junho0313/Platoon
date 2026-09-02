#ifndef __USART_H
#define __USART_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/* 프로토콜 상수 */
#define RX_HEADER       0xAA
#define RX_FOOTER       0x55
#define TX_HEADER       0xBB
#define TX_FOOTER       0x55
#define STEER_OFFSET    70

/* 함수 선언 */
void    USART_Init(void);
uint8_t USART_GetMotorDuty(void);
int8_t  USART_GetSteeringDeg(void);

void USART_SendTelemetry(
            int8_t   steer_deg,
            int16_t  left_delta,
            int16_t  right_delta,
            uint16_t dist_cm
			);

#ifdef __cplusplus
}
#endif

#endif /* __USART_H */
