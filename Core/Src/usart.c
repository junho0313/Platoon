#include "usart.h"
#include <string.h>

extern UART_HandleTypeDef huart2;

#define RX_HEADER    0xAA
#define RX_FOOTER    0x55
#define TX_HEADER    0xBB
#define TX_FOOTER    0x55
#define STEER_OFFSET 70

static uint8_t          rx_single_byte;
static uint8_t          rx_packet[4];
static uint8_t          rx_idx = 0;

static volatile uint8_t g_motor_duty = 0;
static volatile int8_t  g_steer_deg  = 0;
static uint8_t          tx_buf[9];

void USART_Init(void)
{
    rx_idx = 0;
    // 1바이트 단위로 인터럽트 수신 시작 (바이트 밀림 방지)
    HAL_UART_Receive_IT(&huart2, &rx_single_byte, 1);
}

uint8_t USART_GetMotorDuty(void)
{
    return g_motor_duty;
}

int8_t USART_GetSteeringDeg(void)
{
    return g_steer_deg;
}

void USART_SendTelemetry(
    int8_t   steer_deg,
    int16_t  left_delta,
    int16_t  right_delta,
    uint16_t dist_cm)
{
    tx_buf[0] = TX_HEADER;
    tx_buf[1] = (uint8_t)(steer_deg + STEER_OFFSET);

    tx_buf[2] = (uint8_t)((left_delta >> 8) & 0xFF);
    tx_buf[3] = (uint8_t)(left_delta & 0xFF);

    tx_buf[4] = (uint8_t)((right_delta >> 8) & 0xFF);
    tx_buf[5] = (uint8_t)(right_delta & 0xFF);

    tx_buf[6] = (uint8_t)((dist_cm >> 8) & 0xFF);
    tx_buf[7] = (uint8_t)(dist_cm & 0xFF);

    tx_buf[8] = TX_FOOTER;

    HAL_UART_Transmit(&huart2, tx_buf, 9, 10);
}

/* UART 1바이트 수신 콜백 및 동기화 상태 머신 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        uint8_t ch = rx_single_byte;

        if (rx_idx == 0)
        {
            if (ch == RX_HEADER)
            {
                rx_packet[0] = ch;
                rx_idx = 1;
            }
        }
        else if (rx_idx < 3)
        {
            rx_packet[rx_idx++] = ch;
        }
        else if (rx_idx == 3)
        {
            if (ch == RX_FOOTER)
            {
                rx_packet[3] = ch;
                // 패킷 동기화 성공 -> 데이터 반영
                g_motor_duty = rx_packet[1];
                g_steer_deg  = (int8_t)rx_packet[2] - STEER_OFFSET;
                HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5); // 수신 확인용 토글
            }
            rx_idx = 0; // 다음 프레임 대기
        }

        HAL_UART_Receive_IT(&huart2, &rx_single_byte, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        __HAL_UART_CLEAR_OREFLAG(huart);
        rx_idx = 0;
        HAL_UART_Receive_IT(&huart2, &rx_single_byte, 1);
    }
}
