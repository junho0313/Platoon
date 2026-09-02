#include "encoder.h"

extern TIM_HandleTypeDef htim1; // 구동 모터 PWM (CH1: 좌, CH3: 우)
extern TIM_HandleTypeDef htim2; // 좌측 엔코더
extern TIM_HandleTypeDef htim3; // 우측 엔코더

static int32_t  enc_l_prev  = 0;
static int32_t  enc_r_prev  = 0;
static int16_t  enc_l_delta = 0;
static int16_t  enc_r_delta = 0;

void Encoder_Init(void)
{
    // 모터 방향 핀 기본 전진(Low)
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5,  GPIO_PIN_RESET);

    // 모터 PWM 시작
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    Motor_SetDutyPercent(0);

    // 엔코더 인터페이스 시작
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);

    __HAL_TIM_SET_COUNTER(&htim2, 0);
    __HAL_TIM_SET_COUNTER(&htim3, 0);

    enc_l_prev  = 0;
    enc_r_prev  = 0;
    enc_l_delta = 0;
    enc_r_delta = 0;
}

// 0 ~ 100 (%) 듀티를 TIM1 ARR(8999) 기준 카운터로 환산
void Motor_SetDutyPercent(uint8_t duty_percent)
{
    if (duty_percent > 100) duty_percent = 100;

    uint32_t pulse = (uint32_t)duty_percent * 8999 / 100;

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pulse); // 좌측 모터
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, pulse); // 우측 모터
}

// 호출 시점 사이의 엔코더 변화량(Delta) 갱신
void Encoder_Update(void)
{
    int32_t enc_l_now = (int32_t)__HAL_TIM_GET_COUNTER(&htim2);
    enc_l_delta = (int16_t)(enc_l_now - enc_l_prev);
    enc_l_prev  = enc_l_now;

    uint16_t enc_r_raw = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    enc_r_delta = (int16_t)(enc_r_raw - (uint16_t)enc_r_prev);
    enc_r_prev  = (int32_t)enc_r_raw;
}

int16_t Encoder_GetLeftDelta(void)
{
    return enc_l_delta;
}

int16_t Encoder_GetRightDelta(void)
{
    return enc_r_delta;
}
