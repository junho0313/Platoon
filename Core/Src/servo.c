#include "servo.h"

extern TIM_HandleTypeDef htim4;

/* 눕혀진 구조에 맞춘 조향 중립 펄스폭 (1750us) */
#define SERVO_CENTER_US     1750
#define SERVO_TRIM_US       0

#define SERVO_PULSE_MIN     1100
#define SERVO_PULSE_MAX     2400

#define DEG_TO_US(d)        (SERVO_CENTER_US + SERVO_TRIM_US + ((int32_t)(d) * 1000 / 90))

// 현재 적용된 조향각 저장 변수
static int8_t g_current_steer_deg = 0;

void Servo_Init(void)
{
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
    Servo_Apply(0); // 부팅 시 직진(0도 -> 1750us)
}

void Servo_Apply(int8_t deg)
{
    if (deg >  SERVO_MAX_DEG) deg =  SERVO_MAX_DEG;
    if (deg <  SERVO_MIN_DEG) deg =  SERVO_MIN_DEG;

    g_current_steer_deg = deg; // 현재 각도 갱신

    int32_t pulse_us = DEG_TO_US(deg);

    if (pulse_us < SERVO_PULSE_MIN) pulse_us = SERVO_PULSE_MIN;
    if (pulse_us > SERVO_PULSE_MAX) pulse_us = SERVO_PULSE_MAX;

    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, (uint32_t)pulse_us);
}

int8_t Servo_GetAngle(void)
{
    return g_current_steer_deg;
}

void Servo_Test_Loop(uint32_t interval_ms)
{
    static uint32_t last_time = 0;
    static uint8_t step = 0;

    // 테스트 각도 순환: 좌(-30도) -> 직진(0도) -> 우(+30도) -> 직진(0도)
    static const int8_t test_angles[] = {-70, 0, 70, 0};
    const uint8_t total_steps = sizeof(test_angles) / sizeof(test_angles[0]);

    uint32_t current_time = HAL_GetTick();

    if (current_time - last_time >= interval_ms)
    {
        last_time = current_time;
        Servo_Apply(test_angles[step]);
        step = (step + 1) % total_steps;
    }
}
