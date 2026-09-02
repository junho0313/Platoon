#include "supersonic.h"

/* CubeMX에서 생성된 TIM10 핸들 참조 */
extern TIM_HandleTypeDef htim10;

/* 초음파 측정용 내부 정적 변수 */
static volatile uint32_t us_rise_tick = 0;
static volatile uint8_t  us_measuring = 0;
static volatile uint16_t us_dist_cm   = 9999;
static volatile uint8_t  us_obstacle  = 0;
static uint8_t           dwt_ready    = 0;

/* DWT(Data Watchpoint and Trace) 타이머 초기화 (정밀 10us 지연용) */
static void DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/* 마이크로초(us) 단위 딜레이 */
static void Delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t target = us * (SystemCoreClock / 1000000UL);

    while ((DWT->CYCCNT - start) < target) {
    }
}

/* Trig 핀에 10us 트리거 펄스 인가 (PB9) */
static void Trig_Pulse(void)
{
    // CubeMX 라벨에 맞춰 US_TRIG_GPIO_Port / US_TRIG_Pin 사용
    // 라벨 미설정 시 GPIOB / GPIO_PIN_9 로 대체 가능
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
    Delay_us(10);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
}

// 초음파 센서 모듈 초기화 및 타이머 입력 캡처 시작
void Supersonic_Init(void)
{
    us_rise_tick = 0;
    us_measuring = 0;
    us_dist_cm   = 9999;
    us_obstacle  = 0;

    if (!dwt_ready) {
        DWT_Init();
        dwt_ready = 1;
    }

    // TIM10 입력 캡처 인터럽트 가동 (PB8 Echo 수신 대기)
    HAL_TIM_IC_Start_IT(&htim10, TIM_CHANNEL_1);
}

// 초음파 트리거 발사 함수 (주기적으로 호출)
void Supersonic_Trigger(void)
{
    Trig_Pulse();
}

// 측정된 최근 거리(cm) 반환
uint16_t Supersonic_GetDistanceCm(void)
{
    return us_dist_cm;
}

// 장애물 존재 여부 (15cm 이하 감지 시 1 반환)
uint8_t Supersonic_HasObstacle(void)
{
    return us_obstacle;
}

// 타이머 입력 캡처 인터럽트 콜백 (Echo 펄스 폭 측정 및 거리 계산)
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM10)
    {
        // 1. Rising Edge 감지: 펄스 시작 시점 기록 후 Falling 감지로 변경
        if (!us_measuring)
        {
            us_rise_tick = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
            us_measuring = 1;
            __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_FALLING);
        }
        // 2. Falling Edge 감지: 펄스 종료 시점 계산 후 거리 산출
        else
        {
            uint32_t fall = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
            uint32_t pulse_us;

            // 타이머 카운터 오버플로우 처리 (16비트 기준)
            if (fall >= us_rise_tick) {
                pulse_us = fall - us_rise_tick;
            } else {
                pulse_us = (65535U - us_rise_tick) + fall + 1U;
            }

            // 음속 계산: 거리(cm) = 시간(us) / 58
            us_dist_cm = (uint16_t)(pulse_us / 58U);
            us_obstacle = (us_dist_cm <= ULTRASONIC_STOP_CM) ? 1U : 0U;
            us_measuring = 0;

            // 다음 측정을 위해 Rising 감지로 복원
            __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_RISING);
        }
    }
}
