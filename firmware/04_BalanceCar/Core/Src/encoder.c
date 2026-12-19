#include "encoder.h"

static TIM_HandleTypeDef s_htim2;
static TIM_HandleTypeDef s_htim3;

static uint16_t s_prev_left  = 0;
static uint16_t s_prev_right = 0;
static int16_t  s_last_left  = 0;
static int16_t  s_last_right = 0;

/* Two opposing motors on R1 U-bracket rotate opposite directions when going forward */
static int8_t   s_inv_left   = 1;
static int8_t   s_inv_right  = -1;

static void init_encoder_timer(TIM_HandleTypeDef *htim, TIM_TypeDef *inst)
{
    TIM_Encoder_InitTypeDef sConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};

    htim->Instance               = inst;
    htim->Init.Prescaler         = 0;
    htim->Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim->Init.Period            = 65535;
    htim->Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    sConfig.EncoderMode  = TIM_ENCODERMODE_TI12;
    sConfig.IC1Polarity  = TIM_ICPOLARITY_RISING;
    sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
    sConfig.IC1Filter    = 6;

    sConfig.IC2Polarity  = TIM_ICPOLARITY_RISING;
    sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
    sConfig.IC2Filter    = 6;

    HAL_TIM_Encoder_Init(htim, &sConfig);

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    HAL_TIMEx_MasterConfigSynchronization(htim, &sMasterConfig);
}

void Encoder_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* Disable legacy TIM3 5ms interrupt before re-purposing TIM3 for right encoder */
    HAL_NVIC_DisableIRQ(TIM3_IRQn);

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();

    /* Hard reset TIM2 & TIM3 to clear any CubeMX PWM/Base state */
    __HAL_RCC_TIM2_FORCE_RESET();
    __HAL_RCC_TIM2_RELEASE_RESET();
    __HAL_RCC_TIM3_FORCE_RESET();
    __HAL_RCC_TIM3_RELEASE_RESET();

    /* Configure PA0, PA1 (TIM2_CH1/2) and PA6, PA7 (TIM3_CH1/2) as pull-up inputs */
    GPIO_InitStruct.Pin  = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_6 | GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    init_encoder_timer(&s_htim2, TIM2);
    init_encoder_timer(&s_htim3, TIM3);

    __HAL_TIM_SET_COUNTER(&s_htim2, 0U);
    __HAL_TIM_SET_COUNTER(&s_htim3, 0U);

    HAL_TIM_Encoder_Start(&s_htim2, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&s_htim3, TIM_CHANNEL_ALL);

    Encoder_Reset();
}

void Encoder_Reset(void)
{
    s_prev_left  = (uint16_t)__HAL_TIM_GET_COUNTER(&s_htim2);
    s_prev_right = (uint16_t)__HAL_TIM_GET_COUNTER(&s_htim3);
    s_last_left  = 0;
    s_last_right = 0;
}

void Encoder_ReadDelta(int16_t *left_delta, int16_t *right_delta)
{
    uint16_t cur_l = (uint16_t)__HAL_TIM_GET_COUNTER(&s_htim2);
    uint16_t cur_r = (uint16_t)__HAL_TIM_GET_COUNTER(&s_htim3);

    /* Unsigned wrap-around subtraction -> exact signed 16-bit delta without losing pulses */
    int16_t dl = (int16_t)((int16_t)(cur_l - s_prev_left)  * s_inv_left);
    int16_t dr = (int16_t)((int16_t)(cur_r - s_prev_right) * s_inv_right);

    s_prev_left  = cur_l;
    s_prev_right = cur_r;
    s_last_left  = dl;
    s_last_right = dr;

    if (left_delta)  *left_delta  = dl;
    if (right_delta) *right_delta = dr;
}

int16_t Encoder_GetLastLeft(void)
{
    return s_last_left;
}

int16_t Encoder_GetLastRight(void)
{
    return s_last_right;
}

void Encoder_SetInvert(int8_t left_inv, int8_t right_inv)
{
    s_inv_left  = (left_inv  < 0) ? -1 : 1;
    s_inv_right = (right_inv < 0) ? -1 : 1;
}

int8_t Encoder_ToggleLeftInvert(void)
{
    s_inv_left = (int8_t)(-s_inv_left);
    return s_inv_left;
}

int8_t Encoder_ToggleRightInvert(void)
{
    s_inv_right = (int8_t)(-s_inv_right);
    return s_inv_right;
}

int8_t Encoder_GetLeftInvert(void)
{
    return s_inv_left;
}

int8_t Encoder_GetRightInvert(void)
{
    return s_inv_right;
}
