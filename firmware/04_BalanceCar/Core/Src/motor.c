#include "motor.h"

/* TB6612FNG Pinout (1 kHz PWM on TIM1, PSC=71, ARR=999):
 *   Left  motor (A): PWMA = TIM1_CH1 (PA8),  AIN1 = PB12, AIN2 = PB13
 *   Right motor (B): PWMB = TIM1_CH4 (PA11), BIN1 = PB14, BIN2 = PB15
 *   STBY -> 5V, VCC -> 5V, VM -> 7.4V Battery VIN+
 */
#define MOTOR_SLEW_STEP_5MS 300
#define MOTOR_RUN_MAX       960
#define MOTOR_SOFT_ZONE      25

#define MOTOR_PWM_CH_LEFT   TIM_CHANNEL_1
#define MOTOR_PWM_CH_RIGHT  TIM_CHANNEL_4

static TIM_HandleTypeDef s_htim1;
static TIM_HandleTypeDef *s_htim = NULL;
static int8_t   s_inv_left      = 1;
static int8_t   s_inv_right     = 1;
static uint16_t s_dz_left       = 0;
static uint16_t s_dz_right      = 0;
static int16_t  s_last_left     = 0;
static int16_t  s_last_right    = 0;
static int16_t  s_applied_left  = 0;
static int16_t  s_applied_right = 0;

static int16_t clamp_pwm(int32_t val)
{
    if (val > MOTOR_PWM_MAX)  return MOTOR_PWM_MAX;
    if (val < -MOTOR_PWM_MAX) return -MOTOR_PWM_MAX;
    return (int16_t)val;
}

static int16_t slew_toward(int16_t cur, int16_t target, int16_t step)
{
    if (target > cur + step) return (int16_t)(cur + step);
    if (target < cur - step) return (int16_t)(cur - step);
    return target;
}

static void apply_tb6612_channel(uint32_t pwm_ch,
                                 GPIO_TypeDef *port,
                                 uint16_t pin_in1,
                                 uint16_t pin_in2,
                                 int16_t pwm)
{
    if (s_htim == NULL) {
        return;
    }

    if (pwm > 0) {
        HAL_GPIO_WritePin(port, pin_in1, GPIO_PIN_SET);
        HAL_GPIO_WritePin(port, pin_in2, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(s_htim, pwm_ch, (uint32_t)pwm);
    } else if (pwm < 0) {
        HAL_GPIO_WritePin(port, pin_in1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(port, pin_in2, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(s_htim, pwm_ch, (uint32_t)(-pwm));
    } else {
        HAL_GPIO_WritePin(port, pin_in1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(port, pin_in2, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(s_htim, pwm_ch, 0U);
    }
}

void Motor_Init(TIM_HandleTypeDef *htim)
{
    (void)htim; /* TIM1 is configured directly on PA8 (CH1) & PA11 (CH4) */

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    TIM_OC_InitTypeDef sConfigOC = {0};
    TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM1_CLK_ENABLE();

    /* PA8 -> TIM1_CH1 (PWMA), PA11 -> TIM1_CH4 (PWMB) */
    GPIO_InitStruct.Pin   = GPIO_PIN_8 | GPIO_PIN_11;
    GPIO_InitStruct.Mode  = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* TIM1 @ 1 kHz (72 MHz / 72 / 1000) for clean TB6612FNG switching */
    s_htim1.Instance               = TIM1;
    s_htim1.Init.Prescaler         = 71U;
    s_htim1.Init.CounterMode       = TIM_COUNTERMODE_UP;
    s_htim1.Init.Period            = 999U;
    s_htim1.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    s_htim1.Init.RepetitionCounter = 0U;
    s_htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_PWM_Init(&s_htim1);

    sConfigOC.OCMode       = TIM_OCMODE_PWM1;
    sConfigOC.Pulse        = 0U;
    sConfigOC.OCPolarity   = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
    sConfigOC.OCFastMode   = TIM_OCFAST_DISABLE;
    sConfigOC.OCIdleState  = TIM_OCIDLESTATE_RESET;
    sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    HAL_TIM_PWM_ConfigChannel(&s_htim1, &sConfigOC, MOTOR_PWM_CH_LEFT);
    HAL_TIM_PWM_ConfigChannel(&s_htim1, &sConfigOC, MOTOR_PWM_CH_RIGHT);

    sBreakDeadTimeConfig.OffStateRunMode  = TIM_OSSR_DISABLE;
    sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
    sBreakDeadTimeConfig.LockLevel        = TIM_LOCKLEVEL_OFF;
    sBreakDeadTimeConfig.DeadTime         = 0U;
    sBreakDeadTimeConfig.BreakState       = TIM_BREAK_DISABLE;
    sBreakDeadTimeConfig.BreakPolarity    = TIM_BREAKPOLARITY_HIGH;
    sBreakDeadTimeConfig.AutomaticOutput  = TIM_AUTOMATICOUTPUT_DISABLE;
    HAL_TIMEx_ConfigBreakDeadTime(&s_htim1, &sBreakDeadTimeConfig);

    s_htim = &s_htim1;

    HAL_TIM_PWM_Start(s_htim, MOTOR_PWM_CH_LEFT);
    HAL_TIM_PWM_Start(s_htim, MOTOR_PWM_CH_RIGHT);
    __HAL_TIM_MOE_ENABLE(s_htim);

    Motor_Stop();
}

void Motor_Stop(void)
{
    s_last_left     = 0;
    s_last_right    = 0;
    s_applied_left  = 0;
    s_applied_right = 0;
    apply_tb6612_channel(MOTOR_PWM_CH_LEFT,  GPIOB, GPIO_PIN_12, GPIO_PIN_13, 0);
    apply_tb6612_channel(MOTOR_PWM_CH_RIGHT, GPIOB, GPIO_PIN_14, GPIO_PIN_15, 0);
}

void Motor_SetRawPWM(int16_t left_pwm, int16_t right_pwm)
{
    left_pwm  = clamp_pwm(left_pwm);
    right_pwm = clamp_pwm(right_pwm);

    s_last_left     = left_pwm;
    s_last_right    = right_pwm;
    s_applied_left  = left_pwm;
    s_applied_right = right_pwm;

    apply_tb6612_channel(MOTOR_PWM_CH_LEFT,  GPIOB, GPIO_PIN_12, GPIO_PIN_13,
                         (int16_t)(left_pwm * s_inv_left));
    apply_tb6612_channel(MOTOR_PWM_CH_RIGHT, GPIOB, GPIO_PIN_14, GPIO_PIN_15,
                         (int16_t)(right_pwm * s_inv_right));
}

static int32_t apply_soft_deadzone(int32_t cmd, uint16_t dz)
{
    int32_t abs_c = (cmd < 0) ? -cmd : cmd;
    int32_t sign  = (cmd < 0) ? -1 : 1;

    if (abs_c <= 3) {
        return 0;
    }
    if (abs_c < MOTOR_SOFT_ZONE) {
        /* Smooth ramp 0 -> dz: kills zero-crossing Parkinson chatter & current spikes */
        return sign * ((abs_c * (int32_t)dz) / MOTOR_SOFT_ZONE);
    }
    int32_t span = MOTOR_RUN_MAX - (int32_t)dz;
    if (span < 0) {
        span = 0;
    }
    return sign * ((int32_t)dz + ((abs_c - MOTOR_SOFT_ZONE) * span) / (MOTOR_PWM_MAX - MOTOR_SOFT_ZONE));
}

void Motor_SetCmd(int16_t left_cmd, int16_t right_cmd)
{
    int32_t l = apply_soft_deadzone(left_cmd,  s_dz_left);
    int32_t r = apply_soft_deadzone(right_cmd, s_dz_right);

    int16_t tgt_l = clamp_pwm(l);
    int16_t tgt_r = clamp_pwm(r);

    /* Slew-rate limit to crush plug-braking current spikes on reversal */
    s_applied_left  = slew_toward(s_applied_left,  tgt_l, MOTOR_SLEW_STEP_5MS);
    s_applied_right = slew_toward(s_applied_right, tgt_r, MOTOR_SLEW_STEP_5MS);

    s_last_left  = s_applied_left;
    s_last_right = s_applied_right;

    apply_tb6612_channel(MOTOR_PWM_CH_LEFT,  GPIOB, GPIO_PIN_12, GPIO_PIN_13,
                         (int16_t)(s_applied_left * s_inv_left));
    apply_tb6612_channel(MOTOR_PWM_CH_RIGHT, GPIOB, GPIO_PIN_14, GPIO_PIN_15,
                         (int16_t)(s_applied_right * s_inv_right));
}

void Motor_SetInvert(int8_t left_inv, int8_t right_inv)
{
    s_inv_left  = (left_inv < 0) ? -1 : 1;
    s_inv_right = (right_inv < 0) ? -1 : 1;
}

int8_t Motor_ToggleLeftInvert(void)
{
    s_inv_left = (int8_t)(-s_inv_left);
    return s_inv_left;
}

int8_t Motor_ToggleRightInvert(void)
{
    s_inv_right = (int8_t)(-s_inv_right);
    return s_inv_right;
}

int8_t Motor_GetLeftInvert(void)
{
    return s_inv_left;
}

int8_t Motor_GetRightInvert(void)
{
    return s_inv_right;
}

void Motor_SetDeadzone(uint16_t dz_left, uint16_t dz_right)
{
    s_dz_left  = (dz_left > 750U) ? 750U : dz_left;
    s_dz_right = (dz_right > 750U) ? 750U : dz_right;
}

int16_t Motor_GetLeftPWM(void)
{
    return s_last_left;
}

int16_t Motor_GetRightPWM(void)
{
    return s_last_right;
}
