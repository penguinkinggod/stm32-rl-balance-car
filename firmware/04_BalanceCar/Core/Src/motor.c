#include "motor.h"

static TIM_HandleTypeDef *s_htim = NULL;
static int8_t   s_inv_left  = 1;
static int8_t   s_inv_right = 1;
static uint16_t s_dz_left   = 0;
static uint16_t s_dz_right  = 0;
static int16_t  s_last_left  = 0;
static int16_t  s_last_right = 0;

static int16_t clamp_pwm(int32_t val)
{
    if (val > MOTOR_PWM_MAX)  return MOTOR_PWM_MAX;
    if (val < -MOTOR_PWM_MAX) return -MOTOR_PWM_MAX;
    return (int16_t)val;
}

/* L9110S_FOUR channel wiring:
 * Left  motor (MOTORA): A1 = TIM2_CH1 (PA0), A2 = TIM2_CH2 (PA1)
 * Right motor (MOTORB): B1 = TIM2_CH3 (PA2), B2 = TIM2_CH4 (PA3)
 */
static void apply_l9110s_pair(uint32_t ch_fwd, uint32_t ch_rev, int16_t pwm)
{
    if (s_htim == NULL) {
        return;
    }

    if (pwm > 0) {
        __HAL_TIM_SET_COMPARE(s_htim, ch_fwd, (uint32_t)pwm);
        __HAL_TIM_SET_COMPARE(s_htim, ch_rev, 0U);
    } else if (pwm < 0) {
        __HAL_TIM_SET_COMPARE(s_htim, ch_fwd, 0U);
        __HAL_TIM_SET_COMPARE(s_htim, ch_rev, (uint32_t)(-pwm));
    } else {
        __HAL_TIM_SET_COMPARE(s_htim, ch_fwd, 0U);
        __HAL_TIM_SET_COMPARE(s_htim, ch_rev, 0U);
    }
}

void Motor_Init(TIM_HandleTypeDef *htim)
{
    s_htim = htim;
    if (s_htim == NULL) {
        return;
    }

    HAL_TIM_PWM_Start(s_htim, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(s_htim, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(s_htim, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(s_htim, TIM_CHANNEL_4);

    Motor_Stop();
}

void Motor_Stop(void)
{
    s_last_left  = 0;
    s_last_right = 0;
    apply_l9110s_pair(TIM_CHANNEL_1, TIM_CHANNEL_2, 0);
    apply_l9110s_pair(TIM_CHANNEL_3, TIM_CHANNEL_4, 0);
}

void Motor_SetRawPWM(int16_t left_pwm, int16_t right_pwm)
{
    left_pwm  = clamp_pwm(left_pwm);
    right_pwm = clamp_pwm(right_pwm);

    s_last_left  = left_pwm;
    s_last_right = right_pwm;

    apply_l9110s_pair(TIM_CHANNEL_1, TIM_CHANNEL_2, (int16_t)(left_pwm * s_inv_left));
    apply_l9110s_pair(TIM_CHANNEL_3, TIM_CHANNEL_4, (int16_t)(right_pwm * s_inv_right));
}

void Motor_SetCmd(int16_t left_cmd, int16_t right_cmd)
{
    int32_t l = left_cmd;
    int32_t r = right_cmd;

    if (l > 0)      l += (int32_t)s_dz_left;
    else if (l < 0) l -= (int32_t)s_dz_left;

    if (r > 0)      r += (int32_t)s_dz_right;
    else if (r < 0) r -= (int32_t)s_dz_right;

    Motor_SetRawPWM(clamp_pwm(l), clamp_pwm(r));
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

void Motor_SetDeadzone(uint16_t dz_left, uint16_t dz_right)
{
    s_dz_left  = (dz_left > 500U) ? 500U : dz_left;
    s_dz_right = (dz_right > 500U) ? 500U : dz_right;
}

int16_t Motor_GetLeftPWM(void)
{
    return s_last_left;
}

int16_t Motor_GetRightPWM(void)
{
    return s_last_right;
}
