#include "balance_ctrl.h"
#include "motor.h"
#include "encoder.h"
#include "rl_actor.h"
#include "stm32f1xx_hal.h"
#include <math.h>
#include <string.h>

#define DEG_TO_RAD        0.0174532925f
#define CFG_FLASH_ADDR    0x0800FC00U  /* STM32F103C8T6 Page 63 (last 1 KB) */
#define CFG_FLASH_MAGIC   0x5A3C6613U  /* Bumped for R1 MG310 Encoder v3    */

typedef struct {
    uint32_t magic;
    float    roll_zero;
    float    kp;
    float    kd;
    float    kv;
    float    ki_v;
    float    kyaw;
    uint16_t dz_left;
    uint16_t dz_right;
    int8_t   axis_sign;
    int8_t   inv_left;
    int8_t   inv_right;
    int8_t   enc_inv_left;
    int8_t   enc_inv_right;
    uint8_t  reserved[3];
    uint32_t checksum;
} SavedConfig_t;

static BalanceParams_t s_params;
static BalanceMode_t   s_mode = BAL_MODE_STOP;
static uint8_t         s_fallen = 0;
static uint16_t        s_upright_cnt = 0; /* Auto-resume counter when held upright */

/* Remote commands */
static float s_cmd_speed = 0.0f; /* [-1, 1] */
static float s_cmd_turn  = 0.0f; /* [-1, 1] */

/* Real encoder velocity/position state (MiniBalance-proven 100 Hz parallel PI loop) */
static float   s_enc_vel      = 0.0f; /* normalized [-1.5, 1.5] for RL obs */
static float   s_enc_lpf      = 0.0f; /* filtered 10ms sum of L+R counts */
static float   s_enc_int      = 0.0f; /* true position integral (counts) */
static int32_t s_enc_acc_l    = 0;
static int32_t s_enc_acc_r    = 0;
static uint8_t s_vel_div      = 0;
static float   s_vel_pwm_hold = 0.0f;

/* Yaw (gyro Z) anti-spin loop: damping + heading hold */
static float s_yaw_rate    = 0.0f; /* deg/s */
static float s_yaw_heading = 0.0f; /* deg, integrated while not turning */

/* RL (PPO) actor state (100 Hz = every 2nd 5ms tick, exact match to env_balance_car_r1.py!) */
static uint8_t s_rl_div      = 0;
static float   s_rl_u_prev   = 0.0f;
static float   s_rl_u_prev2  = 0.0f;
static float   s_rl_v_norm   = 0.0f; /* EMA 0.7/0.3 of wheel angular speed / 40.0 rad/s */
static float   s_rl_pos_err  = 0.0f; /* wheel position integral error (m), clamped +/-0.40 */
static int32_t s_rl_enc_l    = 0;
static int32_t s_rl_enc_r    = 0;

void Balance_SetYawRate(float gz_dps) { s_yaw_rate = gz_dps; }

void Balance_SetEncoders(int16_t left_delta, int16_t right_delta)
{
    /* Accumulate 5ms ticks for the 10ms (100 Hz) parallel velocity loop */
    s_enc_acc_l += left_delta;
    s_enc_acc_r += right_delta;
    s_rl_enc_l  += left_delta;
    s_rl_enc_r  += right_delta;

    /* Normalized velocity (legacy helper) */
    float v_meas = 0.5f * (float)(left_delta + right_delta) / 30.0f;
    if (v_meas > 1.5f)  v_meas = 1.5f;
    if (v_meas < -1.5f) v_meas = -1.5f;
    s_enc_vel = 0.70f * s_enc_vel + 0.30f * v_meas;
}


static float clampf(float x, float lo, float hi)
{
    if (x > hi) return hi;
    if (x < lo) return lo;
    return x;
}

static void reset_internal_states(void)
{
    s_enc_vel      = 0.0f;
    s_enc_lpf      = 0.0f;
    s_enc_int      = 0.0f;
    s_enc_acc_l    = 0;
    s_enc_acc_r    = 0;
    s_vel_div      = 0;
    s_vel_pwm_hold = 0.0f;
    s_rl_div       = 0;
    s_rl_u_prev    = 0.0f;
    s_rl_u_prev2   = 0.0f;
    s_rl_v_norm    = 0.0f;
    s_rl_pos_err   = 0.0f;
    s_rl_enc_l     = 0;
    s_rl_enc_r     = 0;
    s_cmd_speed    = 0.0f;
    s_cmd_turn     = 0.0f;
    s_yaw_heading  = 0.0f;
}

static uint32_t calc_checksum(const SavedConfig_t *cfg)
{
    const uint32_t *words = (const uint32_t *)cfg;
    uint32_t n = (uint32_t)(sizeof(SavedConfig_t) / 4U) - 1U;
    uint32_t acc = 0x13579BDFU;
    for (uint32_t i = 0; i < n; i++) {
        acc ^= words[i] + 0x9E3779B9U + (acc << 6) + (acc >> 2);
    }
    return acc;
}

void Balance_Init(void)
{
    /* Built-in tuned defaults for WHEELTEC R1 (MG310 7.4V + Hall Encoders + TB6612) */
    s_params.roll_zero = 0.0f;
    s_params.axis_sign = 1;
    s_params.kp        = 55.0f;
    s_params.kd        = 1.8f;
    s_params.kv        = 0.45f;
    s_params.ki_v      = 0.25f;
    s_params.dz_left   = 30U;
    s_params.dz_right  = 30U;
    s_params.fall_deg  = 42.0f;
    s_params.kyaw      = 0.0f;

    s_mode   = BAL_MODE_STOP;
    s_fallen = 0;
    s_upright_cnt = 0;
    reset_internal_states();
    Balance_ApplyDeadzone();
}

uint8_t Balance_LoadFromFlash(void)
{
    SavedConfig_t cfg;
    memcpy(&cfg, (const void *)CFG_FLASH_ADDR, sizeof(SavedConfig_t));
    if (cfg.magic != CFG_FLASH_MAGIC || cfg.checksum != calc_checksum(&cfg)) {
        return 0U;
    }

    s_params.roll_zero = cfg.roll_zero;
    s_params.kp        = cfg.kp;
    s_params.kd        = cfg.kd;
    s_params.kv        = cfg.kv;
    s_params.ki_v      = cfg.ki_v;
    s_params.kyaw      = cfg.kyaw;
    s_params.dz_left   = cfg.dz_left;
    s_params.dz_right  = cfg.dz_right;
    s_params.axis_sign = (cfg.axis_sign < 0) ? -1 : 1;

    Motor_SetInvert(cfg.inv_left, cfg.inv_right);
    Encoder_SetInvert(cfg.enc_inv_left, cfg.enc_inv_right);
    Balance_ApplyDeadzone();
    return 1U;
}

uint8_t Balance_SaveToFlash(void)
{
    SavedConfig_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.magic         = CFG_FLASH_MAGIC;
    cfg.roll_zero     = s_params.roll_zero;
    cfg.kp            = s_params.kp;
    cfg.kd            = s_params.kd;
    cfg.kv            = s_params.kv;
    cfg.ki_v          = s_params.ki_v;
    cfg.kyaw          = s_params.kyaw;
    cfg.dz_left       = s_params.dz_left;
    cfg.dz_right      = s_params.dz_right;
    cfg.axis_sign     = s_params.axis_sign;
    cfg.inv_left      = Motor_GetLeftInvert();
    cfg.inv_right     = Motor_GetRightInvert();
    cfg.enc_inv_left  = Encoder_GetLeftInvert();
    cfg.enc_inv_right = Encoder_GetRightInvert();
    cfg.checksum      = calc_checksum(&cfg);

    Motor_Stop();

    HAL_FLASH_Unlock();
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t page_err = 0;
    erase.TypeErase   = FLASH_TYPEERASE_PAGES;
    erase.PageAddress = CFG_FLASH_ADDR;
    erase.NbPages     = 1;

    if (HAL_FLASHEx_Erase(&erase, &page_err) != HAL_OK) {
        HAL_FLASH_Lock();
        return 0U;
    }

    const uint32_t *words = (const uint32_t *)&cfg;
    uint32_t n = (uint32_t)(sizeof(SavedConfig_t) / 4U);
    for (uint32_t i = 0; i < n; i++) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, CFG_FLASH_ADDR + i * 4U, words[i]) != HAL_OK) {
            HAL_FLASH_Lock();
            return 0U;
        }
    }

    HAL_FLASH_Lock();
    return 1U;
}

void Balance_ApplyDeadzone(void)
{
    Motor_SetDeadzone(s_params.dz_left, s_params.dz_right);
}

BalanceParams_t *Balance_GetParams(void)
{
    return &s_params;
}

void Balance_SetMode(BalanceMode_t mode)
{
    s_mode = mode;
    s_fallen = 0;
    s_upright_cnt = 0;
    reset_internal_states();
    Balance_ApplyDeadzone();

    if (mode == BAL_MODE_STOP) {
        Motor_Stop();
    }
}

BalanceMode_t Balance_GetMode(void)
{
    return s_mode;
}

uint8_t Balance_IsFallen(void)
{
    return s_fallen;
}

void Balance_SetDrive(float speed_norm, float turn_norm)
{
    s_cmd_speed = clampf(speed_norm, -1.0f, 1.0f);
    s_cmd_turn  = clampf(turn_norm,  -1.0f, 1.0f);
}

void Balance_Step5ms(float roll_deg, float gx_dps)
{
    if (s_mode == BAL_MODE_STOP) {
        Motor_Stop();
        return;
    }
    if (s_mode == BAL_MODE_MANUAL) {
        return; /* Keep manual raw PWM set via Motor_SetRawPWM */
    }

    float err_deg  = (roll_deg - s_params.roll_zero) * (float)s_params.axis_sign;
    float rate_dps = gx_dps * (float)s_params.axis_sign;

    /* Safety fall cutoff + convenient hands-free upright auto-resume */
    if (!s_fallen) {
        if (fabsf(err_deg) > s_params.fall_deg) {
            s_fallen = 1;
            s_upright_cnt = 0;
            reset_internal_states();
            Motor_Stop();
            return;
        }
    } else {
        Motor_Stop();
        /* Hold upright within +/- 8 deg for 0.6 s (120 ticks) to auto-resume! */
        if (fabsf(err_deg) < 8.0f && fabsf(rate_dps) < 25.0f) {
            if (++s_upright_cnt >= 120U) {
                s_fallen = 0;
                s_upright_cnt = 0;
                reset_internal_states();
            }
        } else {
            s_upright_cnt = 0;
        }
        return;
    }

    int16_t steer_pwm = (int16_t)(s_cmd_turn * 240.0f);

    /* Anti-spin: oppose measured yaw rate and slowly pull heading back */
    if (fabsf(s_cmd_turn) < 0.05f) {
        s_yaw_heading = clampf(s_yaw_heading + s_yaw_rate * 0.005f, -60.0f, 60.0f);
    } else {
        s_yaw_heading = 0.0f;
    }
    float yaw_corr = clampf(s_params.kyaw * (s_yaw_rate + 1.5f * s_yaw_heading), -200.0f, 200.0f);
    steer_pwm = (int16_t)(steer_pwm + (int16_t)yaw_corr);

    if (s_mode == BAL_MODE_PID)
    {
        /* Parallel Upright PD (200 Hz) + Velocity/Position PI (100 Hz)
         * Proven MiniBalance R1 architecture: positive velocity feedback directly
         * kicks wheels forward to lean body backward and brake instantly. */
        float bal_pwm = s_params.kp * err_deg + s_params.kd * rate_dps;

        if (++s_vel_div >= 2U) {
            s_vel_div = 0;
            float enc_sum = (float)(s_enc_acc_l + s_enc_acc_r);
            s_enc_acc_l = 0;
            s_enc_acc_r = 0;

            s_enc_lpf = 0.70f * s_enc_lpf + 0.30f * enc_sum;
            s_enc_int += s_enc_lpf - 120.0f * s_cmd_speed;
            s_enc_int = clampf(s_enc_int, -10000.0f, 10000.0f);

            /* Factory R1 scale: KV=0.60 -> ~6.0 PWM/(cnt/10ms), KI=0.14 -> ~0.035 PWM/cnt */
            s_vel_pwm_hold = s_params.kv * 10.0f * s_enc_lpf
                           + s_params.ki_v * 0.25f * s_enc_int;
        }

        float u_pwm = bal_pwm + s_vel_pwm_hold;
        u_pwm = clampf(u_pwm, -(float)MOTOR_PWM_MAX, (float)MOTOR_PWM_MAX);

        Motor_SetCmd((int16_t)u_pwm - steer_pwm, (int16_t)u_pwm + steer_pwm);
    }
    else if (s_mode == BAL_MODE_RL)
    {
        /* WHEELTEC R1 MG310 Real-Encoder PPO Actor (100 Hz = every 2nd 5ms tick)
         * Exact observation parity with rl_sim/env_balance_car_r1.py! */
        if (++s_rl_div < 2U) {
            return;
        }
        s_rl_div = 0;

        float enc_avg = 0.5f * (float)(s_rl_enc_l + s_rl_enc_r);
        s_rl_enc_l = 0;
        s_rl_enc_r = 0;

        /* MG310: 1040 counts/rev -> 2*pi/1040 rad/cnt; over 10ms, /40 rad/s = *0.015104 */
        float w_norm = enc_avg * 0.015104f;
        s_rl_v_norm = 0.70f * s_rl_v_norm + 0.30f * w_norm;

        /* Wheel displacement (r = 0.024 m): 2*pi*0.024/1040 = 0.0001450 m/cnt */
        float dx_m = enc_avg * 0.0001450f;
        s_rl_pos_err = clampf(s_rl_pos_err + dx_m - (0.50f * s_cmd_speed) * 0.010f, -0.40f, 0.40f);

        float obs[RL_OBS_DIM];
        /* -1.8 deg aligns PPO's zero-crossing with the exact same Z=5.20 as PID */
        obs[0] = clampf(((err_deg - 1.8f) * DEG_TO_RAD) / 0.5f, -4.0f, 4.0f);
        obs[1] = clampf((rate_dps * DEG_TO_RAD) / 5.0f, -4.0f, 4.0f);
        obs[2] = s_rl_u_prev;
        obs[3] = s_rl_u_prev2;
        obs[4] = clampf(s_rl_v_norm, -1.5f, 1.5f);
        obs[5] = s_cmd_speed;
        obs[6] = clampf(s_rl_pos_err / 0.20f, -2.0f, 2.0f);

        float u_raw = RL_Actor_Forward(obs);
        float u = 0.65f * u_raw + 0.35f * s_rl_u_prev;

        s_rl_u_prev2 = s_rl_u_prev;
        s_rl_u_prev  = u;

        int16_t base_pwm = (int16_t)(u * (float)MOTOR_PWM_MAX);
        Motor_SetCmd(base_pwm - steer_pwm, base_pwm + steer_pwm);
    }
}
