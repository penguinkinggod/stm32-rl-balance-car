#ifndef __BALANCE_CTRL_H
#define __BALANCE_CTRL_H

#include <stdint.h>

typedef enum {
    BAL_MODE_STOP   = 0,
    BAL_MODE_MANUAL = 1,
    BAL_MODE_PID    = 2,
    BAL_MODE_RL     = 3
} BalanceMode_t;

typedef struct {
    float    roll_zero;   /* Mechanical equilibrium angle on Roll axis (deg) */
    int8_t   axis_sign;   /* +1 or -1 so forward lean produces positive err  */
    float    kp;          /* Upright P gain (PWM per deg)                    */
    float    kd;          /* Upright D gain (PWM per deg/s)                  */
    float    kv;          /* Virtual velocity loop gain                      */
    float    ki_v;        /* Virtual position drift integrator gain          */
    uint16_t dz_left;     /* Left TT motor deadzone PWM (0..500)             */
    uint16_t dz_right;    /* Right TT motor deadzone PWM (0..500)            */
    float    fall_deg;    /* Safety tilt cutoff (deg), default 42.0          */
    float    kyaw;        /* Yaw anti-spin gain (PWM per deg/s), persisted   */
} BalanceParams_t;

void Balance_Init(void);
void Balance_SetMode(BalanceMode_t mode);
BalanceMode_t Balance_GetMode(void);
uint8_t Balance_IsFallen(void);

/* Remote drive commands: speed in [-1, 1], turn in [-1, 1] */
void Balance_SetDrive(float speed_norm, float turn_norm);

/* Access & update live tunable parameters */
BalanceParams_t *Balance_GetParams(void);
void Balance_ApplyDeadzone(void);

/* Persist all parameters + wheel polarity in STM32 internal Flash (Page 63) */
uint8_t Balance_LoadFromFlash(void);
uint8_t Balance_SaveToFlash(void);

/* Must be called at fixed 200 Hz (every 5 ms) */
void Balance_Step5ms(float roll_deg, float gx_dps);

/* Feed gyro Z (deg/s) and 5ms encoder deltas before each Balance_Step5ms */
void Balance_SetYawRate(float gz_dps);
void Balance_SetEncoders(int16_t left_delta, int16_t right_delta);

#endif /* __BALANCE_CTRL_H */
