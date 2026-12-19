#ifndef __MPU6050_H
#define __MPU6050_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

/* MPU6050 7-bit address = 0x68 (AD0=GND), HAL uses 8-bit shifted address */
#define MPU6050_ADDR             (0x68U << 1)

/* Key Register Addresses */
#define MPU6050_REG_SMPLRT_DIV   0x19U
#define MPU6050_REG_CONFIG       0x1AU
#define MPU6050_REG_GYRO_CONFIG  0x1BU
#define MPU6050_REG_ACCEL_CONFIG 0x1CU
#define MPU6050_REG_ACCEL_XOUT_H 0x3BU
#define MPU6050_REG_PWR_MGMT_1   0x6BU
#define MPU6050_REG_WHO_AM_I     0x75U

/* 1D Kalman Filter state */
typedef struct {
    float angle;     /* Filtered angle (deg) */
    float bias;      /* Estimated gyro bias (deg/s) */
    float P[2][2];   /* Error covariance matrix */
    float Q_angle;   /* Process noise variance for angle */
    float Q_bias;    /* Process noise variance for gyro bias */
    float R_measure; /* Measurement noise variance (accel) */
} Kalman1D_t;

/* MPU6050 full state & sensor data */
typedef struct {
    /* Raw 16-bit ADC values */
    int16_t raw_ax, raw_ay, raw_az;
    int16_t raw_gx, raw_gy, raw_gz;

    /* Startup static gyro offsets (LSB) */
    float gx_offset, gy_offset, gz_offset;

    /* Physical quantities: accel in g, gyro in deg/s */
    float ax, ay, az;
    float gx, gy, gz;

    /* Raw accelerometer tilt angles (deg) */
    float acc_pitch;
    float acc_roll;

    /* Kalman-filtered tilt angles (deg) */
    float pitch; /* Rotation around Y-axis, matches +gy */
    float roll;  /* Rotation around X-axis, matches +gx */

    Kalman1D_t kf_pitch;
    Kalman1D_t kf_roll;
} MPU6050_t;

/* Public APIs */
void MPU6050_RecoverBus(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef *hi2c, MPU6050_t *dev, uint8_t *who_am_i);
HAL_StatusTypeDef MPU6050_CalibrateGyro(I2C_HandleTypeDef *hi2c, MPU6050_t *dev, uint16_t samples);
HAL_StatusTypeDef MPU6050_Update(I2C_HandleTypeDef *hi2c, MPU6050_t *dev, float dt_sec);

#endif /* __MPU6050_H */
