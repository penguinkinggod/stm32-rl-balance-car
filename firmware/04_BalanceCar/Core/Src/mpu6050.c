#include "mpu6050.h"
#include <math.h>
#include <string.h>

#define RAD_TO_DEG        57.2957795f
#define ACCEL_SENS_2G     16384.0f   /* +/- 2g         */
#define GYRO_SENS_2000DPS 16.4f      /* +/- 2000 deg/s */
#define MPU_I2C_TIMEOUT   4U

static void i2c_short_delay(void)
{
    for (volatile uint32_t i = 0; i < 60U; i++) {
        __NOP();
    }
}

void MPU6050_RecoverBus(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == NULL || hi2c->Instance != I2C1) {
        return;
    }

    HAL_I2C_DeInit(hi2c);

    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    gpio.Pin   = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode  = GPIO_MODE_OUTPUT_OD;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
    i2c_short_delay();

    /* Fast 9 SCL clock pulses (~0.2 ms total) to release any slave holding SDA low */
    for (int i = 0; i < 9; i++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        i2c_short_delay();
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        i2c_short_delay();
    }

    /* Generate STOP condition */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
    i2c_short_delay();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    i2c_short_delay();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
    i2c_short_delay();

    /* Hard-reset I2C1 peripheral silicon to clear STM32F1 BUSY errata cleanly */
    __HAL_RCC_I2C1_FORCE_RESET();
    i2c_short_delay();
    __HAL_RCC_I2C1_RELEASE_RESET();
    i2c_short_delay();

    HAL_I2C_Init(hi2c);
}

static void Kalman1D_Init(Kalman1D_t *kf, float init_angle)
{
    kf->angle     = init_angle;
    kf->bias      = 0.0f;
    kf->P[0][0]   = 0.0f;
    kf->P[0][1]   = 0.0f;
    kf->P[1][0]   = 0.0f;
    kf->P[1][1]   = 0.0f;
    kf->Q_angle   = 0.001f;
    kf->Q_bias    = 0.003f;
    kf->R_measure = 0.35f; /* Trust gyro more during sharp acceleration to prevent accel-coupling runaway */
}

static float Kalman1D_Update(Kalman1D_t *kf, float new_angle, float new_rate, float dt)
{
    /* 1. Predict */
    float rate = new_rate - kf->bias;
    kf->angle += dt * rate;

    kf->P[0][0] += dt * (dt * kf->P[1][1] - kf->P[0][1] - kf->P[1][0] + kf->Q_angle);
    kf->P[0][1] -= dt * kf->P[1][1];
    kf->P[1][0] -= dt * kf->P[1][1];
    kf->P[1][1] += kf->Q_bias * dt;

    /* 2. Update */
    float S  = kf->P[0][0] + kf->R_measure;
    float K0 = kf->P[0][0] / S;
    float K1 = kf->P[1][0] / S;

    float y = new_angle - kf->angle;
    kf->angle += K0 * y;
    kf->bias  += K1 * y;

    float P00_temp = kf->P[0][0];
    float P01_temp = kf->P[0][1];

    kf->P[0][0] -= K0 * P00_temp;
    kf->P[0][1] -= K0 * P01_temp;
    kf->P[1][0] -= K1 * P00_temp;
    kf->P[1][1] -= K1 * P01_temp;

    return kf->angle;
}

static HAL_StatusTypeDef MPU6050_WriteReg(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                             &val, 1, MPU_I2C_TIMEOUT);
}

static HAL_StatusTypeDef MPU6050_ReadRaw(I2C_HandleTypeDef *hi2c, MPU6050_t *dev)
{
    uint8_t buf[14];
    HAL_StatusTypeDef ret = HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, MPU6050_REG_ACCEL_XOUT_H,
                                             I2C_MEMADD_SIZE_8BIT, buf, 14, MPU_I2C_TIMEOUT);
    if (ret != HAL_OK) {
        /* Auto-heal STM32F1 I2C1 BUSY/EMI lockup in <0.3 ms and retry once immediately */
        MPU6050_RecoverBus(hi2c);
        ret = HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, MPU6050_REG_ACCEL_XOUT_H,
                               I2C_MEMADD_SIZE_8BIT, buf, 14, MPU_I2C_TIMEOUT);
        if (ret != HAL_OK) {
            return ret;
        }
    }

    dev->raw_ax = (int16_t)((buf[0]  << 8) | buf[1]);
    dev->raw_ay = (int16_t)((buf[2]  << 8) | buf[3]);
    dev->raw_az = (int16_t)((buf[4]  << 8) | buf[5]);
    /* buf[6..7] is temperature, skipped */
    dev->raw_gx = (int16_t)((buf[8]  << 8) | buf[9]);
    dev->raw_gy = (int16_t)((buf[10] << 8) | buf[11]);
    dev->raw_gz = (int16_t)((buf[12] << 8) | buf[13]);

    return HAL_OK;
}

HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef *hi2c, MPU6050_t *dev, uint8_t *who_am_i)
{
    HAL_StatusTypeDef ret;
    uint8_t id = 0;

    memset(dev, 0, sizeof(MPU6050_t));

    if (__HAL_I2C_GET_FLAG(hi2c, I2C_FLAG_BUSY) != RESET) {
        MPU6050_RecoverBus(hi2c);
    }

    /* 1. Read WHO_AM_I (0x68 = MPU6050, 0x70 = MPU6500 / compatible clone) */
    ret = HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, MPU6050_REG_WHO_AM_I,
                           I2C_MEMADD_SIZE_8BIT, &id, 1, MPU_I2C_TIMEOUT);
    if (ret != HAL_OK) {
        MPU6050_RecoverBus(hi2c);
        ret = HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, MPU6050_REG_WHO_AM_I,
                               I2C_MEMADD_SIZE_8BIT, &id, 1, MPU_I2C_TIMEOUT);
    }
    if (who_am_i != NULL) {
        *who_am_i = id;
    }
    if (ret != HAL_OK || (id != 0x68U && id != 0x70U)) {
        return HAL_ERROR;
    }

    /* 2. Soft reset, wait 100ms, then wake up with X-Gyro PLL clock */
    if (MPU6050_WriteReg(hi2c, MPU6050_REG_PWR_MGMT_1, 0x80U) != HAL_OK) return HAL_ERROR;
    HAL_Delay(100);
    if (MPU6050_WriteReg(hi2c, MPU6050_REG_PWR_MGMT_1, 0x01U) != HAL_OK) return HAL_ERROR;

    /* 3. DLPF = 0x03 (~44Hz Accel / 42Hz Gyro, internal rate = 1kHz) */
    if (MPU6050_WriteReg(hi2c, MPU6050_REG_CONFIG, 0x03U) != HAL_OK) return HAL_ERROR;

    /* 4. Sample rate = 1kHz / (1 + 4) = 200Hz (matches 5ms TIM3) */
    if (MPU6050_WriteReg(hi2c, MPU6050_REG_SMPLRT_DIV, 0x04U) != HAL_OK) return HAL_ERROR;

    /* 5. Gyro full scale = +/- 2000 deg/s (0x18), Accel full scale = +/- 2g (0x00) */
    if (MPU6050_WriteReg(hi2c, MPU6050_REG_GYRO_CONFIG,  0x18U) != HAL_OK) return HAL_ERROR;
    if (MPU6050_WriteReg(hi2c, MPU6050_REG_ACCEL_CONFIG, 0x00U) != HAL_OK) return HAL_ERROR;

    /* For MPU6500 (0x70), also enable Accel DLPF (~44.8Hz) in ACCEL_CONFIG2 (0x1D) */
    if (id == 0x70U) {
        if (MPU6050_WriteReg(hi2c, 0x1DU, 0x03U) != HAL_OK) return HAL_ERROR;
    }

    HAL_Delay(20);

    /* 6. Seed Kalman filters with initial accelerometer angle */
    if (MPU6050_ReadRaw(hi2c, dev) != HAL_OK) return HAL_ERROR;
    dev->ax = (float)dev->raw_ax / ACCEL_SENS_2G;
    dev->ay = (float)dev->raw_ay / ACCEL_SENS_2G;
    dev->az = (float)dev->raw_az / ACCEL_SENS_2G;
    dev->acc_pitch = atan2f(-dev->ax, dev->az) * RAD_TO_DEG;
    dev->acc_roll  = atan2f( dev->ay, dev->az) * RAD_TO_DEG;

    Kalman1D_Init(&dev->kf_pitch, dev->acc_pitch);
    Kalman1D_Init(&dev->kf_roll,  dev->acc_roll);
    dev->pitch = dev->acc_pitch;
    dev->roll  = dev->acc_roll;

    return HAL_OK;
}

HAL_StatusTypeDef MPU6050_CalibrateGyro(I2C_HandleTypeDef *hi2c, MPU6050_t *dev, uint16_t samples)
{
    int32_t sum_gx = 0, sum_gy = 0, sum_gz = 0;

    if (samples == 0U) {
        return HAL_ERROR;
    }

    for (uint16_t i = 0; i < samples; i++) {
        if (MPU6050_ReadRaw(hi2c, dev) != HAL_OK) {
            return HAL_ERROR;
        }
        sum_gx += dev->raw_gx;
        sum_gy += dev->raw_gy;
        sum_gz += dev->raw_gz;
        HAL_Delay(2);
    }

    dev->gx_offset = (float)sum_gx / (float)samples;
    dev->gy_offset = (float)sum_gy / (float)samples;
    dev->gz_offset = (float)sum_gz / (float)samples;

    /* Re-seed initial angle after calibration finishes */
    dev->ax = (float)dev->raw_ax / ACCEL_SENS_2G;
    dev->ay = (float)dev->raw_ay / ACCEL_SENS_2G;
    dev->az = (float)dev->raw_az / ACCEL_SENS_2G;
    dev->acc_pitch = atan2f(-dev->ax, dev->az) * RAD_TO_DEG;
    dev->acc_roll  = atan2f( dev->ay, dev->az) * RAD_TO_DEG;
    Kalman1D_Init(&dev->kf_pitch, dev->acc_pitch);
    Kalman1D_Init(&dev->kf_roll,  dev->acc_roll);

    return HAL_OK;
}

HAL_StatusTypeDef MPU6050_Update(I2C_HandleTypeDef *hi2c, MPU6050_t *dev, float dt_sec)
{
    if (MPU6050_ReadRaw(hi2c, dev) != HAL_OK) {
        return HAL_ERROR;
    }

    dev->ax = (float)dev->raw_ax / ACCEL_SENS_2G;
    dev->ay = (float)dev->raw_ay / ACCEL_SENS_2G;
    dev->az = (float)dev->raw_az / ACCEL_SENS_2G;

    dev->gx = ((float)dev->raw_gx - dev->gx_offset) / GYRO_SENS_2000DPS;
    dev->gy = ((float)dev->raw_gy - dev->gy_offset) / GYRO_SENS_2000DPS;
    dev->gz = ((float)dev->raw_gz - dev->gz_offset) / GYRO_SENS_2000DPS;

    /* Right-hand rule sign consistency:
     * +Pitch (around +Y) -> +gy, acc_pitch = atan2(-ax, az)
     * +Roll  (around +X) -> +gx, acc_roll  = atan2( ay, az)
     */
    dev->acc_pitch = atan2f(-dev->ax, dev->az) * RAD_TO_DEG;
    dev->acc_roll  = atan2f( dev->ay, dev->az) * RAD_TO_DEG;

    dev->pitch = Kalman1D_Update(&dev->kf_pitch, dev->acc_pitch, dev->gy, dt_sec);
    dev->roll  = Kalman1D_Update(&dev->kf_roll,  dev->acc_roll,  dev->gx, dt_sec);

    return HAL_OK;
}
