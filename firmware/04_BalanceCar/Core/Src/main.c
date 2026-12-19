/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
#include "mpu6050.h"
#include "oled.h"
#include "motor.h"
#include "encoder.h"
#include "balance_ctrl.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define RX_BUF_SIZE 48
#define TX_BUF_SIZE 192
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static MPU6050_t g_mpu;
static uint8_t g_imu_id = 0;
TIM_HandleTypeDef htim4;                /* TIM4 5ms (200Hz) 控制循环定时器 */
static volatile uint8_t g_tick_5ms = 0; /* TIM4 5ms (200Hz) 中断置 1 */
static uint16_t g_print_div = 0;        /* 串口打印分频计数器 */
static uint16_t g_oled_div  = 0;        /* OLED 文本更新分频计数器 */
static uint16_t g_led_div   = 0;        /* PC13 心跳灯分频计数器 */
static uint8_t  g_i2c1_err  = 0;        /* I2C1 连续错误计数 */
static int32_t  g_enc_sum_l = 0;        /* 500ms 窗口左编码器累计脉冲 */
static int32_t  g_enc_sum_r = 0;        /* 500ms 窗口右编码器累计脉冲 */

/* 串口非阻塞发送缓冲区（避免 9600bps 下串口阻塞 5ms 平衡控制循环！） */
static char     g_tx_buf[TX_BUF_SIZE];
static volatile uint8_t g_tx_busy = 0;

/* 串口中断接收缓冲区 */
static uint8_t  g_rx_byte = 0;
static char     g_rx_buf[RX_BUF_SIZE];
static uint8_t  g_rx_len = 0;
static volatile uint8_t g_rx_ready = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* 非阻塞异步发送：控制循环中调用几乎零耗时 */
static void UART_SendAsync(const char *s)
{
  if (g_tx_busy || s == NULL) {
    return;
  }
  size_t len = strlen(s);
  if (len == 0U) {
    return;
  }
  if (len >= TX_BUF_SIZE) {
    len = TX_BUF_SIZE - 1U;
  }
  memcpy(g_tx_buf, s, len);
  g_tx_busy = 1;
  if (HAL_UART_Transmit_IT(&huart1, (uint8_t *)g_tx_buf, (uint16_t)len) != HAL_OK) {
    g_tx_busy = 0;
  }
}

/* 开机阶段或指令回复用：短等待后发送，防止信息丢失 */
static void UART_SendStr(const char *s)
{
  uint32_t t0 = HAL_GetTick();
  while (g_tx_busy && (HAL_GetTick() - t0 < 120U)) {
  }
  g_tx_busy = 0;
  HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 150);
}

/* 将浮点数转为两位小数字符串（如 "-0.45"），不依赖 -u _printf_float */
static void FormatFloat2(char *out, size_t size, float val)
{
  int32_t scaled = (int32_t)(val * 100.0f + (val >= 0.0f ? 0.5f : -0.5f));
  char sign = (scaled < 0) ? '-' : ' ';
  int32_t abs_v = (scaled < 0) ? -scaled : scaled;
  snprintf(out, size, "%c%d.%02d", sign, (int)(abs_v / 100), (int)(abs_v % 100));
}

/* 轻量级浮点解析（不引入 strtof 节省 Flash） */
static uint8_t ParseFloat(const char *s, float *out)
{
  while (*s == ' ' || *s == '\t') s++;
  if (*s == '\0') return 0;

  float sign = 1.0f;
  if (*s == '-') { sign = -1.0f; s++; }
  else if (*s == '+') { s++; }

  if (!isdigit((unsigned char)*s) && *s != '.') return 0;

  float val = 0.0f;
  while (isdigit((unsigned char)*s)) {
    val = val * 10.0f + (float)(*s - '0');
    s++;
  }
  if (*s == '.') {
    s++;
    float frac = 0.1f;
    while (isdigit((unsigned char)*s)) {
      val += (float)(*s - '0') * frac;
      frac *= 0.1f;
      s++;
    }
  }
  *out = sign * val;
  return 1;
}

static void PrintParams(void)
{
  BalanceParams_t *p = Balance_GetParams();
  char s_z[12], s_kp[12], s_kd[12], s_kv[12], s_ki[12], s_yk[12];
  char buf[188];
  FormatFloat2(s_z,  sizeof(s_z),  p->roll_zero);
  FormatFloat2(s_kp, sizeof(s_kp), p->kp);
  FormatFloat2(s_kd, sizeof(s_kd), p->kd);
  FormatFloat2(s_kv, sizeof(s_kv), p->kv);
  FormatFloat2(s_ki, sizeof(s_ki), p->ki_v);
  FormatFloat2(s_yk, sizeof(s_yk), p->kyaw);

  snprintf(buf, sizeof(buf),
           "[PARAM] Z=%s s=%d inv=%d,%d einv=%d,%d | KP=%s KD=%s KV=%s KI=%s YK=%s | DZ=%u,%u\r\n",
           s_z, (int)p->axis_sign, (int)Motor_GetLeftInvert(), (int)Motor_GetRightInvert(),
           (int)Encoder_GetLeftInvert(), (int)Encoder_GetRightInvert(),
           s_kp, s_kd, s_kv, s_ki, s_yk,
           (unsigned)p->dz_left, (unsigned)p->dz_right);
  UART_SendAsync(buf);
}

static void PrintHelp(void)
{
  UART_SendStr(
    "Cmds: S(stop) P(PID) RL(PPO) SAVE | M <L> [R] | Z0/Z KP/KD/KV/KI/YK/DZ\r\n"
    "      IL/IR/IA/EL/ER(invert) | F/B/L/R/X(drive) | I(info)\r\n"
  );
}

static void Init_TIM4_5ms(void)
{
  __HAL_RCC_TIM4_CLK_ENABLE();
  htim4.Instance               = TIM4;
  htim4.Init.Prescaler         = 71U;
  htim4.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htim4.Init.Period            = 4999U;
  htim4.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  HAL_TIM_Base_Init(&htim4);

  HAL_NVIC_SetPriority(TIM4_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(TIM4_IRQn);
  HAL_TIM_Base_Start_IT(&htim4);
}

static void ProcessSerialCommand(char *cmd)
{
  char resp[128];
  BalanceParams_t *p = Balance_GetParams();

  while (*cmd == ' ' || *cmd == '\t') cmd++;
  if (*cmd == '\0') return;

  char c0 = (char)toupper((unsigned char)cmd[0]);
  char c1 = (char)toupper((unsigned char)cmd[1]);

  if (c0 == 'S' && c1 == 'A')
  {
    /* SAVE: 永久保存到 STM32 内部 Flash，断电重启不丢！ */
    Balance_SetMode(BAL_MODE_STOP);
    HAL_TIM_Base_Stop_IT(&htim3);
    uint8_t ok = Balance_SaveToFlash();
    HAL_TIM_Base_Start_IT(&htim3);
    UART_SendAsync(ok ? "[OK] Saved to Flash! Reboot keeps all params.\r\n"
                      : "[ERR] Flash save failed!\r\n");
  }
  else if (c0 == 'S' || c0 == '0')
  {
    Balance_SetMode(BAL_MODE_STOP);
    UART_SendAsync("[CMD] STOP\r\n");
  }
  else if (c0 == 'R' && c1 == 'L')
  {
    Balance_SetMode(BAL_MODE_RL);
    UART_SendAsync("[CMD] MODE -> RL (MuJoCo PPO 100Hz)\r\n");
  }
  else if (c0 == 'P' && (c1 == '\0' || c1 == ' '))
  {
    Balance_SetMode(BAL_MODE_PID);
    UART_SendAsync("[CMD] MODE -> PID (200Hz)\r\n");
  }
  else if (c0 == 'M')
  {
    char *q = cmd + 1;
    char *end1 = NULL;
    long l = strtol(q, &end1, 10);
    if (end1 != q) {
      char *end2 = NULL;
      long r = strtol(end1, &end2, 10);
      if (end2 == end1) r = l;
      Balance_SetMode(BAL_MODE_MANUAL);
      Motor_SetRawPWM((int16_t)l, (int16_t)r);
      snprintf(resp, sizeof(resp), "[CMD] MANU L=%d R=%d\r\n",
               (int)Motor_GetLeftPWM(), (int)Motor_GetRightPWM());
      UART_SendAsync(resp);
    } else {
      UART_SendAsync("[ERR] Usage: M 300 or M 300 0\r\n");
    }
  }
  else if (c0 == 'Z' && c1 == '0')
  {
    p->roll_zero = g_mpu.roll;
    char s_z[12];
    FormatFloat2(s_z, sizeof(s_z), p->roll_zero);
    snprintf(resp, sizeof(resp), "[CMD] Zero captured: Z=%s deg\r\n", s_z);
    UART_SendAsync(resp);
  }
  else if (c0 == 'Z')
  {
    float v = 0.0f;
    if (ParseFloat(cmd + 1, &v)) {
      p->roll_zero = v;
      PrintParams();
    }
  }
  else if (c0 == 'K' && c1 == 'P')
  {
    float v = 0.0f;
    if (ParseFloat(cmd + 2, &v)) { p->kp = v; PrintParams(); }
  }
  else if (c0 == 'K' && c1 == 'D')
  {
    float v = 0.0f;
    if (ParseFloat(cmd + 2, &v)) { p->kd = v; PrintParams(); }
  }
  else if (c0 == 'K' && c1 == 'V')
  {
    float v = 0.0f;
    if (ParseFloat(cmd + 2, &v)) { p->kv = v; PrintParams(); }
  }
  else if (c0 == 'Y' && c1 == 'K')
  {
    float v = 0.0f;
    if (ParseFloat(cmd + 2, &v)) {
      p->kyaw = v;
      char s_y[12], resp[40];
      FormatFloat2(s_y, sizeof(s_y), v);
      snprintf(resp, sizeof(resp), "[CMD] YK=%s\r\n", s_y);
      UART_SendAsync(resp);
    }
  }
  else if (c0 == 'K' && c1 == 'I')
  {
    float v = 0.0f;
    if (ParseFloat(cmd + 2, &v)) { p->ki_v = v; PrintParams(); }
  }
  else if (c0 == 'D' && c1 == 'Z')
  {
    char *q = cmd + 2;
    char *end1 = NULL;
    long dl = strtol(q, &end1, 10);
    if (end1 != q) {
      char *end2 = NULL;
      long dr = strtol(end1, &end2, 10);
      if (end2 == end1) dr = dl;
      if (dl < 0) dl = 0;
      if (dr < 0) dr = 0;
      p->dz_left  = (uint16_t)dl;
      p->dz_right = (uint16_t)dr;
      Balance_ApplyDeadzone();
      PrintParams();
    }
  }
  else if (c0 == 'E' && c1 == 'L')
  {
    int8_t inv = Encoder_ToggleLeftInvert();
    snprintf(resp, sizeof(resp), "[CMD] Enc Left inv=%d\r\n", (int)inv);
    UART_SendAsync(resp);
  }
  else if (c0 == 'E' && c1 == 'R')
  {
    int8_t inv = Encoder_ToggleRightInvert();
    snprintf(resp, sizeof(resp), "[CMD] Enc Right inv=%d\r\n", (int)inv);
    UART_SendAsync(resp);
  }
  else if (c0 == 'I' && c1 == 'L')
  {
    int8_t inv = Motor_ToggleLeftInvert();
    snprintf(resp, sizeof(resp), "[CMD] Left inv=%d\r\n", (int)inv);
    UART_SendAsync(resp);
  }
  else if (c0 == 'I' && c1 == 'R')
  {
    int8_t inv = Motor_ToggleRightInvert();
    snprintf(resp, sizeof(resp), "[CMD] Right inv=%d\r\n", (int)inv);
    UART_SendAsync(resp);
  }
  else if (c0 == 'I' && c1 == 'A')
  {
    p->axis_sign = (int8_t)(-p->axis_sign);
    snprintf(resp, sizeof(resp), "[CMD] Axis sign=%d\r\n", (int)p->axis_sign);
    UART_SendAsync(resp);
  }
  else if (c0 == 'I' && (c1 == '\0' || c1 == ' '))
  {
    PrintParams();
  }
  else if (c0 == 'F')
  {
    Balance_SetDrive(0.65f, 0.0f);
    UART_SendAsync("[DRV] FORWARD\r\n");
  }
  else if (c0 == 'B')
  {
    Balance_SetDrive(-0.65f, 0.0f);
    UART_SendAsync("[DRV] BACKWARD\r\n");
  }
  else if (c0 == 'L')
  {
    Balance_SetDrive(0.0f, -0.65f);
    UART_SendAsync("[DRV] LEFT\r\n");
  }
  else if (c0 == 'R' && (c1 == '\0' || c1 == ' '))
  {
    Balance_SetDrive(0.0f, 0.65f);
    UART_SendAsync("[DRV] RIGHT\r\n");
  }
  else if (c0 == 'X')
  {
    Balance_SetDrive(0.0f, 0.0f);
    UART_SendAsync("[DRV] HOVER\r\n");
  }
  else if (c0 == 'H' || c0 == '?')
  {
    PrintHelp();
  }
  else
  {
    snprintf(resp, sizeof(resp), "[ERR] '%s' (send H)\r\n", cmd);
    UART_SendAsync(resp);
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_I2C2_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  char msg[128];
  char oled_line[32];
  uint8_t who_am_i = 0;

  /* 0. 切换 USART1 波特率为 9600 bps，I2C1 降到 200kHz 提高抗电机碳刷干扰能力 */
  huart1.Init.BaudRate = 9600;
  HAL_UART_Init(&huart1);
  hi2c1.Init.ClockSpeed = 200000;
  HAL_I2C_Init(&hi2c1);

  /* 1. 初始化双路硬件编码器 (TIM2 PA0/PA1, TIM3 PA6/PA7)、TIM1 电机 PWM (PA8/PA11) 与控制器 */
  Encoder_Init();
  Motor_Init(NULL);
  Balance_Init();
  uint8_t loaded_cfg = Balance_LoadFromFlash();

  UART_SendStr("\r\n=== BalanceCar R1 MG310-Encoder (PID + RL) @9600bps ===\r\n");
  UART_SendStr(loaded_cfg ? "[OK] Loaded saved params & polarity from Flash!\r\n"
                          : "[INFO] Using built-in defaults (send SAVE to persist).\r\n");

  /* 2. 初始化 OLED (I2C2: PB10/PB11) */
  if (OLED_Init(&hi2c2) == HAL_OK)
  {
    UART_SendStr("[OK] OLED Ready (I2C2).\r\n");
    OLED_ShowString8x16(0, 0, "BalanceCar  Init");
    OLED_ShowString8x16(1, 0, "Finding IMU...  ");
    OLED_RefreshFull();
  }
  else
  {
    snprintf(msg, sizeof(msg),
             "[WARN] OLED Not Found! I2C2 Err=0x%lX SR2=0x%lX PB10=%d PB11=%d\r\n",
             (unsigned long)hi2c2.ErrorCode,
             (unsigned long)hi2c2.Instance->SR2,
             (int)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10),
             (int)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11));
    UART_SendStr(msg);
  }

  /* 3. 初始化 MPU6050/MPU6500 (I2C1: PB6/PB7) */
  while (MPU6050_Init(&hi2c1, &g_mpu, &who_am_i) != HAL_OK)
  {
    snprintf(msg, sizeof(msg),
             "[ERR] MPU Init Failed! WHO_AM_I=0x%02X. Retrying...\r\n",
             who_am_i);
    UART_SendStr(msg);
    if (OLED_IsReady())
    {
      snprintf(oled_line, sizeof(oled_line), "IMU ERR: 0x%02X   ", who_am_i);
      OLED_ShowString8x16(2, 0, oled_line);
      OLED_RefreshFull();
    }
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    HAL_Delay(500);
  }
  g_imu_id = who_am_i;

  snprintf(msg, sizeof(msg),
           "[OK] IMU 0x%02X Found. Keep still 0.5s...\r\n",
           who_am_i);
  UART_SendStr(msg);

  if (OLED_IsReady())
  {
    snprintf(oled_line, sizeof(oled_line), "STOP        0x%02X", who_am_i);
    OLED_ShowString8x16(0, 0, oled_line);
    OLED_ShowString8x16(1, 0, "Calibrating...  ");
    OLED_ShowString8x16(2, 0, "Keep Still!     ");
    OLED_ShowString8x16(3, 0, "L:   +0  R:   +0");
    OLED_RefreshFull();
  }

  MPU6050_CalibrateGyro(&hi2c1, &g_mpu, 200);
  UART_SendStr("[OK] READY! Balance axis = Roll/Gx.\r\n");
  PrintHelp();

  /* 启动 USART1 中断接收 & TIM4 5ms 定时中断 */
  HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1);
  Init_TIM4_5ms();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* 优先处理串口 / 蓝牙指令 */
    if (g_rx_ready)
    {
      char cmd_copy[RX_BUF_SIZE];
      __disable_irq();
      strncpy(cmd_copy, g_rx_buf, sizeof(cmd_copy) - 1U);
      cmd_copy[sizeof(cmd_copy) - 1U] = '\0';
      g_rx_ready = 0;
      __enable_irq();

      ProcessSerialCommand(cmd_copy);
    }

    if (g_tick_5ms)
    {
      g_tick_5ms = 0;

      /* 1. 每 5ms (200Hz) 读取 IMU 并卡尔曼滤波（内部自带 <0.3ms I2C1 抗干扰自愈） */
      if (MPU6050_Update(&hi2c1, &g_mpu, 0.005f) != HAL_OK)
      {
        if (++g_i2c1_err >= 4U)
        {
          g_i2c1_err = 4U;
          Motor_Stop();
          UART_SendAsync("[ERR] I2C1 read failed!\r\n");
        }
        continue;
      }
      g_i2c1_err = 0;

      /* 1.5 读取双路硬件编码器 5ms 增量脉冲（TIM2 左, TIM3 右） */
      int16_t enc_l = 0, enc_r = 0;
      Encoder_ReadDelta(&enc_l, &enc_r);
      g_enc_sum_l += enc_l;
      g_enc_sum_r += enc_r;

      /* 2. 执行双引擎平衡控制（真实编码器串级 PID @ 200Hz / MuJoCo PPO RL @ 100Hz） */
      Balance_SetEncoders(enc_l, enc_r);
      Balance_SetYawRate(g_mpu.gz);
      Balance_Step5ms(g_mpu.roll, g_mpu.gx);

      /* 3. 每 100ms (10Hz) 更新 OLED 显存中的文字内容 */
      if (OLED_IsReady() && (++g_oled_div >= 20U))
      {
        g_oled_div = 0;
        BalanceMode_t m = Balance_GetMode();
        BalanceParams_t *bp = Balance_GetParams();
        const char *m_tag = (m == BAL_MODE_PID)    ? (Balance_IsFallen() ? "PID[F]" : "PID   ") :
                            (m == BAL_MODE_RL)     ? (Balance_IsFallen() ? "RL [F]" : "RL    ") :
                            (m == BAL_MODE_MANUAL) ? "MANUAL" : "STOP  ";

        float rel_roll = (g_mpu.roll - bp->roll_zero) * (float)bp->axis_sign;
        float rel_gx   = g_mpu.gx * (float)bp->axis_sign;
        char s_r[12], s_gx[12];
        FormatFloat2(s_r,  sizeof(s_r),  rel_roll);
        FormatFloat2(s_gx, sizeof(s_gx), rel_gx);

        snprintf(oled_line, sizeof(oled_line), "%s      0x%02X", m_tag, g_imu_id);
        OLED_ShowString8x16(0, 0, oled_line);
        snprintf(oled_line, sizeof(oled_line), "Roll :%7.7sdeg", s_r);
        OLED_ShowString8x16(1, 0, oled_line);
        snprintf(oled_line, sizeof(oled_line), "Gx   :%7.7sdps", s_gx);
        OLED_ShowString8x16(2, 0, oled_line);
        snprintf(oled_line, sizeof(oled_line), "L:%+5d  R:%+5d",
                 (int)Motor_GetLeftPWM(), (int)Motor_GetRightPWM());
        OLED_ShowString8x16(3, 0, oled_line);
      }

      /* 4. 每次 5ms 只发 64 字节 (~1.4ms) 给 OLED，绝不阻塞控制循环 */
      OLED_RefreshStep();

      /* 5. 每 500ms 非阻塞异步上报精简遥测（0ms 阻塞） */
      if (++g_print_div >= 100U)
      {
        g_print_div = 0;
        BalanceParams_t *bp = Balance_GetParams();
        float rel_roll = (g_mpu.roll - bp->roll_zero) * (float)bp->axis_sign;
        char s_r[12], s_gx[12];
        FormatFloat2(s_r,  sizeof(s_r),  rel_roll);
        FormatFloat2(s_gx, sizeof(s_gx), g_mpu.gx * (float)bp->axis_sign);

        snprintf(msg, sizeof(msg), "R:%s G:%s L:%d R:%d E:%ld,%ld\r\n",
                 s_r, s_gx, (int)Motor_GetLeftPWM(), (int)Motor_GetRightPWM(),
                 (long)g_enc_sum_l, (long)g_enc_sum_r);
        g_enc_sum_l = 0;
        g_enc_sum_r = 0;
        UART_SendAsync(msg);
      }

      /* 6. 每 500ms 闪烁一次 PC13，表示主循环正常运行 */
      if (++g_led_div >= 100U)
      {
        g_led_div = 0;
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
      }
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM4)
  {
    g_tick_5ms = 1;
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    if (g_rx_byte == '\r' || g_rx_byte == '\n')
    {
      if (g_rx_len > 0U && !g_rx_ready)
      {
        g_rx_buf[g_rx_len] = '\0';
        g_rx_ready = 1;
      }
      g_rx_len = 0;
    }
    else if (!g_rx_ready && g_rx_len < (RX_BUF_SIZE - 1U))
    {
      g_rx_buf[g_rx_len++] = (char)g_rx_byte;
    }

    HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1);
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    g_tx_busy = 0;
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    g_tx_busy = 0;
    g_rx_len = 0;
    HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1);
  }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
