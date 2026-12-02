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
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
  MODE_STOP   = 0,
  MODE_MANUAL = 1,
  MODE_TILT   = 2
} RunMode_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define RX_BUF_SIZE 48
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static MPU6050_t g_mpu;
static uint8_t g_imu_id = 0;
static volatile uint8_t g_tick_5ms = 0; /* TIM3 5ms (200Hz) 中断置 1 */
static uint16_t g_print_div = 0;        /* 串口打印分频计数器 */
static uint16_t g_oled_div  = 0;        /* OLED 文本更新分频计数器 */
static uint16_t g_led_div   = 0;        /* PC13 心跳灯分频计数器 */

static RunMode_t g_mode = MODE_STOP;
static int16_t g_manual_left  = 0;
static int16_t g_manual_right = 0;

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
static void UART_SendStr(const char *s)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 50);
}

/* 将浮点数转为两位小数字符串（如 "-0.45"），不依赖 -u _printf_float */
static void FormatFloat2(char *out, size_t size, float val)
{
  int32_t scaled = (int32_t)(val * 100.0f + (val >= 0.0f ? 0.5f : -0.5f));
  char sign = (scaled < 0) ? '-' : ' ';
  int32_t abs_v = (scaled < 0) ? -scaled : scaled;
  snprintf(out, size, "%c%d.%02d", sign, (int)(abs_v / 100), (int)(abs_v % 100));
}

static void PrintHelp(void)
{
  UART_SendStr(
    "Commands (send with CRLF):\r\n"
    "  M <val>        : Both motors raw PWM (-1000..1000), e.g. M 350\r\n"
    "  M <L> <R>      : Left & Right raw PWM, e.g. M 300 -300\r\n"
    "  B              : Bench tilt-linked demo (Pitch -> motors, >45deg stop)\r\n"
    "  IL / IR        : Invert Left / Right motor direction\r\n"
    "  S (or 0)       : Emergency STOP\r\n"
  );
}

static void ProcessSerialCommand(char *cmd)
{
  char resp[96];

  /* Trim leading whitespace */
  while (*cmd == ' ' || *cmd == '\t') {
    cmd++;
  }
  if (*cmd == '\0') {
    return;
  }

  /* Uppercase first two chars for easy matching */
  char c0 = (char)toupper((unsigned char)cmd[0]);
  char c1 = (char)toupper((unsigned char)cmd[1]);

  if (c0 == 'S' || c0 == '0')
  {
    g_mode = MODE_STOP;
    g_manual_left = 0;
    g_manual_right = 0;
    Motor_Stop();
    UART_SendStr("[CMD] STOP! Motors = 0\r\n");
  }
  else if (c0 == 'M')
  {
    char *p = cmd + 1;
    char *end1 = NULL;
    long l = strtol(p, &end1, 10);
    if (end1 != p) {
      char *end2 = NULL;
      long r = strtol(end1, &end2, 10);
      if (end2 == end1) {
        r = l;
      }
      g_mode = MODE_MANUAL;
      g_manual_left  = (int16_t)l;
      g_manual_right = (int16_t)r;
      Motor_SetRawPWM(g_manual_left, g_manual_right);
      snprintf(resp, sizeof(resp), "[CMD] MANUAL PWM -> L=%d, R=%d\r\n",
               Motor_GetLeftPWM(), Motor_GetRightPWM());
      UART_SendStr(resp);
    } else {
      UART_SendStr("[ERR] Usage: M 350  or  M 300 -300\r\n");
    }
  }
  else if (c0 == 'B')
  {
    g_mode = MODE_TILT;
    UART_SendStr("[CMD] TILT DEMO ON! Tilt IMU forward/back (|Pitch|>45deg auto-stops)\r\n");
  }
  else if (c0 == 'I' && c1 == 'L')
  {
    int8_t inv = Motor_ToggleLeftInvert();
    snprintf(resp, sizeof(resp), "[CMD] Left motor invert = %d\r\n", (int)inv);
    UART_SendStr(resp);
  }
  else if (c0 == 'I' && c1 == 'R')
  {
    int8_t inv = Motor_ToggleRightInvert();
    snprintf(resp, sizeof(resp), "[CMD] Right motor invert = %d\r\n", (int)inv);
    UART_SendStr(resp);
  }
  else if (c0 == 'H' || c0 == '?')
  {
    PrintHelp();
  }
  else
  {
    snprintf(resp, sizeof(resp), "[ERR] Unknown cmd: '%s' (send H for help)\r\n", cmd);
    UART_SendStr(resp);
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

  /* 0. 初始化电机 PWM (TIM2 CH1~CH4)，保证上电瞬间绝对静止 */
  Motor_Init(&htim2);

  UART_SendStr("\r\n=== BalanceCar Step 2: IMU + OLED + L9110S Motors ===\r\n");

  /* 1. 初始化 OLED (I2C2: PB10/PB11) */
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

  /* 2. 初始化 MPU6050/MPU6500 (I2C1: PB6/PB7) */
  while (MPU6050_Init(&hi2c1, &g_mpu, &who_am_i) != HAL_OK)
  {
    snprintf(msg, sizeof(msg),
             "[ERR] MPU Init Failed! WHO_AM_I=0x%02X (expect 0x68/0x70). Retrying...\r\n",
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
           "[OK] IMU Found (WHO_AM_I=0x%02X). Keep still for gyro calibration...\r\n",
           who_am_i);
  UART_SendStr(msg);

  if (OLED_IsReady())
  {
    snprintf(oled_line, sizeof(oled_line), "MODE:STOP   0x%02X", who_am_i);
    OLED_ShowString8x16(0, 0, oled_line);
    OLED_ShowString8x16(1, 0, "Calibrating...  ");
    OLED_ShowString8x16(2, 0, "Keep Still!     ");
    OLED_ShowString8x16(3, 0, "L:   +0  R:   +0");
    OLED_RefreshFull();
  }

  MPU6050_CalibrateGyro(&hi2c1, &g_mpu, 200);
  UART_SendStr("[OK] Calibration done! Motors READY (STOP mode).\r\n");
  PrintHelp();

  /* 启动 USART1 中断接收 & TIM3 5ms 定时中断 */
  HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1);
  HAL_TIM_Base_Start_IT(&htim3);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* 优先处理串口收到的完整指令 */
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

      /* 1. 每 5ms (200Hz) 读取 IMU 并卡尔曼滤波 */
      if (MPU6050_Update(&hi2c1, &g_mpu, 0.005f) != HAL_OK)
      {
        Motor_Stop();
        UART_SendStr("[ERR] I2C read failed! Motors stopped.\r\n");
        HAL_Delay(200);
        continue;
      }

      /* 2. 根据当前模式更新电机输出 */
      if (g_mode == MODE_TILT)
      {
        if (fabsf(g_mpu.pitch) > 45.0f)
        {
          Motor_Stop();
        }
        else
        {
          /* 桌面手倾负反馈体验：前倾正转、后倾反转，倾角越大转越快 */
          float u = 22.0f * g_mpu.pitch + 1.2f * g_mpu.gy;
          if (u > 750.0f)  u = 750.0f;
          if (u < -750.0f) u = -750.0f;
          /* 轻微死区避免平放时电机嗡嗡响 */
          if (fabsf(g_mpu.pitch) < 2.0f) {
            u = 0.0f;
          }
          Motor_SetRawPWM((int16_t)u, (int16_t)u);
        }
      }
      else if (g_mode == MODE_STOP)
      {
        Motor_Stop();
      }
      /* MODE_MANUAL 下保持 Motor_SetRawPWM 已设定的值 */

      /* 3. 每 100ms (10Hz) 更新 OLED 显存中的文字内容 */
      if (OLED_IsReady() && (++g_oled_div >= 20U))
      {
        g_oled_div = 0;
        const char *mode_str = (g_mode == MODE_MANUAL) ? "MANU" :
                               (g_mode == MODE_TILT)   ? "TILT" : "STOP";
        char s_pitch[12], s_gy[12];
        FormatFloat2(s_pitch, sizeof(s_pitch), g_mpu.pitch);
        FormatFloat2(s_gy,    sizeof(s_gy),    g_mpu.gy);

        snprintf(oled_line, sizeof(oled_line), "MODE:%s   0x%02X", mode_str, g_imu_id);
        OLED_ShowString8x16(0, 0, oled_line);
        snprintf(oled_line, sizeof(oled_line), "Pitch:%7.7sdeg", s_pitch);
        OLED_ShowString8x16(1, 0, oled_line);
        snprintf(oled_line, sizeof(oled_line), "Gy   :%7.7sdps", s_gy);
        OLED_ShowString8x16(2, 0, oled_line);
        snprintf(oled_line, sizeof(oled_line), "L:%+5d  R:%+5d",
                 (int)Motor_GetLeftPWM(), (int)Motor_GetRightPWM());
        OLED_ShowString8x16(3, 0, oled_line);
      }

      /* 4. 每次 5ms 只发 64 字节 (~1.4ms) 给 OLED，绝不阻塞控制循环 */
      OLED_RefreshStep();

      /* 5. 每 400ms 串口打印一次状态 */
      if (++g_print_div >= 80U)
      {
        g_print_div = 0;
        char s_pitch[12], s_gy[12];
        FormatFloat2(s_pitch, sizeof(s_pitch), g_mpu.pitch);
        FormatFloat2(s_gy,    sizeof(s_gy),    g_mpu.gy);

        snprintf(msg, sizeof(msg),
                 "Pitch:%s deg, Gy:%s dps | PWM L:%d R:%d\r\n",
                 s_pitch, s_gy, (int)Motor_GetLeftPWM(), (int)Motor_GetRightPWM());
        UART_SendStr(msg);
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
  if (htim->Instance == TIM3)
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

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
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
