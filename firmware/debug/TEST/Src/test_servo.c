#include "test_sel.h"
#include "bsp_debug.h"
#include "bsp_servo.h"
#include "bsp_board.h"   /* extern huart1，串口微调轮询 RXNE 用 */

/*
 * P3 舵机安全标定测试（窄幅 + 串口微调），2026-12-15 改版。
 *
 * 背景：首版用 500~2500us 跑 0~180° 快扫，SG90 在极限位置顶限位发出异响、
 *       且出现不规则抽动。为不反复烧写调参，本版改为：
 *   1) 默认脉宽先收窄为 600~2400us（bsp_servo.h），只在中间 ±30° 小幅动作：
 *      自动序列 90 → 60 → 90 → 120 → 90，每度一步平滑移动；
 *   2) 之后进入串口微调模式，ComTool 发字符即可改角度、无需重烧：
 *      + / - 每次 5°，0=90° 1=60° 2=120° 3=30° 4=150° a=重播序列 ?=帮助。
 *
 * 说明：
 *   - 串口接收用轮询 RXNE（不占用中断，也不改 it.c）；因此在 Test_Servo_Run
 *     里把 PA10 临时设为内部上拉，降低浮空 RX 的噪声误码。
 *   - 串口是 8-O-1 奇校验，PC 端 ComTool 需保持 8 数据位 / Odd / 1 停止位。
 *   - MicroLIB 不支持 %f，角度/脉宽都按整数打印。
 */

#define SERVO_STEP_MS    15      /* 每 1° 的延时，约 67°/s，慢而稳 */
#define SERVO_SETTLE_MS  350     /* 到位后等舵机稳定再打印 */

static uint8_t s_angle = 90;     /* 软件记录的当前角度，+/- 以它为基准 */

/* 把 PA10 (USART1_RX) 临时设为内部上拉，改善串口接收稳定性 */
static void servo_rx_pullup(void)
{
  GPIO_InitTypeDef gpio = {0};

  gpio.Pin  = GPIO_PIN_10;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &gpio);
}

/* 轮询方式读 1 个接收字节；无数据返回 -1 */
static int servo_poll_cmd(void)
{
  if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE) == RESET)
  {
    return -1;
  }
  return (int)(uint8_t)(huart1.Instance->DR & 0xFFu);
}

/* 逐度平滑移动到目标角度，并打印结果 */
static void servo_move_to(int target)
{
  if (target < 0)
  {
    target = 0;
  }
  if (target > (int)SERVO_ANGLE_MAX)
  {
    target = (int)SERVO_ANGLE_MAX;
  }

  while ((int)s_angle != target)
  {
    if (s_angle < (uint8_t)target)
    {
      s_angle++;
    }
    else
    {
      s_angle--;
    }
    Servo_SetAngle(s_angle);
    HAL_Delay(SERVO_STEP_MS);
  }

  HAL_Delay(SERVO_SETTLE_MS);
  printf("角度 = %d 度  脉宽 = %d us\r\n", (int)s_angle, (int)Servo_GetPulseUs());
}

static void servo_auto_sequence(void)
{
  printf("\r\n【自动安全序列】90 → 60 → 90 → 120 → 90（只在中间 ±30°）\r\n");
  servo_move_to(90);
  servo_move_to(60);
  servo_move_to(90);
  servo_move_to(120);
  servo_move_to(90);
}

static void print_help(void)
{
  printf("\r\n--- 串口微调指令（ComTool 发送，单字符即可）---\r\n");
  printf("  + / -  ：角度 +5 / -5 度\r\n");
  printf("  0=90°  1=60°  2=120°  3=30°  4=150°\r\n");
  printf("  a ：重播自动安全序列      ? ：显示本帮助\r\n");
  printf("  若方向反：改 bsp_servo.h 的 SERVO_ANGLE_REV 为 1 后重烧\r\n");
}

static void print_intro(void)
{
  printf("\r\n=== P3 舵机安全标定测试启动 ===\r\n");
  printf("信号 PB1 → TIM3_CH4，50Hz(20ms)，脉宽范围 %d~%d us\r\n",
         (int)SERVO_MIN_US, (int)SERVO_MAX_US);
#if SERVO_ANGLE_REV
  printf("当前 SERVO_ANGLE_REV = 1（角度增大脉宽减小）\r\n");
#else
  printf("当前 SERVO_ANGLE_REV = 0（角度增大脉宽增大）\r\n");
#endif
  printf("已把 PA10(USART1_RX) 设为内部上拉，便于接收串口指令。\r\n");
}

void Test_Servo_Run(void)
{
  print_intro();
  servo_rx_pullup();

  Servo_Init();          /* 先回中位 90°，再启动 TIM3_CH4 PWM */
  s_angle = 90;
  HAL_Delay(500);

  servo_auto_sequence();

  printf("\r\n--- 已进入串口微调模式 ---\r\n");
  print_help();

  for (;;)
  {
    int ch = servo_poll_cmd();

    if (ch < 0)
    {
      HAL_Delay(10);
      continue;
    }

    switch (ch)
    {
      case '+': servo_move_to((int)s_angle + 5); break;
      case '-': servo_move_to((int)s_angle - 5); break;
      case '0': servo_move_to(90);  break;
      case '1': servo_move_to(60);  break;
      case '2': servo_move_to(120); break;
      case '3': servo_move_to(30);  break;
      case '4': servo_move_to(150); break;
      case 'a':
      case 'A': servo_auto_sequence(); break;
      case '?': print_help(); break;
      default:  break;   /* 忽略换行/空格/噪声字符 */
    }
    HAL_Delay(10);
  }
}
