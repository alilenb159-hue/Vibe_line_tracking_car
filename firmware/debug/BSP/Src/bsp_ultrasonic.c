#include "bsp_ultrasonic.h"
#include "bsp_board.h"

/*
 * 超声波测距驱动。
 *
 * 时序：Trig 给 >=10us 高脉冲 → 模块回发 Echo 高脉冲 → 高电平宽度
 * 与距离成正比（约 58us/cm）。为不占用精密延时，Trig 脉宽和 Echo
 * 宽度都用 TIM4 的 1us 计数来量；Echo 的上升沿/下降沿由 EXTI15
 * 双边沿中断捕捉（stm32f1xx_it.c 的 EXTI15_10_IRQHandler →
 * HAL_GPIO_EXTI_IRQHandler → 下面重写的 HAL_GPIO_EXTI_Callback）。
 *
 * 注意：
 * 1) MX_TIM4_Init() 只配置不启动，必须在这里 HAL_TIM_Base_Start(&htim4)；
 * 2) TIM4 为 16 位、溢出周期 65.5ms，正常回波最长约 23ms 不会溢出，
 *    万一跨界也用 uint16_t 差值自然回绕处理；
 * 3) 测距是阻塞的（最长 ULTRA_TIMEOUT_MS），P2 阶段单测够用，
 *    进 P4/P6 控制循环时要改成非阻塞或放到状态机里。
 */

#define ECHO_IDLE       0u
#define ECHO_WAIT_RISE  1u
#define ECHO_WAIT_FALL  2u
#define ECHO_DONE       3u

static volatile uint8_t  s_echo_state = ECHO_IDLE;
static volatile uint16_t s_t_rise = 0;
static volatile uint16_t s_t_fall = 0;
static uint32_t s_trig_ms = 0;

static void ultra_send_pulse(void)
{
  uint16_t t_trig;
  HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_SET);
  t_trig = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
  while ((uint16_t)((uint16_t)__HAL_TIM_GET_COUNTER(&htim4) - t_trig) < 12u)
  {
  }
  HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);
}

void Ultra_Init(void)
{
  HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);
  HAL_TIM_Base_Start(&htim4);   /* 启动 1us 时基 */
  s_echo_state = ECHO_IDLE;
  s_trig_ms = 0u;
}

/* EXTI15 双边沿回调：上升沿记起点，下降沿记终点 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin != ECHO_Pin)
  {
    return;
  }

  if (HAL_GPIO_ReadPin(ECHO_GPIO_Port, ECHO_Pin) == GPIO_PIN_SET)
  {
    /* 上升沿：只在等待上升沿时接受，避免空闲噪声/重触发 */
    if (s_echo_state == ECHO_WAIT_RISE)
    {
      s_t_rise = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
      s_echo_state = ECHO_WAIT_FALL;
    }
  }
  else
  {
    /* 下降沿：结束计时 */
    if (s_echo_state == ECHO_WAIT_FALL)
    {
      s_t_fall = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
      s_echo_state = ECHO_DONE;
    }
  }
}

void Ultra_Trigger(uint32_t now_ms)
{
  if (s_echo_state != ECHO_IDLE &&
      (uint32_t)(now_ms - s_trig_ms) <= ULTRA_TIMEOUT_MS)
  {
    return;
  }
  s_echo_state = ECHO_WAIT_RISE;
  s_trig_ms = now_ms;
  ultra_send_pulse();
}

uint8_t Ultra_PollCm(uint32_t now_ms, uint16_t *cm_out)
{
  uint16_t duration_us;
  uint16_t cm;

  if (s_echo_state == ECHO_DONE)
  {
    duration_us = (uint16_t)(s_t_fall - s_t_rise);
    s_echo_state = ECHO_IDLE;
    cm = (uint16_t)(duration_us / 58u);
    if (cm < 2u || cm > 400u)
    {
      cm = ULTRA_FAIL_CM;
    }
    if (cm_out)
    {
      *cm_out = cm;
    }
    return 1u;
  }

  if (s_echo_state != ECHO_IDLE &&
      (uint32_t)(now_ms - s_trig_ms) > ULTRA_TIMEOUT_MS)
  {
    s_echo_state = ECHO_IDLE;
    if (cm_out)
    {
      *cm_out = ULTRA_FAIL_CM;
    }
    return 1u;
  }

  return 0u;
}

uint16_t Ultra_GetDistanceCm(void)
{
  uint32_t t_start;
  uint16_t duration_us;

  s_echo_state = ECHO_WAIT_RISE;
  ultra_send_pulse();

  /* 等待 Echo 下降沿，超时则判失败 */
  t_start = HAL_GetTick();
  while (s_echo_state != ECHO_DONE)
  {
    if ((HAL_GetTick() - t_start) > ULTRA_TIMEOUT_MS)
    {
      s_echo_state = ECHO_IDLE;
      return ULTRA_FAIL_CM;
    }
  }

  /* 16 位差值天然处理 TIM4 回绕 */
  duration_us = (uint16_t)(s_t_fall - s_t_rise);
  s_echo_state = ECHO_IDLE;

  return (uint16_t)(duration_us / 58u);
}
