#include "bsp_servo.h"
#include "bsp_board.h"

/*
 * 舵机驱动：TIM3 已由 CubeMX 配成 1us 计数（PSC=71）、周期 20ms（ARR=19999），
 * 所以比较值就直接是脉宽微秒数，不用再换算。只需要 HAL_TIM_PWM_Start 启动
 * CH4 输出（MX_TIM3_Init 只配置不启动）。
 *
 * Servo_Init 把舵机先摆到中位 90°，通电瞬间不会猛甩到极限；
 * 若实际转向与预期相反，改 bsp_servo.h 的 SERVO_ANGLE_REV。
 */
void Servo_Init(void)
{
  Servo_SetAngle(90);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
}

void Servo_SetAngle(uint8_t angle)
{
  uint16_t pulse;
  uint8_t  a;

  if (angle > SERVO_ANGLE_MAX)
  {
    angle = SERVO_ANGLE_MAX;
  }

  a = (SERVO_ANGLE_REV != 0) ? (uint8_t)(SERVO_ANGLE_MAX - angle) : angle;

  pulse = (uint16_t)(SERVO_MIN_US +
                     ((uint32_t)(SERVO_MAX_US - SERVO_MIN_US) * a) / SERVO_ANGLE_MAX);

  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, pulse);
}

uint16_t Servo_GetPulseUs(void)
{
  return (uint16_t)__HAL_TIM_GET_COMPARE(&htim3, TIM_CHANNEL_4);
}
