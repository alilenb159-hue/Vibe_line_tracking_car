#ifndef __BSP_MOTOR_H
#define __BSP_MOTOR_H

#include <stdint.h>

/*
 * TB6612FNG 四轮双通道电机驱动接口（同侧前后两轮并联）。
 *
 * 速度指令约定：
 *   - 范围：-MOTOR_PWM_MAX ~ +MOTOR_PWM_MAX（即 -999 ~ +999），对应 TIM2 占空比 0% ~ 99.9%
 *   - 符号：正数前进，负数后退，0 停止
 *   - 左右基准：一律以「车头前进方向」为准（left = 车身左侧轮，right = 车身右侧轮）
 */
#define MOTOR_PWM_MAX   999

/* 通道左右映射开关：1 表示物理 A/B 通道与车体左右相反，驱动层内部自动交换 */
#ifndef MOTOR_SWAP_LR
#define MOTOR_SWAP_LR   1
#endif

void Motor_Init(void);
void Motor_SetSpeed(int16_t left, int16_t right);
void Motor_Stop(void);
void Motor_Brake(void);

#endif /* __BSP_MOTOR_H */
