#ifndef __BSP_MOTOR_H
#define __BSP_MOTOR_H

#include "main.h"

/*
 * 电机驱动：TB6612FNG
 *   A 通道（PWMA/PA1、AIN1/PA5、AIN2/PA4）与 B 通道（PWMB/PA2、BIN1/PA6、BIN2/PA7）
 *   各驱动一侧两轮；具体哪一侧见 MOTOR_SWAP_LR 说明。
 * 速度范围 -999 ~ +999，对应 TIM2 的 0~999 占空比；
 * 正数 = 前进，具体 IN 组合由 bsp_motor.c 顶部的「方向标定表」决定。
 *
 * MOTOR_SWAP_LR = 左右交换开关。2026-12-15 P4 实测（以车头前进方向为基准，
 * 用 test_tracking 待机的 l/r 指令）：Motor_Set(left,right) 的 left 实际转的
 * 是车体右侧轮组，即通道左右与车体左右相反。置 1 后在 Motor_Set 里交换，
 * 使 left = 车体左侧、right = 车体右侧。
 */
#define MOTOR_PWM_MAX 999

#ifndef MOTOR_SWAP_LR
#define MOTOR_SWAP_LR 1
#endif

void Motor_Init(void);
void Motor_Set(int16_t left, int16_t right);
void Motor_Stop(void);
void Motor_Brake(void);

#endif /* __BSP_MOTOR_H */
