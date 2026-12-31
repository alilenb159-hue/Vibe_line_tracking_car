#ifndef __BSP_BOARD_H
#define __BSP_BOARD_H

#include "main.h"

/*
 * 板级外设句柄集中声明。
 * CubeMX 将外设句柄定义在 Core/Src/main.c 中，BSP 驱动统一通过本头文件引用，
 * 避免在各个 .c 文件里分散写 extern。
 */
extern TIM_HandleTypeDef htim2; /* 电机 PWM 定时器：PA1(CH2) / PA2(CH3)，1 kHz，占空比 0~999 */

#endif /* __BSP_BOARD_H */
