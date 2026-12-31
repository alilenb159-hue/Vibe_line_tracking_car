#ifndef __BSP_BOARD_H
#define __BSP_BOARD_H

#include "main.h"

/*
 * CubeMX 未勾选 per-peripheral .c/.h 对（CoupleFile=false），
 * 所有 MX_xxx_Init() 与外设句柄都定义在 Core/Src/main.c 中。
 * BSP 层统一通过本头文件访问，禁止在各自驱动里散写 extern。
 */
/* BSP = Board Support Package（板级支持包），把具体引脚和外设操作封装起来。
 * extern 只声明别处已有的变量。htim2 是 TIM2 的 HAL 句柄，&htim2 取它的地址，
 * HAL 函数通过这个地址访问外设配置。同理 huart1 对应 USART1。 */
extern TIM_HandleTypeDef  htim2;   /* 电机 PWM：PA1 / PA2 */
extern TIM_HandleTypeDef  htim3;   /* 舵机 PWM：PB1 */
extern TIM_HandleTypeDef  htim4;   /* 超声波 Echo 的 1us 时基 */
extern UART_HandleTypeDef huart1;  /* 调试串口：PA9 / PA10 */

#endif /* __BSP_BOARD_H */
