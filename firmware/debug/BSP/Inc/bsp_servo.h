#ifndef __BSP_SERVO_H
#define __BSP_SERVO_H

#include "main.h"

/*
 * 舵机驱动（180° 舵机，带动超声波旋转）
 *   信号脚 = PB1 → TIM3_CH4，50Hz / 20ms 周期（TIM3 PSC=71、ARR=19999，1us 一步）
 *   角度 0~180° → 脉宽 SERVO_MIN_US ~ SERVO_MAX_US 线性映射
 *
 * 脉宽上下限与角度方向都要 P3 实测标定：若 0°/180° 实际指向反了或到不了端点，
 * 只改下面三个宏；若方向反，把 SERVO_ANGLE_REV 置 1 即可，业务层不用动。
 */
#define SERVO_MIN_US      600u     /* 0° 对应脉宽；P3 先收窄到 600~2400 安全值，实测后再填 */
#define SERVO_MAX_US      2400u    /* 180° 对应脉宽；原 500/2500 会顶限位并发出异响 */
#define SERVO_ANGLE_MAX   180u
#define SERVO_ANGLE_REV   0        /* 0=角度增大脉宽增大；1=反向 */

void Servo_Init(void);
void Servo_SetAngle(uint8_t angle);
uint16_t Servo_GetPulseUs(void);

#endif /* __BSP_SERVO_H */
