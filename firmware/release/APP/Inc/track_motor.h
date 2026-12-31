#ifndef __TRACK_MOTOR_H
#define __TRACK_MOTOR_H

#include "track_types.h"

/*
 * 模块 3：动力分档查表与安全超时保护
 * 职责：把目标偏差与锁向状态映射为左右轮固定 PWM 档位，并执行各类卡死/脱轨超时停机。
 */

/* 保护停车，清理转向与找线等状态（置 is_stopped = 1 并关闭电机） */
void TrackMotor_StopAll(TrackContext_t *ctx, int16_t error);

/* 普通弯道/轻偏/前探固定差速档查表（完全左右对称） */
void TrackMotor_SteerCurve(const TrackContext_t *ctx, int16_t error, uint8_t gentle,
                           int16_t *left_pwm, int16_t *right_pwm);

/* 综合安全超时检查、分档 PWM 决策、起步提速与电机输出 */
void TrackMotor_Drive(TrackContext_t *ctx, uint8_t ir, int16_t error,
                      uint8_t is_cross, uint32_t now_ms);

#endif /* __TRACK_MOTOR_H */
