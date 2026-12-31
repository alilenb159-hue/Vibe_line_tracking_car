#ifndef __BSP_IR_H
#define __BSP_IR_H

#include "main.h"
#include <stdint.h>

/*
 * 五路单路红外循迹模块（数字 DO 输出）
 *   按 User Label 接线：IR_L1=PB7  IR_L2=PB9  IR_M=PB5  IR_R2=PB6  IR_R1=PB8
 *
 * IR_ACTIVE_LEVEL = 检测到黑线时 DO 的电平（0=低，1=高）。
 * 2026-12-14 P1 实测：黑线时 DO 为高，故取 1（初版按多数模块惯例设 0，
 * 打印出来黑/白正好反相，已修正）。
 *
 * IR_SWAP_LR = 左右镜像开关。2026-12-15 P4 实测（以车头前进方向为左右基准）：
 *   用户面对车头视角遮住"最左"探头时打印 L1:黑 —— 面对车头时左右颠倒，
 *   说明 IR_L1 实际接在车体右侧、IR_R1 接在车体左侧。
 *   置 1 后在读位图时把 L1↔R1、L2↔R2 镜像，使 IR_ReadAll() 的 L1 真正
 *   代表车体左侧，循迹控制符号即正确（线偏左 → 左轮慢 → 左转）。
 */
/* 用纯数字 0/1，不要用 GPIO_PIN_RESET/SET 枚举常量：
 * 枚举在 #if 预处理里会被当成 0，导致 test_ir.c 的提示判断出错。 */
#ifndef IR_ACTIVE_LEVEL
#define IR_ACTIVE_LEVEL  1
#endif

#ifndef IR_SWAP_LR
#define IR_SWAP_LR       1
#endif

/* 归一化位图：某位为 1 表示该传感器压在黑线上，与硬件极性无关 */
/* IR = infrared（红外），L/R = 左/右，M = middle（中间），1 在外、2 在内。
 * 按车前进方向，当前 IR_SWAP_LR=1，标签镜像后的对应关系如下。
 * 逻辑名     L1     L2     M      R2     R1
 * 实际引脚   PB8    PB6    PB5    PB9    PB7
 * 二进制     10000  01000  00100  00010  00001
 * 十六进制   0x10   0x08   0x04   0x02   0x01
 * 例如日志 06 表示 0x04 | 0x02，即 00110。MASK 是掩码，0x1F 只保留低五位。 */
#define IR_BIT_L1  0x10
#define IR_BIT_L2  0x08
#define IR_BIT_M   0x04
#define IR_BIT_R2  0x02
#define IR_BIT_R1  0x01
#define IR_MASK    0x1F

void IR_Init(void);
uint8_t IR_ReadRaw(void);     /* 已按左右顺序排列，尚未按黑线有效电平归一化 */
uint8_t IR_ReadAll(void);     /* 归一化位图，APP 层统一用这个 */

/* 只在 Motor_Init 启动 TIM2 后调用。9 个样本覆盖一个电机 PWM 周期。
 * phase 是实际采样所在的 100 us 区间（0~9）。计时异常返回 0。 */
#define IR_BURST_N 9u
typedef struct {
  uint8_t bits[IR_BURST_N], phase[IR_BURST_N];
} IRBurst;
uint8_t IR_ReadBurst(IRBurst *out);

/* 只给 y 的白底对照用。按 TIM2 的实际相位存放，每个时段一个五路位图。
 * 返回 0 表示采样不完整，调用方丢弃本轮。独立于循迹的 9 次投票。 */
#define IR_PWM_SLOTS 10u
uint8_t IR_ReadPhaseSweep(uint8_t slots[IR_PWM_SLOTS]);

#endif /* __BSP_IR_H */
