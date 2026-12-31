#ifndef __BSP_IR_H
#define __BSP_IR_H

#include <stdint.h>

/*
 * 五路红外循迹传感器驱动接口（数字量 DO 输出）。
 *
 * 归一化位图约定（低 5 位，bit4..bit0 = L1 L2 M R2 R1）：
 *   - 某位为 1：对应探头检测到黑线（或抬车悬空无反射）
 *   - 某位为 0：对应探头处于白底
 *   - 左右方向一律以「车头前进方向」为准：
 *       逻辑名   L1(最左)  L2(内左)  M(居中)  R2(内右)  R1(最右)
 *       位掩码    0x10      0x08      0x04     0x02      0x01
 *       实际引脚  PB8       PB6       PB5      PB9       PB7   (IR_SWAP_LR=1 时)
 *
 * 例：0x04 = 00100（仅中间 M 压黑线）；0x06 = 00110（M 与 R2 同时压黑线）。
 */
#ifndef IR_ACTIVE_LEVEL
#define IR_ACTIVE_LEVEL  1  /* 实测压黑线时 DO 输出高电平 */
#endif

#ifndef IR_SWAP_LR
#define IR_SWAP_LR       1  /* 1 表示硬件左右标签与车体左右相反，读入时自动镜像 */
#endif

#define IR_BIT_L1        0x10u
#define IR_BIT_L2        0x08u
#define IR_BIT_M         0x04u
#define IR_BIT_R2        0x02u
#define IR_BIT_R1        0x01u
#define IR_MASK_ALL      0x1Fu

void IR_Init(void);
uint8_t IR_ReadBitmap(void);

#endif /* __BSP_IR_H */
