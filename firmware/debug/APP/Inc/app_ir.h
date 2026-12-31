#ifndef APP_IR_H
#define APP_IR_H
#include "bsp_ir.h"

/* 仅 y 白底测试用，p 直接读取五路红外。 */
#define TRACK_IR_ENTER 7u

/* 本帧首读、逐路过半、加上门槛后的控制输入、周期内有过变化的位。 */
typedef struct { uint8_t raw, vote, filtered, mixed; } IRFrame;
typedef struct { uint32_t last_ms; uint8_t prior; } IRFilter;

IRFrame IR_FilterBurst(IRFilter *history, const IRBurst *burst, uint32_t now);
#endif
