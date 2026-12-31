#ifndef __BSP_ULTRASONIC_H
#define __BSP_ULTRASONIC_H

#include "main.h"

/*
 * 超声波测距（HC-SR04 类，Trig 触发 / Echo 脉宽）
 *   Trig = PB14（GPIO 输出，初始低）
 *   Echo = PB15（EXTI15 双边沿中断）
 *   TIM4 = 1us 时基（PSC=71、ARR=65535），在 Ultra_Init() 内启动
 *
 * 返回 0 表示本次测量失败（无回波/超时），调用方据此过滤。
 * 距离换算：高电平 us / 58 = cm（声速 340m/s 往返取整）。
 * 一次测距最长阻塞 ULTRA_TIMEOUT_MS（4m 往返约 23ms，留 30ms 余量）。
 */
#define ULTRA_TIMEOUT_MS  30u
#define ULTRA_FAIL_CM     0u

void Ultra_Init(void);
uint16_t Ultra_GetDistanceCm(void);
void Ultra_Trigger(uint32_t now_ms);
uint8_t Ultra_PollCm(uint32_t now_ms, uint16_t *cm_out);

#endif /* __BSP_ULTRASONIC_H */
