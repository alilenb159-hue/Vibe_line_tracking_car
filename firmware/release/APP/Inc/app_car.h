#ifndef __APP_CAR_H
#define __APP_CAR_H

#include <stdint.h>

/*
 * 模块 5：整车脱机主状态机（3.3 测试版入口）
 *
 * 运行流程（无需串口、无需按键）：
 *   1. 上电初始化电机与五路红外，立即停机进入【待机态】；
 *   2. 待机态下，检测到「仅中间探头 M 压黑、其余四路全白（0x04）」连续保持 2 秒，
 *      自动进入【循迹态】出发；中途任一帧偏离立即清零重计；
 *   3. 运行中触及任意保护停机（如普通无方向失线满 500 ms，或确认横穿后持续 300 ms），
 *      立即停机回到【待机态】，并要求先离开纯 0x04 满 0.2 秒后解锁下一轮对线发车。
 */
typedef enum
{
  CAR_MODE_STANDBY = 0u, /* 待机：电机停止，等待仅 M 对线保持 2 秒 */
  CAR_MODE_RUNNING = 1u  /* 运行：每 10ms 调用循迹控制器自主循迹 */
} CarMode_t;

typedef struct
{
  uint8_t  mode;       /* CarMode_t */
  uint8_t  need_leave; /* 1 = 刚停车回待机，须先离开纯 0x04 满 200ms 防原地误重启 */
  uint8_t  aligning;   /* 1 = 当前正在累计仅 M(0x04) 对线时长 */
  uint8_t  last_ir;    /* 待机态最近一次五路红外位图 */
  uint16_t align_ms;   /* 当前连续对准 0x04 的已保持时长（ms） */
  uint16_t run_count;  /* 上电以来累计自动发车次数 */
} CarState_t;

void Car_Init(void);
void Car_Step(uint32_t now_ms);
const CarState_t *Car_GetState(void);

/* 单片机主入口（由 main.c 的 USER CODE BEGIN 2 调用，不返回） */
void Car_Run(void);

#endif /* __APP_CAR_H */
