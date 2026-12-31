#ifndef __APP_AVOIDANCE_H
#define __APP_AVOIDANCE_H

#include <stdint.h>

/* 避障模式：off=关闭，auto=舵机扫测选较宽侧，left/right=指定侧对称绕行 */
enum
{
  AVOID_MODE_OFF   = 0u,
  AVOID_MODE_AUTO  = 1u,
  AVOID_MODE_LEFT  = 2u,
  AVOID_MODE_RIGHT = 3u
};

/* 单步输出：纯状态机决策，无硬件依赖，由调用方执行电机/舵机/超声动作 */
typedef struct
{
  uint8_t active;        /* 1 = 正在避障状态机内 */
  uint8_t done;          /* 1 = 本帧完成回线，恢复循迹 */
  uint8_t stopped;       /* 1 = 回线超时保护停车 */
  uint8_t servo_set;     /* 1 = 需要转动舵机到 servo_angle */
  uint8_t servo_angle;   /* 目标舵机角度 */
  uint8_t trigger_ultra; /* 1 = 扫测阶段触发一次超声 */
  uint8_t side;          /* 当前选定的绕行方向 TRACK_DIR_* */
  uint8_t evt;           /* TRACK_EVT_OBS_* 或 TRACK_EVT_NONE */
  uint16_t evt_val;      /* 事件附加数值（触发距离 cm 或阶段耗时 ms） */
  int16_t left;          /* 左轮 PWM */
  int16_t right;         /* 右轮 PWM */
} AvoidOut;

void Avoid_SetMode(uint8_t mode);
uint8_t Avoid_GetMode(void);
const char *Avoid_ModeName(uint8_t mode);
void Avoid_Reset(uint32_t now_ms);
uint8_t Avoid_IsEnabled(void);
uint8_t Avoid_IsActive(void);
AvoidOut Avoid_CheckTrigger(uint32_t now_ms, uint8_t cm_ready, uint16_t cm,
                            uint8_t allow_trigger);
AvoidOut Avoid_Step(uint32_t now_ms, uint8_t ir, uint8_t cm_ready, uint16_t cm);

#endif /* __APP_AVOIDANCE_H */
