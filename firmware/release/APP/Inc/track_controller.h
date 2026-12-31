#ifndef __TRACK_CONTROLLER_H
#define __TRACK_CONTROLLER_H

#include "track_types.h"

/*
 * 模块 4：循迹控制器总调度入口
 * 职责：每 10ms 串联「选线过滤 → 路况决策 → PWM 输出」完整流水线。
 */

/* 开始新一趟循迹：清空全部状态、启用起步提速窗并拉停电机 */
void TrackCtrl_Init(uint32_t now_ms);

/* 执行一帧（10ms）循迹控制 */
void TrackCtrl_Step(uint32_t now_ms);

/* 返回内部状态的只读指针。下一帧仍会原地更新，若要保留两帧作比较，需要拷贝值。 */
const TrackContext_t *TrackCtrl_GetContext(void);

#endif /* __TRACK_CONTROLLER_H */
