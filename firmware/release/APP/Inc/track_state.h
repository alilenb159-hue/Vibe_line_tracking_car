#ifndef __TRACK_STATE_H
#define __TRACK_STATE_H

#include "track_types.h"

/*
 * 模块 2：路况状态机（路口、斜横穿、锐角投票、急弯锁向、失线找线、尽头十字）
 * 职责：根据连续多帧的传感器变化识别当前赛道结构，并给出目标偏差与锁向状态。
 */

/* 检测大倾角斜穿横线（纯单侧弯道后经 M 在 40ms 内过渡到对侧外路） */
void TrackState_CheckObliqueCross(TrackContext_t *ctx, uint8_t raw_ir, uint32_t now_ms);

/* 有线决策：确认路口/出口、锐角短窗投票、单外路确认、锁向回中解锁与对侧过冲解锁 */
int16_t TrackState_FollowLine(TrackContext_t *ctx, uint8_t raw_ir, uint8_t ir,
                              uint32_t now_ms, uint8_t *is_cross_out);

/* 全白丢线决策：直角/锐角入锁、虚线保持、温和弧探、延时升锁、尽头十字触发与丢线超时停机 */
int16_t TrackState_FindLine(TrackContext_t *ctx, uint8_t prev_raw_ir,
                            uint8_t prev_used_ir, uint32_t now_ms);

/* 尽头十字对称恢复：倒回十字中心 → 扫第一侧 → 未见线翻向扫另一侧 → 回中恢复循迹 */
void TrackState_StepDeadend(TrackContext_t *ctx, uint8_t raw_ir, uint32_t now_ms);

#endif /* __TRACK_STATE_H */
