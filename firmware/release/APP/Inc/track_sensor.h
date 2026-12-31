#ifndef __TRACK_SENSOR_H
#define __TRACK_SENSOR_H

#include "track_types.h"

/*
 * 模块 1：传感器读数解读（选线、色带判定、偏差计算）
 * 职责：把五路原始红外位图清洗成干净的有效线位图，并换算为 -200~+200 的位置偏差。
 */

/* 判断位图是否为「从一侧最外探头连续覆盖到中线 M（3~4 路相邻黑）」的斜线色带 */
uint8_t TrackSensor_IsSideBand(uint8_t ir);

/* 判断当前是否仍处于「过路口后的出口屏蔽窗」内 */
uint8_t TrackSensor_InCrossGuard(const TrackContext_t *ctx, uint32_t now_ms);

/* 过滤夹着白点的孤立外路杂点（例如 00101 / 10100 或横穿分离双线），保持方向连续 */
uint8_t TrackSensor_SelectLine(TrackContext_t *ctx, uint8_t raw_ir, uint8_t prev_used_ir);

/* 按五路探头权重（-2,-1,0,+1,+2）计算综合位置偏差，并叠加路口屏蔽限幅规则 */
int16_t TrackSensor_CalcError(const TrackContext_t *ctx, uint8_t ir, uint32_t now_ms);

#endif /* __TRACK_SENSOR_H */
