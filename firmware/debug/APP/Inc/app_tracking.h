#ifndef __APP_TRACKING_H
#define __APP_TRACKING_H

#include <stdint.h>

/*
 * 循迹控制（P4 基础 + P5 路口/虚线）：五路红外归一化位图 → 决策 → 左右轮速度。
 *
 * 位序：bit4..bit0 = L1 L2 M R2 R1（与 bsp_ir 一致，1=压黑线）。
 * 偏差 error：-200~+200，负=线偏左（需左转），正=线偏右（需右转）。
 * 输出：left / right 为左右轮速度。
 * 普通差速按探头位置选 PWM 档位，内轮最低为零。
 * 单外路或已确认的锐角在全白时锁向，持续在外沿不回线则独立保护停车。
 * 急转只按连续居中确认回线，超时保护停车。
 * 路口：全黑、疑似横穿、急转中横穿分别按 1、2、4 帧确认。
 * P5.6：居中解锁后 TRACK_UNLOCK_MEMORY_MS 内首次全白沿原转向临时找线。
 *       中途离开居中带或遇路口就取消记忆。持续居中不刷新计时。
 * 其他丢线：丢线前 |偏差| ≤ TRACK_DASH_ERR_MAX（居中）且 TRACK_SHARP_CAND_MS 内
 *       无急弯候选 → 保持上次偏差直行，最多 TRACK_DASH_LOST_MS（虚线断点）；
 *       > 此值或刚出现过急弯偏差（候选方向）→ 按该方向临时转向找线，最多
 *       TRACK_SHARP_LOST_MS；超时停车保护（stopped=1）。
 * 普通连续急弯受 TRACK_SHARP_MAX_MS 保护。事件 17 延长首次找线时，
 * 从锁向起算的总时限最多为 TRACK_ACUTE_MAX_MS + TRACK_ACUTE_RECOVERY_MS。
 *
 * 调试信息（test 层打印用，16:20 加）：
 *   lock / lock_ms / center_cnt / cross_cnt / cand / cand_ms / sharp_ms /
 *   after_cross / after_cross_ms 反映当前内部状态；evt 是本周期的状态切换事件
 *   （TRACK_EVT_*，每次 Tracking_Step 开头清零，test 层读完即打印一行事件）。
 */

/* 事件码（TrackingState_t.evt） */
#define TRACK_EVT_NONE        0u
#define TRACK_EVT_LOCK        1u   /* 上锁 */
#define TRACK_EVT_UNLOCK      2u   /* 居中确认，解锁 */
#define TRACK_EVT_CROSS_START 3u   /* 看到完整横穿 → 路口直行 */
#define TRACK_EVT_CROSS_CLEAR 4u   /* 锁定期确认路口 → 清锁直行 */
#define TRACK_EVT_CAND_SET    5u   /* 记录急弯候选（方向变/新建） */
#define TRACK_EVT_CAND_CLR    6u   /* 清除急弯候选 */
#define TRACK_EVT_LOST_LOCK   7u   /* 偏侧丢线，临时选方向找线，lock 仍可为 0 */
#define TRACK_EVT_STOP_LOST   8u   /* 丢线超时停车 */
#define TRACK_EVT_STOP_TURN   9u   /* 锁向超时停车 */
#define TRACK_EVT_STOP_SHARP  10u  /* 连续急转超时停车 */
#define TRACK_EVT_UNLOCK_LOST 11u  /* 解锁后全白，沿原方向找线，evt_val 为距解锁毫秒数 */
#define TRACK_EVT_STOP_EDGE   12u  /* 普通弯道长期停留在同侧外沿 */
/* 13 留给测试层的运行限时停车。 */
#define TRACK_EVT_CROSS_EXIT  14u  /* 横线后重新确认弯道 */
#define TRACK_EVT_WIDE_CORNER 17u  /* 同侧外路投票并确认，收窄后首次全白 */
#define TRACK_EVT_STOP_CROSS  18u  /* 连续横线直行超时 */
#define TRACK_EVT_OBS_START   19u  /* 确认前方障碍，启动绕行 */
#define TRACK_EVT_OBS_DONE    20u  /* 避障回线对正完成，恢复循迹 */
#define TRACK_EVT_OBS_STOP    21u  /* 避障回线超时，安全停车 */

static inline uint8_t Tracking_IsAcuteEvent(uint8_t evt)
{
  return evt == TRACK_EVT_WIDE_CORNER;
}

/* 方向码（lock / cand / evt_dir） */
#define TRACK_DIR_NONE        0u
#define TRACK_DIR_LEFT        1u
#define TRACK_DIR_RIGHT       2u

typedef struct
{
  uint8_t used_ir;         /* P5.7 实际参与控制的位图，ir 保留原始读数 */
  uint8_t ir;              /* 归一化位图：bit4..0 = L1 L2 M R2 R1 */
  uint8_t lost;            /* 1 = 正在找线或已保护停车，原始探头状态看 ir */
  uint8_t stopped;         /* 1 = 已停车保护 */
  uint8_t cross;           /* 1 = 当前处于路口直行（完整横穿） */
  uint8_t lock;            /* 0=未锁 1=锁左 2=锁右 */
  uint8_t center_need;     /* 本次连续居中解锁所需帧数 */
  uint8_t center_cnt;      /* 锁定期连续居中帧数 */
  uint8_t cross_cnt;       /* 锁定期连续完整横穿帧数 */
  uint8_t cand;            /* 急弯候选方向 0/1/2 */
  uint8_t after_cross;     /* 1 = 处于路口后屏蔽窗 */
  uint8_t evt;             /* 本周期事件 TRACK_EVT_*（每 Step 开头清零） */
  uint8_t evt_dir;         /* 事件方向 0/1/2 */
  uint16_t evt_val;        /* 事件附加数值（ms 或帧数） */
  uint16_t lock_ms;        /* 本次锁定已持续 ms（未锁=0） */
  uint16_t cand_ms;        /* 候选已过 ms（无候选=0） */
  uint16_t sharp_ms;       /* 连续急弯输出已持续 ms（0=不在急弯） */
  uint16_t after_cross_ms; /* 路口后屏蔽窗剩余 ms */
  int16_t error;           /* 综合偏差 -200~+200 */
  int16_t base;            /* 当前设定的 base，弯中临时减速量不写回这里 */
  int16_t left;            /* 左轮输出速度 */
  int16_t right;           /* 右轮输出速度 */
} TrackingState_t;

typedef struct
{
  /* 依次为直道基础指令、固定差速参数、急转外轮、急转内轮、锁向全白后的内轮、
   * 偏侧找线超时、解锁后方向记忆时长。后两项单位为 ms，串口名为 lost 和 memory。 */
  int16_t base, kp, outer, inner, search, lost_ms, memory_ms;
  int16_t acute_ms, boost; /* 仅确认锐角的首次全白。0 沿用 lost，boost 为后段外轮增量。 */
} TrackingParams;

/* GetParams 和 GetState 返回只读指针。前者回答“设置了什么”，后者回答
 * “刚才这一帧做了什么”。读取结构体用点号 p.base，读取指针指向的字段用 p->base。 */
const TrackingParams *Tracking_GetParams(void);
uint8_t Tracking_SetParams(const TrackingParams *p);
void Tracking_ResetParams(void);
void Tracking_Init(void);
/* 仅在本轮初始化之后调用，下一次 Tracking_Init 自动恢复原算法。 */
void Tracking_EnableCalibratedCurve(uint32_t now_ms);
void Tracking_SetBase(int16_t base);
void Tracking_Step(uint32_t now_ms);
const TrackingState_t *Tracking_GetState(void);

#endif /* __APP_TRACKING_H */
