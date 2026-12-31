#ifndef __TRACK_TYPES_H
#define __TRACK_TYPES_H

#include <stdint.h>

/*
 * 调试时先展开 TrackContext_t 的 raw_ir、used_ir、error、left_pwm、right_pwm，
 * 再根据现象查看下方子结构。五种子结构可以同时记录信息，互相影响。
 * 例如 turn.lock_dir 指明一个已确认的弯，lost.lost_active 表示当前失线，
 * 两者同时有效就可能在执行“保持转向直到重新见线”。
 *
 * 注意单位。TRACK_DIR_LEFT 的枚举值为 1，IR_BIT_R1 的掩码也为 1。
 * 前者表达动作方向，后者表示最右探头，数值相同也不能混用。
 * *_ms 既有时间戳也有时长。时间戳需用 now_ms 减去它才得到已过时长。
 */
typedef enum
{
  TRACK_DIR_NONE  = 0u,
  TRACK_DIR_LEFT  = 1u,
  TRACK_DIR_RIGHT = 2u
} TrackDirection_t;

/* 尽头十字对称恢复阶段 */
typedef enum
{
  DEADEND_OFF    = 0u, /* 未激活 */
  DEADEND_REV    = 1u, /* 倒回十字中心 */
  DEADEND_SWEEP1 = 2u, /* 优先扫第一侧找续行黑线 */
  DEADEND_SWEEP2 = 3u  /* 第一侧未见线，翻向扫另一侧 */
} TrackDeadendPhase_t;

/* 路口与斜横穿识别子状态 */
typedef struct
{
  uint8_t  confirm_cnt;      /* 当前连续横线候选帧数 */
  uint8_t  prev_confirm_cnt; /* 上一帧横线候选帧数（供选线与入弯偏向冻结判断） */
  uint8_t  guard_active;     /* 常规横穿或斜横穿已设置保护，实际生效见 InCrossGuard */
  uint32_t last_cross_ms;   /* 最近一次确认横穿的时间戳 */
  uint32_t hold_start_ms;   /* 本段连续横穿起始时刻（用于 300ms 超时/抬车停机） */
  uint8_t  exit_confirmed;  /* 1 = 出口已确认回到同侧弯道外沿，提前解除限幅 */
  uint8_t  exit_side;       /* 出口同侧外沿方向（TrackDirection_t） */
  uint8_t  exit_frames;     /* 出口同侧外沿连续帧数 */
  uint8_t  entry_dir;       /* 弯道入横线前的转向方向（TrackDirection_t） */
  uint8_t  entry_edge;      /* 横穿入口记下的同侧外探头位（L1 或 R1） */
  int16_t  entry_bias;      /* 当前普通循迹偏向（-50 / 0 / +50） */
  int16_t  last_bias;       /* 进入横穿瞬间快照的偏向（供尽头十字选优先侧） */
  uint8_t  bias_frames;     /* 稳定保持同一偏向的连续帧数 */
  uint8_t  bias_edge;       /* 稳定偏向期间压黑的外探头位 */
  uint8_t  bias_edge_miss;  /* 短暂未压到外探头的帧数 */
  uint8_t  oblique_side;    /* 斜横穿前纯单侧弯道方向（TrackDirection_t） */
  uint8_t  oblique_frames;  /* 斜横穿前纯单侧弯道连续帧数 */
  uint32_t oblique_ms;      /* 最近一次纯单侧弯道时间戳 */
} TrackCrossState_t;

/* 锐角/急弯短窗投票子状态 */
typedef struct
{
  uint8_t  vote_side;       /* 当前投票窗口指向的外探头（L1 或 R1） */
  uint8_t  vote_bits;       /* 最近 8 帧投票移位寄存器（1 位 = 1 帧） */
  uint8_t  vote_split;      /* 累计的分离票数，最多 20，清零条件见 update_acute_voting */
  uint8_t  bend_dir;        /* 投票确认后的锐角弯道方向（TrackDirection_t） */
  uint32_t bend_ms;         /* 最近一次确认锐角方向的时间戳 */
  uint8_t  apex_locked;     /* 1 = 已确认汇合尖端顶点，穿越期间禁止反打 */
  uint32_t apex_ms;         /* 顶点确认时间戳 */
  uint8_t  apex_full_cnt;   /* 顶点保护期间连续 1F/1B 帧数（防灰砖无限续期） */
  uint8_t  split_dir;       /* 路口确认前的对称分离锐角(12/13/16/17 <-> 09/19/0D/1D)方向 */
  uint8_t  split_cnt;       /* 对称分离锐角连续帧数 */
  uint32_t split_ms;        /* 最近一次对称分离锐角时间戳 */
  uint8_t  recent_side;     /* 刚出现大偏向时的外探头（防 40ms 内对侧毛刺） */
  uint32_t recent_ms;       /* 最近一次大偏向时间戳 */
  uint32_t start_ms;        /* 本次锁向真实起始时刻（不扣全白时间，供最小锁时与锐角总限时） */
  uint32_t total_limit_ms;  /* 锐角专属总保护时长（0 表示普通锁向） */
} TrackAcuteState_t;

/* 急弯锁向、外沿跟踪与短时记忆子状态 */
typedef struct
{
  uint8_t  lock_dir;        /* 当前急弯方向锁（TrackDirection_t） */
  uint32_t lock_start_ms;   /* 锁向计时起点（全白找线期间会顺延，供 2500ms 锁向超时） */
  uint8_t  center_cnt;      /* 锁向期间连续居中帧数 */
  uint8_t  saw_lead_edge;   /* 1 = 锁向期间已扫过同侧最外探头（供弯道横条解锁判断） */
  uint8_t  passed_center;   /* 1 = 锁向期间已过居中或来自回锁（供对侧过冲解锁判断） */
  uint8_t  from_unlock;     /* 1 = 本次锁向来自居中解锁后的短时全白回锁 */
  uint8_t  opp_cnt;         /* 锁向期间连续落入对侧解锁区的帧数 */
  uint8_t  forward_hold;    /* 锁向刚见居中后的前进差速保持剩余帧数 */
  uint8_t  unlock_dir;      /* 居中解锁后短时保留的原弯向（TrackDirection_t） */
  uint32_t unlock_ms;       /* 最近一次居中解锁时间戳 */
  uint8_t  last_turn_dir;   /* 出弯短时记忆，窗内开始的首个白隙可保留到见线或锁向 */
  uint32_t last_turn_ms;    /* 记录 last_turn_dir 的时间戳 */
  uint8_t  cand_dir;        /* 满偏记录的急弯候选方向（TrackDirection_t） */
  uint32_t cand_ms;         /* 记录候选方向的时间戳 */
  uint8_t  edge_ir;         /* 当前连续计数的单外路位图（L1 或 R1） */
  uint8_t  edge_cnt;        /* 单外路连续确认帧数 */
  uint8_t  outer_dir;       /* 连续外双黑/大偏方向（TrackDirection_t） */
  uint8_t  outer_cnt;       /* 连续外双黑帧数（满 6 帧视为直角尾沿） */
  uint32_t outer_ms;        /* 最近一次外双黑/大偏时间戳 */
  uint8_t  band_dir;        /* 最近侧三黑/侧四黑（1C/1E/07/0F）方向（TrackDirection_t） */
  uint8_t  band_cnt;        /* 侧带确认计数，可继承同侧外双黑的一次计数 */
  uint32_t band_ms;         /* 最近侧带时间戳 */
  uint8_t  band_center_cnt; /* 连续纯中线 0x04 帧数（满 4 帧清除旧侧带记忆） */
  uint8_t  band_mild_dir;   /* 连续轻偏 06/0C 的方向（仅同侧轻偏才清除对应侧带/弯向） */
  uint8_t  band_mild_cnt;   /* 同侧连续轻偏 06/0C 帧数（满 4 帧或满 3 帧接同侧内路清除） */
  uint8_t  dash_active;     /* 记录未锁向跨隙后进入的虚线状态，入隙时再判断有效期 */
  uint32_t dash_since_ms;   /* 进入虚线巡航态的时间戳 */
} TrackTurnState_t;

/* 丢线找线与尽头十字子状态 */
typedef struct
{
  uint8_t  lost_active;     /* 已开始失线计时，选线过滤后为 0 也能触发 */
  uint32_t lost_since_ms;   /* 本次连续全白起始时间戳 */
  uint8_t  search_active;   /* 1 = 未锁向但正在按方向临时寻线（不加方向锁） */
  uint8_t  search_dir;      /* 临时寻线方向（TrackDirection_t） */
  uint32_t pivot_since_ms;  /* 找线转向/前探相位切换起点 */
  uint8_t  pivot_phase;     /* 0 = 转向相位，1 = 斜前探相位 */
  uint8_t  deadend_phase;   /* TrackDeadendPhase_t */
  uint8_t  deadend_dir;     /* 尽头十字当前扫线方向（TrackDirection_t） */
  uint32_t deadend_since_ms;/* 尽头十字当前阶段起始时间戳 */
} TrackLostState_t;

/* 安全超时保护子状态 */
typedef struct
{
  uint8_t  sharp_active;    /* 1 = 正在连续输出急转指令 */
  uint32_t sharp_since_ms;  /* 连续急转起始时间戳 */
  uint8_t  far_side;        /* 持续压外沿（|err| >= 150）的方向（TrackDirection_t） */
  uint32_t far_since_ms;    /* 持续压外沿起始时间戳 */
  uint8_t  far_back_frames; /* 压外沿后连续回到内路范围的帧数 */
} TrackGuardState_t;

/* 循迹控制器完整上下文（集中管理全部运行态，无零散文件级静态变量） */
typedef struct
{
  /* 实时传感器与输出快照 */
  uint8_t  raw_ir;          /* 本帧原始五路红外位图 */
  uint8_t  used_ir;         /* 过滤孤立杂点后实际参与控制的位图 */
  int16_t  error;           /* 综合位置偏差（-200 极左 ~ +200 极右） */
  int16_t  last_error;      /* 最近见线决策保存的偏差，连续失线时供找线参考 */
  int16_t  left_pwm;        /* 本帧左轮输出 PWM */
  int16_t  right_pwm;       /* 本帧右轮输出 PWM */
  uint8_t  is_cross;        /* 1 = 本帧处于已确认路口直行 */
  uint8_t  is_lost;         /* 1 = 本帧处于全白找线或保护停机 */
  uint8_t  is_stopped;      /* 1 = 已触发保护停机 */
  uint8_t  seen_any_line;   /* 1 = 本趟至少见过一次黑线 */
  uint32_t prev_step_ms;    /* 上一帧调用时间戳（用于检测采样间隔断档） */

  /* 起步短暂提速状态 */
  uint8_t  launch_active;   /* 1 = 处于起步首段纯中线 600/600 提速窗 */
  uint32_t launch_start_ms; /* 本趟发车时间戳 */

  /* 分模块子状态 */
  TrackCrossState_t cross;
  TrackAcuteState_t acute;
  TrackTurnState_t  turn;
  TrackLostState_t  lost;
  TrackGuardState_t guard;
} TrackContext_t;

#endif /* __TRACK_TYPES_H */
