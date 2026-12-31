#include "app_tracking.h"
#include "app_config.h"
#include "bsp_ir.h"
#include "bsp_motor.h"

/* P5.11.49 每 10 ms 读取五路黑线。先选有效色带，再判断横穿、弯道与回线。
 * 有线时按位置调整差速。单外路或已确认的锐角遇全白锁向，普通偏侧丢线仍临时找线。
 * 原始值和控制使用值分别保存在 ir、used_ir。所有时间差使用无符号减法。 */
/* 阅读入口在本文件末尾 Tracking_Step。第一遍先跟随 00110（M、R2 黑）
 * 走 select_line → follow_line → line_error → drive → steer_curve → Motor_Set。
 * 等读通普通弯道后，再看全白时的 find_line 和锁向时的居中确认。
 *  
 * 命名约定：s_ 是本文件的静态变量，函数返回后仍保留，供下次采样使用。
 * st = state（当前状态），params = parameters（可调参数），cnt = count（次数），
 * evt = event（本帧事件），dir = direction（方向），prev = previous（上次值）。
 * now_ms 是当前时刻，since / start 记录起始时刻，两者相减才是经过的毫秒数。 */
#define TRACK_IR_NUM  5u

/* 与位序 bit4..bit0 = L1 L2 M R2 R1 对应的权重 */
static const int8_t s_weight[TRACK_IR_NUM] = {-2, -1, 0, 1, 2};

#define TURN_LOCK_NONE   0u
#define TURN_LOCK_LEFT   1u
#define TURN_LOCK_RIGHT  2u

static TrackingState_t s_st;
/* 按 app_tracking.h 中 TrackingParams 的字段顺序初始化。行末反斜杠表示宏还没写完。
 * s_defaults 保存出厂值，s_params 保存当前值，Tracking_Init 开新一趟时保留后者。 */
#define TRACK_DEFAULTS { TRACK_SPEED_BASE, TRACK_KP, TRACK_SHARP_OUTER, TRACK_SHARP_INNER, \
                         TRACK_LOCK_LOST_INNER, TRACK_SHARP_LOST_MS, TRACK_UNLOCK_MEMORY_MS, \
                         TRACK_ACUTE_DEFAULT_MS, TRACK_ACUTE_DEFAULT_BOOST }
static const TrackingParams s_defaults = TRACK_DEFAULTS;
static TrackingParams s_params = TRACK_DEFAULTS;

const TrackingParams *Tracking_GetParams(void) { return &s_params; }

/* 整组校验后再提交。Tracking_Init 只重置行驶状态。 */
uint8_t Tracking_SetParams(const TrackingParams *p)
{
  if (!p || p->base < TRACK_SPEED_MIN || p->base > TRACK_SPEED_MAX ||
      p->kp < 0 || p->kp > 300 ||
      p->outer < TRACK_SPEED_MIN || p->outer > TRACK_SPEED_MAX ||
      p->inner < -400 || p->inner > 0 || p->search < -650 || p->search > 0 ||
      p->lost_ms < 100 || p->lost_ms > 1500 ||
      (p->acute_ms && (p->acute_ms < 100 || p->acute_ms > TRACK_ACUTE_MAX_MS)) ||
      p->boost < 0 || p->boost > TRACK_ACUTE_BOOST_MAX ||
      p->memory_ms < 0 || p->memory_ms > 300) return 0u;
  s_params = *p;
  s_st.base = p->base;
  return 1u;
}

void Tracking_ResetParams(void) { (void)Tracking_SetParams(&s_defaults); }
static int16_t  s_last_error = 0;
static uint32_t s_lost_since = 0;
static uint8_t  s_lost_flag = 0;
static uint8_t  s_lock = TURN_LOCK_NONE;   /* 急弯方向锁：0=未锁 1=锁左 2=锁右 */
static uint32_t s_lock_start = 0;
/* s_lock_start 会扣除丢线时间。锐角的总保护必须从首次全白独立计时。 */
static uint32_t s_acute_start;
static uint32_t s_acute_limit; /* 0 表示没有启用独立锐角计时 */
static uint8_t  s_unlock_dir = TURN_LOCK_NONE; /* 居中解锁时保存，首次丢线后失效 */
static uint32_t s_unlock_ms = 0;
static uint8_t  s_center_cnt = 0;          /* 锁定后连续居中帧数 */
static uint8_t  s_cross_cnt = 0;           /* 锁定期间连续完整横穿的帧数 */
static uint8_t  s_cand_dir = 0u;           /* 最近一次急弯方向候选：0=无 1=左 2=右 */
static uint32_t s_cand_ms = 0;             /* 候选记录时刻 */
static uint8_t  s_lost_lock = 0u;          /* 1 = 丢线找线中（临时按 s_lost_dir 转，不上锁） */
static uint8_t  s_lost_dir = 0u;           /* 丢线找线方向 1=左 2=右 */
static uint32_t s_lost_pivot_since = 0;    /* 本次丢线找线开始时刻 */
static uint8_t  s_lost_pivot_cnt = 0;      /* 丢线找线阶段计数（找线→停顿→再找线） */
static uint8_t  s_sharp_on = 0u;           /* 连续急弯输出计时中 */
static uint32_t s_sharp_since = 0;
static uint8_t  s_cross_ok = 0u;           /* 见过完整横穿（用于路口出口屏蔽窗） */
static uint32_t s_cross_ms = 0;            /* 最近一次完整横穿时刻 */
static uint32_t s_cross_start;             /* 本段连续确认横线的第一帧 */
/* 提前解除出口限幅时仍保留原横线的时间戳，防止同一条横线重复清锁。 */
static uint8_t s_exit_side, s_exit_frames, s_exit_confirmed, s_cross_entry_dir;
static uint8_t s_curve_side, s_curve_frames;
static uint32_t s_curve_ms;
static uint8_t s_bend_dir, s_bend_apex;
static uint32_t s_bend_apex_ms;
static int16_t s_cross_bias, s_cross_last_bias; /* 最近普通循迹方向与过十字快照，负左正右 */
static uint8_t s_deadend, s_deadend_dir, s_seen_line; /* 尽头十字对称恢复阶段 0=关 1=倒车 2=扫侧1 3=扫侧2 */
static uint32_t s_deadend_ms;
static uint8_t s_bias_frames;
static uint8_t s_cross_edge, s_bias_edge, s_bias_edge_miss; /* 横穿入口及入弯稳定压黑的外探头 */
static uint32_t s_bend_ms;
/* 连续单外路和回线确认只在相邻控制帧之间累积。 */
static uint8_t s_edge, s_edge_count;
static uint8_t s_far_side, s_back_frames;
static uint32_t s_far_since;
static uint8_t s_forward_hold; /* 回线附近短暂维持前进差速，避免连续换向 */
static uint32_t s_previous_ms;

static uint16_t ms16(uint32_t v)
{
  return (v > 65535u) ? (uint16_t)65535u : (uint16_t)v;
}

/* 一帧只有一个事件槽。保护停车优先于同帧先发生的候选、锁向等事件。 */
static void emit_evt(uint8_t code, uint8_t dir, uint16_t val)
{
  if (s_st.evt == TRACK_EVT_NONE || code == TRACK_EVT_LOCK ||
      code == TRACK_EVT_UNLOCK || code == TRACK_EVT_CROSS_CLEAR ||
      code == TRACK_EVT_STOP_LOST || code == TRACK_EVT_STOP_EDGE ||
      code == TRACK_EVT_STOP_TURN || code == TRACK_EVT_STOP_SHARP ||
      code == TRACK_EVT_STOP_CROSS)
  {
    s_st.evt = code;
    s_st.evt_dir = dir;
    s_st.evt_val = val;
  }
}

/* 刷新调试快照字段（供 test 层打印，不参与控制） */
static void debug_refresh(uint32_t now_ms)
{
  uint32_t d;

  s_st.lock = s_lock;
  s_st.center_cnt = s_center_cnt;
  s_st.cross_cnt = s_cross_cnt;
  s_st.cand = s_cand_dir;

  d = (s_lock != TURN_LOCK_NONE) ? (uint32_t)(now_ms - s_lock_start) : 0u;
  s_st.lock_ms = ms16(d);
  d = (s_cand_dir != 0u) ? (uint32_t)(now_ms - s_cand_ms) : 0u;
  s_st.cand_ms = ms16(d);
  d = (s_sharp_on != 0u) ? (uint32_t)(now_ms - s_sharp_since) : 0u;
  s_st.sharp_ms = ms16(d);

  s_st.after_cross = 0u;
  s_st.after_cross_ms = 0u;
  if (s_cross_ok && !s_exit_confirmed)
  {
    d = (uint32_t)(now_ms - s_cross_ms);
    if (d <= (uint32_t)TRACK_AFTER_CROSS_MS)
    {
      s_st.after_cross = 1u;
      s_st.after_cross_ms = (uint16_t)((uint32_t)TRACK_AFTER_CROSS_MS - d);
    }
  }
}

static uint8_t s_calibrated, s_launch, s_straight_cnt;
static uint32_t s_launch_start;
static uint8_t s_vote_side, s_votes, s_vote_split, s_recent_side, s_outer_dir, s_outer_cnt, s_band_dir, s_band_m, s_last_turn_dir, s_lock_lead, s_lock_opp_cnt;
static uint32_t s_recent_ms, s_outer_ms, s_band_ms, s_last_turn_ms;

void Tracking_EnableCalibratedCurve(uint32_t now_ms)
{
  s_calibrated = s_launch = 1u;
  s_launch_start = now_ms;
}

void Tracking_Init(void)
{
  s_acute_limit = 0;
  s_calibrated = s_launch = s_straight_cnt = 0u;
  s_cross_bias = s_cross_last_bias = s_bias_frames = s_cross_edge = s_bias_edge = s_bias_edge_miss = 0;
  s_deadend = s_deadend_dir = s_seen_line = 0;
  s_deadend_ms = 0;
  s_exit_side = s_exit_frames = s_exit_confirmed = s_cross_entry_dir = 0;
  s_curve_side = s_curve_frames = 0;
  s_curve_ms = 0;
  s_bend_dir = s_bend_apex = 0;
  s_bend_apex_ms = 0;
  s_vote_side = s_votes = s_vote_split = s_recent_side = s_outer_dir = s_outer_cnt = s_band_dir = s_band_m = s_last_turn_dir = s_lock_lead = s_lock_opp_cnt = 0;
  s_outer_ms = s_band_ms = s_last_turn_ms = 0;
  s_edge = s_edge_count = 0;
  s_far_side = s_back_frames = 0;
  s_previous_ms = 0;
  s_forward_hold = 0;
  s_st.ir = 0;
  s_st.used_ir = 0;
  s_st.lost = 0;
  s_st.stopped = 0;
  s_st.cross = 0;
  s_st.lock = 0;
  s_st.center_cnt = 0;
  s_st.center_need = TRACK_CENTER_FRAMES;
  s_st.cross_cnt = 0;
  s_st.cand = 0;
  s_st.after_cross = 0;
  s_st.evt = TRACK_EVT_NONE;
  s_st.evt_dir = 0;
  s_st.evt_val = 0;
  s_st.lock_ms = 0;
  s_st.cand_ms = 0;
  s_st.sharp_ms = 0;
  s_st.after_cross_ms = 0;
  s_st.error = 0;
  s_st.base = s_params.base;
  s_st.left = 0;
  s_st.right = 0;
  s_last_error = 0;
  s_lost_flag = 0;
  s_lost_since = 0;
  s_lock = TURN_LOCK_NONE;
  s_lock_start = 0;
  s_unlock_dir = TURN_LOCK_NONE;
  s_unlock_ms = 0;
  s_center_cnt = 0;
  s_cross_cnt = 0;
  s_cand_dir = 0u;
  s_cand_ms = 0;
  s_lost_lock = 0u;
  s_lost_dir = 0u;
  s_lost_pivot_since = 0;
  s_lost_pivot_cnt = 0;
  s_sharp_on = 0u;
  s_sharp_since = 0;
  s_cross_ok = 0u;
  s_cross_ms = 0;
  s_cross_start = 0;
  Motor_Stop();
}

void Tracking_SetBase(int16_t base)
{
  if (base < TRACK_SPEED_MIN)
  {
    base = TRACK_SPEED_MIN;
  }
  if (base > TRACK_SPEED_MAX)
  {
    base = TRACK_SPEED_MAX;
  }
  s_params.base = base;
  s_st.base = base;
}

const TrackingState_t *Tracking_GetState(void)
{
  return &s_st;
}

static int16_t clamp_speed(int32_t v)
{
  if (v < (int32_t)TRACK_SPEED_MIN)
  {
    return TRACK_SPEED_MIN;
  }
  if (v > (int32_t)TRACK_SPEED_MAX)
  {
    return TRACK_SPEED_MAX;
  }
  return (int16_t)v;
}

/* 仅匹配从一侧外探头连续覆盖到 M 或再多一路的色带。
 * 中间断开、仅外侧单路和完整横穿仍走原有分支。 */
static uint8_t is_side_band(uint8_t ir)
{
  const uint8_t right = IR_BIT_M | IR_BIT_R2 | IR_BIT_R1;
  const uint8_t left = IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M;
  return (ir == right || ir == (right | IR_BIT_L2) ||
          ir == left  || ir == (left | IR_BIT_R2)) ? 1u : 0u;
}

/* P5.7 只在未锁向时处理夹着白点的孤立外路。位序 L1 L2 M R2 R1。
 * 用上次采用的位置保持方向，避免连续 00101 自己强化错误的右偏。
 * 全白、连续色带、L1/M/R1 同时黑的路口都原样传递。 */
static uint8_t select_line(uint8_t raw, uint8_t prev)
{
  const uint8_t left = IR_BIT_L1 | IR_BIT_L2;
  const uint8_t right = IR_BIT_R1 | IR_BIT_R2;
  const uint8_t ends = IR_BIT_L1 | IR_BIT_R1;
  /* 横穿入口只记一次。出口两端仍黑而中间变白，沿用入弯侧实际压黑的色带。
   * 任一端消失即结束，普通分离读数仍由下面的规则处理。 */
  if ((raw & ends) != ends)
    s_cross_edge = 0;
  else if (raw & IR_BIT_M)
  {
    if (!s_st.cross_cnt)
    {
      uint8_t side = s_cross_bias < 0 ? IR_BIT_L1 : IR_BIT_R1;
      s_cross_edge = s_calibrated && s_bias_frames >= TRACK_CENTER_FRAMES
                       ? (uint8_t)((prev | s_bias_edge) & side) : 0u;
    }
  }
  else if (s_cross_edge)
    return (uint8_t)(raw & (s_cross_edge == IR_BIT_L1 ? left : right));

  if (raw == (IR_BIT_M | IR_BIT_R1))  /* 00101 */
    return (prev == IR_BIT_R1 || prev == right || prev == (right | IR_BIT_M)) ? IR_BIT_R1 : IR_BIT_M;
  if (raw == (IR_BIT_M | IR_BIT_L1))  /* 10100 */
    return (prev == IR_BIT_L1 || prev == left || prev == (left | IR_BIT_M)) ? IR_BIT_L1 : IR_BIT_M;

  if (raw == ends && s_calibrated && !s_st.cross_cnt && s_bias_frames >= TRACK_CENTER_FRAMES)
  {
    uint8_t side = s_cross_bias < 0 ? IR_BIT_L1 : IR_BIT_R1;
    if (prev & side)
      return side;
  }

  /* 两路相邻，另一端孤立。只有稳定偏向且外探头连续见黑才沿用原侧。
   * 没有入口证据时不从横穿候选继承方向。持续偏外仍有超时保护。 */
  uint8_t edge = 0;
  if (raw == (left | IR_BIT_R1) || raw == (IR_BIT_L2 | IR_BIT_M | IR_BIT_R1))
    edge = IR_BIT_R1;
  if (raw == (right | IR_BIT_L1) || raw == (IR_BIT_M | IR_BIT_R2 | IR_BIT_L1))
    edge = IR_BIT_L1;
  if (edge)
  {
    if (s_calibrated && !s_st.cross_cnt && s_bias_frames >= TRACK_CENTER_FRAMES &&
        (prev & edge) && edge == (s_cross_bias < 0 ? IR_BIT_L1 : IR_BIT_R1))
      return edge;
    return (uint8_t)(raw ^ edge);
  }
  return raw;
}

/* 只有超过 1800 ms 的首次全白才需额外回中时间。旧设置仍为 2000 ms。 */
static uint32_t acute_total_ms(uint32_t white_ms)
{
  uint32_t total = white_ms + TRACK_ACUTE_RECOVERY_MS;
  return total > 2000u ? total : 2000u;
}

static void start_turn(uint8_t direction, uint32_t now, uint8_t event)
{
  s_acute_limit = 0;
  if (s_params.acute_ms && Tracking_IsAcuteEvent(event))
    s_acute_limit = acute_total_ms((uint32_t)s_params.acute_ms);
  s_acute_start = now;
  s_forward_hold = 0;
  s_lock = direction;
  s_lock_start = now;
  s_lost_pivot_since = now;
  s_cross_entry_dir = TURN_LOCK_NONE;
  s_curve_side = s_curve_frames = 0;
  s_bend_apex = s_vote_split = s_outer_dir = s_outer_cnt = s_band_dir = s_band_m = s_last_turn_dir = s_lock_opp_cnt = 0;
  s_lock_lead = (event == TRACK_EVT_UNLOCK_LOST) ? 6u : 0u;
  s_center_cnt = s_cross_cnt = s_edge_count = 0;
  emit_evt(event, s_lock, 0u);
}

/* 单外路先限幅，再给满偏差。满偏只增加差速，不触发反转。 */
static int16_t curve_error(uint8_t raw, int16_t error)
{
  if (error > -TRACK_SHARP_ERR && error < TRACK_SHARP_ERR)
  {
    s_edge_count = 0;
    return error;
  }
  if (raw != s_edge || (raw != IR_BIT_L1 && raw != IR_BIT_R1))
    s_edge_count = 0;
  s_edge = raw;
  if ((raw == IR_BIT_L1 || raw == IR_BIT_R1) && s_edge_count < TRACK_EDGE_CONFIRM_FRAMES)
    ++s_edge_count;
  if (s_edge_count >= TRACK_EDGE_CONFIRM_FRAMES)
    return error;
  return error < 0 ? -TRACK_CURVE_LIMIT : TRACK_CURVE_LIMIT;
}

/* 全黑可立即通过；不完整横线需重复出现；锁向时要求更长的确认。
 * 只有确认后才启动路口屏蔽计时，候选帧不改写上次路口时间。 */
static uint8_t confirm_cross(uint8_t ir, uint32_t now)
{
  /* 标定模式已锁向时，只有连续五路全黑才允许横线清锁。 */
  const uint8_t span = (s_calibrated && s_lock) ? IR_MASK :
                       (IR_BIT_L1 | IR_BIT_M | IR_BIT_R1);
  uint8_t need = (s_lock != TURN_LOCK_NONE) ? TRACK_CROSS_CONFIRM_FRAMES :
                 (ir == 0x1Fu ? 1u : TRACK_PARTIAL_CROSS_FRAMES);
  uint8_t recent = s_cross_ok && (now - s_cross_ms <= TRACK_AFTER_CROSS_MS);
  if (s_bend_apex || (ir & span) != span || (s_lock && recent))
  {
    s_cross_cnt = 0;
    return 0;
  }
  if (s_cross_cnt < need) ++s_cross_cnt;
  if (s_cross_cnt < need) return 0;

  if (s_lock)
  {
    emit_evt(TRACK_EVT_CROSS_CLEAR, s_lock, s_cross_cnt);
    s_cross_entry_dir = TURN_LOCK_NONE;
  }
  else
  {
    if (!recent)
      emit_evt(TRACK_EVT_CROSS_START, 0u, 0u);
    if (!s_st.cross)
    {
      s_cross_entry_dir = s_cross_edge == IR_BIT_L1 ? TURN_LOCK_LEFT :
                          (s_cross_edge == IR_BIT_R1 ? TURN_LOCK_RIGHT : TURN_LOCK_NONE);
      s_cross_last_bias = s_cross_bias;
    }
  }
  s_cross_ms = now;
  s_cross_ok = 1u;
  s_exit_confirmed = 0u;
  s_lock = TURN_LOCK_NONE;
  s_curve_side = s_curve_frames = 0;
  s_bend_dir = s_bend_apex = s_vote_split = s_outer_dir = s_outer_cnt = s_band_dir = s_band_m = s_last_turn_dir = s_lock_lead = s_lock_opp_cnt = 0;
  s_center_cnt = s_edge_count = s_cand_dir = 0;
  return 1;
}

/* 分离色带只算一帧，仍须连续两帧原始同侧压黑才能确认出口。 */
static void check_cross_exit(uint8_t raw, uint32_t now)
{
  uint8_t side = TURN_LOCK_NONE;
  /* 仅采用入口选线实际分出的色带，普通杂点修正仍看原始值。 */
  uint8_t split = s_cross_edge && raw != s_st.used_ir;
  uint8_t sample = split ? s_st.used_ir : raw;
  if (s_cross_ok && !s_exit_confirmed && !s_lock &&
      now - s_cross_ms <= TRACK_AFTER_CROSS_MS)
  {
    if (sample == IR_BIT_R1 || sample == (IR_BIT_R1 | IR_BIT_R2)) side = TURN_LOCK_RIGHT;
    if (sample == IR_BIT_L1 || sample == (IR_BIT_L1 | IR_BIT_L2)) side = TURN_LOCK_LEFT;
    if (s_cross_entry_dir && side != s_cross_entry_dir) side = TURN_LOCK_NONE;
  }
  if (side != s_exit_side || !side) s_exit_frames = 0;
  s_exit_side = side;
  /* 同一分离段不重复计数。 */
  if (side && (!split || !s_exit_frames)) ++s_exit_frames;
  if (side && !split && s_exit_frames >= TRACK_EXIT_EDGE_FRAMES)
  {
    s_exit_confirmed = 1u;
    emit_evt(TRACK_EVT_CROSS_EXIT, side, ms16(now - s_cross_ms));
  }
}

/* 这里从高位到低位依次检查五个探头。0x10u >> i 每次把 1 向右移一位。
 * 00110 的有效权重是 0 和 +1，sum=1、cnt=2，所以 err=1×100/2=+50。
 * 先乘后除避免整数 1/2 被截成 0。后面几条判断再处理路口和多路压黑。 */
static int16_t line_error(uint8_t ir, uint32_t now)
{
  int16_t sum = 0;
  uint8_t cnt = 0;
  for (uint8_t i = 0; i < TRACK_IR_NUM; i++)
  {
    if (ir & (0x10u >> i))
    {
      sum += s_weight[i];
      ++cnt;
    }
  }
  int16_t err = cnt ? (int16_t)(sum * 100 / cnt) : 0;
  if (s_cross_ok && !s_exit_confirmed && now - s_cross_ms <= TRACK_AFTER_CROSS_MS)
    return err > 100 ? 100 : (err < -100 ? -100 : err);
  if (s_cross_cnt) return 0; /* 未确认的横穿：暂直行，不锁向 */
  if (cnt >= TRACK_CROSS_MIN_ON &&
      !(TRACK_SIDE_BAND_DIFF && !s_lock && is_side_band(ir)))
    return sum > 0 ? 200 : (sum < 0 ? -200 : 0);
  return err;
}

static void release_turn(uint32_t now)
{
  s_unlock_dir = s_params.memory_ms ? s_lock : TURN_LOCK_NONE;
  s_unlock_ms = now;
  s_last_turn_dir = s_lock;
  s_last_turn_ms = now;
  emit_evt(TRACK_EVT_UNLOCK, s_lock, ms16(now - s_lock_start));
  s_lock = TURN_LOCK_NONE;
  s_lock_lead = s_lock_opp_cnt = 0;
  s_center_cnt = 0;
}

static void stop_tracking(uint32_t now, int16_t error)
{
  s_lock = s_lost_lock = s_lost_dir = s_cand_dir = 0;
  s_deadend = s_deadend_dir = s_seen_line = 0;
  s_curve_side = s_curve_frames = 0;
  s_bend_dir = s_bend_apex = s_vote_split = s_outer_dir = s_outer_cnt = s_band_dir = s_band_m = s_last_turn_dir = s_lock_lead = s_lock_opp_cnt = 0;
  s_cross_cnt = s_center_cnt = s_edge_count = 0;
  s_st.lost = s_st.stopped = 1;
  s_st.cross = 0;
  s_st.error = error;
  s_st.left = s_st.right = 0;
  Motor_Stop();
  debug_refresh(now);
}

/* 看见线：计算弯道差速，必要时进入/退出急转。 */
static int16_t follow_line(uint32_t now_ms, uint8_t raw, uint8_t ir,
                           uint8_t *cross_out)
{
  uint8_t cross, centered;
  int16_t err;
  if (s_lost_flag != 0u) s_outer_cnt = 0u;
  s_seen_line = 1u;
  /* 第一次见线就收回未用的延长时间。以后再丢线也不能刷新总时限。 */
  if (s_acute_limit && s_lost_flag && s_lost_since == s_acute_start)
  {
    uint32_t elapsed = now_ms - s_acute_start;
    if (elapsed < (uint32_t)s_params.acute_ms)
      s_acute_limit = acute_total_ms(elapsed);
  }
  cross = confirm_cross(ir, now_ms);
  if (s_calibrated) check_cross_exit(raw, now_ms);
  err = cross ? 0 : line_error(ir, now_ms);
  /* P5.11 侧边三连黑的平均偏差只有 100。短窗投票确认后再加强转向。
   * 仅在刚有明确偏向时忽略一帧突然跳到对侧的单外路。 */
  if (s_calibrated && !s_lock && !cross && !s_cross_cnt &&
      !(s_cross_ok && !s_exit_confirmed && now_ms - s_cross_ms <= TRACK_AFTER_CROSS_MS))
  {
    uint8_t side = err < 0 ? IR_BIT_L1 : IR_BIT_R1;
    /* 外路指出支线方向。分离双线(如 16/13 或 0D/19)和同侧三黑均投票，四黑或已立向分离汇合(1B/13/19)确认顶点。 */
    uint8_t split_v = 0u;
    if (s_vote_split && (raw == (IR_BIT_L1 | IR_BIT_R1) ||
                         raw == (IR_BIT_L1 | IR_BIT_R2 | IR_BIT_R1) ||
                         raw == (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_R1) ||
                         raw == (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_R2 | IR_BIT_R1)))
      split_v = s_vote_side;
    else if (raw == (IR_BIT_L1 | IR_BIT_R2 | IR_BIT_R1))
      split_v = IR_BIT_L1;
    else if (raw == (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_R1))
      split_v = IR_BIT_R1;
    else if (raw == (IR_BIT_L1 | IR_BIT_R1) && (ir == IR_BIT_L1 || ir == IR_BIT_R1))
      split_v = (uint8_t)(raw ^ ir);
    uint8_t edge = split_v ? split_v : (uint8_t)(raw & (IR_BIT_L1 | IR_BIT_R1));
    uint8_t single = edge == IR_BIT_L1 || edge == IR_BIT_R1;
    uint8_t near_inner = edge == IR_BIT_L1 ? IR_BIT_L2 : IR_BIT_R2;
    uint8_t far_inner = edge == IR_BIT_L1 ? IR_BIT_R2 : IR_BIT_L2;
    uint8_t opp_edge = edge == IR_BIT_L1 ? IR_BIT_R1 : IR_BIT_L1;
    uint8_t band = is_side_band(raw);
    uint8_t wide = band && (raw & far_inner);
    uint8_t apex_meet = single && (raw & near_inner) && (raw & (far_inner | opp_edge));
    uint8_t vote = single && !wide && (raw & (IR_BIT_M | far_inner | opp_edge));
    if (s_bend_apex && (uint32_t)(now_ms - s_bend_apex_ms) > (uint32_t)TRACK_ACUTE_APEX_MS)
      s_bend_apex = 0;
    if (s_bend_apex && s_bend_dir)
    {
      /* 分离锐角已确认汇合顶点(1E/1A 或镜像 0F/0B)后，穿越尖端尾沿期间不让对侧覆写方向，也不向反侧偏打。 */
      uint8_t apex_edge = s_bend_dir == TURN_LOCK_LEFT ? IR_BIT_L1 : IR_BIT_R1;
      if (apex_meet && edge == apex_edge) s_bend_apex_ms = now_ms;
      s_bend_ms = now_ms;
      if ((s_bend_dir == TURN_LOCK_LEFT && err > 0) ||
          (s_bend_dir == TURN_LOCK_RIGHT && err < 0))
        err = 0;
    }
    else
    {
      if ((edge && edge != s_vote_side) || (edge && !single) || raw == edge ||
          raw == (IR_BIT_L2 | IR_BIT_R2))
        s_votes = s_vote_split = s_bend_dir = 0;
      if (single) s_vote_side = edge;
      if (!edge && raw != (IR_BIT_M | (s_vote_side == IR_BIT_L1 ? IR_BIT_L2 : IR_BIT_R2)))
        s_votes = s_vote_split = 0;
      if (now_ms - s_bend_ms > TRACK_BEND_MEMORY_MS) s_bend_dir = 0;

      /* 四黑到达时先读上一窗，避免挤掉恰好够用的第六票。 */
      uint8_t previous = s_votes;
      if (vote && !(raw & near_inner)) s_vote_split = 1u;
      s_votes = (uint8_t)((s_votes << 1) | vote);
      if (band || (apex_meet && s_vote_split))
      {
        unsigned count = 0;
        for (unsigned bits = wide ? previous : s_votes; bits; bits >>= 1) count += bits & 1u;
        /* 窗口内已无方向票时，四黑不能给旧方向续时。 */
        if (count >= TRACK_BAND_VOTES || (wide && previous && s_bend_dir))
        {
          if (band && !wide) err = err < 0 ? -150 : 150;
          if (!s_cross_ok || now_ms - s_cross_ms > TRACK_AFTER_CROSS_MS)
          {
            s_bend_dir = edge == IR_BIT_L1 ? TURN_LOCK_LEFT : TURN_LOCK_RIGHT;
            s_bend_ms = now_ms;
            if (apex_meet && s_vote_split)
            {
              s_bend_apex = 1u;
              s_bend_apex_ms = now_ms;
            }
          }
        }
      }
    }
    if (s_recent_side && now_ms - s_recent_ms <= 40u &&
        raw == side && side != s_recent_side)
    {
      err = s_recent_side == IR_BIT_L1 ? -150 : 150;
      s_recent_side = 0;
    }
    else if (err >= 150 || err <= -150)
    {
      s_recent_side = side;
      s_recent_ms = now_ms;
    }
    else if (err >= 100 || err <= -100) s_recent_side = 0;
  }
  else if (s_bend_apex && s_bend_dir && s_cross_cnt && !cross && !s_lock &&
           (uint32_t)(now_ms - s_bend_apex_ms) <= (uint32_t)TRACK_ACUTE_APEX_MS)
    s_bend_ms = now_ms;
  else s_votes = s_vote_split = s_recent_side = s_bend_dir = s_bend_apex = 0;
  if (!s_lock)
    err = curve_error(raw, err);

  /* 用原始探头确认回线。中间有黑、两端都白，不把单侧杂点当作居中。 */
  centered = !cross && !s_cross_cnt && (raw & IR_BIT_M) && !(raw & (IR_BIT_L1 | IR_BIT_R1));
  if (centered) s_cross_entry_dir = TURN_LOCK_NONE;

  /* 新偏向、路口或超时均作废。居中帧不延长记忆窗口；p 模式高档纯中线 04 稳跑满 20ms(连同解锁共 50ms)即结束回锁记忆。 */
  if (centered == 0u || (uint32_t)(now_ms - s_unlock_ms) > (uint32_t)s_params.memory_ms ||
      (s_calibrated && s_params.outer >= 600 && s_params.search <= -500 &&
       ir == IR_BIT_M && (uint32_t)(now_ms - s_unlock_ms) >= 20u))
  {
    s_unlock_dir = TURN_LOCK_NONE;
  }

  /* 记录急弯方向候选（供随后丢线找线用）；真回到居中就清掉候选 */
  if ((err >= TRACK_SHARP_ERR) || (err <= (int16_t)(-TRACK_SHARP_ERR)))
  {
    uint8_t new_dir = (err < 0) ? TURN_LOCK_LEFT : TURN_LOCK_RIGHT;

    if (s_cand_dir != new_dir)
    {
      emit_evt(TRACK_EVT_CAND_SET, new_dir, 0u);
    }
    s_cand_dir = new_dir;
    s_cand_ms = now_ms;
  }
  else if (centered != 0u)
  {
    if (ir == IR_BIT_M && s_outer_cnt < 6u) s_outer_dir = s_outer_cnt = 0u;
    if (s_cand_dir != 0u)
    {
      emit_evt(TRACK_EVT_CAND_CLR, s_cand_dir, 0u);
    }
    s_cand_dir = 0u;
  }
  if (!s_lock && !cross && (ir == (IR_BIT_L1 | IR_BIT_L2) || ir == (IR_BIT_R2 | IR_BIT_R1)))
  {
    uint8_t pdir = (ir == (IR_BIT_L1 | IR_BIT_L2)) ? TURN_LOCK_LEFT : TURN_LOCK_RIGHT;
    if (s_outer_dir == pdir && (uint32_t)(now_ms - s_outer_ms) <= 20u)
    {
      if (s_outer_cnt < 6u) ++s_outer_cnt;
    }
    else
      s_outer_cnt = 1u;
  }
  else if (s_outer_dir && ((s_outer_dir == TURN_LOCK_LEFT && err > 0) ||
                           (s_outer_dir == TURN_LOCK_RIGHT && err < 0)))
    s_outer_cnt = 0u;
  if (!s_lock && !cross && (err >= 150 || err <= -150 || (err != 0 && is_side_band(ir))))
  {
    s_outer_dir = (err < 0) ? TURN_LOCK_LEFT : TURN_LOCK_RIGHT;
    s_outer_ms = now_ms;
  }
  if (!s_lock && s_calibrated && !cross && !s_cross_cnt && raw == ir &&
      !(s_cross_ok && !s_exit_confirmed && (uint32_t)(now_ms - s_cross_ms) <= (uint32_t)TRACK_AFTER_CROSS_MS))
  {
    if (ir == (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M))
    {
      s_band_dir = TURN_LOCK_LEFT;
      s_band_ms = now_ms;
    }
    else if (ir == (IR_BIT_M | IR_BIT_R2 | IR_BIT_R1))
    {
      s_band_dir = TURN_LOCK_RIGHT;
      s_band_ms = now_ms;
    }
  }

  if (s_last_turn_dir && (uint32_t)(now_ms - s_last_turn_ms) > 300u)
    s_last_turn_dir = TURN_LOCK_NONE;

  if (s_lock && centered)
  {
    s_lock_opp_cnt = 0;
    /* p 模式内三路同时黑可能正在扫横线。照常前进，等窄线连续回中再解锁。 */
    if (s_calibrated && raw == (IR_BIT_L2 | IR_BIT_M | IR_BIT_R2))
      s_center_cnt = 0;
    else
    {
      s_lock_lead |= 2u;
      if (s_center_cnt < TRACK_CENTER_FRAMES) ++s_center_cnt;
    }
    if (s_center_cnt >= TRACK_CENTER_FRAMES &&
        (uint32_t)(now_ms - s_acute_start) >= (uint32_t)TRACK_TURN_LOCK_MIN_MS)
      release_turn(now_ms);
  }
  else if (s_lock)
  {
    uint8_t lead = (s_lock == TURN_LOCK_LEFT) ? IR_BIT_L1 : IR_BIT_R1;
    uint8_t opp_band = (s_lock == TURN_LOCK_LEFT)
                         ? (IR_BIT_M | IR_BIT_R2 | IR_BIT_R1)
                         : (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M);
    uint8_t opp_mask = (s_lock == TURN_LOCK_LEFT)
                         ? (IR_BIT_R2 | IR_BIT_R1)
                         : (IR_BIT_L1 | IR_BIT_L2);
    uint8_t opp_only = (raw != 0u) && ((raw & (uint8_t)(~opp_mask)) == 0u);
    uint8_t opp_overshoot = ((s_lock_lead & 2u) != 0u) && opp_only;
    uint8_t opp_hit = (((s_lock_lead & 1u) != 0u) && (raw & lead) == 0u && (raw & opp_band) == opp_band) ||
                      opp_overshoot;
    uint8_t opp_need = opp_overshoot ? 2u : TRACK_CENTER_FRAMES;
    uint8_t in_guard = s_cross_ok && !s_exit_confirmed &&
                       (uint32_t)(now_ms - s_cross_ms) <= (uint32_t)TRACK_AFTER_CROSS_MS;
    s_center_cnt = 0;
    if ((raw & lead) != 0u) s_lock_lead |= 1u;
    /* 锁向转向已扫过同侧外路(bit0)进入对侧三/四黑连续 3 帧立即解锁清记忆；
     * 已过中心(bit1/evt11)仍过冲到纯对侧(08/18/10 或 02/03/01)时，首帧停甩(err=0)、第 2 帧即解锁回拉
     * 并保留原弯向记忆 s_last_turn_dir，避免左/右回拉回 04 后首段虚线直冲偏出(B1/B2/B3 场景)。 */
    if (s_calibrated && !cross && !in_guard && opp_hit)
    {
      if (s_lock_opp_cnt < opp_need) ++s_lock_opp_cnt;
      if (s_lock_opp_cnt >= opp_need &&
          (((s_lock_lead & 4u) != 0u) ||
           (uint32_t)(now_ms - s_acute_start) >= (uint32_t)TRACK_TURN_LOCK_MIN_MS))
      {
        uint8_t keep_turn = opp_overshoot ? s_lock : TURN_LOCK_NONE;
        release_turn(now_ms);
        s_unlock_dir = TURN_LOCK_NONE;
        s_last_turn_dir = keep_turn;
        err = line_error(ir, now_ms);
      }
    }
    else
      s_lock_opp_cnt = 0;
    if (s_lock)
      err = (s_calibrated && !cross && !in_guard && opp_overshoot)
              ? 0 : (s_lock == TURN_LOCK_LEFT ? -200 : 200);
  }

  /* 锁定超时：停止，防原地打转 */
  if ((s_lock != TURN_LOCK_NONE) &&
      ((uint32_t)(now_ms - s_lock_start) >= TRACK_TURN_MAX_MS))
  {
    emit_evt(TRACK_EVT_STOP_TURN, s_lock, (uint16_t)TRACK_TURN_MAX_MS);
    stop_tracking(now_ms, 0);
    return 0;
  }

  /* 解锁仍按真实证据判断。刚出现居中后，如果 M 还在黑线上，
   * 给内轮几个周期继续前进，避免每 10 ms 在前进与反转之间切换。 */
  if (!s_lock || !(ir & IR_BIT_M))
    s_forward_hold = 0;
  else if (centered)
    s_forward_hold = TRACK_FORWARD_HOLD_FRAMES;
  else if (s_forward_hold)
  {
    --s_forward_hold;
    err = s_lock == TURN_LOCK_LEFT ? -TRACK_CURVE_LIMIT : TRACK_CURVE_LIMIT;
  }
  s_last_error = err;
  s_lost_flag = 0;
  s_lost_lock = 0u;
  s_lost_dir = 0u;
  s_lost_pivot_cnt = 0u;
  s_st.lost = 0;
  s_st.stopped = 0;
  *cross_out = cross;
  return err;
}

/* 全白：在虚线保持和定向找线之间选择，保留超时保护。 */
static int16_t find_line(uint32_t now_ms, uint8_t previous_ir, uint8_t previous_used)
{
  s_votes = s_recent_side = 0;
  uint8_t pivot;
  uint32_t lost_limit;
  int16_t err;
  uint8_t in_cross_guard = s_cross_ok && !s_exit_confirmed &&
                           (uint32_t)(now_ms - s_cross_ms) <= (uint32_t)TRACK_AFTER_CROSS_MS;
  s_forward_hold = 0;
  /* 单外路后直接全白是直角证据，不再等满四帧。 */
  if (!s_lock && s_edge_count)
    start_turn(s_edge == IR_BIT_L1 ? TURN_LOCK_LEFT : TURN_LOCK_RIGHT, now_ms, TRACK_EVT_LOCK);
  /* 弯道横穿屏蔽窗内未回中前遇全白(含已过滤对侧横条残余)，按原入弯方向上锁原地回线。 */
  else if (!s_lock && s_calibrated && in_cross_guard && s_cross_entry_dir != TURN_LOCK_NONE)
    start_turn(s_cross_entry_dir, now_ms, TRACK_EVT_LOCK);
  /* 方向只由标定模式的投票写入，首次全白后即清除。只接受内区读数；
   * 若紧接同侧分离单外路(如 07->05->00)且不在横线屏蔽窗，按普通直角锁向。 */
  else if (!s_lock && s_calibrated && !in_cross_guard && s_bend_dir &&
           now_ms - s_bend_ms <= TRACK_BEND_MEMORY_MS)
  {
    uint8_t bend_edge = s_bend_dir == TURN_LOCK_LEFT ? IR_BIT_L1 : IR_BIT_R1;
    int toward = s_bend_dir == TURN_LOCK_RIGHT ? s_last_error : -s_last_error;
    if (previous_used == bend_edge)
      start_turn(s_bend_dir, now_ms, TRACK_EVT_LOCK);
    else if (s_bend_apex ||
             (!(previous_ir & (IR_BIT_L1 | IR_BIT_R1)) &&
              (!(previous_ir & IR_BIT_M) || toward <= 0)))
      start_turn(s_bend_dir, now_ms, TRACK_EVT_WIDE_CORNER);
    else if (!(previous_ir & (IR_BIT_L1 | IR_BIT_R1)))
      start_turn(s_bend_dir, now_ms, TRACK_EVT_LOCK);
  }
  /* 直角外三黑(1C/07)直接全白，或高档模式下经 <=40ms 短内收尾沿(如 1C->0C->04->00)后全白，立即锁向。 */
  else if (!s_lock && s_calibrated && !in_cross_guard && previous_ir == previous_used &&
           (previous_ir == (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M) ||
            previous_ir == (IR_BIT_M | IR_BIT_R2 | IR_BIT_R1)))
  {
    start_turn(previous_ir == (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M) ? TURN_LOCK_LEFT : TURN_LOCK_RIGHT,
               now_ms, TRACK_EVT_LOCK);
  }
  else if (!s_lock && s_calibrated && !in_cross_guard &&
           s_params.outer >= 600 && s_params.search <= -500 &&
           s_band_dir && (uint32_t)(now_ms - s_band_ms) <= 80u)
  {
    start_turn(s_band_dir, now_ms, TRACK_EVT_LOCK);
  }
  else if (!s_lock && !s_lost_flag && s_calibrated && !in_cross_guard &&
           s_params.outer >= 600 && s_params.search <= -500 &&
           previous_ir != IR_BIT_M &&
           s_outer_dir && s_outer_cnt >= 6u &&
           (uint32_t)(now_ms - s_outer_ms) <= 80u &&
           !(s_last_turn_dir && (uint32_t)(now_ms - s_last_turn_ms) <= 300u))
  {
    start_turn(s_outer_dir, now_ms, TRACK_EVT_LOCK);
  }
  s_band_dir = s_band_m = 0;
  s_edge_count = 0;
  /* 丢线：居中→虚线直行；偏侧/候选→上锁原地找线；超时停车 */
  if (s_lost_flag == 0u)
  {
    s_lost_flag = 1u;
    s_lost_since = now_ms;
    s_lost_pivot_since = now_ms;
  }
  s_cross_cnt = 0;

  if ((s_lock == TURN_LOCK_NONE) && (s_lost_lock == 0u))
  {
    uint8_t dir = 0u;
    uint8_t event = TRACK_EVT_LOST_LOCK;
    uint32_t since_unlock = (uint32_t)(now_ms - s_unlock_ms);

    if ((s_last_error > (int16_t)TRACK_DASH_ERR_MAX) ||
        (s_last_error < (int16_t)(-TRACK_DASH_ERR_MAX)))
    {
      dir = (s_last_error > 0) ? TURN_LOCK_RIGHT : TURN_LOCK_LEFT;
    }
    else if ((s_cand_dir != 0u) &&
             ((uint32_t)(now_ms - s_cand_ms) <= (uint32_t)TRACK_SHARP_CAND_MS))
    {
      dir = s_cand_dir;
    }
    else if (s_unlock_dir != TURN_LOCK_NONE && since_unlock <= (uint32_t)s_params.memory_ms)
    {
      if (s_calibrated)
      {
        start_turn(s_unlock_dir, now_ms, TRACK_EVT_UNLOCK_LOST);
        s_st.evt_val = ms16(since_unlock);
      }
      else
      {
        dir = s_unlock_dir;
        event = TRACK_EVT_UNLOCK_LOST;
      }
    }
    else if (s_calibrated && !in_cross_guard && s_params.outer >= 600 && s_params.search <= -500 &&
             s_last_turn_dir != TURN_LOCK_NONE &&
             (uint32_t)(now_ms - s_last_turn_ms) <= 300u &&
             ((s_last_turn_dir == TURN_LOCK_RIGHT && s_last_error >= 0) ||
              (s_last_turn_dir == TURN_LOCK_LEFT && s_last_error <= 0)))
    {
      /* 11cm 前探头出直角后 300ms 内若以居中(含短暂对侧回拉回 04)或同侧微偏遇虚线白隙，沿原弯向 700/50 温和弧探接回首段虚线。 */
      dir = s_last_turn_dir;
    }
    s_last_turn_dir = TURN_LOCK_NONE;

    if (dir != 0u)
    {
      /* 丢线找线：只临时按该方向转，不上方向锁（不出锁向事件），
       * 避免「上锁→解锁→直走→再丢线→再上锁」的循环。 */
      s_lost_lock = 1u;
      s_lost_dir = dir;
      s_lost_pivot_since = now_ms;
      s_lost_pivot_cnt = 0;
      emit_evt(event, dir, event == TRACK_EVT_UNLOCK_LOST ? ms16(since_unlock) : 0u);
    }
  }
  if (s_calibrated && !s_lock && !in_cross_guard &&
      ((s_lost_lock &&
        (((s_last_error >= 150 || s_last_error <= -150) &&
          (uint32_t)(now_ms - s_lost_since) >= (uint32_t)TRACK_LOOP_MS) ||
         (s_outer_dir == s_lost_dir &&
          (uint32_t)(s_lost_since - s_outer_ms) <= 80u &&
          (uint32_t)(now_ms - s_lost_since) >= 420u))) ||
       (!s_lost_lock && s_params.outer >= 600 && s_params.search <= -500 &&
        s_outer_dir && s_outer_cnt >= 6u &&
        (uint32_t)(s_lost_since - s_outer_ms) <= 80u &&
        (uint32_t)(now_ms - s_lost_since) >= 420u)))
  {
    /* 外双黑(03/18)直接全白第 2 帧即升锁；经内路或短 04 尾沿入全白先跨过 420ms 虚线白隙，仍全白再在停机前升锁补转。 */
    start_turn(s_lost_lock ? s_lost_dir : s_outer_dir, now_ms, TRACK_EVT_LOCK);
    s_lost_lock = 0u;
  }
  s_unlock_dir = TURN_LOCK_NONE;
  s_bend_dir = s_bend_apex = s_vote_split = s_exit_frames = 0;

  s_center_cnt = 0;
  if ((s_lock != TURN_LOCK_NONE) || (s_lost_lock != 0u))
  {
    pivot = 1u;
    /* 仅第一次全白使用专属预算。重见有效黑线后若再次丢线，使用普通 lost。
     * 锁向总时限在 drive 中检查，不受短暂跳黑或连续重入影响。 */
    lost_limit = (s_acute_limit && s_lost_since == s_acute_start)
                   ? (uint32_t)s_params.acute_ms : (uint32_t)s_params.lost_ms;
  }
  else
  {
    pivot = 0u;
    lost_limit = (s_calibrated && s_seen_line && s_params.outer >= 600 && s_params.search <= -500)
                   ? (uint32_t)TRACK_BLANK_LOST_MS : (uint32_t)TRACK_DASH_LOST_MS;
  }

  if ((uint32_t)(now_ms - s_lost_since) >= lost_limit)
  {
    emit_evt(TRACK_EVT_STOP_LOST, (s_lock != TURN_LOCK_NONE) ? s_lock : s_lost_dir, ms16(lost_limit));
    stop_tracking(now_ms, s_last_error);
    return 0;
  }
  /* 直道十字后短距即遇长白尽头(大于虚线间隙)：倒回十字中心并左右对称扫找真正续行支路。 */
  if (s_calibrated && !s_lock && !s_lost_lock && s_cross_ok && !s_cross_entry_dir &&
      (uint32_t)(s_lost_since - s_cross_ms) <= (uint32_t)TRACK_DEADEND_CROSS_MS &&
      (uint32_t)(now_ms - s_lost_since) >= (uint32_t)TRACK_DEADEND_WHITE_MS)
  {
    int16_t hint = s_cross_last_bias ? s_cross_last_bias : s_last_error;
    s_deadend = 1u;
    s_deadend_dir = (hint < 0) ? TURN_LOCK_LEFT : TURN_LOCK_RIGHT;
    s_deadend_ms = now_ms;
    s_cross_ok = 0u;
    s_lost_flag = 0u;
    s_center_cnt = 0u;
    emit_evt(TRACK_EVT_LOCK, s_deadend_dir, 0u);
    return 0;
  }

  if (s_lock != TURN_LOCK_NONE)
  {
    /* 锁定中丢线：按锁向继续转；把丢失时间从锁向超时里扣掉（丢失期间本来就
     * 在找线，不该算"锁了多久又没复位"，否则丢一次线就把超时提前耗掉一半） */
    s_lock_start += (uint32_t)(now_ms - s_lost_pivot_since);
    s_lost_pivot_since = now_ms;
    err = (s_lock == TURN_LOCK_LEFT) ? (int16_t)(-200) : (int16_t)200;
    s_lost_lock = 0u;
  }
  else if (pivot != 0u)
  {
    uint8_t pdir = (s_lost_lock != 0u) ? s_lost_dir
                                       : ((s_last_error > 0) ? TURN_LOCK_RIGHT : TURN_LOCK_LEFT);

    /* 找线相位：满偏原地转一小段 → 斜着往前探一段（轻差速前进，把线扫回
     * 视野而不是原地甩头）→ 再转，循环；超过 s_params.lost_ms 停车 */
    {
      uint32_t phase = (uint32_t)(now_ms - s_lost_pivot_since);
      uint32_t turn_ms = (uint32_t)TRACK_LOST_PIVOT_MS;
      uint32_t probe_ms = (uint32_t)TRACK_LOST_PROBE_MS;

      if (s_lost_pivot_cnt == 0u)
      {
        /* 转相位 */
        if (phase >= turn_ms)
        {
          s_lost_pivot_cnt = 1u;
          s_lost_pivot_since = now_ms;
          phase = 0u;
        }
      }
      if (s_lost_pivot_cnt == 1u)
      {
        /* 前探相位：轻差速斜着往前走 */
        if (phase >= probe_ms)
        {
          s_lost_pivot_cnt = 0u;
          s_lost_pivot_since = now_ms;
          phase = 0u;
        }
      }

      {
        uint32_t lost_ms = (uint32_t)(now_ms - s_lost_since);
        /* p 模式内路/出弯白隙前探：前 220ms 保持两轮 700/50 纠偏，220~420ms 改为 475/325 顺滑滑行跨隙，
         * 避免第 3 轮 700/50 过度拐偏至对侧 08/18/10(B1/B4 场景)；满 420ms 未见线再升锁或恢复寻线。 */
        uint8_t dash_glide = s_calibrated && s_lost_lock &&
                             s_last_error >= -100 && s_last_error <= 100 &&
                             lost_ms >= 220u && lost_ms < 420u;
        if (s_lost_pivot_cnt == 0u && !dash_glide)
        {
          err = (pdir == TURN_LOCK_LEFT) ? (int16_t)(-200) : (int16_t)200;
        }
        else
        {
          err = (pdir == TURN_LOCK_LEFT) ? (int16_t)(-60) : (int16_t)60;
        }
      }
    }
  }
  else
  {
    /* 超过常规虚线间隙(250 ms)进入长空白直行段时回正 err=0，避免 06/0C 轻偏持续跑弧。 */
    err = (s_calibrated && (uint32_t)(now_ms - s_lost_since) >= (uint32_t)TRACK_DEADEND_WHITE_MS)
            ? 0 : s_last_error;
  }
  s_st.lost = 1;
  s_st.stopped = 0;
  return err;
}

/* 根据探头位置选预设档。kp 保留串口旧名，只设置固定档差。
 * 锁向回线和全白前探只用轻偏档，让两轮继续前进。 */
static void steer_curve(int16_t err, uint8_t gentle, int16_t *left, int16_t *right)
{
  int16_t distance = err < 0 ? -err : err;
  int16_t fast, slow;
  uint8_t hi = s_calibrated && s_params.outer >= 600 && s_params.search <= -500;
  if (!s_lock && s_st.used_ir && s_calibrated && distance >= 100)
  {
    fast = 700;
    slow = distance >= 150 ? 0 : 250;
  }
  else if (!gentle && !s_lock && s_st.used_ir && hi && distance == 50)
  {
    /* p 模式高档 06/0C(err=±50) 用适度 525/275 克服横滑静摩擦、拉回 04，避免长压 06 斜入直角。 */
    fast = 525;
    slow = 275;
  }
  else if (!s_lock && s_st.used_ir && distance >= 150)
  {
    fast = distance >= TRACK_SHARP_ERR ? 600 : 575;
    slow = distance >= TRACK_SHARP_ERR ? 0 : 125;
  }
  else
  {
    int16_t delta = distance ? s_params.kp / 2 : 0;
    if (!s_lock && s_st.used_ir && distance >= 100) delta = s_params.kp;
    fast = clamp_speed(s_params.base + delta);
    slow = s_params.base - delta; /* base >= 300，delta <= 300 */
    if (s_lock || !s_st.used_ir) slow = clamp_speed(slow);
  }
  *left = err < 0 ? slow : fast;
  *right = err < 0 ? fast : slow;
}

/* 持续偏在同侧外沿仍要停车。连续三帧回到内路范围才清计时。 */
static uint8_t edge_timeout(uint32_t now, int16_t err)
{
  uint8_t side = err < 0 ? TURN_LOCK_LEFT : TURN_LOCK_RIGHT;
  if (err <= -150 || err >= 150)
  {
    if (side != s_far_side) s_far_since = now;
    s_far_side = side;
    s_back_frames = 0;
  }
  else if (s_far_side && ++s_back_frames >= TRACK_CENTER_FRAMES)
    s_far_side = 0;
  return s_far_side &&
         (uint32_t)(now - s_far_since) >= (s_calibrated ? (uint32_t)TRACK_CURVE_EDGE_MAX_MS : (uint32_t)TRACK_TURN_MAX_MS);
}

static void drive(uint32_t now_ms, uint8_t ir, int16_t err, uint8_t cross)
{
  int16_t lv, rv;
  uint8_t sharp;
  /* s_st.cross 仍是上一帧。s_cross_ms 每帧更新，只能用来判断路口出口。 */
  if (cross)
  {
    if (!s_st.cross) s_cross_start = now_ms;
    if (now_ms - s_cross_start >= TRACK_CROSS_MAX_MS)
    {
      emit_evt(TRACK_EVT_STOP_CROSS, TURN_LOCK_NONE, TRACK_CROSS_MAX_MS);
      stop_tracking(now_ms, err);
      return;
    }
  }
  if (s_acute_limit && now_ms - s_acute_start >= s_acute_limit)
  {
    emit_evt(TRACK_EVT_STOP_TURN, s_lock, ms16(s_acute_limit));
    stop_tracking(now_ms, err);
    return;
  }
  /* 锁向、全白找线以及 p 模式连续确认的单外路允许使用 outer/inner 急转档，但不额外上锁。 */
  sharp = (s_lock || !ir || (s_calibrated && !cross && s_edge_count >= TRACK_EDGE_CONFIRM_FRAMES)) &&
          (err >= TRACK_SHARP_ERR || err <= -TRACK_SHARP_ERR);
  if (s_lock || !ir || cross)
    s_far_side = s_back_frames = 0;
  else if (edge_timeout(now_ms, err))
  {
    emit_evt(TRACK_EVT_STOP_EDGE, s_far_side,
             (uint16_t)(s_calibrated ? TRACK_CURVE_EDGE_MAX_MS : TRACK_TURN_MAX_MS));
    stop_tracking(now_ms, err);
    return;
  }

  /* 连续急转超时保护：一直原地转向（线贴探头下打转/卡住）→ 强制停车 */
  if ((sharp != 0u) && (cross == 0u))
  {
    /* 仅当连续急转从本次锐角开始时，才沿用它的独立上限。 */
    uint32_t sharp_limit = s_acute_limit && s_sharp_since == s_acute_start
                             ? s_acute_limit : TRACK_SHARP_MAX_MS;
    if (s_sharp_on == 0u)
    {
      s_sharp_on = 1u;
      s_sharp_since = now_ms;
    }
    else if ((uint32_t)(now_ms - s_sharp_since) >= sharp_limit)
    {
      emit_evt(TRACK_EVT_STOP_SHARP, (err < 0) ? TURN_LOCK_LEFT : TURN_LOCK_RIGHT,
               ms16(sharp_limit));
      s_sharp_on = 0u;
      stop_tracking(now_ms, err);
      return;
    }
  }
  else
  {
    s_sharp_on = 0u;
  }

  /* 只统计连续的普通循迹帧。横穿候选或内三黑横线前缘时冻结，离开后从头计数。 */
  if (!s_calibrated || !ir || s_lock)
    s_cross_bias = s_bias_frames = s_cross_edge = s_bias_edge = s_bias_edge_miss = 0;
  else if (!s_cross_cnt &&
           (ir & (IR_BIT_L2 | IR_BIT_M | IR_BIT_R2)) != (IR_BIT_L2 | IR_BIT_M | IR_BIT_R2))
  {
    int16_t bias = err < 0 ? -50 : (err > 0 ? 50 : 0);
    if (s_st.cross_cnt || !bias || bias != s_cross_bias)
      s_bias_frames = s_bias_edge = s_bias_edge_miss = 0;
    s_cross_bias = bias;
    if (bias)
    {
      uint8_t side = bias < 0 ? IR_BIT_L1 : IR_BIT_R1;
      if (s_bias_frames < TRACK_CENTER_FRAMES) ++s_bias_frames;
      if (ir & side)
      {
        s_bias_edge = side;
        s_bias_edge_miss = 0;
      }
      else if (s_bias_edge && ++s_bias_edge_miss > TRACK_BIAS_EDGE_MISS_MAX)
        s_bias_edge = s_bias_edge_miss = 0;
    }
  }

  if (cross != 0u)
  {
    if (s_bias_frames >= TRACK_CENTER_FRAMES)
      steer_curve(s_cross_bias, 1u, &lv, &rv);
    else
      lv = rv = clamp_speed((int32_t)TRACK_CROSS_SPEED);
  }
  else if (sharp != 0u)
  {
    uint8_t hi = s_calibrated && s_params.outer >= 600 && s_params.search <= -500;
    /* p 模式高档连续单外路(01/10 满 4 帧)用 700/-350 跨过内轮静摩擦死区，加快拉回内路并减半前冲(防冲过虚线/灰砖)。 */
    int16_t inner = (!s_lock && ir && hi) ? -350 : (int16_t)s_params.inner;
    int16_t outer = (!s_lock && ir && s_calibrated) ? clamp_speed(700) : (int16_t)s_params.outer;
    /* p 模式内路(02/08)遇全白在前探窗内使用不反转内轮的 700/50 跨过虚线间隙，兼顾纠偏力度与防甩摆。 */
    if (s_calibrated && !s_lock && !ir && s_lost_lock &&
        s_last_error >= -100 && s_last_error <= 100)
    {
      outer = clamp_speed(700);
      inner = 50;
    }
    /* 锐角和锁向共用内轮反转参数。普通锁向前 80 ms 用 inner，之后用 search；
     * p 模式默认高占空比锐角(evt=17)首次全白立即 500/-750 原地略后撤快转，减小前探头甩幅防扫出灰砖。 */
    if ((ir == 0u) && s_lock != TURN_LOCK_NONE)
    {
      uint8_t acute_first = s_calibrated && s_acute_limit && s_lost_since == s_acute_start;
      if (acute_first && hi)
      {
        outer = clamp_speed(500);
        inner = -TRACK_SPEED_MAX;
        if (now_ms - s_acute_start >= TRACK_ACUTE_BOOST_MS)
          outer = clamp_speed(outer + s_params.boost);
      }
      else if (hi ? ((s_lock_lead & 4u) == 0u || (uint32_t)(now_ms - s_acute_start) >= 30u)
                  : ((uint32_t)(now_ms - s_lost_since) >= (uint32_t)TRACK_LOCK_LOST_DELAY_MS))
      {
        inner = (int16_t)s_params.search;
        /* 首次全白满一秒切换外轮档位。再次丢线不加力，不重启总计时。 */
        if (acute_first && now_ms - s_acute_start >= TRACK_ACUTE_BOOST_MS)
          outer = clamp_speed(outer + s_params.boost);
      }
    }
    else if ((s_lock
                ? (uint32_t)(now_ms - s_lock_start)
                : (s_calibrated && s_far_side ? (uint32_t)(now_ms - s_far_since) : 0u)) >=
             (s_calibrated ? 500u : (uint32_t)TRACK_EDGE_BOOST_MS) &&
             ((err > 0 && (ir == IR_BIT_R1 || ir == (IR_BIT_R1 | IR_BIT_R2))) ||
              (err < 0 && (ir == IR_BIT_L1 || ir == (IR_BIT_L1 | IR_BIT_L2)))))
    {
      /* 只接受转向侧最外一路或外侧两路。见中线、对侧黑或全白即退出。
       * p 模式小半径圆环(无论是否上锁)持续压外沿满 500 ms 时加力收紧转弯半径，避免被旧 560 反向降速。 */
      if (s_calibrated)
      {
        outer = clamp_speed(outer + 50);
        inner = -350;
      }
      else
        outer = clamp_speed(TRACK_EDGE_OUTER);
    }
    else if (hi && s_lock != TURN_LOCK_NONE && ir != 0u)
    {
      /* p 模式高档锁向见线回正阶段用 600/-650 微后撤紧转对正，防低电内轮拖慢向前滑出末端 8cm 短尾。 */
      outer = clamp_speed(600);
      inner = -650;
    }
    if (err < 0)
    {
      /* 线在左 → 左转：左侧内轮反转，右侧外轮前进 */
      lv = inner;
      rv = outer;
    }
    else
    {
      /* 线在右 → 右转：右侧内轮反转，左侧外轮前进 */
      lv = outer;
      rv = inner;
    }
  }
  else
    steer_curve(err, 0u, &lv, &rv);

  /* 起步只允许首段中探头单黑，偏出或到时立即退出，本趟不重复触发。 */
  if (s_launch)
  {
    if (now_ms - s_launch_start >= 300u || s_st.ir != IR_BIT_M ||
        ir != IR_BIT_M || cross || s_lock || err != 0)
      s_launch = 0u;
    else
      lv = rv = 600;
  }
  /* p 模式连续纯中路直行满 200 ms 后切入直道加速预设档，任一偏离立即回常规档。 */
  if (s_calibrated && !s_launch && !cross && !s_lock && err == 0 &&
      s_st.ir == IR_BIT_M && ir == IR_BIT_M &&
      !(s_cross_ok && !s_exit_confirmed &&
        (uint32_t)(now_ms - s_cross_ms) <= (uint32_t)TRACK_AFTER_CROSS_MS))
  {
    if (s_straight_cnt < TRACK_STRAIGHT_CONFIRM_FRAMES) ++s_straight_cnt;
    if (s_straight_cnt >= TRACK_STRAIGHT_CONFIRM_FRAMES &&
        s_params.base < TRACK_STRAIGHT_SPEED)
      lv = rv = clamp_speed((int32_t)TRACK_STRAIGHT_SPEED);
  }
  else
    s_straight_cnt = 0u;
  s_st.cross = cross;
  s_st.error = err;
  s_st.left = lv;
  s_st.right = rv;
  debug_refresh(now_ms);
  Motor_Set(lv, rv);
}

/* 尽头十字对称恢复：1=倒回十字中心；2=扫第一侧找窄线；3=翻向另一侧跨过断头找窄线。 */
static void step_deadend(uint32_t now_ms, uint8_t raw)
{
  uint32_t elapsed = (uint32_t)(now_ms - s_deadend_ms);
  int16_t lv = 0, rv = 0, err = 0;

  s_st.ir = raw;
  s_st.used_ir = raw;
  s_st.cross = 0u;
  s_st.lost = (raw == 0u) ? 1u : 0u;
  s_st.stopped = 0u;

  if (s_deadend == 1u)
  {
    if (elapsed >= (uint32_t)TRACK_DEADEND_REV_MS)
    {
      s_deadend = 2u;
      s_deadend_ms = now_ms;
      s_center_cnt = 0u;
      elapsed = 0u;
    }
    else
    {
      lv = rv = TRACK_DEADEND_REV_SPEED;
    }
  }
  if (s_deadend >= 2u)
  {
    uint32_t skip_ms = (s_deadend == 2u) ? (uint32_t)TRACK_DEADEND_SKIP1_MS
                                         : (uint32_t)TRACK_DEADEND_SKIP2_MS;
    uint32_t max_ms = (s_deadend == 2u) ? (uint32_t)TRACK_DEADEND_SWEEP1_MS
                                        : (uint32_t)TRACK_DEADEND_SWEEP2_MS;
    uint8_t centered = (raw & IR_BIT_M) && !(raw & (IR_BIT_L1 | IR_BIT_R1)) &&
                       raw != (IR_BIT_L2 | IR_BIT_M | IR_BIT_R2);
    uint8_t lead = (s_deadend_dir == TURN_LOCK_LEFT) ? IR_BIT_L1 : IR_BIT_R1;
    uint8_t opp = (s_deadend_dir == TURN_LOCK_LEFT) ? IR_BIT_R1 : IR_BIT_L1;

    if (elapsed >= max_ms)
    {
      if (s_deadend == 2u)
      {
        s_deadend = 3u;
        s_deadend_dir = (s_deadend_dir == TURN_LOCK_LEFT) ? TURN_LOCK_RIGHT : TURN_LOCK_LEFT;
        s_deadend_ms = now_ms;
        s_center_cnt = 0u;
        elapsed = 0u;
        skip_ms = (uint32_t)TRACK_DEADEND_SKIP2_MS;
        lead = (s_deadend_dir == TURN_LOCK_LEFT) ? IR_BIT_L1 : IR_BIT_R1;
        opp = (s_deadend_dir == TURN_LOCK_LEFT) ? IR_BIT_R1 : IR_BIT_L1;
        emit_evt(TRACK_EVT_LOCK, s_deadend_dir, 0u);
      }
      else
      {
        emit_evt(TRACK_EVT_STOP_LOST, s_deadend_dir, ms16(max_ms));
        stop_tracking(now_ms, (s_deadend_dir == TURN_LOCK_LEFT) ? -200 : 200);
        return;
      }
    }

    if (elapsed >= skip_ms && centered)
    {
      err = line_error(raw, now_ms);
      steer_curve(err, 0u, &lv, &rv);
      if (++s_center_cnt >= TRACK_CENTER_FRAMES)
      {
        emit_evt(TRACK_EVT_UNLOCK, s_deadend_dir, ms16(elapsed));
        s_deadend = 0u;
        s_center_cnt = 0u;
        s_last_error = err;
      }
    }
    else
    {
      int16_t outer = (int16_t)s_params.outer;
      int16_t inner = (elapsed >= skip_ms && (raw & lead) && !(raw & opp))
                        ? (int16_t)s_params.inner : (int16_t)s_params.search;
      s_center_cnt = 0u;
      err = (s_deadend_dir == TURN_LOCK_LEFT) ? (int16_t)(-200) : (int16_t)200;
      lv = (s_deadend_dir == TURN_LOCK_LEFT) ? inner : outer;
      rv = (s_deadend_dir == TURN_LOCK_LEFT) ? outer : inner;
    }
  }
  s_st.error = err;
  s_st.left = lv;
  s_st.right = rv;
  debug_refresh(now_ms);
  Motor_Set(lv, rv);
}

/* 弯道以较大倾角斜穿横线时，L1 与 R1 可能错开 20~100 ms 而不同帧重叠。
 * 仅在持续纯单侧弯道后、M 保持见黑且短窗内出现对侧带 M 外路时，按弯道横穿处理。 */
static void check_oblique_cross(uint8_t raw, uint32_t now)
{
  uint8_t in_guard = s_cross_ok && !s_exit_confirmed &&
                     (uint32_t)(now - s_cross_ms) <= (uint32_t)TRACK_AFTER_CROSS_MS;
  uint8_t pure_left = (raw & IR_BIT_L1) && !(raw & (IR_BIT_R2 | IR_BIT_R1));
  uint8_t pure_right = (raw & IR_BIT_R1) && !(raw & (IR_BIT_L2 | IR_BIT_L1));
  uint8_t both_ends = (raw & (IR_BIT_L1 | IR_BIT_R1)) == (IR_BIT_L1 | IR_BIT_R1);
  if (!s_calibrated || s_lock || !raw || in_guard)
  {
    s_curve_side = s_curve_frames = 0;
    return;
  }
  if (both_ends)
  {
    if (!(raw & IR_BIT_M)) s_curve_side = s_curve_frames = 0;
    return;
  }
  if (s_curve_side && s_curve_frames >= TRACK_OBLIQUE_CURVE_FRAMES &&
      (raw & IR_BIT_M) &&
      (uint32_t)(now - s_curve_ms) <= (uint32_t)TRACK_OBLIQUE_CROSS_MS)
  {
    uint8_t opp_hit = (s_curve_side == TURN_LOCK_LEFT)
                        ? ((raw & IR_BIT_R1) && !(raw & IR_BIT_L1))
                        : ((raw & IR_BIT_L1) && !(raw & IR_BIT_R1));
    if (opp_hit)
    {
      s_cross_ok = 1u;
      s_cross_ms = now;
      s_exit_confirmed = 0u;
      s_cross_entry_dir = s_curve_side;
      s_center_cnt = s_edge_count = s_cand_dir = 0;
      s_curve_side = s_curve_frames = 0;
      emit_evt(TRACK_EVT_CROSS_START, 0u, 0u);
      return;
    }
  }
  if (pure_left || pure_right)
  {
    uint8_t side = pure_left ? TURN_LOCK_LEFT : TURN_LOCK_RIGHT;
    if (side != s_curve_side) s_curve_frames = 0;
    s_curve_side = side;
    if (s_curve_frames < TRACK_OBLIQUE_CURVE_FRAMES) ++s_curve_frames;
    s_curve_ms = now;
  }
  else if (!(raw & IR_BIT_M) ||
           raw == (IR_BIT_L2 | IR_BIT_M | IR_BIT_R2) ||
           (uint32_t)(now - s_curve_ms) > (uint32_t)TRACK_OBLIQUE_CROSS_MS)
  {
    s_curve_side = s_curve_frames = 0;
  }
}

/* 每次调用处理一帧，循环和定时由 TEST/Src/test_tracking.c 负责。
 * ir 为 0 表示五路全白。s_lock 为 0 表示没有锁住转向。
 * s_st.ir 在本次赋值前仍是上一帧，故先做依赖历史值的判断，再写入本帧。 */
void Tracking_Step(uint32_t now_ms)
{
  uint8_t previous_ir = s_st.ir;
  uint8_t previous_used = s_st.used_ir;
  uint8_t raw = IR_ReadAll();
  uint8_t ir = raw;
  uint8_t gap = now_ms - s_previous_ms > 2u * TRACK_LOOP_MS;
  int16_t err;
  uint8_t cross = 0u;

  s_st.evt = TRACK_EVT_NONE;
  s_st.evt_dir = 0u;
  s_st.evt_val = 0u;
  /* 两次采样相隔太久时，旧的连续帧计数失效。无符号时间相减可跨越计数器回绕。 */
  if (gap)
  {
    s_cross_bias = s_cross_last_bias = s_bias_frames = s_cross_edge = s_bias_edge = s_bias_edge_miss = 0;
    s_deadend = s_deadend_dir = s_seen_line = 0;
    s_exit_frames = s_bend_dir = s_bend_apex = s_cross_entry_dir = 0;
    s_curve_side = s_curve_frames = 0;
    s_votes = s_vote_split = s_recent_side = s_outer_dir = s_outer_cnt = s_band_dir = s_band_m = s_last_turn_dir = s_lock_lead = s_lock_opp_cnt = 0;
    s_edge_count = s_cross_cnt = s_center_cnt = s_forward_hold = s_straight_cnt = 0;
  }
  /* 出口内的票仅用于普通转向。离开屏蔽窗时重新采集。 */
  if (s_cross_ok && s_previous_ms - s_cross_ms <= TRACK_AFTER_CROSS_MS &&
      now_ms - s_cross_ms > TRACK_AFTER_CROSS_MS)
    s_votes = s_bend_dir = s_cross_entry_dir = 0;
  s_previous_ms = now_ms;
  if (!s_st.stopped && s_deadend)
  {
    step_deadend(now_ms, raw);
    return;
  }
  if (!s_st.stopped && !s_lock)
  {
    check_oblique_cross(raw, now_ms);
    ir = select_line(raw, s_st.used_ir);
  }
  /* 弯道横穿屏蔽窗内未回中前，忽略对侧横条外伸段(单外/外双/外三黑)，沿原入弯方向找线。 */
  if (s_calibrated && !s_st.stopped && !s_lock && s_cross_entry_dir && s_cross_ok &&
      !s_exit_confirmed && (uint32_t)(now_ms - s_cross_ms) <= (uint32_t)TRACK_AFTER_CROSS_MS)
  {
    if ((s_cross_entry_dir == TURN_LOCK_LEFT &&
         (raw == IR_BIT_R1 || raw == (IR_BIT_R1 | IR_BIT_R2) ||
          raw == (IR_BIT_M | IR_BIT_R2 | IR_BIT_R1))) ||
        (s_cross_entry_dir == TURN_LOCK_RIGHT &&
         (raw == IR_BIT_L1 || raw == (IR_BIT_L1 | IR_BIT_L2) ||
          raw == (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M))))
      ir = 0;
  }
  /* 正在向一侧找线时，另一端偶发的单黑不能重启丢线计时。
   * 连续第二帧才采用它。双黑、居中和正常 S 弯不经此判断。 */
  if (s_calibrated && s_lost_flag && !s_st.stopped && (gap || raw != s_st.ir))
  {
    uint8_t dir = s_lock ? s_lock : s_lost_dir;
    if ((dir == TURN_LOCK_LEFT && raw == IR_BIT_R1) ||
        (dir == TURN_LOCK_RIGHT && raw == IR_BIT_L1))
      ir = 0;
  }
  s_st.ir = raw;
  s_st.used_ir = ir;

  /* 已停车：保持停车状态，等重新发 s<N>（Tracking_Init）再恢复，不重复事件 */
  if (s_st.stopped != 0u)
  {
    s_sharp_on = 0u;
    Motor_Stop();
    debug_refresh(now_ms);
    return;
  }

  if (ir == IR_BIT_M)
  {
    if (s_band_m < 4u) ++s_band_m;
    if (s_band_m >= 4u) s_band_dir = 0;
  }
  else
    s_band_m = 0;
  if (ir)
    err = follow_line(now_ms, raw, ir, &cross);
  else
  {
    err = find_line(now_ms, previous_ir, previous_used);
    if (s_deadend)
    {
      step_deadend(now_ms, raw);
      return;
    }
  }

  if (!s_lock) s_acute_limit = 0;
  if (!s_st.stopped) drive(now_ms, ir, err, cross);
}
