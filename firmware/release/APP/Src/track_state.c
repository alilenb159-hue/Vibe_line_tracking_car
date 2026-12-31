#include "track_state.h"
#include "track_config.h"
#include "track_sensor.h"
#include "track_motor.h"
#include "bsp_ir.h"
#include "bsp_motor.h"

/*
 * 【路况决策的阅读顺序】可以先搜索函数名，从中间两个入口开始。
 *
 *   见到有效线 → TrackState_FollowLine 计算偏差，同时保存最近的线形和方向。
 *   缺少有效线 → TrackState_FindLine 根据失线前的证据决定直行、弧探或锁向。
 *   再次见线 → FollowLine 先处理刚结束的白隙，再按当前线形决定能否解锁。
 *
 * “锁向”表示优先沿已选方向找回主线，避免旋转时探头扫过另一侧就反向。
 * “弧探”表示暂有方向，保留前进分量寻找下一段线。两者都可能返回 ±200，
 * 电机层还会查看 lock_dir 和 search_active，才能决定内轮是否需要反转。
 * 绝大多数分支只交还目标偏差。尽头十字的倒车扫线由 StepDeadend 单独输出。
 */
/* 锐角总时限：给首次全白留足至少 TRACK_ACUTE_RECOVERY_MS 回中裕量，不低于 2000ms */
static uint32_t calc_acute_total_ms(uint32_t white_ms)
{
  /* 初次按 2200 + 200 = 2400 ms 预留。首次只丢线 600 ms 就见线时，
   * 总预算按 max(600 + 200, 2000) 改成 2000 ms，仍从最初锁向时刻起算。 */
  uint32_t total = white_ms + TRACK_ACUTE_RECOVERY_MS;
  return (total > 2000u) ? total : 2000u;
}

/*
 * 进入急弯/直角方向锁定：
 *   - is_acute       : 1 = 由锐角短窗投票触发，启用专属 2200ms 找线与略后撤快转
 *   - from_unlock    : 1 = 由居中解锁后 60ms 内再次全白触发（回锁前 30ms 留缓冲）
 */
static void enter_turn_lock(TrackContext_t *ctx, uint8_t dir, uint32_t now_ms,
                            uint8_t is_acute, uint8_t from_unlock)
{
  /* 每次入锁都记录实际开始时间 acute.start_ms，普通直角也会用到它。
   * turn.lock_start_ms 另计锁向超时，连续全白期间会顺延。两者用途不同，
   * 如果用顺延的时钟检查最短锁时，长时间全白后见线就可能错过解锁。 */
  ctx->acute.total_limit_ms = is_acute ? calc_acute_total_ms(TRACK_ACUTE_LOST_MS) : 0u;
  ctx->acute.start_ms       = now_ms;

  ctx->turn.lock_dir      = dir;
  ctx->turn.lock_start_ms = now_ms;
  ctx->turn.forward_hold  = 0u;
  ctx->turn.center_cnt    = 0u;
  ctx->turn.edge_cnt        = 0u;
  ctx->turn.outer_dir       = TRACK_DIR_NONE;
  ctx->turn.outer_cnt       = 0u;
  ctx->turn.band_dir        = TRACK_DIR_NONE;
  ctx->turn.band_cnt        = 0u;
  ctx->turn.band_center_cnt = 0u;
  ctx->turn.band_mild_dir   = TRACK_DIR_NONE;
  ctx->turn.band_mild_cnt   = 0u;
  ctx->turn.dash_active     = 0u;
  ctx->turn.last_turn_dir   = TRACK_DIR_NONE;
  ctx->turn.opp_cnt         = 0u;
  ctx->turn.saw_lead_edge = 0u;
  ctx->turn.passed_center = from_unlock ? 1u : 0u;
  ctx->turn.from_unlock   = from_unlock ? 1u : 0u;

  ctx->lost.pivot_since_ms = now_ms;

  ctx->cross.confirm_cnt    = 0u;
  ctx->cross.entry_dir      = TRACK_DIR_NONE;
  ctx->cross.oblique_side   = TRACK_DIR_NONE;
  ctx->cross.oblique_frames = 0u;

  ctx->acute.apex_locked   = 0u;
  ctx->acute.apex_full_cnt = 0u;
  ctx->acute.split_dir     = TRACK_DIR_NONE;
  ctx->acute.split_cnt     = 0u;
  ctx->acute.vote_split    = 0u;
}

/* 居中确认或对侧过冲确认后解除锁向，并记下原弯向短时记忆 */
static void release_turn_lock(TrackContext_t *ctx, uint32_t now_ms)
{
  /* 清锁前把方向抄到两个独立的记忆中。以右弯为例：
   * unlock_dir 用于刚居中又立即丢线时的短时回锁，纯中线稳定后很快清除。
   * last_turn_dir 用于出弯后第一段白隙。即使前者清除，后者仍能引导弧探。
   * 对侧过冲或横条解除锁向时，调用方会立即清除 unlock_dir。 */
  uint8_t prev_dir = ctx->turn.lock_dir;

  ctx->turn.unlock_dir    = prev_dir;
  ctx->turn.unlock_ms     = now_ms;
  ctx->turn.last_turn_dir = prev_dir;
  ctx->turn.last_turn_ms  = now_ms;

  ctx->turn.lock_dir      = TRACK_DIR_NONE;
  ctx->turn.saw_lead_edge = 0u;
  ctx->turn.passed_center = 0u;
  ctx->turn.from_unlock   = 0u;
  ctx->turn.opp_cnt       = 0u;
  ctx->turn.center_cnt    = 0u;
}

/* 单外路(L1/R1)消抖确认：前 3 帧先限幅至 ±175，第 4 帧起才放开满偏 ±200 */
static int16_t confirm_single_edge(TrackContext_t *ctx, uint8_t raw_ir, int16_t err)
{
  if (err > -TRACK_ERR_SHARP && err < TRACK_ERR_SHARP)
  {
    ctx->turn.edge_cnt = 0u;
    return err;
  }

  if (raw_ir != ctx->turn.edge_ir || (raw_ir != IR_BIT_L1 && raw_ir != IR_BIT_R1))
  {
    ctx->turn.edge_cnt = 0u;
  }
  ctx->turn.edge_ir = raw_ir;

  if ((raw_ir == IR_BIT_L1 || raw_ir == IR_BIT_R1) &&
      ctx->turn.edge_cnt < TRACK_EDGE_CONFIRM_FRAMES)
  {
    ++ctx->turn.edge_cnt;
  }

  if (ctx->turn.edge_cnt >= TRACK_EDGE_CONFIRM_FRAMES)
  {
    return err;
  }
  return (err < 0) ? (int16_t)(-TRACK_ERR_EDGE_LIMIT) : (int16_t)TRACK_ERR_EDGE_LIMIT;
}

/*
 * 路口横穿确认：
 *   - 未锁向：五路全黑(0x1F) 1 帧即确认；L1+M+R1 不完整横穿需连续 2 帧
 *   - 已锁向：必须五路全黑(0x1F)连续满 4 帧才清锁直行（防止弯角叠层打断急转）
 */
static uint8_t confirm_cross(TrackContext_t *ctx, uint8_t ir, uint32_t now_ms)
{
  const uint8_t is_locked = (ctx->turn.lock_dir != TRACK_DIR_NONE);
  /* 掩码只要求指定的位全部为黑，其余位可黑可白。未锁向时要求 10101，
   * 所以 10111 覆盖这三位，00111 虽然也有三路黑，却少了左外探头。
   * 已锁向时要求 11111，避免转过拐角时被扫过的侧带提前解除锁向。
   * 下方还有顶点和近期横穿保护，形状命中只是其中一个条件。 */
  const uint8_t span_mask = is_locked ? IR_MASK_ALL : (IR_BIT_L1 | IR_BIT_M | IR_BIT_R1);
  const uint8_t need      = is_locked ? TRACK_LOCK_CROSS_FRAMES
                                      : ((ir == IR_MASK_ALL) ? 1u : TRACK_PARTIAL_CROSS_FRAMES);
  const uint8_t recent    = ctx->cross.guard_active &&
                            ((uint32_t)(now_ms - ctx->cross.last_cross_ms) <= TRACK_AFTER_CROSS_MS);

  if (ctx->acute.apex_locked || (ir & span_mask) != span_mask || (is_locked && recent))
  {
    ctx->cross.confirm_cnt = 0u;
    return 0u;
  }

  if (ctx->cross.confirm_cnt < need)
  {
    ++ctx->cross.confirm_cnt;
  }
  if (ctx->cross.confirm_cnt < need)
  {
    return 0u;
  }

  if (is_locked)
  {
    ctx->cross.entry_dir = TRACK_DIR_NONE;
  }
  else if (!ctx->is_cross)
  {
    if (ctx->cross.entry_edge == IR_BIT_L1)      ctx->cross.entry_dir = TRACK_DIR_LEFT;
    else if (ctx->cross.entry_edge == IR_BIT_R1) ctx->cross.entry_dir = TRACK_DIR_RIGHT;
    else                                         ctx->cross.entry_dir = TRACK_DIR_NONE;
    ctx->cross.last_bias = ctx->cross.entry_bias;
  }

  /* 每个确认横穿的帧都会刷新 last_cross_ms，所以出口保护从最近一帧算。
   * 电机层的 hold_start_ms 只在进入横穿时设置，连续横穿仍能触发超时。 */
  ctx->cross.last_cross_ms  = now_ms;
  ctx->cross.guard_active   = 1u;
  ctx->cross.exit_confirmed = 0u;
  ctx->cross.oblique_side   = TRACK_DIR_NONE;
  ctx->cross.oblique_frames = 0u;

  ctx->turn.lock_dir      = TRACK_DIR_NONE;
  ctx->turn.saw_lead_edge = 0u;
  ctx->turn.passed_center = 0u;
  ctx->turn.from_unlock   = 0u;
  ctx->turn.opp_cnt       = 0u;
  ctx->turn.center_cnt    = 0u;
  ctx->turn.edge_cnt      = 0u;
  ctx->turn.cand_dir        = TRACK_DIR_NONE;
  ctx->turn.outer_dir       = TRACK_DIR_NONE;
  ctx->turn.outer_cnt       = 0u;
  ctx->turn.band_dir        = TRACK_DIR_NONE;
  ctx->turn.band_cnt        = 0u;
  ctx->turn.band_center_cnt = 0u;
  ctx->turn.band_mild_dir   = TRACK_DIR_NONE;
  ctx->turn.band_mild_cnt   = 0u;
  ctx->turn.dash_active     = 0u;
  ctx->turn.last_turn_dir   = TRACK_DIR_NONE;

  ctx->acute.bend_dir      = TRACK_DIR_NONE;
  ctx->acute.apex_locked   = 0u;
  ctx->acute.apex_full_cnt = 0u;
  ctx->acute.vote_split    = 0u;
  return 1u;
}

/*
 * 路口确认前先识别对称分离双线锐角（12/13/16/17 <-> 09/19/0D/1D）：
 * 偏移入锐角时，外探头先看到锐角支线（中间夹着白点），连续 >=4 帧后在顶点(1B/1F/1E 或 0F)
 * 汇合；若不提前锁定顶点，confirm_cross 会把 17/1F 误判为十字而清空锐角方向导致反向锁死。
 */
static void update_split_v_apex(TrackContext_t *ctx, uint8_t raw_ir, uint32_t now_ms)
{
  /* 转入 V 形尖角时，阵列可能同时切到来线和去线。例如 0x12=10010，
   * 两团黑之间有空白。若只看选线后的单支，汇合瞬间就很难区分尖角与横线。
   * 下面用原始位图找两支，再看它们能否在短时间内汇合；左右情况互为镜像。 */
  const uint8_t left_split =
    (raw_ir == (IR_BIT_L1 | IR_BIT_R2) ||
     raw_ir == (IR_BIT_L1 | IR_BIT_R2 | IR_BIT_R1) ||
     raw_ir == (IR_BIT_L1 | IR_BIT_M | IR_BIT_R2) ||
     raw_ir == (IR_BIT_L1 | IR_BIT_M | IR_BIT_R2 | IR_BIT_R1));
  const uint8_t right_split =
    (raw_ir == (IR_BIT_L2 | IR_BIT_R1) ||
     raw_ir == (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_R1) ||
     raw_ir == (IR_BIT_L2 | IR_BIT_M | IR_BIT_R1) ||
     raw_ir == (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M | IR_BIT_R1));
  const uint8_t left_bridge  = (raw_ir == (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_R2));
  const uint8_t right_bridge = (raw_ir == (IR_BIT_L2 | IR_BIT_R2 | IR_BIT_R1));
  uint8_t       in_guard     = TrackSensor_InCrossGuard(ctx, now_ms);

  if (ctx->turn.lock_dir != TRACK_DIR_NONE || ctx->acute.apex_locked ||
      (ctx->is_cross && (uint32_t)(now_ms - ctx->cross.hold_start_ms) >= 40u))
  {
    ctx->acute.split_dir = TRACK_DIR_NONE;
    ctx->acute.split_cnt = 0u;
    return;
  }

  /* 允许刚被 17/1D 触发的首帧假横穿（<=120ms）仍由分离双线晋升顶点，真正的十字窗(>120ms)禁止起计数 */
  if (in_guard &&
      (ctx->acute.split_cnt == 0u ||
       (uint32_t)(now_ms - ctx->cross.last_cross_ms) > 120u))
  {
    ctx->acute.split_dir = TRACK_DIR_NONE;
    ctx->acute.split_cnt = 0u;
    return;
  }

  if (left_split || right_split)
  {
    uint8_t dir = left_split ? TRACK_DIR_LEFT : TRACK_DIR_RIGHT;
    if (dir != ctx->acute.split_dir ||
        (uint32_t)(now_ms - ctx->acute.split_ms) > TRACK_SPLIT_V_GAP_MS)
    {
      ctx->acute.split_dir = dir;
      ctx->acute.split_cnt = 1u;
    }
    else if (ctx->acute.split_cnt < 20u)
    {
      ++ctx->acute.split_cnt;
    }
    ctx->acute.split_ms = now_ms;
    return;
  }

  /* bridge 是两支靠拢时可能出现的中间形状。已有同向记录才能接续计数，
   * 单独看见一帧 bridge 不会从零建立尖端判定。 */
  if (ctx->acute.split_cnt >= 2u &&
      (uint32_t)(now_ms - ctx->acute.split_ms) <= TRACK_SPLIT_V_GAP_MS &&
      ((ctx->acute.split_dir == TRACK_DIR_LEFT  && left_bridge) ||
       (ctx->acute.split_dir == TRACK_DIR_RIGHT && right_bridge)))
  {
    if (ctx->acute.split_cnt < 20u) ++ctx->acute.split_cnt;
    ctx->acute.split_ms = now_ms;
    return;
  }

  /* 满 4 帧分离双线后在 40ms 内汇合到顶点（1B/1F/1E 或 1B/1F/0F）-> 锁定锐角顶点 */
  if (ctx->acute.split_dir != TRACK_DIR_NONE &&
      ctx->acute.split_cnt >= TRACK_SPLIT_V_FRAMES &&
      (uint32_t)(now_ms - ctx->acute.split_ms) <= TRACK_SPLIT_V_GAP_MS)
  {
    uint8_t apex_hit = (raw_ir == (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_R2 | IR_BIT_R1)) ||
                       (raw_ir == IR_MASK_ALL) ||
                       (ctx->acute.split_dir == TRACK_DIR_LEFT &&
                        raw_ir == (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M | IR_BIT_R2)) ||
                       (ctx->acute.split_dir == TRACK_DIR_RIGHT &&
                        raw_ir == (IR_BIT_L2 | IR_BIT_M | IR_BIT_R2 | IR_BIT_R1));
    if (apex_hit)
    {
      ctx->acute.bend_dir      = ctx->acute.split_dir;
      ctx->acute.bend_ms       = now_ms;
      ctx->acute.apex_locked   = 1u;
      ctx->acute.apex_ms       = now_ms;
      ctx->acute.apex_full_cnt = 0u;
      ctx->cross.confirm_cnt   = 0u;
      ctx->cross.entry_edge    = 0u;
      if (ctx->cross.guard_active &&
          (uint32_t)(now_ms - ctx->cross.last_cross_ms) <= 120u)
      {
        ctx->cross.guard_active = 0u;
        ctx->cross.entry_dir    = TRACK_DIR_NONE;
      }
      ctx->acute.split_dir = TRACK_DIR_NONE;
      ctx->acute.split_cnt = 0u;
      return;
    }
  }

  if ((uint32_t)(now_ms - ctx->acute.split_ms) > TRACK_SPLIT_V_GAP_MS)
  {
    ctx->acute.split_dir = TRACK_DIR_NONE;
    ctx->acute.split_cnt = 0u;
  }
}

/* 过路口后的出口确认：横线消失后若连续 3 帧稳定压同侧外沿，提前解除出口限幅 */
static void update_cross_exit(TrackContext_t *ctx, uint8_t raw_ir, uint32_t now_ms)
{
  uint8_t side   = TRACK_DIR_NONE;
  uint8_t split  = (ctx->cross.entry_edge != 0u) && (raw_ir != ctx->used_ir);
  uint8_t sample = split ? ctx->used_ir : raw_ir;

  if (ctx->turn.lock_dir == TRACK_DIR_NONE && TrackSensor_InCrossGuard(ctx, now_ms))
  {
    if (sample == IR_BIT_R1 || sample == (IR_BIT_R1 | IR_BIT_R2)) side = TRACK_DIR_RIGHT;
    if (sample == IR_BIT_L1 || sample == (IR_BIT_L1 | IR_BIT_L2)) side = TRACK_DIR_LEFT;
    if (ctx->cross.entry_dir != TRACK_DIR_NONE && side != ctx->cross.entry_dir)
    {
      side = TRACK_DIR_NONE;
    }
  }

  if (side != ctx->cross.exit_side || side == TRACK_DIR_NONE)
  {
    ctx->cross.exit_frames = 0u;
  }
  ctx->cross.exit_side = side;

  /* 选线过滤能从两团黑中暂取一团。这样的 split 帧最多帮助起计一次，
   * 之后要有真实的同侧外沿读数补足计数。若每帧都依赖软件选线，
   * 就不能用自己的推断反过来证明已经通过路口。 */
  if (side != TRACK_DIR_NONE && (!split || ctx->cross.exit_frames == 0u))
  {
    ++ctx->cross.exit_frames;
  }
  if (side != TRACK_DIR_NONE && !split && ctx->cross.exit_frames >= TRACK_EXIT_EDGE_FRAMES)
  {
    ctx->cross.exit_confirmed = 1u;
  }
}

/* 8 帧短窗锐角投票：通过连续侧三黑/分离双线识别尖锐折角方向并锁住尖端穿越 */
static int16_t update_acute_voting(TrackContext_t *ctx, uint8_t raw_ir, uint8_t ir,
                                   int16_t err, uint8_t is_cross, uint32_t now_ms)
{
  uint8_t in_guard = TrackSensor_InCrossGuard(ctx, now_ms);

  if (ctx->turn.lock_dir == TRACK_DIR_NONE && !is_cross &&
      ctx->cross.confirm_cnt == 0u && !in_guard)
  {
    uint8_t side = (err < 0) ? IR_BIT_L1 : IR_BIT_R1;
    uint8_t split_vote = 0u;

    /* 分离双线（如 10011 / 11001 / 10001 / 11011）指出即将折回的锐角支线方向 */
    if (ctx->acute.vote_split &&
        (raw_ir == (IR_BIT_L1 | IR_BIT_R1) ||
         raw_ir == (IR_BIT_L1 | IR_BIT_R2 | IR_BIT_R1) ||
         raw_ir == (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_R1) ||
         raw_ir == (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_R2 | IR_BIT_R1)))
    {
      split_vote = ctx->acute.vote_side;
    }
    else if (raw_ir == (IR_BIT_L1 | IR_BIT_R2 | IR_BIT_R1))
    {
      split_vote = IR_BIT_L1;
    }
    else if (raw_ir == (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_R1))
    {
      split_vote = IR_BIT_R1;
    }
    else if (raw_ir == (IR_BIT_L1 | IR_BIT_R1) && (ir == IR_BIT_L1 || ir == IR_BIT_R1))
    {
      split_vote = (uint8_t)(raw_ir ^ ir);
    }

    {
      uint8_t edge       = split_vote ? split_vote : (uint8_t)(raw_ir & (IR_BIT_L1 | IR_BIT_R1));
      uint8_t single     = (edge == IR_BIT_L1 || edge == IR_BIT_R1);
      uint8_t near_inner = (edge == IR_BIT_L1) ? IR_BIT_L2 : IR_BIT_R2;
      uint8_t far_inner  = (edge == IR_BIT_L1) ? IR_BIT_R2 : IR_BIT_L2;
      uint8_t opp_edge   = (edge == IR_BIT_L1) ? IR_BIT_R1 : IR_BIT_L1;
      uint8_t band       = TrackSensor_IsSideBand(raw_ir);
      uint8_t wide_band  = band && ((raw_ir & far_inner) != 0u);
      uint8_t apex_meet  = single && ((raw_ir & near_inner) != 0u) &&
                           ((raw_ir & (far_inner | opp_edge)) != 0u);
      uint8_t vote       = single && !wide_band &&
                           ((raw_ir & (IR_BIT_M | far_inner | opp_edge)) != 0u);

      if (ctx->acute.apex_locked &&
          (uint32_t)(now_ms - ctx->acute.apex_ms) > TRACK_ACUTE_APEX_MS)
      {
        ctx->acute.apex_locked = 0u;
      }

      if (ctx->acute.apex_locked && ctx->acute.bend_dir != TRACK_DIR_NONE)
      {
        /* 已进入锐角尖端汇合区：穿越尖端期间禁止被对侧覆写方向，也禁止向反侧打舵；
         * 连续 1F/1B 最多刷新 12 次顶点时间，保护过期后才有机会进入横穿确认及其超时检测。 */
        uint8_t apex_edge = (ctx->acute.bend_dir == TRACK_DIR_LEFT) ? IR_BIT_L1 : IR_BIT_R1;
        uint8_t is_full   = (raw_ir == IR_MASK_ALL ||
                             raw_ir == (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_R2 | IR_BIT_R1));
        if (is_full)
        {
          if (ctx->acute.apex_full_cnt < TRACK_APEX_FULL_CAP)
          {
            ++ctx->acute.apex_full_cnt;
            ctx->acute.apex_ms = now_ms;
          }
        }
        else
        {
          ctx->acute.apex_full_cnt = 0u;
          if (apex_meet && edge == apex_edge) ctx->acute.apex_ms = now_ms;
        }
        ctx->acute.bend_ms = now_ms;
        if ((ctx->acute.bend_dir == TRACK_DIR_LEFT && err > 0) ||
            (ctx->acute.bend_dir == TRACK_DIR_RIGHT && err < 0))
        {
          err = 0;
        }
      }
      else
      {
        if ((edge != 0u && edge != ctx->acute.vote_side) || (edge != 0u && !single) ||
            raw_ir == edge || raw_ir == (IR_BIT_L2 | IR_BIT_R2))
        {
          ctx->acute.vote_bits  = 0u;
          ctx->acute.vote_split = 0u;
          ctx->acute.bend_dir   = TRACK_DIR_NONE;
        }
        if (single) ctx->acute.vote_side = edge;

        {
          uint8_t same_mild = (uint8_t)(IR_BIT_M | ((ctx->acute.vote_side == IR_BIT_L1) ? IR_BIT_L2 : IR_BIT_R2));
          if (edge == 0u && raw_ir != same_mild)
          {
            ctx->acute.vote_bits  = 0u;
            ctx->acute.vote_split = 0u;
          }
        }

        if ((uint32_t)(now_ms - ctx->acute.bend_ms) > TRACK_BEND_MEMORY_MS)
        {
          ctx->acute.bend_dir = TRACK_DIR_NONE;
        }

        /* 四黑宽带到达时先读上一窗，避免挤掉刚够数的第 6 票；vote_split 记录分离票数而非单帧标志 */
        {
          uint8_t prev_bits = ctx->acute.vote_bits;
          if (vote && (raw_ir & near_inner) == 0u && ctx->acute.vote_split < 20u)
          {
            ++ctx->acute.vote_split;
          }
          /* 例：原窗口 00110111，左移一位后把新票 1 填到最低位，得到 01101111。
           * 转回 uint8_t 时只保留低 8 位，最早的一票自然移出。下方循环每次
           * 用 bits & 1 读最低位，再右移一位，最终统计到 6 票。
           * 票数用于判断方向，是否进入此判断还取决于侧带或汇合形状。 */
          ctx->acute.vote_bits = (uint8_t)((ctx->acute.vote_bits << 1) | vote);

          if (band || (apex_meet && ctx->acute.vote_split != 0u))
          {
            unsigned count = 0u;
            for (unsigned bits = wide_band ? prev_bits : ctx->acute.vote_bits; bits != 0u; bits >>= 1)
            {
              count += bits & 1u;
            }
            /* >=3 帧分离双线直抵汇合顶点(0F/1E)时，顶点帧本身计为收敛第 6 票 */
            if (apex_meet && ctx->acute.vote_split >= 3u && wide_band)
            {
              ++count;
            }
            if (count >= TRACK_ACUTE_VOTES ||
                (wide_band && prev_bits != 0u && ctx->acute.bend_dir != TRACK_DIR_NONE))
            {
              if (band && !wide_band) err = (err < 0) ? -150 : 150;
              if (!ctx->cross.guard_active ||
                  (uint32_t)(now_ms - ctx->cross.last_cross_ms) > TRACK_AFTER_CROSS_MS)
              {
                ctx->acute.bend_dir = (edge == IR_BIT_L1) ? TRACK_DIR_LEFT : TRACK_DIR_RIGHT;
                ctx->acute.bend_ms  = now_ms;
                if (ctx->acute.vote_split != 0u &&
                    (apex_meet || (band && ctx->acute.vote_split >= 3u)))
                {
                  ctx->acute.apex_locked   = 1u;
                  ctx->acute.apex_ms       = now_ms;
                  ctx->acute.apex_full_cnt = 0u;
                }
              }
            }
          }
        }
      }
    }

    /* 刚出现大偏向后 40ms 内，忽略突然跳到对侧的单外路杂点 */
    if (ctx->acute.recent_side != 0u &&
        (uint32_t)(now_ms - ctx->acute.recent_ms) <= TRACK_RECENT_SIDE_MS &&
        raw_ir == side && side != ctx->acute.recent_side)
    {
      err = (ctx->acute.recent_side == IR_BIT_L1) ? -150 : 150;
      ctx->acute.recent_side = 0u;
    }
    else if (err >= 150 || err <= -150)
    {
      ctx->acute.recent_side = side;
      ctx->acute.recent_ms   = now_ms;
    }
    else if (err >= 100 || err <= -100)
    {
      ctx->acute.recent_side = 0u;
    }
  }
  else if (ctx->acute.apex_locked && ctx->acute.bend_dir != TRACK_DIR_NONE &&
           ctx->cross.confirm_cnt != 0u && !is_cross &&
           ctx->turn.lock_dir == TRACK_DIR_NONE &&
           (uint32_t)(now_ms - ctx->acute.apex_ms) <= TRACK_ACUTE_APEX_MS)
  {
    ctx->acute.bend_ms = now_ms;
  }
  else
  {
    ctx->acute.vote_bits   = 0u;
    ctx->acute.vote_split  = 0u;
    ctx->acute.recent_side = 0u;
    ctx->acute.bend_dir    = TRACK_DIR_NONE;
    ctx->acute.apex_locked = 0u;
  }

  return err;
}

/* 斜着穿横线时，两端探头可能先后压线，很难同帧满足横穿掩码。
 * 这里先累计单侧弯道证据，再找短时间内 M 与对侧外探头同时变黑的情形。
 * 命中后写入原弯向和出口保护窗。真正设置本帧 is_cross 的是 confirm_cross。 */
void TrackState_CheckObliqueCross(TrackContext_t *ctx, uint8_t raw_ir, uint32_t now_ms)
{
  uint8_t pure_left  = ((raw_ir & IR_BIT_L1) != 0u) && ((raw_ir & (IR_BIT_R2 | IR_BIT_R1)) == 0u);
  uint8_t pure_right = ((raw_ir & IR_BIT_R1) != 0u) && ((raw_ir & (IR_BIT_L2 | IR_BIT_L1)) == 0u);
  uint8_t both_ends  = (raw_ir & (IR_BIT_L1 | IR_BIT_R1)) == (IR_BIT_L1 | IR_BIT_R1);

  if (ctx->turn.lock_dir != TRACK_DIR_NONE || raw_ir == 0u ||
      TrackSensor_InCrossGuard(ctx, now_ms))
  {
    ctx->cross.oblique_side   = TRACK_DIR_NONE;
    ctx->cross.oblique_frames = 0u;
    return;
  }

  if (both_ends)
  {
    /* 仅 M=0 且非四路 1B 弯道横穿时清空，避免 1B 提前打断已建立的弯道斜横穿检测 */
    if ((raw_ir & IR_BIT_M) == 0u &&
        raw_ir != (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_R2 | IR_BIT_R1))
    {
      ctx->cross.oblique_side   = TRACK_DIR_NONE;
      ctx->cross.oblique_frames = 0u;
    }
    return;
  }

  /* 持续纯单侧弯道满 10 帧后，经 M 在 40ms 内过渡到对侧外路 -> 判为弯道斜横穿 */
  if (ctx->cross.oblique_side != TRACK_DIR_NONE &&
      ctx->cross.oblique_frames >= TRACK_OBLIQUE_CURVE_FRAMES &&
      (raw_ir & IR_BIT_M) != 0u &&
      (uint32_t)(now_ms - ctx->cross.oblique_ms) <= TRACK_OBLIQUE_CROSS_MS)
  {
    uint8_t opp_hit = (ctx->cross.oblique_side == TRACK_DIR_LEFT)
                        ? (((raw_ir & IR_BIT_R1) != 0u) && ((raw_ir & IR_BIT_L1) == 0u))
                        : (((raw_ir & IR_BIT_L1) != 0u) && ((raw_ir & IR_BIT_R1) == 0u));
    if (opp_hit)
    {
      ctx->cross.guard_active   = 1u;
      ctx->cross.last_cross_ms  = now_ms;
      ctx->cross.exit_confirmed = 0u;
      ctx->cross.entry_dir      = ctx->cross.oblique_side;
      ctx->cross.oblique_side   = TRACK_DIR_NONE;
      ctx->cross.oblique_frames = 0u;
      ctx->turn.center_cnt      = 0u;
      ctx->turn.edge_cnt        = 0u;
      ctx->turn.cand_dir        = TRACK_DIR_NONE;
      return;
    }
  }

  if (pure_left || pure_right)
  {
    uint8_t side = pure_left ? TRACK_DIR_LEFT : TRACK_DIR_RIGHT;
    if (side != ctx->cross.oblique_side) ctx->cross.oblique_frames = 0u;
    ctx->cross.oblique_side = side;
    if (ctx->cross.oblique_frames < TRACK_OBLIQUE_CURVE_FRAMES) ++ctx->cross.oblique_frames;
    ctx->cross.oblique_ms = now_ms;
  }
  else if ((raw_ir & IR_BIT_M) == 0u ||
           raw_ir == (IR_BIT_L2 | IR_BIT_M | IR_BIT_R2) ||
           (uint32_t)(now_ms - ctx->cross.oblique_ms) > TRACK_OBLIQUE_CROSS_MS)
  {
    ctx->cross.oblique_side   = TRACK_DIR_NONE;
    ctx->cross.oblique_frames = 0u;
  }
}

int16_t TrackState_FollowLine(TrackContext_t *ctx, uint8_t raw_ir, uint8_t ir,
                              uint32_t now_ms, uint8_t *is_cross_out)
{
  uint8_t is_cross;
  uint8_t centered;
  int16_t err;

  if (ctx->lost.lost_active)
  {
    uint32_t white_ms = (uint32_t)(now_ms - ctx->lost.lost_since_ms);
    /* 出弯首隙可能还在弧探。只在未锁向且重新见线后确认跨隙。 */
    /* 3.3 在此读取上个白隙的状态，必须早于本函数末尾的 search_active 清零。
     * 普通跨隙按 40..780 ms 识别。若出弯后一直在主动弧探，首次见线可以
     * 晚于 780 ms。此前的每个失线帧仍按 FindLine 阶段 D 检查停车时限。
     * 本次见线会消耗 last_turn_dir，下一段白隙由新建立的 dash_active 接管。 */
    uint8_t exit_probe = ctx->turn.last_turn_dir != TRACK_DIR_NONE && ctx->lost.search_active;
    ctx->turn.outer_cnt = 0u;
    if (ctx->turn.lock_dir == TRACK_DIR_NONE &&
        !TrackSensor_InCrossGuard(ctx, now_ms) &&
        white_ms >= TRACK_DASH_GAP_MIN_MS &&
        (white_ms <= TRACK_DASH_GAP_MAX_MS || exit_probe))
    {
      ctx->turn.dash_active   = 1u;
      ctx->turn.dash_since_ms = now_ms;
    }
    ctx->turn.last_turn_dir = TRACK_DIR_NONE;
  }
  else if (ctx->turn.dash_active &&
           (uint32_t)(now_ms - ctx->turn.dash_since_ms) > TRACK_DASH_MODE_MS)
  {
    ctx->turn.dash_active = 0u;
  }
  ctx->seen_any_line = 1u;

  /* 锐角首次找线一见黑线即收回未用的延时预算，避免后续再次丢线无限续命 */
  if (ctx->acute.total_limit_ms != 0u && ctx->lost.lost_active &&
      ctx->lost.lost_since_ms == ctx->acute.start_ms)
  {
    uint32_t elapsed = (uint32_t)(now_ms - ctx->acute.start_ms);
    if (elapsed < TRACK_ACUTE_LOST_MS)
    {
      ctx->acute.total_limit_ms = calc_acute_total_ms(elapsed);
    }
  }

  /* 顺序影响结果。先用原始数据保住锐角顶点，再用有效位图确认横穿；
   * 接着允许出口提前解除保护，使本帧算偏差时就能恢复完整转向幅度。
   * 最后叠加方向投票和单外路消抖，防止一个瞬时极值直接触发满偏。 */
  update_split_v_apex(ctx, raw_ir, now_ms);
  is_cross = confirm_cross(ctx, ir, now_ms);
  update_cross_exit(ctx, raw_ir, now_ms);
  err = is_cross ? 0 : TrackSensor_CalcError(ctx, ir, now_ms);
  err = update_acute_voting(ctx, raw_ir, ir, err, is_cross, now_ms);

  if (ctx->turn.lock_dir == TRACK_DIR_NONE)
  {
    err = confirm_single_edge(ctx, raw_ir, err);
  }

  /* 真实居中判据：中间 M 见黑、最左 L1 与最右 R1 均为白，且不在路口/候选横穿中 */
  centered = !is_cross && (ctx->cross.confirm_cnt == 0u) &&
             ((raw_ir & IR_BIT_M) != 0u) && ((raw_ir & (IR_BIT_L1 | IR_BIT_R1)) == 0u);
  if (centered) ctx->cross.entry_dir = TRACK_DIR_NONE;

  /* 回锁记忆至多保留 60 ms。离开居中就清除；若本帧恰为纯中线且距解锁
   * 已满 20 ms，也提前清除。这里比较的是解锁时间戳，没有额外的纯中线计时器。 */
  if (!centered ||
      (uint32_t)(now_ms - ctx->turn.unlock_ms) > TRACK_UNLOCK_MEMORY_MS ||
      (ir == IR_BIT_M && (uint32_t)(now_ms - ctx->turn.unlock_ms) >= TRACK_UNLOCK_CLEAR_M_MS))
  {
    ctx->turn.unlock_dir = TRACK_DIR_NONE;
  }

  /* 更新急弯候选方向（满偏记下，真回中清除） */
  if (err >= TRACK_ERR_SHARP || err <= -TRACK_ERR_SHARP)
  {
    ctx->turn.cand_dir = (err < 0) ? TRACK_DIR_LEFT : TRACK_DIR_RIGHT;
    ctx->turn.cand_ms  = now_ms;
  }
  else if (centered)
  {
    if (ir == IR_BIT_M && ctx->turn.outer_cnt < TRACK_OUTER_PAIR_FRAMES)
    {
      ctx->turn.outer_dir = TRACK_DIR_NONE;
      ctx->turn.outer_cnt = 0u;
    }
    ctx->turn.cand_dir = TRACK_DIR_NONE;
  }

  /* 外双黑（18/03）连续计数：满 6 帧视为直角尾沿证据；超 80ms 自动过期，防旧计数跨半秒残留 */
  if (ctx->turn.outer_cnt != 0u &&
      (uint32_t)(now_ms - ctx->turn.outer_ms) > TRACK_OUTER_TAIL_MS)
  {
    ctx->turn.outer_dir = TRACK_DIR_NONE;
    ctx->turn.outer_cnt = 0u;
  }

  if (ctx->turn.lock_dir == TRACK_DIR_NONE && !is_cross &&
      (ir == (IR_BIT_L1 | IR_BIT_L2) || ir == (IR_BIT_R2 | IR_BIT_R1)))
  {
    uint8_t pair_dir = (ir == (IR_BIT_L1 | IR_BIT_L2)) ? TRACK_DIR_LEFT : TRACK_DIR_RIGHT;
    if (ctx->turn.outer_dir == pair_dir && (uint32_t)(now_ms - ctx->turn.outer_ms) <= 20u)
    {
      if (ctx->turn.outer_cnt < TRACK_OUTER_PAIR_FRAMES) ++ctx->turn.outer_cnt;
    }
    else
    {
      ctx->turn.outer_cnt = 1u;
    }
  }
  else if (ctx->turn.outer_dir != TRACK_DIR_NONE &&
           ((ctx->turn.outer_dir == TRACK_DIR_LEFT && err > 0) ||
            (ctx->turn.outer_dir == TRACK_DIR_RIGHT && err < 0)))
  {
    ctx->turn.outer_cnt = 0u;
  }

  if (ctx->turn.lock_dir == TRACK_DIR_NONE && !is_cross &&
      (err >= 150 || err <= -150 || (err != 0 && TrackSensor_IsSideBand(ir))))
  {
    ctx->turn.outer_dir = (err < 0) ? TRACK_DIR_LEFT : TRACK_DIR_RIGHT;
    ctx->turn.outer_ms  = now_ms;
  }

  /* 侧三黑/侧四黑（1C/1E 与 07/0F）连续 3 帧消抖记录：覆盖四黑直角，屏蔽 10ms 单帧毛刺 */
  if (ctx->turn.lock_dir == TRACK_DIR_NONE && !is_cross &&
      ctx->cross.confirm_cnt == 0u && raw_ir == ir &&
      !TrackSensor_InCrossGuard(ctx, now_ms))
  {
    uint8_t bdir = TRACK_DIR_NONE;
    if (ir == (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M) ||
        ir == (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M | IR_BIT_R2))
    {
      bdir = TRACK_DIR_LEFT;
    }
    else if (ir == (IR_BIT_M | IR_BIT_R2 | IR_BIT_R1) ||
             ir == (IR_BIT_L2 | IR_BIT_M | IR_BIT_R2 | IR_BIT_R1))
    {
      bdir = TRACK_DIR_RIGHT;
    }

    if (bdir != TRACK_DIR_NONE)
    {
      if (bdir == ctx->turn.band_dir &&
          (uint32_t)(now_ms - ctx->turn.band_ms) <= 30u)
      {
        if (ctx->turn.band_cnt < TRACK_BAND_CONFIRM_FRAMES) ++ctx->turn.band_cnt;
      }
      else
      {
        /* 刚从已积累的同侧外双黑扩展到侧带，可以多给一次确认计数。
         * 因而 band_cnt 达到 3 时，实际看到的侧带可能只有 2 帧。 */
        uint8_t from_pair = (ctx->turn.outer_dir == bdir &&
                             ctx->turn.outer_cnt >= 3u &&
                             (uint32_t)(now_ms - ctx->turn.outer_ms) <= 20u) ? 1u : 0u;
        ctx->turn.band_dir = bdir;
        ctx->turn.band_cnt = (uint8_t)(1u + from_pair);
      }
      ctx->turn.band_ms = now_ms;
      /* 确认 3 帧垂直侧带(1C/1E/07/0F)即视为离开虚线段到达 90° 直角横条，立即退出虚线巡航态 */
      if (ctx->turn.band_cnt >= TRACK_BAND_CONFIRM_FRAMES)
      {
        ctx->turn.dash_active = 0u;
      }
    }
  }
  if (is_cross)
  {
    ctx->turn.dash_active = 0u;
  }

  if (ctx->turn.last_turn_dir != TRACK_DIR_NONE &&
      (uint32_t)(now_ms - ctx->turn.last_turn_ms) > TRACK_LAST_TURN_MS)
  {
    ctx->turn.last_turn_dir = TRACK_DIR_NONE;
  }

  /* 锁向状态下的解锁判断（居中 3 帧解锁 / 横条穿线解锁 / 对侧过冲刹车解锁） */
  if (ctx->turn.lock_dir != TRACK_DIR_NONE && centered)
  {
    ctx->turn.opp_cnt = 0u;
    /* 内三路同时黑(0x0E) 属斜切宽线或横条：保持原锁向继续旋转对正，禁止降成 400/400 提前放行 */
    if (raw_ir == (IR_BIT_L2 | IR_BIT_M | IR_BIT_R2))
    {
      ctx->turn.center_cnt   = 0u;
      ctx->turn.forward_hold = 0u;
      err = (ctx->turn.lock_dir == TRACK_DIR_LEFT) ? -200 : 200;
    }
    else
    {
      ctx->turn.passed_center = 1u;
      if (ctx->turn.center_cnt < TRACK_CENTER_FRAMES) ++ctx->turn.center_cnt;
    }

    if (ctx->turn.center_cnt >= TRACK_CENTER_FRAMES &&
        (uint32_t)(now_ms - ctx->acute.start_ms) >= TRACK_LOCK_MIN_MS)
    {
      release_turn_lock(ctx, now_ms);
    }
  }
  else if (ctx->turn.lock_dir != TRACK_DIR_NONE)
  {
    /* 以右锁为例，lead_bit 是右外 R1。两种“看到左边”的情况含义不同：
     *   先见右外，随后右外消失而左侧三点含 M 同黑，可能是在扫过横条。
     *   已经过中心，随后只见左侧，可能已经转过头，需要更快停止原方向旋转。
     * opp_mask 仅包含对侧两位，取反后与 raw_ir 相与为 0 表示其余位置全白。 */
    uint8_t lead_bit = (ctx->turn.lock_dir == TRACK_DIR_LEFT) ? IR_BIT_L1 : IR_BIT_R1;
    uint8_t opp_band = (ctx->turn.lock_dir == TRACK_DIR_LEFT)
                         ? (IR_BIT_M | IR_BIT_R2 | IR_BIT_R1)
                         : (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M);
    uint8_t opp_mask = (ctx->turn.lock_dir == TRACK_DIR_LEFT)
                         ? (IR_BIT_R2 | IR_BIT_R1)
                         : (IR_BIT_L1 | IR_BIT_L2);
    uint8_t opp_only      = (raw_ir != 0u) && ((raw_ir & (uint8_t)(~opp_mask)) == 0u);
    uint8_t opp_overshoot = ctx->turn.passed_center && opp_only;
    uint8_t opp_crossbar  = ctx->turn.saw_lead_edge && ((raw_ir & lead_bit) == 0u) &&
                            ((raw_ir & opp_band) == opp_band);
    uint8_t opp_hit       = opp_crossbar || opp_overshoot;
    uint8_t opp_need      = opp_overshoot ? 2u : TRACK_CENTER_FRAMES;
    uint8_t in_guard      = TrackSensor_InCrossGuard(ctx, now_ms);

    ctx->turn.center_cnt = 0u;
    if ((raw_ir & lead_bit) != 0u) ctx->turn.saw_lead_edge = 1u;

    /* 1. 弯道横条穿线至对侧三/四黑连续 3 帧：解锁并保留原弯向 last_turn_dir（防出弯首段虚线误反锁），清回锁 unlock_dir
     * 2. 已过中心仍过冲至纯对侧：首帧让偏差归零（通常 400/400），达到 2 帧且满足锁时条件后解锁回拉 */
    if (!is_cross && !in_guard && opp_hit)
    {
      if (ctx->turn.opp_cnt < opp_need) ++ctx->turn.opp_cnt;
      if (ctx->turn.opp_cnt >= opp_need &&
          (ctx->turn.from_unlock || (uint32_t)(now_ms - ctx->acute.start_ms) >= TRACK_LOCK_MIN_MS))
      {
        release_turn_lock(ctx, now_ms);
        ctx->turn.unlock_dir = TRACK_DIR_NONE;
        err = opp_overshoot ? TrackSensor_CalcError(ctx, ir, now_ms) : 0;
      }
    }
    else
    {
      ctx->turn.opp_cnt = 0u;
    }

    if (ctx->turn.lock_dir != TRACK_DIR_NONE)
    {
      if (!is_cross && !in_guard && opp_hit) ctx->turn.forward_hold = 0u;
      err = (!is_cross && !in_guard && opp_overshoot)
              ? 0
              : ((ctx->turn.lock_dir == TRACK_DIR_LEFT) ? -200 : 200);
    }
  }

  /* 单次锁向超时停机（防原地死转） */
  if (ctx->turn.lock_dir != TRACK_DIR_NONE &&
      (uint32_t)(now_ms - ctx->turn.lock_start_ms) >= TRACK_LOCK_MAX_MS)
  {
    TrackMotor_StopAll(ctx, 0);
    return 0;
  }

  /* 锁向刚见窄居中(非 0x0E 斜切宽线)后若 M 仍压黑，短暂维持前进差速避免 10ms 级来回切正反转 */
  if (ctx->turn.lock_dir == TRACK_DIR_NONE || (ir & IR_BIT_M) == 0u ||
      raw_ir == (IR_BIT_L2 | IR_BIT_M | IR_BIT_R2))
  {
    ctx->turn.forward_hold = 0u;
  }
  else if (centered)
  {
    ctx->turn.forward_hold = TRACK_FORWARD_HOLD_FRAMES;
  }
  else if (ctx->turn.forward_hold != 0u)
  {
    --ctx->turn.forward_hold;
    err = (ctx->turn.lock_dir == TRACK_DIR_LEFT)
            ? (int16_t)(-TRACK_ERR_EDGE_LIMIT)
            : (int16_t)TRACK_ERR_EDGE_LIMIT;
  }

  /* 保存的是本次有线决策后的偏差，可能经消抖、投票或锁向调整。
   * FindLine 返回的找线指令不会写在这里，因此白隙中的 ±200 不会被当成
   * 下一帧刚测到的线位置。is_cross_out 则把另一项结果写回调用者。 */
  ctx->last_error       = err;
  ctx->lost.lost_active = 0u;
  ctx->lost.search_active = 0u;
  ctx->lost.search_dir  = TRACK_DIR_NONE;
  ctx->lost.pivot_phase = 0u;
  ctx->is_lost          = 0u;
  ctx->is_stopped       = 0u;
  *is_cross_out         = is_cross;
  return err;
}

/* 直道末端虚线尾沿判定：侧带/非顶点弯向后稳定回到同侧轻偏(06/0C>=4 帧，或>=3 帧接同侧 02/08)再全白 */
static uint8_t is_same_mild_tail(const TrackContext_t *ctx, uint8_t dir, uint8_t prev_raw_ir)
{
  uint8_t same_mild  = (dir == TRACK_DIR_RIGHT) ? (IR_BIT_M | IR_BIT_R2) : (IR_BIT_L2 | IR_BIT_M);
  uint8_t same_inner = (dir == TRACK_DIR_RIGHT) ? IR_BIT_R2 : IR_BIT_L2;
  if (dir == TRACK_DIR_NONE || ctx->turn.band_mild_dir != dir) return 0u;
  if (prev_raw_ir == same_mild  && ctx->turn.band_mild_cnt >= TRACK_BAND_MILD_CLEAR) return 1u;
  if (prev_raw_ir == same_inner && ctx->turn.band_mild_cnt >= 3u) return 1u;
  return 0u;
}

int16_t TrackState_FindLine(TrackContext_t *ctx, uint8_t prev_raw_ir,
                            uint8_t prev_used_ir, uint32_t now_ms)
{
  uint8_t  in_guard = TrackSensor_InCrossGuard(ctx, now_ms);
  /* 【3.3 的关键】每帧都会调用 FindLine，但一段连续白隙只开始一次。
   * 假设 1000 ms 解锁，1350 ms 首次入白，入白时相距 350 ms，仍在 380 ms 内。
   * 到 1400 ms 若仍全白，资格判断仍用 1350 - 1000；失线时长用 1400 - 1350。
   * 前者决定沿用哪种策略，后者决定何时改变动作或停车。 */
  uint32_t gap_start_ms = ctx->lost.lost_active ? ctx->lost.lost_since_ms : now_ms;
  uint8_t  post_turn = (ctx->turn.last_turn_dir != TRACK_DIR_NONE &&
                        (uint32_t)(gap_start_ms - ctx->turn.last_turn_ms) <= TRACK_LAST_TURN_MS)
                         ? 1u : 0u;
  uint8_t  in_dash = (ctx->turn.dash_active &&
                      (uint32_t)(gap_start_ms - ctx->turn.dash_since_ms) <= TRACK_DASH_MODE_MS)
                       ? 1u : 0u;
  uint8_t  need_pivot;
  uint32_t lost_limit;
  int16_t  err;

  ctx->acute.vote_bits   = 0u;
  ctx->acute.recent_side = 0u;
  ctx->acute.split_dir   = TRACK_DIR_NONE;
  ctx->acute.split_cnt   = 0u;
  ctx->turn.forward_hold = 0u;

  /* A 采用 if / else if，靠前且满足的证据先决定。对照两种单外路入白：
   *   普通循迹时刚看到单外路再全白，可立即按该侧进入方向锁。
   *   出弯早期若只擦到 1~2 帧单外路，先跳过这一条，继续检查其他证据。
   * 真正进锁时 enter_turn_lock 会清掉旧的转向记忆。 */
  /* --- 阶段 A：依据丢线前几何证据，判断是否立即上急弯/直角/锐角锁 --- */
  if (ctx->turn.lock_dir == TRACK_DIR_NONE && !in_guard &&
      ctx->acute.apex_locked && ctx->acute.bend_dir != TRACK_DIR_NONE &&
      (uint32_t)(now_ms - ctx->acute.bend_ms) <= TRACK_BEND_MEMORY_MS)
  {
    /* 已确认汇合尖端顶点的锐角：最高优先级立即按顶点方向锐角锁向，防尖端尾沿单外路反劫持 */
    enter_turn_lock(ctx, ctx->acute.bend_dir, now_ms, 1u, 0u);
  }
  else if (ctx->turn.lock_dir == TRACK_DIR_NONE && ctx->turn.edge_cnt != 0u && !in_dash &&
           !(post_turn &&
             (uint32_t)(now_ms - ctx->turn.last_turn_ms) <= TRACK_LAST_TURN_EDGE_MS &&
             ctx->turn.edge_cnt < 3u))
  {
    /* 单外路(L1/R1)后直接全白 -> 典型直角，立即锁向（出弯 300ms 内屏蔽 1~2 帧擦边毛刺防虚线首隙误锁） */
    enter_turn_lock(ctx, (ctx->turn.edge_ir == IR_BIT_L1) ? TRACK_DIR_LEFT : TRACK_DIR_RIGHT,
                    now_ms, 0u, 0u);
  }
  else if (ctx->turn.lock_dir == TRACK_DIR_NONE && in_guard &&
           ctx->cross.entry_dir != TRACK_DIR_NONE)
  {
    /* 弯道横穿屏蔽窗内未回中前遇全白 -> 按原入弯方向上锁回线 */
    enter_turn_lock(ctx, ctx->cross.entry_dir, now_ms, 0u, 0u);
  }
  else if (ctx->turn.lock_dir == TRACK_DIR_NONE && !in_guard &&
           !post_turn && !in_dash &&
           ctx->acute.bend_dir != TRACK_DIR_NONE &&
           !is_same_mild_tail(ctx, ctx->acute.bend_dir, prev_raw_ir) &&
           (uint32_t)(now_ms - ctx->acute.bend_ms) <= TRACK_BEND_MEMORY_MS)
  {
    /* 普通锐角短窗投票已立向 -> 进入锐角专属锁向或直角锁向 */
    uint8_t bend_edge = (ctx->acute.bend_dir == TRACK_DIR_LEFT) ? IR_BIT_L1 : IR_BIT_R1;
    int16_t toward    = (ctx->acute.bend_dir == TRACK_DIR_RIGHT) ? ctx->last_error : (int16_t)(-ctx->last_error);
    if (prev_used_ir == bend_edge)
    {
      enter_turn_lock(ctx, ctx->acute.bend_dir, now_ms, 0u, 0u);
    }
    else if ((prev_raw_ir & (IR_BIT_L1 | IR_BIT_R1)) == 0u &&
             ((prev_raw_ir & IR_BIT_M) == 0u || toward <= 0))
    {
      enter_turn_lock(ctx, ctx->acute.bend_dir, now_ms, 1u, 0u);
    }
    else if ((prev_raw_ir & (IR_BIT_L1 | IR_BIT_R1)) == 0u)
    {
      enter_turn_lock(ctx, ctx->acute.bend_dir, now_ms, 0u, 0u);
    }
  }
  else if (ctx->turn.lock_dir == TRACK_DIR_NONE && !in_guard && !post_turn && !in_dash &&
           ctx->turn.band_dir != TRACK_DIR_NONE &&
           ctx->turn.band_cnt >= TRACK_BAND_CONFIRM_FRAMES &&
           !is_same_mild_tail(ctx, ctx->turn.band_dir, prev_raw_ir) &&
           (uint32_t)(now_ms - ctx->turn.band_ms) <= TRACK_OUTER_TAIL_MS)
  {
    /* 连续 >=3 帧侧三黑/侧四黑(1C/1E/07/0F) 直入或经 <=80ms 短尾沿全白 -> 直角立即锁向 */
    enter_turn_lock(ctx, ctx->turn.band_dir, now_ms, 0u, 0u);
  }
  else if (ctx->turn.lock_dir == TRACK_DIR_NONE && !ctx->lost.lost_active &&
           !in_guard && !post_turn && !in_dash &&
           prev_raw_ir != IR_BIT_M &&
           ctx->turn.outer_dir != TRACK_DIR_NONE &&
           ctx->turn.outer_cnt >= TRACK_OUTER_PAIR_FRAMES &&
           (uint32_t)(now_ms - ctx->turn.outer_ms) <= TRACK_OUTER_TAIL_MS)
  {
    /* 连续 >=6 帧外双黑(18/03)经短内路尾沿全白 -> 立即锁向 */
    enter_turn_lock(ctx, ctx->turn.outer_dir, now_ms, 0u, 0u);
  }

  ctx->turn.band_dir        = TRACK_DIR_NONE;
  ctx->turn.band_cnt        = 0u;
  ctx->turn.band_center_cnt = 0u;
  ctx->turn.band_mild_dir   = TRACK_DIR_NONE;
  ctx->turn.band_mild_cnt   = 0u;
  ctx->turn.edge_cnt        = 0u;

  if (!ctx->lost.lost_active)
  {
    /* 一个白隙只判断一次出弯资格，直到见线或锁向才清除。 */
    if (!post_turn) ctx->turn.last_turn_dir = TRACK_DIR_NONE;
    ctx->lost.lost_active    = 1u;
    ctx->lost.lost_since_ms  = now_ms;
    ctx->lost.pivot_since_ms = now_ms;
  }
  ctx->cross.confirm_cnt = 0u;

  /* --- 阶段 B：未锁向时，在「虚线直行保持」与「温和弧探找线」之间选择 --- */
  if (ctx->turn.lock_dir == TRACK_DIR_NONE && !ctx->lost.search_active)
  {
    uint8_t  dir          = TRACK_DIR_NONE;
    uint32_t since_unlock = (uint32_t)(now_ms - ctx->turn.unlock_ms);

    if (!in_guard && post_turn &&
        (uint32_t)(now_ms - ctx->turn.last_turn_ms) <= 150u &&
        TrackSensor_IsSideBand(prev_raw_ir) &&
        ((ctx->turn.last_turn_dir == TRACK_DIR_RIGHT && ctx->last_error < 0) ||
         (ctx->turn.last_turn_dir == TRACK_DIR_LEFT  && ctx->last_error > 0)))
    {
      /* 刚由对侧横条(1C/07)解锁随即入白：禁止按横条反侧偏差倒搜出图，沿原弯向找线 */
      dir = ctx->turn.last_turn_dir;
    }
    else if (ctx->last_error > TRACK_ERR_DASH_MAX || ctx->last_error < -TRACK_ERR_DASH_MAX)
    {
      dir = (ctx->last_error > 0) ? TRACK_DIR_RIGHT : TRACK_DIR_LEFT;
    }
    else if (ctx->turn.cand_dir != TRACK_DIR_NONE &&
             (uint32_t)(now_ms - ctx->turn.cand_ms) <= TRACK_SHARP_CAND_MS)
    {
      dir = ctx->turn.cand_dir;
    }
    else if (ctx->turn.unlock_dir != TRACK_DIR_NONE && since_unlock <= TRACK_UNLOCK_MEMORY_MS)
    {
      enter_turn_lock(ctx, ctx->turn.unlock_dir, now_ms, 0u, 1u);
    }
    else if (!in_guard && post_turn &&
             ((ctx->turn.last_turn_dir == TRACK_DIR_RIGHT && ctx->last_error >= 0) ||
              (ctx->turn.last_turn_dir == TRACK_DIR_LEFT  && ctx->last_error <= 0)))
    {
      /* 出弯记忆窗内遇首隙，沿原弯向温和弧探 */
      dir = ctx->turn.last_turn_dir;
    }

    if (dir != TRACK_DIR_NONE)
    {
      ctx->lost.search_active  = 1u;
      ctx->lost.search_dir     = dir;
      ctx->lost.pivot_since_ms = now_ms;
      ctx->lost.pivot_phase    = 0u;
    }
  }

  /* 出弯首隙和虚线都禁止用旧偏差在第二帧升锁。
   * 持续外双黑仍可按原延时升锁，保留连续直角的找线能力。 */
  if (ctx->turn.lock_dir == TRACK_DIR_NONE && !in_guard)
  {
    uint32_t lost_elapsed  = (uint32_t)(now_ms - ctx->lost.lost_since_ms);
    uint32_t delay_lock_ms = in_dash ? TRACK_DASH_LOCK_MS : TRACK_DELAYED_LOCK_MS;
    /* 两条路径要分开读。第一条只凭旧偏差，在普通找线时最快下一帧就能上锁。
     * 第二条需要外双黑证据，入白前最后的外沿时间还要足够近，并等到延时届满。
     * 例如白隙开始时外沿记录只有 30 ms，420 ms 后仍按“入白时的 30 ms”
     * 核验它的有效性。已开始弧探时还要求外双黑与弧探方向一致。 */
    uint8_t  allow_outer_upgrade =
      ctx->turn.outer_dir != TRACK_DIR_NONE &&
      ctx->turn.outer_cnt >= TRACK_OUTER_PAIR_FRAMES &&
      (uint32_t)(ctx->lost.lost_since_ms - ctx->turn.outer_ms) <= TRACK_OUTER_TAIL_MS &&
      lost_elapsed >= delay_lock_ms;
    uint8_t  upgrade_search = ctx->lost.search_active &&
                              ((!in_dash && !post_turn &&
                                (ctx->last_error >= 150 || ctx->last_error <= -150) &&
                                lost_elapsed >= TRACK_LOOP_MS) ||
                               (allow_outer_upgrade && ctx->turn.outer_dir == ctx->lost.search_dir));
    uint8_t  upgrade_center = !ctx->lost.search_active && allow_outer_upgrade;

    if (upgrade_search || upgrade_center)
    {
      enter_turn_lock(ctx, ctx->lost.search_active ? ctx->lost.search_dir : ctx->turn.outer_dir,
                      now_ms, 0u, 0u);
      ctx->lost.search_active = 0u;
    }
  }

  ctx->turn.unlock_dir     = TRACK_DIR_NONE;
  ctx->acute.bend_dir      = TRACK_DIR_NONE;
  ctx->acute.apex_locked   = 0u;
  ctx->acute.apex_full_cnt = 0u;
  ctx->acute.vote_split    = 0u;
  ctx->cross.exit_frames = 0u;
  ctx->turn.center_cnt   = 0u;

  /* 阶段 D 使用最早的 lost_since_ms。中途从弧探升级为锁向不会重开失线计时。
   * 已见过线且无方向时，普通空白给 500 ms，虚线给 780 ms；
   * 有方向找线时一般为 1500 ms，锐角首次失线为 2200 ms。
   * 其他独立保护也可能先到期，例如电机层的连续急转保护。 */
  /* --- 阶段 D：丢线超时停机保护 --- */
  if (ctx->turn.lock_dir != TRACK_DIR_NONE || ctx->lost.search_active)
  {
    need_pivot = 1u;
    lost_limit = (ctx->acute.total_limit_ms != 0u &&
                  ctx->lost.lost_since_ms == ctx->acute.start_ms)
                   ? TRACK_ACUTE_LOST_MS : TRACK_SHARP_LOST_MS;
  }
  else
  {
    need_pivot = 0u;
    lost_limit = ctx->seen_any_line
                   ? (in_dash ? TRACK_DASH_BLANK_MS : TRACK_BLANK_LOST_MS)
                   : 400u;
  }

  if ((uint32_t)(now_ms - ctx->lost.lost_since_ms) >= lost_limit)
  {
    TrackMotor_StopAll(ctx, ctx->last_error);
    return 0;
  }

  /* --- 阶段 E：直道十字后短距即遇尽头全白 -> 触发对称尽头十字倒车扫线恢复 --- */
  if (ctx->turn.lock_dir == TRACK_DIR_NONE && !ctx->lost.search_active &&
      ctx->cross.guard_active && ctx->cross.entry_dir == TRACK_DIR_NONE &&
      (uint32_t)(ctx->lost.lost_since_ms - ctx->cross.last_cross_ms) <= TRACK_DEADEND_CROSS_MS &&
      (uint32_t)(now_ms - ctx->lost.lost_since_ms) >= TRACK_DEADEND_WHITE_MS)
  {
    int16_t hint = (ctx->cross.last_bias != 0) ? ctx->cross.last_bias : ctx->last_error;
    ctx->lost.deadend_phase    = (uint8_t)DEADEND_REV;
    ctx->lost.deadend_dir      = (hint < 0) ? TRACK_DIR_LEFT : TRACK_DIR_RIGHT;
    ctx->lost.deadend_since_ms = now_ms;
    ctx->cross.guard_active    = 0u;
    ctx->lost.lost_active      = 0u;
    ctx->turn.center_cnt       = 0u;
    return 0;
  }

  /* --- 阶段 F：计算本帧找线输出偏差 --- */
  if (ctx->turn.lock_dir != TRACK_DIR_NONE)
  {
    /* 锁向全白找线期间顺延锁向超时起点，避免把正常找线时间错算成卡死 */
    ctx->turn.lock_start_ms += (uint32_t)(now_ms - ctx->lost.pivot_since_ms);
    ctx->lost.pivot_since_ms = now_ms;
    ctx->lost.search_active  = 0u;
    err = (ctx->turn.lock_dir == TRACK_DIR_LEFT) ? -200 : 200;
  }
  else if (need_pivot)
  {
    uint8_t  pdir       = ctx->lost.search_active
                            ? ctx->lost.search_dir
                            : ((ctx->last_error > 0) ? TRACK_DIR_RIGHT : TRACK_DIR_LEFT);
    /* phase_time 只量本次转向或前探，lost_ms 量整段白隙。
     * 两个相位通常按 80 ms、60 ms 交替；符合 dash_glide 时优先用较小差速。
     * 下方返回 ±60 后，电机层选 475/325 或其镜像；返回 0 时回到等速。 */
    uint32_t phase_time = (uint32_t)(now_ms - ctx->lost.pivot_since_ms);
    uint32_t lost_ms    = (uint32_t)(now_ms - ctx->lost.lost_since_ms);
    uint8_t  dash_glide;

    if (ctx->lost.pivot_phase == 0u && phase_time >= TRACK_LOST_PIVOT_MS)
    {
      ctx->lost.pivot_phase    = 1u;
      ctx->lost.pivot_since_ms = now_ms;
      phase_time               = 0u;
    }
    if (ctx->lost.pivot_phase == 1u && phase_time >= TRACK_LOST_PROBE_MS)
    {
      ctx->lost.pivot_phase    = 0u;
      ctx->lost.pivot_since_ms = now_ms;
    }

    /* 长虚线隙 220~420ms 改为 475/325 顺滑滑行（虚线巡航态不限 |last_error|<=100，防擦边后甩尾）；
     * 若丢线前已基本居中(|last_error|<=50，多为出弯短尾进空白区)，超过 420ms 仍无虚线则回正直行防弧偏 */
    dash_glide = ctx->lost.search_active &&
                 (in_dash || post_turn || (ctx->last_error >= -100 && ctx->last_error <= 100)) &&
                 lost_ms >= TRACK_DASH_GLIDE_MIN_MS &&
                 (lost_ms < TRACK_DASH_GLIDE_MAX_MS ||
                  (ctx->last_error >= -TRACK_ERR_DASH_MAX &&
                   ctx->last_error <= TRACK_ERR_DASH_MAX));

    if (ctx->lost.pivot_phase == 0u && !dash_glide)
    {
      err = (pdir == TRACK_DIR_LEFT) ? -200 : 200;
    }
    else if (dash_glide && lost_ms >= TRACK_DASH_GLIDE_MAX_MS)
    {
      err = 0;
    }
    else
    {
      err = (pdir == TRACK_DIR_LEFT) ? -60 : 60;
    }
  }
  else
  {
    /* 超过常规虚线间隙进入长空白直行段时回正偏差为 0，走直线 */
    err = ((uint32_t)(now_ms - ctx->lost.lost_since_ms) >= TRACK_DEADEND_WHITE_MS)
            ? 0 : ctx->last_error;
  }

  ctx->is_lost    = 1u;
  ctx->is_stopped = 0u;
  return err;
}

/* 触发条件见 FindLine 阶段 E。此处每次调用只推进当前阶段，随即交还主循环。
 * 倒车后先扫一侧，再视超时情况翻向。每次换阶段都重设阶段起点。
 * skip_ms 内仍在运动，只暂缓接受回中结果，避免把刚穿过的断头线当作出口。
 * 扫到窄中线后先按线给差速，连续确认才退出恢复；第二侧也超时就停车。 */
void TrackState_StepDeadend(TrackContext_t *ctx, uint8_t raw_ir, uint32_t now_ms)
{
  uint32_t elapsed  = (uint32_t)(now_ms - ctx->lost.deadend_since_ms);
  int16_t  left_pwm = 0;
  int16_t  right_pwm = 0;
  int16_t  err      = 0;

  ctx->raw_ir     = raw_ir;
  ctx->used_ir    = raw_ir;
  ctx->is_cross   = 0u;
  ctx->is_lost    = (raw_ir == 0u) ? 1u : 0u;
  ctx->is_stopped = 0u;

  /* 阶段 1：倒回十字中心 */
  if (ctx->lost.deadend_phase == (uint8_t)DEADEND_REV)
  {
    if (elapsed >= TRACK_DEADEND_REV_MS)
    {
      ctx->lost.deadend_phase    = (uint8_t)DEADEND_SWEEP1;
      ctx->lost.deadend_since_ms = now_ms;
      ctx->turn.center_cnt       = 0u;
      elapsed                    = 0u;
    }
    else
    {
      left_pwm = right_pwm = TRACK_DEADEND_REV_PWM;
    }
  }

  /* 阶段 2/3：先扫优先侧，若超时未见窄线则对称翻向扫另一侧 */
  if (ctx->lost.deadend_phase >= (uint8_t)DEADEND_SWEEP1)
  {
    uint32_t skip_ms = (ctx->lost.deadend_phase == (uint8_t)DEADEND_SWEEP1)
                         ? TRACK_DEADEND_SKIP1_MS : TRACK_DEADEND_SKIP2_MS;
    uint32_t max_ms  = (ctx->lost.deadend_phase == (uint8_t)DEADEND_SWEEP1)
                         ? ((elapsed >= skip_ms && raw_ir != 0u)
                              ? (uint32_t)(TRACK_DEADEND_SWEEP1_MS + TRACK_DEADEND_SWEEP1_EXT)
                              : (uint32_t)TRACK_DEADEND_SWEEP1_MS)
                         : (uint32_t)TRACK_DEADEND_SWEEP2_MS;
    uint8_t  centered = ((raw_ir & IR_BIT_M) != 0u) &&
                        ((raw_ir & (IR_BIT_L1 | IR_BIT_R1)) == 0u) &&
                        (raw_ir != (IR_BIT_L2 | IR_BIT_M | IR_BIT_R2));
    uint8_t  lead_bit = (ctx->lost.deadend_dir == TRACK_DIR_LEFT) ? IR_BIT_L1 : IR_BIT_R1;
    uint8_t  opp_bit  = (ctx->lost.deadend_dir == TRACK_DIR_LEFT) ? IR_BIT_R1 : IR_BIT_L1;

    if (elapsed >= max_ms)
    {
      if (ctx->lost.deadend_phase == (uint8_t)DEADEND_SWEEP1)
      {
        ctx->lost.deadend_phase    = (uint8_t)DEADEND_SWEEP2;
        ctx->lost.deadend_dir      = (ctx->lost.deadend_dir == TRACK_DIR_LEFT)
                                       ? TRACK_DIR_RIGHT : TRACK_DIR_LEFT;
        ctx->lost.deadend_since_ms = now_ms;
        ctx->turn.center_cnt       = 0u;
        elapsed                    = 0u;
        skip_ms                    = TRACK_DEADEND_SKIP2_MS;
        lead_bit = (ctx->lost.deadend_dir == TRACK_DIR_LEFT) ? IR_BIT_L1 : IR_BIT_R1;
        opp_bit  = (ctx->lost.deadend_dir == TRACK_DIR_LEFT) ? IR_BIT_R1 : IR_BIT_L1;
      }
      else
      {
        TrackMotor_StopAll(ctx, (ctx->lost.deadend_dir == TRACK_DIR_LEFT) ? -200 : 200);
        return;
      }
    }

    if (elapsed >= skip_ms && centered)
    {
      err = TrackSensor_CalcError(ctx, raw_ir, now_ms);
      TrackMotor_SteerCurve(ctx, err, 0u, &left_pwm, &right_pwm);
      if (++ctx->turn.center_cnt >= TRACK_CENTER_FRAMES)
      {
        ctx->lost.deadend_phase = (uint8_t)DEADEND_OFF;
        ctx->turn.center_cnt    = 0u;
        ctx->last_error         = err;
      }
    }
    else
    {
      int16_t outer = TRACK_PWM_LOCK_OUTER;
      int16_t inner = (elapsed >= skip_ms && (raw_ir & lead_bit) != 0u && (raw_ir & opp_bit) == 0u)
                        ? TRACK_PWM_EDGE_INNER : TRACK_PWM_LOCK_INNER;
      ctx->turn.center_cnt = 0u;
      err       = (ctx->lost.deadend_dir == TRACK_DIR_LEFT) ? -200 : 200;
      left_pwm  = (ctx->lost.deadend_dir == TRACK_DIR_LEFT) ? inner : outer;
      right_pwm = (ctx->lost.deadend_dir == TRACK_DIR_LEFT) ? outer : inner;
    }
  }

  ctx->error                 = err;
  ctx->left_pwm              = left_pwm;
  ctx->right_pwm             = right_pwm;
  ctx->cross.prev_confirm_cnt = ctx->cross.confirm_cnt;
  Motor_SetSpeed(left_pwm, right_pwm);
}
