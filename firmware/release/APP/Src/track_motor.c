#include "track_motor.h"
#include "track_config.h"
#include "bsp_ir.h"
#include "bsp_motor.h"

/*
 * 读输出时区分三种量。error 是要向哪边修正、修正多大；PWM 是给驱动器的
 * 有符号指令；轮速是车轮实际转动的快慢。本控制器按偏差和状态选固定档位。
 * clamp_pwm 只用于部分正向档位的计算。若给所有指令都套这个下限，
 * 停车的 0 和反转的负数也会被抬到 +300，下面直接赋值的分支有意保留原符号。
 */
static int16_t clamp_pwm(int32_t value)
{
  if (value < TRACK_PWM_MIN) return TRACK_PWM_MIN;
  if (value > TRACK_PWM_MAX) return TRACK_PWM_MAX;
  return (int16_t)value;
}

/* 持续压在同侧外沿（|err| >= 150）超时检测；连续 3 帧回到内路清零计时 */
static uint8_t check_edge_timeout(TrackContext_t *ctx, uint32_t now_ms, int16_t err)
{
  uint8_t side = (err < 0) ? TRACK_DIR_LEFT : TRACK_DIR_RIGHT;

  if (err <= -150 || err >= 150)
  {
    if (side != ctx->guard.far_side) ctx->guard.far_since_ms = now_ms;
    ctx->guard.far_side        = side;
    ctx->guard.far_back_frames = 0u;
  }
  else if (ctx->guard.far_side != TRACK_DIR_NONE &&
           ++ctx->guard.far_back_frames >= TRACK_CENTER_FRAMES)
  {
    ctx->guard.far_side = TRACK_DIR_NONE;
  }

  return (ctx->guard.far_side != TRACK_DIR_NONE &&
          (uint32_t)(now_ms - ctx->guard.far_since_ms) >= TRACK_CURVE_EDGE_MAX_MS)
           ? 1u : 0u;
}

void TrackMotor_StopAll(TrackContext_t *ctx, int16_t error)
{
  ctx->turn.lock_dir      = TRACK_DIR_NONE;
  ctx->turn.cand_dir      = TRACK_DIR_NONE;
  ctx->turn.outer_dir     = TRACK_DIR_NONE;
  ctx->turn.outer_cnt     = 0u;
  ctx->turn.band_dir        = TRACK_DIR_NONE;
  ctx->turn.band_cnt        = 0u;
  ctx->turn.band_center_cnt = 0u;
  ctx->turn.band_mild_dir   = TRACK_DIR_NONE;
  ctx->turn.band_mild_cnt   = 0u;
  ctx->turn.dash_active     = 0u;
  ctx->turn.last_turn_dir   = TRACK_DIR_NONE;
  ctx->turn.saw_lead_edge = 0u;
  ctx->turn.passed_center = 0u;
  ctx->turn.from_unlock   = 0u;
  ctx->turn.opp_cnt       = 0u;
  ctx->turn.center_cnt    = 0u;
  ctx->turn.edge_cnt      = 0u;

  ctx->lost.search_active = 0u;
  ctx->lost.search_dir    = TRACK_DIR_NONE;
  ctx->lost.deadend_phase = (uint8_t)DEADEND_OFF;
  ctx->lost.deadend_dir   = TRACK_DIR_NONE;

  ctx->cross.confirm_cnt      = 0u;
  ctx->cross.prev_confirm_cnt = 0u;
  ctx->cross.oblique_side     = TRACK_DIR_NONE;
  ctx->cross.oblique_frames   = 0u;

  ctx->acute.bend_dir      = TRACK_DIR_NONE;
  ctx->acute.apex_locked   = 0u;
  ctx->acute.apex_full_cnt = 0u;
  ctx->acute.split_dir     = TRACK_DIR_NONE;
  ctx->acute.split_cnt     = 0u;
  ctx->acute.vote_split    = 0u;

  ctx->seen_any_line = 0u;
  ctx->is_lost       = 1u;
  ctx->is_stopped    = 1u;
  ctx->is_cross      = 0u;
  ctx->error         = error;
  ctx->left_pwm      = 0;
  ctx->right_pwm     = 0;

  Motor_Stop();
}

/*
 * 普通弯道固定差速档查表（完全左右对称）：
 *   - 见线偏离 |err| >= 150  -> 700 / 0   （强收弯，内轮不反转）
 *   - 见线偏离 |err| >= 100  -> 700 / 250 （内路偏线快速拉回）
 *   - 见线轻偏 |err| == 50   -> 525 / 275 （克服横滑静摩擦拉回中线）
 *   - 过路口/回线/前探(gentle 或全白) -> 475 / 325 或直行 400 / 400
 */
void TrackMotor_SteerCurve(const TrackContext_t *ctx, int16_t error, uint8_t gentle,
                           int16_t *left_pwm, int16_t *right_pwm)
{
  int16_t abs_err = (error < 0) ? (int16_t)(-error) : error;
  int16_t fast_pwm;
  int16_t slow_pwm;

  if (ctx->turn.lock_dir == TRACK_DIR_NONE && ctx->used_ir != 0u && abs_err >= 100)
  {
    fast_pwm = (abs_err >= 150) ? TRACK_PWM_OUTER_FAST : TRACK_PWM_INNER_FAST;
    slow_pwm = (abs_err >= 150) ? TRACK_PWM_OUTER_SLOW : TRACK_PWM_INNER_SLOW;
  }
  else if (!gentle && ctx->turn.lock_dir == TRACK_DIR_NONE &&
           ctx->used_ir != 0u && abs_err == 50)
  {
    fast_pwm = TRACK_PWM_SLIGHT_FAST;
    slow_pwm = TRACK_PWM_SLIGHT_SLOW;
  }
  else
  {
    int16_t delta = (abs_err != 0) ? TRACK_PWM_GENTLE_STEP : 0;
    fast_pwm = clamp_pwm((int32_t)TRACK_PWM_BASE + delta);
    slow_pwm = (int16_t)(TRACK_PWM_BASE - delta);
    if (ctx->turn.lock_dir != TRACK_DIR_NONE || ctx->used_ir == 0u)
    {
      slow_pwm = clamp_pwm(slow_pwm);
    }
  }

  /* 调用者传来 &left_pwm 和 &right_pwm，通过指针一次写回两个结果。
   * 同一组快慢档只需交换左右。右修正时左轮在弯外，应当更快。
   * 普通轻偏 0x06 → +50 → 左 525、右 275；镜像 0x0C → -50 → 左 275、右 525。
   * 路口若带 +50 入弯偏向，gentle=1 跳过普通轻偏档，改用 400±75。 */
  *left_pwm  = (error < 0) ? slow_pwm : fast_pwm;
  *right_pwm = (error < 0) ? fast_pwm : slow_pwm;
}

void TrackMotor_Drive(TrackContext_t *ctx, uint8_t ir, int16_t error,
                      uint8_t is_cross, uint32_t now_ms)
{
  int16_t left_pwm;
  int16_t right_pwm;
  uint8_t is_sharp;

  /* 先检查能否继续运动，再计算左右指令。is_cross 是本次判路结果，
   * ctx->is_cross 到函数末尾才更新，所以此处可用它判断上一帧是否在横穿。
   * 连续横穿时只在第一帧记起点，后续不会每帧重新开始计时。 */
  /* 1. 连续横穿超时停机（兼作抬车悬空全黑 300ms 快速停机） */
  if (is_cross)
  {
    if (!ctx->is_cross) ctx->cross.hold_start_ms = now_ms;
    if ((uint32_t)(now_ms - ctx->cross.hold_start_ms) >= TRACK_CROSS_MAX_MS)
    {
      TrackMotor_StopAll(ctx, error);
      return;
    }
  }

  /* 2. 锐角专属总保护超时停机 */
  if (ctx->acute.total_limit_ms != 0u &&
      (uint32_t)(now_ms - ctx->acute.start_ms) >= ctx->acute.total_limit_ms)
  {
    TrackMotor_StopAll(ctx, error);
    return;
  }

  /* 3. 判断是否进入急转档，并检查长时间压外沿保护 */
  /* 两组条件必须同时满足。即使已有方向锁，偏差降到 ±175 或 0 时也会
   * 退出急转档，允许回中；反过来，偏差达到 ±200 也要有锁向、失线或
   * 持续单外路等依据。这样一次短促的边缘触发不会自动要求内轮反转。 */
  is_sharp = (ctx->turn.lock_dir != TRACK_DIR_NONE || ir == 0u ||
              (!is_cross && ctx->turn.edge_cnt >= TRACK_EDGE_CONFIRM_FRAMES)) &&
             (error >= TRACK_ERR_SHARP || error <= -TRACK_ERR_SHARP);

  if (ctx->turn.lock_dir != TRACK_DIR_NONE || ir == 0u || is_cross)
  {
    ctx->guard.far_side        = TRACK_DIR_NONE;
    ctx->guard.far_back_frames = 0u;
  }
  else if (check_edge_timeout(ctx, now_ms, error))
  {
    TrackMotor_StopAll(ctx, error);
    return;
  }

  /* 4. 连续急转超时停机（防卡死原地空磨） */
  if (is_sharp && !is_cross)
  {
    uint32_t sharp_limit = (ctx->acute.total_limit_ms != 0u &&
                            ctx->guard.sharp_since_ms == ctx->acute.start_ms)
                             ? ctx->acute.total_limit_ms : TRACK_SHARP_MAX_MS;
    if (!ctx->guard.sharp_active)
    {
      ctx->guard.sharp_active   = 1u;
      ctx->guard.sharp_since_ms = now_ms;
    }
    else if ((uint32_t)(now_ms - ctx->guard.sharp_since_ms) >= sharp_limit)
    {
      ctx->guard.sharp_active = 0u;
      TrackMotor_StopAll(ctx, error);
      return;
    }
  }
  else
  {
    ctx->guard.sharp_active = 0u;
  }

  /* 5. 记录普通循迹入弯稳定偏向（供弯道十字直行轻偏与选线延续参考） */
  if (ir == 0u || ctx->turn.lock_dir != TRACK_DIR_NONE)
  {
    ctx->cross.entry_bias     = 0;
    ctx->cross.bias_frames    = 0u;
    ctx->cross.entry_edge     = 0u;
    ctx->cross.bias_edge      = 0u;
    ctx->cross.bias_edge_miss = 0u;
  }
  else if (ctx->cross.confirm_cnt == 0u &&
           (ir & (IR_BIT_L2 | IR_BIT_M | IR_BIT_R2)) != (IR_BIT_L2 | IR_BIT_M | IR_BIT_R2))
  {
    int16_t bias = (error < 0) ? -50 : ((error > 0) ? 50 : 0);
    if (ctx->cross.prev_confirm_cnt != 0u || bias == 0 || bias != ctx->cross.entry_bias)
    {
      ctx->cross.bias_frames    = 0u;
      ctx->cross.bias_edge      = 0u;
      ctx->cross.bias_edge_miss = 0u;
    }
    ctx->cross.entry_bias = bias;
    if (bias != 0)
    {
      uint8_t side = (bias < 0) ? IR_BIT_L1 : IR_BIT_R1;
      if (ctx->cross.bias_frames < TRACK_CENTER_FRAMES) ++ctx->cross.bias_frames;
      if ((ir & side) != 0u)
      {
        ctx->cross.bias_edge      = side;
        ctx->cross.bias_edge_miss = 0u;
      }
      else if (ctx->cross.bias_edge != 0u &&
               ++ctx->cross.bias_edge_miss > TRACK_BIAS_EDGE_MISS_MAX)
      {
        ctx->cross.bias_edge      = 0u;
        ctx->cross.bias_edge_miss = 0u;
      }
    }
  }

  /* 6. 分档 PWM 决策（路口直行 / 急转与锁向 / 普通差速） */
  if (is_cross)
  {
    if (ctx->cross.bias_frames >= TRACK_CENTER_FRAMES)
    {
      TrackMotor_SteerCurve(ctx, ctx->cross.entry_bias, 1u, &left_pwm, &right_pwm);
    }
    else
    {
      left_pwm = right_pwm = clamp_pwm(TRACK_PWM_CROSS);
    }
  }
  else if (is_sharp)
  {
    int16_t outer = TRACK_PWM_LOCK_OUTER;
    int16_t inner = (ctx->turn.lock_dir == TRACK_DIR_NONE && ir != 0u)
                      ? TRACK_PWM_EDGE_INNER : TRACK_PWM_LOCK_SOFT_INNER;

    /* 读 3.3 的出弯变化可在此观察 inner。以向右找线、error=+200 为例：
     *   未锁向且仍带出弯记忆，选外 700、内 +50，给内轮很小的正向指令。
     *   普通直角已锁向且无回锁缓冲，后面会选 700/-650，内轮主动反转。
     * +50 可能低于电机起转死区，所以更准确的解释是避免施加反向驱动。 */
    if (ctx->turn.lock_dir == TRACK_DIR_NONE && ir == 0u && ctx->lost.search_active &&
        (ctx->turn.dash_active || ctx->turn.last_turn_dir != TRACK_DIR_NONE ||
         (ctx->last_error >= -100 && ctx->last_error <= 100)))
    {
      /* 虚线白隙前探（含虚线巡航态擦边 03/01 出隙）：内轮保持小正转 50，平稳跨隙不甩尾 */
      outer = TRACK_PWM_PROBE_OUTER;
      inner = TRACK_PWM_PROBE_INNER;
    }

    if (ir == 0u && ctx->turn.lock_dir != TRACK_DIR_NONE)
    {
      uint8_t acute_first = (ctx->acute.total_limit_ms != 0u) &&
                            (ctx->lost.lost_since_ms == ctx->acute.start_ms);
      if (acute_first)
      {
        /* 锐角首次全白：500/-750 原地略后撤快转，满 1 秒外轮再加 75 */
        outer = TRACK_PWM_ACUTE_OUTER;
        inner = TRACK_PWM_ACUTE_INNER;
        if ((uint32_t)(now_ms - ctx->acute.start_ms) >= TRACK_ACUTE_BOOST_MS)
        {
          outer = clamp_pwm((int32_t)outer + TRACK_PWM_ACUTE_BOOST);
        }
      }
      else if (!ctx->turn.from_unlock ||
               (uint32_t)(now_ms - ctx->acute.start_ms) >= TRACK_UNLOCK_REENTRY_MS)
      {
        /* 普通直角锁向全白：立即 700/-650 紧转；解锁回锁前 30ms 保留 -100 缓冲 */
        inner = TRACK_PWM_LOCK_INNER;
      }
    }
    else
    {
      uint32_t edge_hold_ms = (ctx->turn.lock_dir != TRACK_DIR_NONE)
                                ? (uint32_t)(now_ms - ctx->turn.lock_start_ms)
                                : ((ctx->guard.far_side != TRACK_DIR_NONE)
                                     ? (uint32_t)(now_ms - ctx->guard.far_since_ms) : 0u);
      uint8_t on_same_edge = (error > 0 && (ir == IR_BIT_R1 || ir == (IR_BIT_R1 | IR_BIT_R2))) ||
                             (error < 0 && (ir == IR_BIT_L1 || ir == (IR_BIT_L1 | IR_BIT_L2)));

      if (edge_hold_ms >= TRACK_EDGE_BOOST_MS && on_same_edge)
      {
        /* 小半径圆环持续压外沿满 0.5 秒：750/-350 加力收紧转弯半径 */
        outer = clamp_pwm((int32_t)outer + TRACK_PWM_EDGE_BOOST_ADD);
        inner = TRACK_PWM_EDGE_INNER;
      }
      else if (ctx->turn.lock_dir != TRACK_DIR_NONE && ir != 0u)
      {
        /* 锁向见线回正阶段：600/-650 微后撤紧转对正，防止低电滑出短尾 */
        outer = TRACK_PWM_LOCK_ALIGN_OUTER;
        inner = TRACK_PWM_LOCK_ALIGN_INNER;
      }
    }

    if (error < 0)
    {
      left_pwm  = inner;
      right_pwm = outer;
    }
    else
    {
      left_pwm  = outer;
      right_pwm = inner;
    }
  }
  else
  {
    TrackMotor_SteerCurve(ctx, error, 0u, &left_pwm, &right_pwm);
  }

  /* 7. 起步提速窗：仅首段纯中线 0x04 且未偏离时输出 600/600 快速起步，退出后本趟不再触发 */
  if (ctx->launch_active)
  {
    if ((uint32_t)(now_ms - ctx->launch_start_ms) >= TRACK_LAUNCH_MS ||
        ctx->raw_ir != IR_BIT_M || ir != IR_BIT_M ||
        is_cross || ctx->turn.lock_dir != TRACK_DIR_NONE || error != 0)
    {
      ctx->launch_active = 0u;
    }
    else
    {
      left_pwm = right_pwm = TRACK_PWM_LAUNCH;
    }
  }

  /* 这里保存的是起步覆盖之后的最终指令。若读到 error=0，也要查 launch_active
   * 和 is_cross 才知道为何选 600/600、420/420 或普通的 400/400。
   * 接下来进入 BSP/Src/bsp_motor.c，查看正负号和绝对值怎样映射到硬件。 */
  ctx->is_cross               = is_cross;
  ctx->error                  = error;
  ctx->left_pwm               = left_pwm;
  ctx->right_pwm              = right_pwm;
  ctx->cross.prev_confirm_cnt = ctx->cross.confirm_cnt;

  Motor_SetSpeed(left_pwm, right_pwm);
}
