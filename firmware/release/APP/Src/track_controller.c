#include "track_controller.h"
#include "track_config.h"
#include "track_sensor.h"
#include "track_state.h"
#include "track_motor.h"
#include "bsp_ir.h"
#include "bsp_motor.h"
#include <string.h>

/*
 * 初读时先认清三个层次：
 *   s_car（app_car.c）保存待机、对线和发车信息，跨趟保留发车次数。
 *   s_ctx 保存这一趟的循迹历史，发车时由 TrackCtrl_Init 整体清零。
 *   TrackCtrl_Step 中的局部变量只描述本次调用，返回后要沿用的值写回 s_ctx。
 * 下游函数收到的 &s_ctx 是同一块内存的地址。读到 ctx->turn.lock_dir 被赋值时，
 * 可直接回到本文件看下一步怎样使用更新后的锁向。字段含义见 track_types.h。
 */
static TrackContext_t s_ctx;

void TrackCtrl_Init(uint32_t now_ms)
{
  memset(&s_ctx, 0, sizeof(s_ctx));
  s_ctx.launch_active   = 1u;
  s_ctx.launch_start_ms = now_ms;
  Motor_Stop();
}

const TrackContext_t *TrackCtrl_GetContext(void)
{
  return &s_ctx;
}

/*
 * 循迹主控制流水线（每 10ms 执行一帧）：
 *   步骤 1：采样五路红外，若距上一帧间隔断档则清空短时连续计数器；
 *   步骤 2：若处于尽头十字倒车扫线阶段，交由尽头恢复子状态机接管；
 *   步骤 3：过滤孤立杂点、屏蔽弯道横穿残余与找线期间对侧单帧毛刺；
 *   步骤 4：有线走 TrackState_FollowLine，全白走 TrackState_FindLine；
 *   步骤 5：交由 TrackMotor_Drive 检查超时保护、查表输出左右轮 PWM。
 */
void TrackCtrl_Step(uint32_t now_ms)
{
  /* 一帧中同时要用“刚刚看见什么”和“丢线前最后看见什么”。
   * 先保留两份上帧数据，再采本帧，防止写回 s_ctx 时覆盖了入白前的证据。
   * is_gap 表示两次调用相隔超过 20 ms。与路面上的白隙是两个独立概念。 */
  uint8_t prev_raw_ir  = s_ctx.raw_ir;
  uint8_t prev_used_ir = s_ctx.used_ir;
  uint8_t raw_ir       = IR_ReadBitmap();
  uint8_t ir           = raw_ir;
  uint8_t is_gap       = ((uint32_t)(now_ms - s_ctx.prev_step_ms) > (2u * TRACK_LOOP_MS)) ? 1u : 0u;
  uint8_t is_cross     = 0u;
  int16_t error;

  /* 采样时间断档（例如新一趟首帧）时清空连续帧计数，避免跨段误累积 */
  if (is_gap)
  {
    s_ctx.cross.entry_bias     = 0;
    s_ctx.cross.last_bias      = 0;
    s_ctx.cross.bias_frames    = 0u;
    s_ctx.cross.entry_edge     = 0u;
    s_ctx.cross.bias_edge      = 0u;
    s_ctx.cross.bias_edge_miss = 0u;
    s_ctx.cross.exit_frames    = 0u;
    s_ctx.cross.entry_dir      = TRACK_DIR_NONE;
    s_ctx.cross.oblique_side   = TRACK_DIR_NONE;
    s_ctx.cross.oblique_frames = 0u;
    s_ctx.cross.confirm_cnt    = 0u;

    s_ctx.lost.deadend_phase   = (uint8_t)DEADEND_OFF;
    s_ctx.lost.deadend_dir     = TRACK_DIR_NONE;
    s_ctx.seen_any_line        = 0u;

    s_ctx.acute.bend_dir       = TRACK_DIR_NONE;
    s_ctx.acute.apex_locked    = 0u;
    s_ctx.acute.apex_full_cnt  = 0u;
    s_ctx.acute.split_dir      = TRACK_DIR_NONE;
    s_ctx.acute.split_cnt      = 0u;
    s_ctx.acute.vote_bits      = 0u;
    s_ctx.acute.vote_split     = 0u;
    s_ctx.acute.recent_side    = 0u;

    s_ctx.turn.outer_dir       = TRACK_DIR_NONE;
    s_ctx.turn.outer_cnt       = 0u;
    s_ctx.turn.band_dir        = TRACK_DIR_NONE;
    s_ctx.turn.band_cnt        = 0u;
    s_ctx.turn.band_center_cnt = 0u;
    s_ctx.turn.band_mild_dir   = TRACK_DIR_NONE;
    s_ctx.turn.band_mild_cnt   = 0u;
    s_ctx.turn.dash_active     = 0u;
    s_ctx.turn.last_turn_dir   = TRACK_DIR_NONE;
    s_ctx.turn.saw_lead_edge   = 0u;
    s_ctx.turn.passed_center   = 0u;
    s_ctx.turn.from_unlock     = 0u;
    s_ctx.turn.opp_cnt         = 0u;
    s_ctx.turn.edge_cnt        = 0u;
    s_ctx.turn.center_cnt      = 0u;
    s_ctx.turn.forward_hold    = 0u;
  }

  /* 离开路口出口屏蔽窗的瞬间清空窗内累积的投票与入弯方向 */
  if (s_ctx.cross.guard_active &&
      (uint32_t)(s_ctx.prev_step_ms - s_ctx.cross.last_cross_ms) <= TRACK_AFTER_CROSS_MS &&
      (uint32_t)(now_ms - s_ctx.cross.last_cross_ms) > TRACK_AFTER_CROSS_MS)
  {
    s_ctx.acute.vote_bits = 0u;
    s_ctx.acute.bend_dir  = TRACK_DIR_NONE;
    s_ctx.cross.entry_dir = TRACK_DIR_NONE;
  }
  s_ctx.prev_step_ms = now_ms;

  /* 尽头十字对称倒车扫线接管 */
  if (!s_ctx.is_stopped && s_ctx.lost.deadend_phase != (uint8_t)DEADEND_OFF)
  {
    TrackState_StepDeadend(&s_ctx, raw_ir, now_ms);
    return;
  }

  /* 未锁向时检测弯道斜横穿，并过滤孤立杂点 */
  if (!s_ctx.is_stopped && s_ctx.turn.lock_dir == TRACK_DIR_NONE)
  {
    /* 斜穿判断依赖横线两侧探头出现的先后，须先看完整位图。
     * 随后 SelectLine 可去掉孤立端。若先过滤，可能已经丢掉判断斜穿的那一位。 */
    TrackState_CheckObliqueCross(&s_ctx, raw_ir, now_ms);
    ir = TrackSensor_SelectLine(&s_ctx, raw_ir, prev_used_ir);
  }

  /* 弯道横穿屏蔽窗内未回中前，仅屏蔽纯对侧外伸残余（不含 M），避免 X 路口主线 1C/07 被误掩锁死 */
  if (!s_ctx.is_stopped && s_ctx.turn.lock_dir == TRACK_DIR_NONE &&
      s_ctx.cross.entry_dir != TRACK_DIR_NONE &&
      TrackSensor_InCrossGuard(&s_ctx, now_ms))
  {
    uint8_t opp_left  = (raw_ir == IR_BIT_L1 || raw_ir == (IR_BIT_L1 | IR_BIT_L2));
    uint8_t opp_right = (raw_ir == IR_BIT_R1 || raw_ir == (IR_BIT_R1 | IR_BIT_R2));
    if ((s_ctx.cross.entry_dir == TRACK_DIR_LEFT  && opp_right) ||
        (s_ctx.cross.entry_dir == TRACK_DIR_RIGHT && opp_left))
    {
      ir = 0u;
    }
  }

  /* 丢线找线期间忽略对侧最外路单帧毛刺（连续第二帧才采纳） */
  if (s_ctx.lost.lost_active && !s_ctx.is_stopped && (is_gap || raw_ir != s_ctx.raw_ir))
  {
    uint8_t dir = (s_ctx.turn.lock_dir != TRACK_DIR_NONE) ? s_ctx.turn.lock_dir
                                                          : s_ctx.lost.search_dir;
    if ((dir == TRACK_DIR_LEFT && raw_ir == IR_BIT_R1) ||
        (dir == TRACK_DIR_RIGHT && raw_ir == IR_BIT_L1))
    {
      ir = 0u;
    }
  }

  /* 在这里同时观察 raw_ir 和 ir 最容易理解选线。比如左弯穿过横线，
   * 仍处于出口保护期时，原始 0x03 可能来自右侧横条，最终 ir 可为 0。
   * 因此走 FindLine 代表本帧没有可采信的线，五个引脚仍可能有高电平。 */
  s_ctx.raw_ir  = raw_ir;
  s_ctx.used_ir = ir;

  /* 已保护停机：保持电机关闭，等待上层重新发车 */
  if (s_ctx.is_stopped)
  {
    s_ctx.guard.sharp_active = 0u;
    Motor_Stop();
    return;
  }

  /* 连续 4 帧纯中线 0x04 清除旧侧带记忆；记录同侧轻偏(06/0C)连续帧数供 FindLine 区分直道虚线与锐角/直角 */
  if (ir == IR_BIT_M)
  {
    if (s_ctx.turn.band_center_cnt < 4u) ++s_ctx.turn.band_center_cnt;
    if (s_ctx.turn.band_center_cnt >= 4u)
    {
      s_ctx.turn.band_dir = TRACK_DIR_NONE;
      s_ctx.turn.band_cnt = 0u;
    }
    s_ctx.turn.band_mild_dir = TRACK_DIR_NONE;
    s_ctx.turn.band_mild_cnt = 0u;
  }
  else if (ir == (IR_BIT_M | IR_BIT_R2) || ir == (IR_BIT_L2 | IR_BIT_M))
  {
    uint8_t mdir = (ir == (IR_BIT_M | IR_BIT_R2)) ? TRACK_DIR_RIGHT : TRACK_DIR_LEFT;
    s_ctx.turn.band_center_cnt = 0u;
    if (mdir != s_ctx.turn.band_mild_dir)
    {
      s_ctx.turn.band_mild_dir = mdir;
      s_ctx.turn.band_mild_cnt = 1u;
    }
    else if (s_ctx.turn.band_mild_cnt < 20u)
    {
      ++s_ctx.turn.band_mild_cnt;
    }
  }
  else if ((ir == IR_BIT_R2 && s_ctx.turn.band_mild_dir == TRACK_DIR_RIGHT &&
            s_ctx.turn.band_mild_cnt >= 3u) ||
           (ir == IR_BIT_L2 && s_ctx.turn.band_mild_dir == TRACK_DIR_LEFT &&
            s_ctx.turn.band_mild_cnt >= 3u))
  {
    /* 同侧 06/0C>=3 帧紧接同侧单内路 02/08：保持 band_mild_cnt 供紧随的 00 判为直道末虚线 */
    s_ctx.turn.band_center_cnt = 0u;
  }
  else
  {
    s_ctx.turn.band_center_cnt = 0u;
    if (ir != 0u)
    {
      s_ctx.turn.band_mild_dir = TRACK_DIR_NONE;
      s_ctx.turn.band_mild_cnt = 0u;
    }
  }

  /* 第一次读代码，可先假设稳定循迹、无特殊路况、采到 0x06。
   * FollowLine 通过返回值给出偏差 +50，通过 &is_cross 这个输出参数写回 0。
   * Drive 据此选 525/275。再次进入本函数时，刚存的 0x06 成为 prev_used_ir。
   * 改看 ir=0 的情况时，沿 FindLine 追踪 last_error、search_dir、lock_dir。
   * 尽头恢复分支自行写电机后立即 return，避免同一帧又被普通 Drive 覆盖。 */
  /* 核心决策分流：见线循迹 vs 全白找线 */
  if (ir != 0u)
  {
    error = TrackState_FollowLine(&s_ctx, raw_ir, ir, now_ms, &is_cross);
  }
  else
  {
    error = TrackState_FindLine(&s_ctx, prev_raw_ir, prev_used_ir, now_ms);
    if (s_ctx.lost.deadend_phase != (uint8_t)DEADEND_OFF)
    {
      TrackState_StepDeadend(&s_ctx, raw_ir, now_ms);
      return;
    }
  }

  if (s_ctx.turn.lock_dir == TRACK_DIR_NONE)
  {
    s_ctx.acute.total_limit_ms = 0u;
  }

  /* 两个判路函数都可能因超时调用 StopAll 并返回 0。只有未停车时，
   * 误差 0 才能交给 Drive 解释为直行，否则会在刚触发保护时重新给油。 */
  if (!s_ctx.is_stopped)
  {
    TrackMotor_Drive(&s_ctx, ir, error, is_cross, now_ms);
  }
}
