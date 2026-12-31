#include "track_sensor.h"
#include "track_config.h"
#include "bsp_ir.h"

/* 五路探头由左到右的位置权重（L1=-2, L2=-1, M=0, R2=+1, R1=+2） */
static const int8_t s_sensor_weight[TRACK_IR_COUNT] = {-2, -1, 0, 1, 2};

/* 这里的“侧带”只接受四种形状。0x07=00111 与 0x1C=11100 互为镜像，
 * 0x0F=01111 与 0x1E=11110 互为镜像。它们都只碰到一个最外探头。
 * 对比 0x15=10101，同样有三路黑，却横跨左右两端，需要交给路口逻辑判断。 */
uint8_t TrackSensor_IsSideBand(uint8_t ir)
{
  const uint8_t right_band = IR_BIT_M | IR_BIT_R2 | IR_BIT_R1;
  const uint8_t left_band  = IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M;

  return (ir == right_band || ir == (right_band | IR_BIT_L2) ||
          ir == left_band  || ir == (left_band  | IR_BIT_R2)) ? 1u : 0u;
}

/* guard_active 记录曾经进入保护；实际生效还要同时满足未确认出口、没有超时。
 * 判断某一帧是否限幅时，应看本函数的返回值，单独看 guard_active 容易误读。 */
uint8_t TrackSensor_InCrossGuard(const TrackContext_t *ctx, uint32_t now_ms)
{
  return (ctx->cross.guard_active && !ctx->cross.exit_confirmed &&
          (uint32_t)(now_ms - ctx->cross.last_cross_ms) <= (uint32_t)TRACK_AFTER_CROSS_MS)
           ? 1u : 0u;
}

/*
 * 选线过滤（仅在未锁向时调用）：
 * 弯道十字或相邻折线靠近时，可能出现中间夹着白点的分裂读数（如 00101 / 10100 / 11001）。
 * 根据上一帧实际跟踪位置与入弯偏向，保留真正的行进主线，过滤对侧孤立杂点。
 */
uint8_t TrackSensor_SelectLine(TrackContext_t *ctx, uint8_t raw_ir, uint8_t prev_used_ir)
{
  const uint8_t left_pair  = IR_BIT_L1 | IR_BIT_L2;
  const uint8_t right_pair = IR_BIT_R1 | IR_BIT_R2;
  const uint8_t both_ends  = IR_BIT_L1 | IR_BIT_R1;

  /* 1. 横穿入口记录：两端同黑且中间为黑(或四路 1B 弯道横穿)时记下入弯侧；出口中间变白时沿用原侧色带 */
  if ((raw_ir & both_ends) != both_ends)
  {
    ctx->cross.entry_edge = 0u;
  }
  else if ((raw_ir & IR_BIT_M) != 0u ||
           (raw_ir == (left_pair | right_pair) && ctx->cross.entry_edge == 0u &&
            ctx->cross.bias_frames >= TRACK_CENTER_FRAMES))
  {
    if (ctx->cross.prev_confirm_cnt == 0u && ctx->cross.entry_edge == 0u)
    {
      uint8_t side = (ctx->cross.entry_bias < 0) ? IR_BIT_L1 : IR_BIT_R1;
      ctx->cross.entry_edge = (ctx->cross.bias_frames >= TRACK_CENTER_FRAMES)
                                ? (uint8_t)((prev_used_ir | ctx->cross.bias_edge) & side)
                                : 0u;
    }
  }
  else if (ctx->cross.entry_edge != 0u)
  {
    return (uint8_t)(raw_ir & ((ctx->cross.entry_edge == IR_BIT_L1) ? left_pair : right_pair));
  }

  /* 2. 中间与单侧最外同时见黑（00101 / 10100）：按上一帧延续性二选一 */
  /* 例：0x05=00101，M 和 R1 黑，夹在中间的 R2 却是白。
   * 直接取平均会给出 +100，仿佛黑线正好压在 R2。这里先问上一帧跟的是哪条线：
   * 上一帧 0x03 时沿用 R1，上一帧 0x04 时沿用 M。下面是相同思路的左侧分支。 */
  if (raw_ir == (IR_BIT_M | IR_BIT_R1))
  {
    uint8_t was_right = (prev_used_ir == IR_BIT_R1 || prev_used_ir == right_pair ||
                         prev_used_ir == (right_pair | IR_BIT_M));
    return was_right ? IR_BIT_R1 : IR_BIT_M;
  }
  if (raw_ir == (IR_BIT_M | IR_BIT_L1))
  {
    uint8_t was_left = (prev_used_ir == IR_BIT_L1 || prev_used_ir == left_pair ||
                        prev_used_ir == (left_pair | IR_BIT_M));
    return was_left ? IR_BIT_L1 : IR_BIT_M;
  }

  /* 3. 仅最左与最右同时见黑（10001）：已有稳定入弯偏向且上一帧在同侧时沿用该侧 */
  if (raw_ir == both_ends && ctx->cross.prev_confirm_cnt == 0u &&
      ctx->cross.bias_frames >= TRACK_CENTER_FRAMES)
  {
    uint8_t side = (ctx->cross.entry_bias < 0) ? IR_BIT_L1 : IR_BIT_R1;
    if ((prev_used_ir & side) != 0u)
    {
      return side;
    }
  }

  /* 4. 一侧两路相邻黑 + 对侧孤立最外黑（11001 / 01101 / 10011 / 10110）：
   *    常规过滤掉孤立端；仅在稳定偏同侧且持续见外沿时保留该孤立端。 */
  {
    uint8_t isolated = 0u;
    if (raw_ir == (left_pair | IR_BIT_R1) || raw_ir == (IR_BIT_L2 | IR_BIT_M | IR_BIT_R1))
    {
      isolated = IR_BIT_R1;
    }
    else if (raw_ir == (right_pair | IR_BIT_L1) || raw_ir == (IR_BIT_M | IR_BIT_R2 | IR_BIT_L1))
    {
      isolated = IR_BIT_L1;
    }

    if (isolated != 0u)
    {
      uint8_t bias_edge = (ctx->cross.entry_bias < 0) ? IR_BIT_L1 : IR_BIT_R1;
      if (ctx->cross.prev_confirm_cnt == 0u &&
          ctx->cross.bias_frames >= TRACK_CENTER_FRAMES &&
          (prev_used_ir & isolated) != 0u && isolated == bias_edge)
      {
        return isolated;
      }
      /* 上面的形状匹配已保证 isolated 这一位为 1。此时异或只会清除它，
       * 例如 11001 ^ 00001 = 11000，留下左侧相邻的两个有效点。 */
      return (uint8_t)(raw_ir ^ isolated);
    }
  }

  return raw_ir;
}

/*
 * 每相邻两探头相差 100 个偏差单位。先乘 100 再做整数除法，保留半格偏差。
 * i 从 0 到 4，0x10 >> i 依次得到 10、08、04、02、01（十六进制）。
 * 只把压黑探头的权重加入 sum，除数 cnt 是压黑路数。负值表示线在车左侧。
 * 例：00011（R2、R1）得到 (1+2)×100/2 = +150；11000 则为 -150。
 * 例：00110（M=0, R2=+1）-> sum=+1, cnt=2 -> error = +50。
 */
int16_t TrackSensor_CalcError(const TrackContext_t *ctx, uint8_t ir, uint32_t now_ms)
{
  int16_t sum = 0;
  uint8_t cnt = 0u;
  int16_t err;

  for (uint8_t i = 0u; i < TRACK_IR_COUNT; ++i)
  {
    if ((ir & (uint8_t)(IR_BIT_L1 >> i)) != 0u)
    {
      sum = (int16_t)(sum + s_sensor_weight[i]);
      ++cnt;
    }
  }

  err = (cnt != 0u) ? (int16_t)((sum * 100) / (int16_t)cnt) : 0;

  /* 过路口后的出口屏蔽窗内，将偏差限制在 ±100，防止横条残余触发急弯 */
  if (TrackSensor_InCrossGuard(ctx, now_ms))
  {
    if (err > 100) return 100;
    if (err < -100) return -100;
    return err;
  }

  /* 尚未凑满横穿确认帧时先按直行处理，不触发锁向 */
  if (ctx->cross.confirm_cnt != 0u)
  {
    return 0;
  }

  /* 上面算的是几何位置，下面还有控制策略。以 00111 为例，几何偏差为 +100。
   * 未锁向时它是侧带，保留 +100；已锁向时本函数可给 +200。FollowLine 还会
   * 根据投票和解锁状态修正结果。调试时可比较这里的 err 与 Drive 收到的 error。 */
  /* 多路（>=3）压黑且非未锁向斜线色带时，放大至满偏 ±200 */
  if (cnt >= 3u && !(ctx->turn.lock_dir == TRACK_DIR_NONE && TrackSensor_IsSideBand(ir)))
  {
    if (sum > 0) return 200;
    if (sum < 0) return -200;
    return 0;
  }

  return err;
}
