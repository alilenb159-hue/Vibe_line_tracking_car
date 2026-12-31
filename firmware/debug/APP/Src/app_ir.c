#include "app_ir.h"
#include "app_config.h"

/* 单独对每个探头计数，不能把 00100 和 00001 这两个数直接求平均。
 * 数字输出只剩黑或白。进入黑色要较多证据，已为黑色时过半就保持。
 * 这样 5、6 票附近抖动不会反复切换。没有跨帧强制等待，真边沿可当帧响应。 */
IRFrame IR_FilterBurst(IRFilter *history, const IRBurst *burst, uint32_t now)
{
  IRFrame f = {0};
  uint8_t prior = now - history->last_ms <= 2u * TRACK_LOOP_MS ? history->prior : 0;
  f.raw = burst->bits[0];
  for (uint8_t bit = IR_BIT_L1; bit; bit >>= 1)
  {
    unsigned n = 0;
    for (unsigned j=0; j<IR_BURST_N; ++j)
      if (burst->bits[j] & bit) ++n;
    if (n && n < IR_BURST_N) f.mixed |= bit;
    if (n > IR_BURST_N / 2u) f.vote |= bit;
    if (n >= TRACK_IR_ENTER || (prior & f.vote & bit)) f.filtered |= bit;
  }
  history->last_ms = now;
  history->prior = f.filtered;
  return f;
}
