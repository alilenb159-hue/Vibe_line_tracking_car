#ifndef IR_DIAGNOSTICS_H
#define IR_DIAGNOSTICS_H
#include <stdint.h>
#include <string.h>
#include "app_ir.h"
#include "app_config.h"

/* 只由 y 的四段运动使用。所有判据共用原来的 9 次快照。
 * 另一次 PWM 扫描只做相位比较，不投票，不控制电机。 */
#if IR_BURST_N != 9
#error Review the diagnostic thresholds and single-digit vote format
#endif
#define IR_MOVE_CAP  220u  /* 2 秒，每 10 ms 一帧，另留余量 */
enum { IR_TEST_8, IR_TEST_9, IR_TEST_COUNT };

typedef struct {
  uint16_t streak[5], longest[5];
  uint32_t since[5];
  uint16_t span_ms[5]; /* 连续报黑的首末采样时间差，单帧为 0 */
} IRStreak;

typedef struct {
  uint16_t any, black[5], stage[4];
  IRStreak runs;
} IRStrict;

typedef struct {
  uint16_t any, black[5], streak, longest;
  uint16_t stage_any[4], stage_m[4], stage_r1[4];
} IRPhaseStats;

typedef struct {
  IRStreak raw, filtered;
  IRStrict strict[IR_TEST_COUNT];
  uint16_t phase_total[IR_PWM_SLOTS], phase_any[IR_PWM_SLOTS]; /* 原 9 次的实际分布 */
  IRPhaseStats sweep[IR_PWM_SLOTS]; /* 额外扫描，每帧各时段恰好一次 */
  uint16_t max_gap, frames;
  uint8_t votes[IR_MOVE_CAP][5]; /* 每行按 L1 L2 M R2 R1 保存各自的 0~9 票 */
} IRMotion;

static void count_streak(IRStreak *s, uint8_t bits, uint32_t now)
{
  for (unsigned k=0; k<5; ++k)
  {
    if (bits & (IR_BIT_L1 >> k))
    {
      if (!s->streak[k]) s->since[k] = now;
      uint32_t span = now-s->since[k];
      if (span > s->span_ms[k]) s->span_ms[k] = (uint16_t)span;
      if (++s->streak[k] > s->longest[k]) s->longest[k] = s->streak[k];
    }
    else s->streak[k] = 0;
  }
}

/* 同一帧两路同时报黑，any 仍只加 1。8 票和 9 票都不沿用上一帧。 */
static void count_strict(IRStrict *s, unsigned stage, const uint8_t votes[5],
                         unsigned threshold, uint32_t now)
{
  uint8_t bits = 0;
  for (unsigned k=0; k<5; ++k)
    if (votes[k] >= threshold)
    {
      ++s->black[k];
      bits |= (uint8_t)(IR_BIT_L1 >> k);
    }
  if (bits) { ++s->any; ++s->stage[stage]; }
  count_streak(&s->runs, bits, now);
}

/* stage 从 0 开始，依次为起步、直行、左转、恢复直行。
 * 跨动作持续报黑也要计入，只有采样中断才打断连续计数。 */
static int ir_record_motion(IRMotion *m, unsigned stage, uint32_t now, uint32_t gap,
                            const IRBurst *b, const IRFrame *f,
                            const uint8_t slots[IR_PWM_SLOTS])
{
  if (stage >= 4 || m->frames >= IR_MOVE_CAP) return 0;
  int interrupted = m->frames && gap > 2u*TRACK_LOOP_MS;
  if (m->frames && gap > m->max_gap) m->max_gap = (uint16_t)gap;
  if (interrupted)
  {
    memset(m->raw.streak, 0, sizeof m->raw.streak);
    memset(m->filtered.streak, 0, sizeof m->filtered.streak);
    for (unsigned i=0; i<IR_TEST_COUNT; ++i)
      memset(m->strict[i].runs.streak, 0, sizeof m->strict[i].runs.streak);
  }
  count_streak(&m->raw, f->raw, now);
  count_streak(&m->filtered, f->filtered, now);
  uint8_t *votes = m->votes[m->frames];
  for (unsigned j=0; j<IR_BURST_N; ++j)
  {
    ++m->phase_total[b->phase[j]];
    if (b->bits[j]) ++m->phase_any[b->phase[j]];
    for (unsigned k=0; k<5; ++k)
      if (b->bits[j] & (IR_BIT_L1 >> k)) ++votes[k];
  }
  count_strict(&m->strict[IR_TEST_8], stage, votes, 8, now);
  count_strict(&m->strict[IR_TEST_9], stage, votes, 9, now);

  for (unsigned i=0; i<IR_PWM_SLOTS; ++i)
  {
    IRPhaseStats *s = &m->sweep[i];
    if (interrupted || !slots[i]) s->streak = 0;
    if (!slots[i]) continue;
    ++s->any;
    ++s->stage_any[stage];
    if (++s->streak > s->longest) s->longest = s->streak;
    for (unsigned k=0; k<5; ++k)
      if (slots[i] & (IR_BIT_L1 >> k)) ++s->black[k];
    if (slots[i] & IR_BIT_M) ++s->stage_m[stage];
    if (slots[i] & IR_BIT_R1) ++s->stage_r1[stage];
  }
  ++m->frames;
  return 1;
}

/* 各时段的样本总数相同。优先看报黑帧少的，同数时选最长连续报黑更短的。
 * 只有已知全程白底时，才可把这个时段作为候选。 */
static unsigned ir_quiet_slot(const IRMotion *m)
{
  unsigned best = 0;
  for (unsigned i=1; i<IR_PWM_SLOTS; ++i)
  {
    const IRPhaseStats *a = &m->sweep[i], *b = &m->sweep[best];
    if (a->any < b->any || (a->any == b->any && a->longest < b->longest)) best = i;
  }
  return best;
}
#endif
