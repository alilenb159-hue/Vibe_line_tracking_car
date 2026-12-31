#include "test_sel.h"
#include "bsp_debug.h"
#include "bsp_board.h"
#include "bsp_ir.h"
#include "bsp_motor.h"
#include "app_config.h"
#include "app_tracking.h"
#include "app_ir.h"
#include "app_avoidance.h"
#include "bsp_ultrasonic.h"
#include "bsp_servo.h"

/* Keil Lite 的镜像上限为 32 KiB。仅测试层优先减小代码体积，
 * 避免 -O3 把投票、逐路打印等固定次数的循环全部展开。 */
#if defined(__ARMCC_VERSION) && defined(__clang__)
#pragma clang attribute push(__attribute__((minsize)), apply_to=function)
#endif
#include "track_command.h"
#include "motor_cal.h"
#include "ir_diagnostics.h"

/*
 * P4/P5 循迹测试（基础循迹 + 路口直行 / 虚线丢线保持 / 急弯）。
 *
 * 三种状态：
 *   ST_IDLE      默认静默，ion 开启变化打印，ioff 关闭。
 *   ST_COUNTDOWN 发 s<N> 进入 N 秒倒计时（如 s20 = 20 秒后启动；只发 s 默认 5 秒），
 *                每秒打印剩余秒数；这 N 秒用来拔掉 CH340 串口线并离开赛道；
 *                倒计时中发空格可取消。
 *   ST_RUN       每 10ms 循迹，ion 开启实时状态与事件，停车原因始终保留。
 *
 * 串口指令：
 *   m5 / h5 / n5 / u5 / q5 / f5 / g5 / w5 / y5  延时标定，见 motor_cal.h。s20,15 倒计时 20 秒，运行上限 15 秒。
 *   s<N>  ：N 秒后启动，例如发送 "s20" 表示 20 秒后开始；只发 "s" 默认 5 秒
 *            （数字 1~120 秒，超出拒绝；ComTool 里不用加换行）
 *   空格  ：运行中/倒计时中 → 停车回待机（待机中无动作），立即生效
 *   v     ：切换运行态打印周期 200ms ↔ 50ms（调试时看中间帧用）
 *   i     ：待机时停车读红外 15 秒，按控制周期采样，仅串口输出变化，空格提前结束
 *   + / - ：基础速度 ±25（原有运行态微调保留）
 *   l / r ：【仅待机】左/右轮组单独前进 1 秒，用来确认电机左右通道有没有接反
 *            l = 左轮组（车体左侧=车头前进方向的左侧）；r = 右轮组
 *   ?     ：帮助
 *
 * 接收说明：USART1 RXNE 中断收字节，PA10 内部上拉。ComTool 整条发送，
 *   150ms 静默或换行后执行，空格优先取消。待机 show / reset / scan 见 ?。
 *
 * 注意：
 *   - 若发现车朝黑线外侧转（越偏越远离线），先看待机打印的 L1..R1 黑/白是否与实物一致；
 *   - 丢线会按丢线前状态处理：居中→保持直行（虚线，TRACK_DASH_LOST_MS）；偏一侧→原地转向
 *     找线（TRACK_SHARP_LOST_MS）；都超时则停放保护（stopped=1），此时可再发 s<N> 重来。
 */

/* PRINT 管串口显示，LOOP 管电机控制，两个周期相互独立。
 * _MS 表示毫秒，_S 表示秒。ioff 关闭周期显示，仍会执行循迹并保存运行记录。 */
#define TRACK_PRINT_MS       200
#define TRACK_PRINT_FAST_MS  50
#define IDLE_PRINT_MS        300
#define IR_SCAN_MS           15000u
#define COUNTDOWN_DEFAULT_S  5
#define COUNTDOWN_MAX_S      120


enum
{
  ST_IDLE = 0,
  ST_COUNTDOWN,
  ST_RUN
};

static int      s_mode = ST_IDLE;
static MotorCal s_cal;
static uint32_t s_limit_ms; /* 只用于本次循迹，0 沿用原 sN 行为 */
static uint8_t s_next_curve, s_run_curve;
#define TEST_EVT_LIMIT 13u

/* y 白底对照。0 倒计时末秒，1~4 四段运动，5 停车后首秒。
 * raw、vote、filtered 取自同一组采样，首读单独保留，避免两趟车混比。
 * 只有保证全程白底时，这些计数才表示误报。 */
typedef struct {
  uint16_t samples, any_black, black[5];
  uint16_t vote_any, filtered_any, filtered[5];
} IRWindow;

static IRWindow s_white[6];
static IRMotion s_motion;
static IRFilter s_white_filter;
static uint32_t s_white_last, s_white_stop;
static uint8_t s_white_after, s_white_ready, s_white_fault;

static void white_abort(void)
{
  Motor_Stop();
  s_cal.phase = CAL_OFF;
  s_white_after = s_white_ready = 0;
  s_white_fault = 1;
  printf("IRLOG 采样异常，已停车。\r\n");
}

static void white_sample(unsigned phase, uint32_t now)
{
  IRWindow *w = &s_white[phase];
  uint32_t gap = now - s_white_last;
  if (w->samples && gap < TRACK_LOOP_MS) return;
  s_white_last = now;
  IRBurst b;
  if (!IR_ReadBurst(&b)) { white_abort(); return; }
  IRFrame f = IR_FilterBurst(&s_white_filter, &b, now);
  if (phase >= 1 && phase <= 4)
  {
    uint8_t slots[IR_PWM_SLOTS];
    if (!IR_ReadPhaseSweep(slots) ||
        !ir_record_motion(&s_motion, phase-1u, now, gap, &b, &f, slots))
    {
      white_abort();
      return;
    }
  }
  ++w->samples;
  if (f.raw) ++w->any_black;
  if (f.vote) ++w->vote_any;
  if (f.filtered) ++w->filtered_any;
  for (unsigned k=0; k<5; ++k)
  {
    if (f.raw & (IR_BIT_L1 >> k)) ++w->black[k];
    if (f.filtered & (IR_BIT_L1 >> k)) ++w->filtered[k];
  }
}

/* 所有详细输出都等停车后用户发 irlog。连续相同的票数只打印一次，
 * 例如 00801*3 表示连续三帧 M 得 8 票，R1 得 1 票，其余均为 0。 */
static void white_details(void)
{
  for (unsigned i=0; i<IR_TEST_COUNT; ++i)
  {
    const IRStrict *s = &s_motion.strict[i];
    printf("STRICT%u any=%u stage", 8u+i, (unsigned)s->any);
    for (unsigned j=0; j<4; ++j) printf(" %u", (unsigned)s->stage[j]);
    printf(" count/max_frames/span_ms");
    for (unsigned k=0; k<5; ++k)
      printf(" %u/%u/%u", (unsigned)s->black[k], (unsigned)s->runs.longest[k],
             (unsigned)s->runs.span_ms[k]);
    printf("\r\n");
  }
  printf("SWEEP N=%u min_slot=%u slot,any,max_frames,L1,L2,M,R2,R1 stage1..4=any/M/R1\r\n",
         (unsigned)s_motion.frames, ir_quiet_slot(&s_motion));
  for (unsigned i=0; i<IR_PWM_SLOTS; ++i)
  {
    const IRPhaseStats *s = &s_motion.sweep[i];
    printf("%u,%u,%u", i, (unsigned)s->any, (unsigned)s->longest);
    for (unsigned k=0; k<5; ++k) printf(",%u", (unsigned)s->black[k]);
    for (unsigned j=0; j<4; ++j)
      printf(" %u/%u/%u", (unsigned)s->stage_any[j], (unsigned)s->stage_m[j],
             (unsigned)s->stage_r1[j]);
    printf("\r\n");
  }
  printf("VOTES L1L2MR2R1*frames\r\n");
  unsigned pos = 0;
  for (unsigned stage=1; stage<=4; ++stage)
  {
    unsigned end = pos + s_white[stage].samples;
    printf("V%u", stage);
    while (pos < end)
    {
      const uint8_t *v = s_motion.votes[pos];
      unsigned first = pos++;
      while (pos < end && !memcmp(v, s_motion.votes[pos], 5)) ++pos;
      printf(" %u%u%u%u%u", (unsigned)v[0], (unsigned)v[1], (unsigned)v[2],
             (unsigned)v[3], (unsigned)v[4]);
      if (pos-first > 1) printf("*%u", pos-first);
    }
    printf("\r\n");
  }
  printf("IRLOG END\r\n");
}

static void white_report(void)
{
  if (s_white_fault) { printf("IRLOG 采样异常，记录无效。\r\n"); return; }
  if (!s_white_ready) { printf("IRLOG 无完整 y 记录\r\n"); return; }
  if (s_white_after) { printf("IRLOG 等停车满1秒后重发\r\n"); return; }
  unsigned total=0, raw=0, vote=0, filtered=0;
  printf("IRLOG phase,N,any,L1,L2,M,R2,R1,vote,filtered,fL1,fL2,fM,fR2,fR1\r\n");
  for (unsigned i=0; i<6; ++i)
  {
    const IRWindow *w = &s_white[i];
    printf("%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\r\n", i, (unsigned)w->samples,
      (unsigned)w->any_black,(unsigned)w->black[0],(unsigned)w->black[1],
      (unsigned)w->black[2],(unsigned)w->black[3],(unsigned)w->black[4],
      (unsigned)w->vote_any,(unsigned)w->filtered_any,(unsigned)w->filtered[0],
      (unsigned)w->filtered[1],(unsigned)w->filtered[2],(unsigned)w->filtered[3],
      (unsigned)w->filtered[4]);
    if (i>0 && i<5)
    {
      total += w->samples; raw += w->any_black;
      vote += w->vote_any; filtered += w->filtered_any;
    }
  }
  printf("MOVE N=%u raw=%u vote=%u filtered=%u gap_ms=%u\r\n",
         total,raw,vote,filtered,(unsigned)s_motion.max_gap);
  printf("MAX_FRAMES raw/filtered");
  for (unsigned k=0;k<5;++k)
    printf(" %u/%u",(unsigned)s_motion.raw.longest[k],(unsigned)s_motion.filtered.longest[k]);
  printf("\r\nMAX_SPAN_MS raw/filtered");
  for (unsigned k=0;k<5;++k)
    printf(" %u/%u",(unsigned)s_motion.raw.span_ms[k],(unsigned)s_motion.filtered.span_ms[k]);
  printf("\r\nPWM100us any/N");
  for (unsigned k=0;k<IR_PWM_SLOTS;++k)
    printf(" %u/%u",(unsigned)s_motion.phase_any[k],(unsigned)s_motion.phase_total[k]);
  printf("\r\n");
  if (total) white_details();
}

static void calibration_tick(uint32_t now, int ch)
{
  int action = cal_tick(&s_cal, now, ch);
  if (action == CAL_NO_CHANGE)
  {
    if (s_cal.key == 'y')
    {
      if (s_cal.phase == CAL_WAIT && now-s_cal.since >= s_cal.duration-1000u)
        white_sample(0, now);
      if (s_cal.phase == CAL_MOVE) white_sample(1u+s_cal.index, now);
    }
    return;
  }
  if (action == CAL_SET)
  {
    const CalPair *p = &s_cal.steps[s_cal.index];
    Motor_Set(p->left, p->right);
    printf("[%c%u] %d/%d\r\n", s_cal.key, (unsigned)s_cal.index + 1u,
           (int)p->left, (int)p->right);
    return;
  }
  Motor_Stop();
  if (s_cal.key == 'y' && action == CAL_DONE)
  {
    s_white_stop = now;
    s_white_ready = s_white_after = 1u;
  }
  if (action != CAL_STOP)
    printf("标定%s，已停车。\r\n", action == CAL_DONE ? "完成" : "取消");
}
static uint32_t s_turn_test_start;
enum TurnPhase { TURN_OFF, TURN_WAIT, TURN_FIRST, TURN_GAP, TURN_LAST };
static enum TurnPhase s_turn_phase;
static uint32_t s_turn_wait_ms;

static void turn_pulse(enum TurnPhase phase)
{
  int16_t inner = phase == TURN_FIRST ? -220 : -400;
  printf("[t] 右转短测 350ms 左=475 右=%d\r\n", (int)inner);
  s_turn_phase = phase;
  s_turn_test_start = HAL_GetTick();
  Motor_Set(475, inner);
}

static void turn_tick(uint32_t now, int ch)
{
  uint32_t elapsed = now - s_turn_test_start;
  if (ch == ' ' || ch == -2)
  {
    Motor_Stop();
    s_turn_phase = TURN_OFF;
    printf("短测已取消。\r\n");
  }
  else if (s_turn_phase == TURN_WAIT && elapsed >= s_turn_wait_ms)
    turn_pulse(TURN_FIRST);
  else if (s_turn_phase == TURN_GAP && elapsed >= 2000u)
    turn_pulse(TURN_LAST);
  else if ((s_turn_phase == TURN_FIRST || s_turn_phase == TURN_LAST) && elapsed >= 350u)
  {
    Motor_Stop();
    s_turn_test_start = HAL_GetTick();
    s_turn_phase = (s_turn_phase == TURN_FIRST) ? TURN_GAP : TURN_OFF;
    printf("%s\r\n", s_turn_phase == TURN_GAP ? "已停，2秒后第二次右转。" : "右转短测结束，已停车。");
  }
}
static int      s_count_secs = COUNTDOWN_DEFAULT_S;
static uint32_t s_count_start = 0;
static int      s_remain_printed = 0;
static uint32_t s_last_ctrl = 0;
static uint32_t s_ultra_ping_ms = 0;
static int s_ir_output;
static int s_idle_prev = -1;
static uint32_t s_last_print = 0;
static uint32_t s_print_ms = TRACK_PRINT_MS;   /* 运行态打印周期，v 键切换 200/50ms */
static uint32_t s_tx_sync_tick = 0;

static TrackLine s_line;
static TrackingParams s_run_params;

static void print_params(const char *label, const TrackingParams *p)
{
  printf("%s base=%d kp=%d outer=%d inner=%d search=%d lost=%d memory=%d acute=%d boost=%d obs=%s\r\n",
         label, p->base, p->kp, p->outer, p->inner, p->search, p->lost_ms, p->memory_ms,
         p->acute_ms, p->boost, Avoid_ModeName(Avoid_GetMode()));
}

static const char *bw_str(uint8_t bm, uint8_t mask)
{
  return ((bm & mask) != 0u) ? "黑" : "白";
}

/* 把 PA10 (USART1_RX) 设为内部上拉，改善串口指令接收稳定性 */
static void rx_pullup(void)
{
  GPIO_InitTypeDef gpio = {0};

  gpio.Pin  = GPIO_PIN_10;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &gpio);
}

/* 每个控制周期保留一帧。停车保护后冻结，直到下一次实际发车。 */
/* TRACE 是逐帧记录，CAP = capacity（容量）。每帧约 10 ms，512 帧约 5.12 秒。
 * next 指下一次写入位置，% TRACE_CAP 让下标从 511 回到 0，写满后覆盖最老数据。
 * 保护停车后 frozen 置 1，d 导出当前记录。重新发车会清空记录，断电也会丢失。 */
#define TRACE_CAP 512u
typedef struct
{
  uint32_t ms;
  int16_t error, left, right;
  uint8_t ir, used_ir, lock, cross, after, evt, stopped;
} TraceFrame;
static TraceFrame s_trace[TRACE_CAP];
static uint32_t s_trace_start;
static uint16_t s_trace_next, s_trace_count;
static uint8_t s_trace_frozen;

/* 逐帧记录会被覆盖。单独保留本趟最早的八个锐角，在停车后才打印。
 * seen 是首次有效黑线，end 是解锁或结束，均从事件 17 开始计时。 */
#define CORNER_CAP 8u
typedef struct {
  uint32_t start;
  int32_t seen, end;
  uint8_t evt, dir, ir, result;
} CornerLog;
static CornerLog s_corners[CORNER_CAP];
static unsigned s_corner_count;

static void corner_push(const TraceFrame *f)
{
  if (Tracking_IsAcuteEvent(f->evt))
  {
    if (++s_corner_count <= CORNER_CAP)
      s_corners[s_corner_count-1] = (CornerLog){f->ms,-1,-1,f->evt,f->lock,0,0};
  }
  if (!s_corner_count || s_corner_count > CORNER_CAP) return;
  CornerLog *c = &s_corners[s_corner_count-1];
  if (c->end >= 0) return;
  int32_t dt = (int32_t)(f->ms - c->start);
  if (c->seen < 0 && f->used_ir && f->evt != TEST_EVT_LIMIT)
  {
    c->seen = dt;
    c->ir = f->used_ir;
  }
  if (f->stopped || !f->lock)
  {
    c->end = dt;
    c->result = f->evt;
  }
}

static void trace_push(uint32_t now, const TrackingState_t *st)
{
  TraceFrame *f;
  if (s_trace_frozen) return;
  f = &s_trace[s_trace_next];
  f->ms = now - s_trace_start;
  f->ir = st->ir;
  f->used_ir = st->used_ir;
  f->error = st->error;
  f->left = st->left;
  f->right = st->right;
  f->lock = st->lock;
  f->cross = st->cross;
  f->after = st->after_cross;
  f->evt = st->evt;
  f->stopped = st->stopped;
  if (s_run_curve) corner_push(f);
  s_trace_next = (s_trace_next + 1u) % TRACE_CAP;
  if (s_trace_count < TRACE_CAP) ++s_trace_count;
  s_trace_frozen = st->stopped;
}

static void run_summary(void)
{
  if (!s_trace_count) return;
  if (s_run_curve) printf("PROFILE V2.7.7\r\n");
  print_params("START", &s_run_params);
  const TraceFrame *last = &s_trace[(s_trace_next + TRACE_CAP - 1u) % TRACE_CAP];
  printf("RUN ms=%lu evt=%u stop=%u corners=%u\r\n", (unsigned long)last->ms,
         (unsigned)last->evt, (unsigned)last->stopped, s_corner_count);
  for (unsigned i=0; i<s_corner_count && i<CORNER_CAP; ++i)
  {
    const CornerLog *c = &s_corners[i];
    printf("CORNER ms=%lu evt=%u dir=%u seen=%ld ir=%02X end=%ld result=%u\r\n",
           (unsigned long)c->start,(unsigned)c->evt,(unsigned)c->dir,(long)c->seen,
           (unsigned)c->ir,(long)c->end,(unsigned)c->result);
  }
}

static void trace_dump(void)
{
  unsigned i;
  run_summary();
  printf("\r\nTRACE BEGIN %u\r\nms,raw_ir_hex,err,L,R,lock,cross,after,evt,stop,used_ir_hex\r\n",
         (unsigned)s_trace_count);
  for (i = 0; i < s_trace_count; ++i)
  {
    const TraceFrame *f = &s_trace[(s_trace_next + TRACE_CAP - s_trace_count + i) % TRACE_CAP];
    printf("%lu,%02X,%d,%d,%d,%d,%d,%d,%d,%d,%02X\r\n",
           (unsigned long)f->ms, (unsigned)f->ir, f->error, f->left, f->right,
           f->lock, f->cross, f->after, f->evt, f->stopped, (unsigned)f->used_ir);
  }
  printf("TRACE END\r\n");
}

static void print_help(void)
{
  printf("  p15,8 分档循迹，15秒后启动、最多8秒。p15 默认跑5秒。空格停车或取消。\r\n");
  printf("  t15   15秒后右转两次，各350ms，间隔2秒。倒计时1~120秒。\r\n");
  printf("  d 完整日志 / stat 摘要 / show 参数 / reset 恢复默认 / ? 帮助\r\n");
  printf("  s20,15 基础循迹，s20 不限时，单发 s 默认倒计时5秒。\r\n");
  printf("  标定 m5 起转 / h5 高档 / n5 降速 / u5 维持250 / q5 静止右转\r\n");
  printf("  行进右转 f5 550/250 | g5 700/250 | w5 700/0 | 左转 y5 0/700\r\n");
  printf("  irlog 查看 y 的投票和相位诊断，停车后等2秒。\r\n");
  printf("  i     ：待机红外扫描 15 秒，电机不转，空格结束。\r\n");
  printf("  + / - ：基础速度 +25 / -25（当前 %d）\r\n",
         (int)Tracking_GetState()->base);
  printf("  l / r ：仅待机：左/右轮组单独前进 1 秒（查电机左右通道）\r\n");
  printf("  v     ：切换运行态打印周期 200ms / 50ms（调试用，当前 %dms）\r\n", (int)s_print_ms);
  printf("  ion / ioff  开关实时打印，待机仅报变化，L1 L2 M R2 R1，黑=压线\r\n");
  printf("  set1~set14 待机整组换参，不发车。set3 同 reset。再发 p15,8 跑，停车后 d 导出。\r\n");
  printf("  待机整条发送 base300~750 / kp0~300(轻偏档差) / outer300~750\r\n");
  printf("  inner-400~0 急弯 / search-400~0 锁向丢线 / lost100~1500ms / memory0~300ms\r\n");
  printf("  锐角首次全白 acute100~%dms，acute0 跟随 lost 并关闭增量。boost0~100 后段外轮增量\r\n", TRACK_ACUTE_MAX_MS);
  printf("  scan  停车测距 90/60/120/90 度，空格取消回中\r\n");
  printf("  obs1/obsl/obsr/obs0  避障开关：自动扫测 / 左绕 / 右绕 / 关闭\r\n");
}

/* 仅待机调用。记录变化沿和采样间隔，不占用原有循迹 TRACE 缓冲。 */
static void ir_scan(void)
{
  uint32_t start, last, elapsed, max_gap = 0u;
  unsigned samples = 0u;
  uint8_t prev = 0xffu;

  Motor_Stop();
  printf("IR BEGIN 15s,ms,L1L2MR2R1 (1=black)\r\n");
  start = HAL_GetTick();
  last = start;
  for (;;)
  {
    uint32_t now = HAL_GetTick();
    uint32_t gap = now - last;
    elapsed = now - start;
    if (elapsed >= IR_SCAN_MS || Debug_ReadByte() == ' ')
      break;
    if (samples == 0u || gap >= TRACK_LOOP_MS)
    {
      uint8_t ir = IR_ReadAll();
      last = now;
      if (gap > max_gap) max_gap = gap;
      ++samples;
      if (ir != prev)
      {
        printf("%lu,%d%d%d%d%d\r\n", (unsigned long)elapsed,
               (ir & IR_BIT_L1) != 0u, (ir & IR_BIT_L2) != 0u,
               (ir & IR_BIT_M) != 0u, (ir & IR_BIT_R2) != 0u, (ir & IR_BIT_R1) != 0u);
        prev = ir;
      }
    }
    HAL_Delay(1);
  }
  printf("IR END ms=%lu samples=%u max_gap_ms=%lu\r\n",
         (unsigned long)elapsed, samples, (unsigned long)max_gap);
}

/* 待机时打印红外状态：直接读一次位图，不驱动电机 */
static void print_idle(void)
{
  uint8_t ir = IR_ReadAll();

  if (s_idle_prev == ir) return;
  s_idle_prev = ir;
  printf("[待机] L1:%s L2:%s M:%s R2:%s R1:%s\r\n",
         bw_str(ir, IR_BIT_L1), bw_str(ir, IR_BIT_L2), bw_str(ir, IR_BIT_M),
         bw_str(ir, IR_BIT_R2), bw_str(ir, IR_BIT_R1));
}

static const char *dir_str(uint8_t d)
{
  if (d == TRACK_DIR_LEFT)
  {
    return "左";
  }
  if (d == TRACK_DIR_RIGHT)
  {
    return "右";
  }
  return "无";
}

/* 状态切换事件（Tracking_Step 每周期的 evt，只打印非 NONE 的） */
static void print_event(const TrackingState_t *st)
{
  switch (st->evt)
  {
    case TRACK_EVT_LOCK:
      printf("  [事件] 上锁%s\r\n", dir_str(st->evt_dir));
      break;
    case TRACK_EVT_UNLOCK:
      printf("  [事件] 解锁（居中确认，锁了%dms）\r\n", (int)st->evt_val);
      break;
    case TRACK_EVT_CROSS_START:
      printf("  [事件] 路口直行\r\n");
      break;
    case TRACK_EVT_CROSS_CLEAR:
      printf("  [事件] 锁向遇路口→清锁直行\r\n");
      break;
    case TRACK_EVT_CAND_SET:
      printf("  [事件] 急弯候选=%s\r\n", dir_str(st->evt_dir));
      break;
    case TRACK_EVT_CAND_CLR:
      printf("  [事件] 清除急弯候选\r\n");
      break;
    case TRACK_EVT_CROSS_EXIT:
      printf("  [事件] 横线后%ums确认%s弯，恢复差速\r\n",(unsigned)st->evt_val,dir_str(st->evt_dir));
      break;
    case TRACK_EVT_WIDE_CORNER:
      printf("  [事件] 连续同侧三黑后回中丢线，锁%s转\r\n",dir_str(st->evt_dir));
      break;
    case TRACK_EVT_LOST_LOCK:
      printf("  [事件] 丢线临时向%s找线\r\n", dir_str(st->evt_dir));
      break;
    case TRACK_EVT_UNLOCK_LOST:
      printf("  [事件] 解锁后%ums全白，沿原方向向%s找线\r\n",
             (unsigned)st->evt_val, dir_str(st->evt_dir));
      break;
    case TRACK_EVT_STOP_LOST:
      printf("  [事件] 丢线超时停车（%dms）\r\n", (int)st->evt_val);
      break;
    case TRACK_EVT_STOP_EDGE:
      printf("  [事件] 持续偏在外沿停车（%dms）\r\n", (int)st->evt_val);
      break;
    case TRACK_EVT_STOP_TURN:
      printf("  [事件] 锁向超时停车（%dms）\r\n", (int)st->evt_val);
      break;
    case TRACK_EVT_STOP_SHARP:
      printf("  [事件] 连续急转超时停车（%dms）\r\n", (int)st->evt_val);
      break;
    case TRACK_EVT_STOP_CROSS:
      printf("  [事件] 连续横线直行超时停车（%dms）\r\n", (int)st->evt_val);
      break;
    case TRACK_EVT_OBS_START:
      printf("  [事件] 识别前方障碍（%ucm），启动避障\r\n", (unsigned)st->evt_val);
      break;
    case TRACK_EVT_OBS_DONE:
      printf("  [事件] 避障回线完成（对正%ums），恢复循迹\r\n", (unsigned)st->evt_val);
      break;
    case TRACK_EVT_OBS_STOP:
      printf("  [事件] 避障回线超时停车（%ums）\r\n", (unsigned)st->evt_val);
      break;
    default:
      break;
  }
}

static void print_state(void)
{
  const TrackingState_t *st = Tracking_GetState();
  printf("%s%s%s%s%s e=%d L=%d R=%d\r\n",
         bw_str(st->ir, IR_BIT_L1), bw_str(st->ir, IR_BIT_L2),
         bw_str(st->ir, IR_BIT_M), bw_str(st->ir, IR_BIT_R2),
         bw_str(st->ir, IR_BIT_R1), (int)st->error, (int)st->left, (int)st->right);
}

/* 串口链路保活（可跟车走时减少电脑端丢字符）：每 40ms 发一个不可见的 0x00 字节，
 * 防止 COM 口在长连接下因空闲丢首字符；ComTool 显示为空白/忽略。 */
static void tx_sync(void)
{
  uint32_t now = HAL_GetTick();
  if ((uint32_t)(now - s_tx_sync_tick) < 40u)
  {
    return;
  }
  s_tx_sync_tick = now;
  {
    uint8_t z = 0u;
    (void)HAL_UART_Transmit(&huart1, &z, 1, 10);
  }
}

static void begin_countdown(int secs, uint32_t now)
{
  if (secs <= 0)
  {
    secs = COUNTDOWN_DEFAULT_S;
  }
  if (secs > COUNTDOWN_MAX_S)
  {
    secs = COUNTDOWN_MAX_S;
  }

  s_mode = ST_COUNTDOWN;
  s_count_secs = secs;
  s_count_start = now;
  s_remain_printed = secs;
  printf("\r\n倒计时 %d 秒，到时直接启动。请拔线、放车并离开赛道。\r\n", secs);
}

/* 停车扫描和单侧轮短测期间仅读取取消信号，丢弃其余输入。 */
static int wait_cancelable(uint32_t ms)
{
  uint32_t start = HAL_GetTick();
  while ((uint32_t)(HAL_GetTick() - start) < ms)
  {
    int c = Debug_ReadByte();
    if (c == ' ' || c == -2) return 0;
    HAL_Delay(1);
  }
  return 1;
}

static void scan_distance(void)
{
  static const uint8_t angles[] = {90,60,120,90};
  static uint8_t ready;
  unsigned i, j;
  Motor_Stop();
  if (!ready)
  {
    Ultra_Init();
    Servo_Init();
    ready = 1u;
  }
  printf("SCAN BEGIN\r\n");
  for (i=0; i<sizeof(angles); ++i)
  {
    Servo_SetAngle(angles[i]);
    if (!wait_cancelable(500u)) goto cancel;
    for (j=0; j<3; ++j)
    {
      uint16_t d = Ultra_GetDistanceCm();
      if (d == ULTRA_FAIL_CM) printf("angle=%u timeout\r\n", (unsigned)angles[i]);
      else printf("angle=%u cm=%u\r\n", (unsigned)angles[i], (unsigned)d);
      if (!wait_cancelable(80u)) goto cancel;
    }
  }
  printf("SCAN END\r\n");
  return;
cancel:
  Servo_SetAngle(90);
  printf("SCAN CANCEL\r\n");
}

static void dispatch(const char *cmd, uint32_t now)
{
  char key = cmd[0];
  int single = !cmd[1];
  if (!strcmp(cmd,"ion") || !strcmp(cmd,"ioff"))
  {
    s_ir_output = !strcmp(cmd,"ion");
    s_idle_prev = -1;
    s_last_print = now;
    printf("IR %s\r\n", s_ir_output ? "ON" : "OFF");
    if (s_ir_output && s_mode == ST_IDLE) print_idle();
  }
  else if (single && (key == '+' || key == '-'))
  {
    Tracking_SetBase((int16_t)(Tracking_GetState()->base + (key == '+' ? 25 : -25)));
    printf("基础速度 = %d\r\n", (int)Tracking_GetState()->base);
  }
  else if (single && key == 'v')
  {
    s_print_ms = s_print_ms == TRACK_PRINT_MS ? TRACK_PRINT_FAST_MS : TRACK_PRINT_MS;
    printf("运行态打印周期 = %dms\r\n", (int)s_print_ms);
  }
  else if (s_mode != ST_IDLE)
    printf("ERR 运行或倒计时中，请先发空格停车。\r\n");
  else if (single && key == 'd') trace_dump();
  else if (!strcmp(cmd,"stat")) run_summary();
  else if (!strcmp(cmd,"irlog")) white_report();
  else if (single && key == '?') print_help();
  else if (!strcmp(cmd,"show")) print_params("PARAM", Tracking_GetParams());
  else if (!strcmp(cmd,"scan")) scan_distance();
  else if (!strcmp(cmd,"obs0") || !strcmp(cmd,"obs1") ||
           !strcmp(cmd,"obsl") || !strcmp(cmd,"obsr"))
  {
    uint8_t m = !strcmp(cmd,"obs0") ? AVOID_MODE_OFF :
                !strcmp(cmd,"obsl") ? AVOID_MODE_LEFT :
                !strcmp(cmd,"obsr") ? AVOID_MODE_RIGHT : AVOID_MODE_AUTO;
    Avoid_SetMode(m);
    printf("OBS mode=%s\r\n", Avoid_ModeName(m));
  }
  else if (single && key == 'i') ir_scan();
  else if (cal_parse(cmd))
  {
    int delay = cal_parse(cmd);
    Motor_Stop();
    if (key == 'y')
    {
      memset(s_white, 0, sizeof s_white);
      memset(&s_motion, 0, sizeof s_motion);
      s_white_filter = (IRFilter){0};
      s_white_fault = 0;
      s_white_ready = s_white_after = 0u;
    }
    cal_begin(&s_cal, key, delay, now);
    printf("[%c] %d秒后开始，%u档，空格取消。\r\n", key, delay, (unsigned)s_cal.count);
  }
  else if (single && (key == 'l' || key == 'r'))
  {
    printf("%c 单侧前进 1 秒\r\n", key);
    Motor_Set(key == 'l' ? 300 : 0, key == 'r' ? 300 : 0);
    (void)wait_cancelable(1000u);
    Motor_Stop();
    printf("已停。\r\n");
  }
  else if (key == 'p')
  {
    int secs = 0;
    uint32_t limit = 5000u;
    const char *args = cmd + 1;
    if (!strchr(args, ',')) secs = track_digits(args);
    else if (!limited_run(cmd, &secs, &limit)) secs = 0;
    if (secs < 1 || secs > COUNTDOWN_MAX_S) { printf("ERR p倒计时,运行秒数，各1~120，例 p30,10\r\n"); return; }
    s_next_curve = 1u;
    s_limit_ms = limit;
    printf("PROFILE V2.7.7 等待%d秒，最多运行%lu秒\r\n", secs, (unsigned long)(limit/1000u));
    begin_countdown(secs, now);
  }
  else if (key == 't')
  {
    int secs = track_digits(cmd + 1);
    if (secs < 1 || secs > COUNTDOWN_MAX_S)
    {
      printf("ERR 例 t15，倒计时1~120秒。\r\n");
      return;
    }
    Motor_Stop();
    s_turn_wait_ms = (uint32_t)secs * 1000u;
    s_turn_test_start = now;
    s_turn_phase = TURN_WAIT;
    printf("组合短测 %d 秒后右转两次，间隔2秒，空格取消。\r\n", secs);
  }
  else if (key == 's' && (single || (cmd[1] >= '0' && cmd[1] <= '9')))
  {
    int secs = single ? COUNTDOWN_DEFAULT_S : track_digits(cmd + 1);
    uint32_t limit = 0;
    if (strchr(cmd, ',') && !limited_run(cmd, &secs, &limit))
    {
      printf("ERR 例 s20,15，两项均为1~120秒。\r\n");
      return;
    }
    if (secs < 0 || secs > COUNTDOWN_MAX_S) { printf("ERR 倒计时范围错误。\r\n"); return; }
    s_next_curve = 0u;
    s_limit_ms = limit;
    if (limit) printf("LIMIT %lu ms\r\n", (unsigned long)limit);
    print_params("START", Tracking_GetParams());
    begin_countdown(secs, now);
  }
  else if (track_tune(cmd))
    print_params("OK", Tracking_GetParams());
  else if (!strncmp(cmd,"lost",4) || !strncmp(cmd,"acute",5))
    printf("ERR 参数未改。普通 lost100~1500，锐角首次找线 acute100~%d，acute0 跟随 lost。\r\n", TRACK_ACUTE_MAX_MS);
  else printf("ERR 指令或范围错误，参数未改。发 ? 查看范围。\r\n");
}

/* 从 main.c 的 Test_Run 进入这里。第一次阅读可直接看 for (;;) 里的三种状态。
 * 例如 s40 经 track_feed 拼成完整命令，dispatch 交给 begin_countdown，
 * ST_COUNTDOWN 到期进入 ST_RUN，随后按 TRACK_LOOP_MS 调用 Tracking_Step。 */
void Test_Track_Run(void)
{
  /* 记录启动以来累积的复位标志，清除后下次启动可独立判断。 */
  /* CSR 是 RCC 的控制和状态寄存器。POR 电源复位，PIN 复位引脚，SW 软件复位，
   * IWDG / WWDG 独立 / 窗口看门狗，LP 低功耗复位。标志可同时出现。 */
  uint32_t csr = RCC->CSR;
  __HAL_RCC_CLEAR_RESET_FLAGS();
  printf("V2.7.7 待机 | p15,8 循迹 | scan 超声舵机 | obs1/0 避障 | d 日志 | ? 帮助\r\n");
  print_params("PARAM", Tracking_GetParams());
  printf("[RESET] POR=%d PIN=%d SW=%d IWDG=%d WWDG=%d LP=%d\r\n",
         (csr & RCC_CSR_PORRSTF) != 0u, (csr & RCC_CSR_PINRSTF) != 0u,
         (csr & RCC_CSR_SFTRSTF) != 0u, (csr & RCC_CSR_IWDGRSTF) != 0u,
         (csr & RCC_CSR_WWDGRSTF) != 0u, (csr & RCC_CSR_LPWRRSTF) != 0u);
  rx_pullup();
  Debug_RxStart();
  Motor_Init();
  IR_Init();
  Ultra_Init();
  Servo_Init();
  Tracking_Init();
  Avoid_Reset(HAL_GetTick());
  s_last_print = HAL_GetTick();

  for (;;)
  {
    uint32_t now = HAL_GetTick();
    int ch = Debug_ReadByte();
    int result;
    if (s_white_after)
    {
      if (now-s_white_stop >= 1000u) s_white_after = 0u;
      else if (s_mode != ST_IDLE || s_turn_phase != TURN_OFF || s_cal.phase != CAL_OFF)
        s_white_ready = s_white_after = 0u;
      else white_sample(5, now);
    }
    if (s_cal.phase != CAL_OFF)
    {
      calibration_tick(now, ch);
      /* 本工程 HAL_Delay(0) 等到下一毫秒。y 额外扫描约 1 ms，
       * 运动时每个 tick 都检查进度，以免 2 tick 轮询错过第 10 ms。 */
      if (s_cal.key == 'y' && s_cal.phase == CAL_MOVE) HAL_Delay(0);
      else HAL_Delay(1);
      continue;
    }
    /* 限时从实际发车算起。先停电机，再记录事件，不覆盖已有保护停车。 */
    if (s_mode == ST_RUN && !s_trace_frozen && s_limit_ms &&
        now - s_trace_start >= s_limit_ms)
    {
      TrackingState_t last;
      Motor_Stop();
      if (Avoid_IsActive())
      {
        Avoid_Reset(now);
        Servo_SetAngle(AVOID_SERVO_CENTER);
      }
      last = *Tracking_GetState();
      last.left = last.right = 0;
      last.stopped = 1u;
      last.evt = TEST_EVT_LIMIT;
      trace_push(now, &last);
      s_mode = ST_IDLE;
      s_idle_prev = -1;
      printf("[事件] 13 运行时限到，已停车。\r\n");
    }
    if (s_turn_phase != TURN_OFF)
    {
      turn_tick(now, ch);
      HAL_Delay(1);
      continue;
    }
    result = track_feed(&s_line, ch, now);
    if (result == CMD_CANCEL)
    {
      Motor_Stop();
      if (Avoid_IsActive())
      {
        Avoid_Reset(now);
        Servo_SetAngle(AVOID_SERVO_CENTER);
      }
      s_mode = ST_IDLE;
      s_idle_prev = -1;
      printf("已停车，回到待机。\r\n");
    }
    else if (result == CMD_BAD)
      printf("ERR 接收错误或指令过长，请整条重发。\r\n");
    else if (result == CMD_READY)
      dispatch(s_line.text, now);

    /* ---- 状态机 ---- */
    now = HAL_GetTick();
    if (s_mode == ST_IDLE)
    {
      if (s_ir_output && (uint32_t)(now - s_last_print) >= IDLE_PRINT_MS)
      {
        s_last_print = now;
        print_idle();
      }
    }
    else if (s_mode == ST_COUNTDOWN)
    {
      uint32_t elapsed = (uint32_t)(now - s_count_start);
      int remain = s_count_secs - (int)(elapsed / 1000u);

      if (elapsed >= (uint32_t)s_count_secs * 1000u)
      {
        /* 可在桌上启动倒计时。到时直接进入循迹，首帧起按原规则纠偏和处理丢线。 */
        s_mode = ST_RUN;
        Tracking_Init();
        s_run_curve = s_next_curve;
        if (s_run_curve) Tracking_EnableCalibratedCurve(now);
        Avoid_Reset(now);
        s_ultra_ping_ms = now;
        if (Avoid_IsEnabled()) Servo_SetAngle(AVOID_SERVO_CENTER);
        s_run_params = *Tracking_GetParams();
        s_trace_start = now;
        s_corner_count = 0;
        s_trace_next = s_trace_count = 0u;
        s_trace_frozen = 0u;
        s_last_ctrl = now;
        s_last_print = now;
        printf("启动！\r\n");
      }
      else if (remain != s_remain_printed)
      {
        s_remain_printed = remain;
        printf("  %d\r\n", remain);
      }
    }
    else  /* ST_RUN */
    {
      if ((uint32_t)(now - s_last_ctrl) >= TRACK_LOOP_MS)
      {
        uint16_t cm = ULTRA_FAIL_CM;
        uint8_t cm_ready = 0u;
        s_last_ctrl = now;
        if (Avoid_IsEnabled())
        {
          cm_ready = Ultra_PollCm(now, &cm);
        }
        if (Avoid_IsActive())
        {
          uint8_t ir = IR_ReadAll();
          AvoidOut ao = Avoid_Step(now, ir, cm_ready, cm);
          TrackingState_t ast = {0};
          if (ao.servo_set) Servo_SetAngle(ao.servo_angle);
          if (ao.trigger_ultra) Ultra_Trigger(now);
          if (ao.stopped) Motor_Stop();
          else if (ao.active) Motor_Set(ao.left, ao.right);
          ast.ir = ast.used_ir = ir;
          ast.left = ao.left;
          ast.right = ao.right;
          ast.lock = ao.side;
          ast.evt = ao.evt;
          ast.evt_dir = ao.side;
          ast.evt_val = ao.evt_val;
          ast.stopped = ao.stopped;
          trace_push(now, &ast);
          if (ast.evt != TRACK_EVT_NONE && (s_ir_output || ast.stopped))
            print_event(&ast);
          if (ao.stopped)
          {
            Servo_SetAngle(AVOID_SERVO_CENTER);
            s_mode = ST_IDLE;
            s_idle_prev = -1;
            continue;
          }
          if (ao.done)
          {
            Tracking_Init();
            if (s_run_curve) Tracking_EnableCalibratedCurve(now - 300u);
            s_ultra_ping_ms = now;
          }
        }
        else
        {
          const TrackingState_t *st;
          /* 先执行一帧控制，再复制结果进日志。now 是 HAL_GetTick 的毫秒值，
           * 日志里的 ms 则减去了本次发车时间，不含 s40 的倒计时。 */
          Tracking_Step(now);
          st = Tracking_GetState();
          if (Avoid_IsEnabled() && !st->stopped)
          {
            AvoidOut trig = Avoid_CheckTrigger(now, cm_ready, cm,
                                               (uint8_t)(!st->lock && !st->cross));
            if (trig.active)
            {
              TrackingState_t ast = *st;
              Motor_Stop();
              if (trig.servo_set) Servo_SetAngle(trig.servo_angle);
              ast.left = ast.right = 0;
              ast.evt = trig.evt;
              ast.evt_dir = trig.side;
              ast.evt_val = trig.evt_val;
              trace_push(now, &ast);
              if (s_ir_output) print_event(&ast);
              continue;
            }
            if ((uint32_t)(now - s_ultra_ping_ms) >= AVOID_PING_MS)
            {
              s_ultra_ping_ms = now;
              Ultra_Trigger(now);
            }
          }
          trace_push(now, st);
          if (st->evt != TRACK_EVT_NONE && (s_ir_output || st->stopped))
          {
            print_event(st);
          }
          /* 保护停车和限时停车都回待机。最后一帧已经冻结，保留给 d。 */
          if (st->stopped)
          {
            s_mode = ST_IDLE;
            s_idle_prev = -1;
            continue;
          }
        }
      }
      if (s_ir_output && (uint32_t)(now - s_last_print) >= s_print_ms)
      {
        s_last_print = now;
        print_state();
      }
      if (s_ir_output) tx_sync();
    }

    HAL_Delay(1);
  }
}

#if defined(__ARMCC_VERSION) && defined(__clang__)
#pragma clang attribute pop
#endif
