/* 仅在电脑上运行，不加入 Keil 工程。在工程根目录使用 MSVC 开发者命令行：
 * cl /utf-8 /D__MAIN_H /ICore/Inc /IBSP/Inc /IAPP/Inc TEST/Host/tracking_replay.c APP/Src/app_tracking.c
 * 无参数运行默认值测试。传入一个 ComTool 日志时仅回放其中的 TRACE。
 * 文件名后加 p 回放分档差速，可再加调参命令，例如 p lost1500 search-250。其他参数使用默认值。
 */
#ifdef NDEBUG
#error "Run the host tests with assertions enabled"
#endif
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "app_tracking.h"
#include "app_config.h"
#include "../Inc/track_command.h"
#include "bsp_ir.h"
#include "bsp_motor.h"

static uint8_t bits;
static int16_t motor_l, motor_r;

uint8_t IR_ReadAll(void) { return bits; }
void Motor_Set(int16_t l, int16_t r) { motor_l = l; motor_r = r; }
void Motor_Stop(void) { Motor_Set(0, 0); }

static const TrackingState_t *step(uint32_t ms, uint8_t ir)
{
  const TrackingState_t *s;
  bits = ir;
  Tracking_Step(ms);
  s = Tracking_GetState();
  assert(s->left == motor_l && s->right == motor_r);
  assert(motor_l >= -TRACK_SPEED_MAX && motor_l <= TRACK_SPEED_MAX);
  assert(motor_r >= -TRACK_SPEED_MAX && motor_r <= TRACK_SPEED_MAX);
  return s;
}

/* 单外路后全白才上锁，下一帧重新看到外沿。 */
static const TrackingState_t *lock_at(uint32_t t, uint8_t edge)
{
  const TrackingState_t *s;
  unsigned i;
  for (i = TRACK_EDGE_CONFIRM_FRAMES - 1; i; --i)
  {
    s = step(t - i * 10u, edge);
    assert(!s->lock && motor_l > 0 && motor_r > 0);
  }
  s = step(t, 0);
  assert(s->lock && s->evt == TRACK_EVT_LOCK);
  return step(t+10u, edge);
}

/* t 为解锁时刻。用偏向另一侧的双黑模拟直角横线。 */
static void unlock_at(uint32_t t, uint8_t edge)
{
  uint8_t center = IR_BIT_M | (edge == IR_BIT_R1 ? IR_BIT_L2 : IR_BIT_R2);
  Tracking_Init();
  lock_at(t - 100u, edge);
  step(t - 20u, center);
  step(t - 10u, center);
  assert(step(t, center)->evt == TRACK_EVT_UNLOCK);
}

static void check_tuning(void)
{
  TrackLine line = {0};
  const char *c;
  const TrackingParams *p = Tracking_GetParams();
  const TrackingState_t *state;
  for (c = "RESET"; *c; ++c) assert(track_feed(&line, *c, 10) == CMD_WAIT);
  assert(track_feed(&line, -1, 159) == CMD_WAIT);
  assert(track_feed(&line, -1, 160) == CMD_READY && !strcmp(line.text, "reset"));
  for (c = "show"; *c; ++c) assert(track_feed(&line, *c, 200) == CMD_WAIT);
  assert(track_feed(&line, '\r', 201) == CMD_READY && !strcmp(line.text, "show"));
  assert(track_feed(&line, '\n', 202) == CMD_WAIT);
  assert(track_feed(&line, 's', 300) == CMD_WAIT);
  assert(track_feed(&line, ' ', 301) == CMD_CANCEL);
  assert(track_feed(&line, -1, 500) == CMD_WAIT);
  for (c = "base444444444444444444444444444444"; *c; ++c)
    assert(track_feed(&line, *c, 510) == CMD_WAIT);
  assert(track_feed(&line, '\n', 520) == CMD_BAD);
  assert(!track_tune("base751") && !track_tune("kp-1") && !track_tune("inner-401"));
  assert(!track_tune("search1") && !track_tune("search-651") && track_tune("search-650") &&
         !track_tune("memory301") && !track_tune("lost99"));
  assert(!track_tune("lost1550") && !track_tune("acute99") && !track_tune("acute2201"));
  assert(track_tune("acute2200") && !track_tune("lost1600") && p->acute_ms==2200);
  assert(!track_tune("boost101") && !track_tune("boost-1") && !track_tune("acute-1"));
  assert(track_tune("acute1800") && track_tune("boost100") && track_tune("acute0"));
  assert(track_tune("reset") && p->acute_ms==2200 && p->boost==75);
  for (unsigned i=1;i<=14;i++)
  {
    char command[16];
    snprintf(command,sizeof command,"set%u",i);
    assert(track_tune("base350") && track_tune(command));
    assert(p->base==400 && p->kp==150 && p->lost_ms==1500 && p->memory_ms==60);
    assert(p->acute_ms==(i==2 ? 2100 : i==3 ? 2200 : i==4 ? 1900 : 2000));
    assert(p->boost==(i==5 ? 25 : (i==3 || i==6) ? 75 : i==7 ? 0 : i==8 ? 100 : 50));
    assert(p->inner==(i==9 ? -75 : i==10 ? -125 : -100));
    assert(p->outer==(i==3 ? 700 : i==11 ? 575 : i==12 ? 625 : 600));
    assert(p->search==(i==3 ? -650 : i==13 ? -375 : i==14 ? -350 : -400));
  }
  assert(!track_tune("set") && !track_tune("set0") && !track_tune("set01") &&
         !track_tune("set15") && !track_tune("set-1") && !track_tune("set1x") && p->search==-350);
  assert(track_tune("reset"));
  assert(!track_tune("reset1") && !track_tune("kp") && !track_tune("outer450x"));
  assert(!track_tune("base999999999999") && p->base == 400);
  assert(track_tune("base450") && track_tune("kp100") && track_tune("outer500"));
  assert(track_tune("inner-120") && track_tune("search-300") && track_tune("lost500"));
  assert(track_tune("memory0"));
  Tracking_Init();
  state = step(0, IR_BIT_R2);
  assert(state->left == 550 && state->right == 350);
  state = lock_at(10, IR_BIT_R1);
  assert(state->left == 500 && state->right == -120);
  step(30, 0);
  assert(step(110, 0)->right == -300);
  assert(!step(529, 0)->stopped && step(530, 0)->stopped);
  unlock_at(100, IR_BIT_R1);
  assert(step(111, 0)->evt == TRACK_EVT_NONE);
  assert(track_tune("reset") && p->base == 400 && p->kp == 150 && p->memory_ms == 60);
}

/* 旧回归用例都在同一组历史参数下比较输出。 */
static void use_legacy_params(void)
{
  const TrackingParams legacy={400,150,475,-75,-220,900,60,0,0};
  assert(Tracking_SetParams(&legacy));
}

static void check_legacy_defaults(void)
{
  const TrackingState_t *s;
  unlock_at(100, IR_BIT_R1);
  step(120, IR_BIT_M | IR_BIT_L2);
  s = step(131, 0);
  assert(s->evt == TRACK_EVT_UNLOCK_LOST && s->evt_val == 31);
  assert(s->evt_dir == TRACK_DIR_RIGHT && !s->lock && motor_l == 475 && motor_r == -75);
  assert(!step(1030, 0)->stopped);
  assert(step(1031, 0)->evt == TRACK_EVT_STOP_LOST && !motor_l && !motor_r);
  assert(step(1041, IR_BIT_M)->stopped);

  unlock_at(UINT32_MAX - 20u, IR_BIT_L1);
  s = step(39, 0); /* 计时器回绕，正好 60ms */
  assert(s->evt == TRACK_EVT_UNLOCK_LOST && s->evt_val == 60);
  assert(s->evt_dir == TRACK_DIR_LEFT && motor_l == -75 && motor_r == 475);

  unlock_at(100, IR_BIT_R1);
  step(150, IR_BIT_M);
  assert(step(161, 0)->evt == TRACK_EVT_NONE && motor_l == 400 && motor_r == 400);
  assert(step(561, 0)->evt == TRACK_EVT_STOP_LOST);

  unlock_at(100, IR_BIT_R1);
  assert(step(111, 0)->evt == TRACK_EVT_UNLOCK_LOST);
  step(121, IR_BIT_M);
  assert(step(131, 0)->evt == TRACK_EVT_NONE); /* 不重复使用 */

  unlock_at(100, IR_BIT_R1);
  assert(step(110, 0x1F)->cross);
  assert(step(120, 0)->evt == TRACK_EVT_NONE);
  unlock_at(100, IR_BIT_R1);
  step(110, IR_BIT_L2);
  s = step(120, 0);
  assert(s->evt == TRACK_EVT_LOST_LOCK && s->evt_dir == TRACK_DIR_LEFT);

  unlock_at(100, IR_BIT_R1);
  Tracking_Init();
  step(110, IR_BIT_M);
  assert(step(120, 0)->evt == TRACK_EVT_NONE);
  Tracking_Init();
  lock_at(0, IR_BIT_L1);
  assert(step(TRACK_TURN_MAX_MS + 10u, IR_BIT_L1)->evt == TRACK_EVT_STOP_TURN);
}

/* ComTool 记录中偶有单独的 CR，按 LF 分行会漏掉后面的采样。 */
static int read_line(FILE *f, char *line, size_t size)
{
  int ch;
  size_t n = 0;
  while ((ch = fgetc(f)) != EOF && ch != '\r' && ch != '\n')
  {
    if (ch != 0 && n + 1 < size) line[n++] = (char)ch;
  }
  line[n] = '\0';
  return ch != EOF || n != 0;
}

static void check_signal(void)
{
  const TrackingState_t *s;
  unsigned t, raw;
  Tracking_Init();
  step(0, IR_BIT_M);
  for (t = 10; t <= 410; t += 10)
  {
    s = step(t, 0x05);
    assert(s->ir == 5 && s->used_ir == 4 && !s->lock);
    assert(motor_l == 400 && motor_r == 400);
  }
  s = step(420, 0x0D);
  assert(s->used_ir == 0x0C && s->error == -50 && !s->lock);
  assert(step(430, 0x16)->error == 50);
  assert(step(440, 0x14)->used_ir == 4);
  assert(step(441, 0x19)->error == -150 && !s->lock);
  assert(step(442, 0x13)->error == 150 && !s->lock);
  step(450, 3);
  assert(step(460, 5)->used_ir == 1 && motor_r > 0);
  Tracking_Init();
  step(0, 0x18);
  assert(step(10, 0x14)->used_ir == 0x10 && motor_l > 0);
  Tracking_Init();
  assert(step(0, 5)->used_ir == 4);
  assert(step(10, 0x1F)->cross);
  for (raw = 0; raw < 32; ++raw)
  {
    if (raw == 5 || raw == 0x14 || raw == 0x0D || raw == 0x16 ||
        raw == 0x19 || raw == 0x13) continue;
    Tracking_Init();
    assert(step(0, (uint8_t)raw)->used_ir == raw);
  }
}

/* 只认可连续居中。两帧扫中、外侧干扰和漏采都不能提前解锁。 */
static void check_recovery(uint8_t edge, uint8_t inner)
{
  uint8_t pair=IR_BIT_M | inner;
  uint8_t other=edge==IR_BIT_R1 ? IR_BIT_L1 : IR_BIT_R1;
  uint8_t noise[]={edge,other,IR_BIT_M | edge,IR_BIT_M | other,
                   pair | edge,pair | other,edge | inner};
  for (unsigned i=0;i<sizeof noise;i++)
  {
    Tracking_Init();
    lock_at(0,edge);
    assert(step(100,IR_BIT_M)->lock);
    assert(step(110,pair)->lock);
    assert(step(120,noise[i])->center_cnt==0);
    for (unsigned t=130;t<=180;t+=10) assert(step(t,noise[i])->lock);
    assert(step(190,IR_BIT_M)->lock);
    assert(step(200,pair)->lock);
    assert(step(210,IR_BIT_M)->evt==TRACK_EVT_UNLOCK);
  }
  Tracking_Init();
  lock_at(0,edge);
  step(100,pair); step(110,pair);
  assert(step(140,pair)->center_cnt==1);
  assert(step(150,pair)->lock);
  assert(step(160,pair)->evt==TRACK_EVT_UNLOCK);
}

static void check_arc(uint8_t edge, uint8_t inner)
{
  const TrackingState_t *s;
  unsigned i;
  Tracking_Init();
  for (i=0; i<90; ++i)
  {
    s = step(i*10, edge);
    assert(!s->stopped && !s->lock && motor_l >= 0 && motor_r >= 0);
  }
  assert(edge == IR_BIT_R1 ? motor_l == 600 && motor_r == 0 : motor_r == 600 && motor_l == 0);
  step(900, edge | inner);
  assert(motor_l + motor_r == 700);
  for (i=91; i<300; ++i)
  {
    s = step(i*10, edge | inner | IR_BIT_M);
    assert(!s->stopped && !s->lock && motor_l + motor_r == 800);
  }
  step(3000, IR_BIT_M);
  assert(motor_l == 400 && motor_r == 400);
  Tracking_Init();
  for (i=0; i<TRACK_TURN_MAX_MS/10u; ++i) assert(!step(i*10, edge)->stopped);
  assert(step(TRACK_TURN_MAX_MS, edge)->evt == TRACK_EVT_STOP_EDGE && !motor_l && !motor_r);
}

static void check_curve(uint8_t edge)
{
  const uint8_t pair = IR_BIT_M | (edge == IR_BIT_R1 ? IR_BIT_L2 : IR_BIT_R2);
  unsigned i;
  Tracking_Init();
  for (i = 0; i < 12; ++i)
  {
    uint8_t ir = i % 3 ? edge : edge | (edge == IR_BIT_R1 ? IR_BIT_R2 : IR_BIT_L2);
    assert(!step(i * 10, ir)->lock && motor_l > 0 && motor_r > 0);
  }
  assert(step(120, 0)->evt == TRACK_EVT_LOCK && Tracking_GetState()->lock);
  Tracking_Init();
  lock_at(30, edge);
  step(120, pair);
  for (i = 1; i <= 3; ++i)
    assert(step(120 + 10*i, pair | edge)->lock && motor_l > 0 && motor_r > 0);
  assert(step(160, pair)->lock);
  assert(step(170, pair)->lock);
  assert(step(180, pair)->evt == TRACK_EVT_UNLOCK);
  Tracking_Init();
  lock_at(30, edge);
  step(120, pair);
  for (i = 1; i <= 4; ++i) assert(step(120 + 10*i, pair | edge)->lock);
  assert(step(170, pair)->lock);
  step(180, 0);
  step(210, pair);
  assert(step(220, pair | edge)->center_cnt == 0);
  Tracking_Init();
  lock_at(30, edge);
  step(120, pair);
  step(130, pair | edge);
  assert(step(180, pair)->lock); /* 采样间断后不能沿用旧窗口 */
  Tracking_Init();
  lock_at(30, edge);
  step(120, IR_BIT_M);
  for (i = 1; i <= TRACK_FORWARD_HOLD_FRAMES; ++i)
    assert(step(120 + 10*i, 7)->lock && motor_l > 0 && motor_r > 0);
  assert(step(160, edge)->lock && (motor_l < 0 || motor_r < 0));
  Tracking_Init();
  assert(!step(0, edge)->lock);
  assert(step(10, IR_BIT_M)->error == 0);
  assert(!step(20, 0)->lock);
  Tracking_Init();
  lock_at(30, edge);
  step(100, 0);
  for (i = 0; i < 2; ++i) assert(step(130+10*i, IR_BIT_M)->lock);
  assert(step(150, IR_BIT_M)->evt == TRACK_EVT_UNLOCK);
}

static void check_cross(void)
{
  Tracking_Init();
  assert(!step(0, 0x1D)->cross);
  assert(!step(10, 4)->after_cross);
  assert(!step(20, 0x1D)->cross);
  assert(step(30, 0x1D)->evt == TRACK_EVT_CROSS_START);
  assert(step(40, 4)->after_cross);
  Tracking_Init();
  lock_at(30, IR_BIT_R1);
  for (unsigned i=1; i<TRACK_CROSS_CONFIRM_FRAMES; ++i)
    assert(step(120+10*i, 31)->lock && !Tracking_GetState()->after_cross);
  assert(step(120+10*TRACK_CROSS_CONFIRM_FRAMES, 31)->evt == TRACK_EVT_CROSS_CLEAR);
  assert(!Tracking_GetState()->lock && motor_l == 420 && motor_r == 420);
}

static void begin_curve(uint32_t t)
{
  Tracking_Init();
  Tracking_EnableCalibratedCurve(t);
}

/* 镜像重放弯顶横线、尖角和直线虚线。每种情形从全新发车开始。 */
static void check_bend(uint8_t edge, uint8_t inner, uint8_t opposite)
{
  const uint8_t pair = edge | inner, band = pair | IR_BIT_M;
  const uint8_t dir = edge == IR_BIT_R1 ? 2u : 1u;
  const TrackingState_t *s;
  begin_curve(0);
  assert(step(10, IR_MASK)->cross);
  assert(step(20, pair)->after_cross);
  assert(step(30, opposite)->after_cross); /* 方向变化重新计数 */
  assert(step(40, edge)->after_cross);
  assert(step(50, pair)->after_cross);
  s = step(60, edge);
  assert(!s->after_cross && s->evt==TRACK_EVT_CROSS_EXIT && s->evt_dir==dir);
  assert(dir==2 ? (motor_l==700 && !motor_r) : (!motor_l && motor_r==700));
  assert(step(70, 0)->lock==dir);
  s=step(80, opposite);
  assert(s->lost && s->ir==opposite && !s->used_ir && s->lock==dir);
  assert(step(90, 0)->lock==dir);
  for (unsigned t=100; t<970; t+=10)
    assert(!step(t, t%40==0 ? opposite : 0)->stopped);
  assert(step(970, 0)->evt==TRACK_EVT_STOP_LOST);
  assert(!motor_l && !motor_r);

  begin_curve(0);
  step(0, IR_MASK); step(10, pair); step(20, edge);
  assert(step(60, edge)->after_cross); /* 漏采，不能连续确认 */
  assert(step(70, IR_BIT_M)->after_cross);
  assert(!step(80, 0)->lock && motor_l==motor_r);
  assert(step(90, IR_BIT_M)->used_ir==IR_BIT_M);

  /* 07 → 06 → 04 持续五帧 → 00。时间计数跨过 UINT32_MAX。 */
  uint32_t t=UINT32_MAX-65u;
  begin_curve(t);
  for (unsigned i=0;i<4;i++) step(t+i*10u,band);
  step(t+40u,inner|IR_BIT_M);
  for (unsigned i=5;i<=9;i++) step(t+i*10u,IR_BIT_M);
  s=step(t+100u,0);
  for (unsigned i=10;i<50;i++)
  {
    if (i>10) s=step(t+i*10u,0);
    assert(!s->stopped && !s->lock && s->lost && motor_l==400 && motor_r==400);
  }
  assert(step(t+500u,0)->evt==TRACK_EVT_STOP_LOST && !motor_l && !motor_r);

  /* 两份实车记录均有 13 帧侧带，回中 6 帧。模拟在 200 ms 找回中线。 */
  begin_curve(0);
  for (unsigned i=0;i<13;i++) step(i*10u,band);
  step(130,inner|IR_BIT_M);
  for (unsigned i=14;i<19;i++) step(i*10u,IR_BIT_M);
  assert(step(190,0)->evt==TRACK_EVT_WIDE_CORNER);
  for (unsigned i=20;i<39;i++) step(i*10u,0);
  assert(dir==2 ? motor_r==-220 : motor_l==-220);
  assert(!step(390,IR_BIT_M)->lost && motor_l==400 && motor_r==400);
  for (unsigned ms=400;ms<=540;ms+=10) s=step(ms,IR_BIT_M);
  assert(!s->lock && !s->lost);
  assert(!step(550,0)->lock && motor_l==400 && motor_r==400);

  /* 普通偏侧丢线仍在 80 ms 后向前探。 */
  begin_curve(0);
  step(0,inner);
  assert(step(10,0)->evt==TRACK_EVT_LOST_LOCK);
  for (unsigned i=2;i<=9;i++) step(i*10u,0);
  assert(motor_l>0 && motor_r>0 && motor_l!=motor_r);

  begin_curve(0);
  for (unsigned i=0;i<4;i++) step(i*10u,band);
  for (unsigned i=4;i<12;i++) step(i*10u,IR_BIT_M);
  assert(step(120,0)->evt!=TRACK_EVT_WIDE_CORNER && motor_l==motor_r);
  begin_curve(0);
  step(0,band); step(10,band); step(20,band); step(30,IR_BIT_M);
  assert(step(40,0)->evt!=TRACK_EVT_WIDE_CORNER && motor_l==motor_r);
  begin_curve(0);
  for (unsigned i=0;i<4;i++) step(i*10u,band);
  step(40,IR_MASK); step(50,IR_BIT_M);
  assert(step(60,0)->evt!=TRACK_EVT_WIDE_CORNER && motor_l==motor_r);

  begin_curve(0);
  step(10,inner);
  assert(step(20,0)->evt==TRACK_EVT_LOST_LOCK);
  assert(step(30,opposite)->lost && !Tracking_GetState()->used_ir);
  assert(step(40,opposite)->used_ir==opposite && !Tracking_GetState()->lost);

  /* s 的路口逻辑保持原样。 */
  Tracking_Init();
  step(0,IR_MASK); step(10,edge); step(20,edge);
  assert(step(30,edge)->after_cross);
}

/* 同侧三黑短窗投票和方向时限。左右镜像，包含回绕和长时间饱和。 */
static void check_simple_corner(int right)
{
  uint8_t band=right ? 7 : 28, pair=right ? 6 : 12, dir=right ? 2 : 1;
  uint8_t invalid[]={10, 15, 23, 27, 29, 30, 31, 21, right ? 16 : 1};
  const TrackingState_t *s;
  for (unsigned n=1;n<=460;n++)
  {
    uint32_t t=UINT32_MAX-95u;
    begin_curve(t);
    step(t,pair);
    for (unsigned i=0;i<n;i++) { t+=10; assert(!step(t,band)->lock); }
    step(t+10,pair); step(t+20,4);
    s=step(t+30,0);
    /* 第六帧开始连续大偏。返回两帧内路时仍受 TRACK_CURVE_EDGE_MAX_MS 外沿保护。 */
    if (n>=4u+TRACK_CURVE_EDGE_MAX_MS/10u) { assert(s->stopped && !motor_l && !motor_r); continue; }
    assert(!s->stopped && s->lock==(n>=6 ? dir : 0));
    assert((s->evt==TRACK_EVT_WIDE_CORNER)==(n>=6));
    assert(step(t+40,0)->evt==TRACK_EVT_NONE);
  }
  /* 每种八帧组合，票数达标即可，不能依赖某个固定插入位置。 */
  for (unsigned mask=0;mask<256;mask++)
    for (unsigned f=0;f<2;f++)
    {
      unsigned count=0;
      uint8_t blank=f ? (right ? 3 : 24) : pair;
      begin_curve(0);
      for (unsigned i=0;i<8;i++)
      {
        unsigned vote=(mask>>i)&1u;
        count+=vote;
        step(10*i,vote ? band : blank);
      }
      step(80,4); assert(motor_l==400 && motor_r==400);
      step(90,4); assert(motor_l==400 && motor_r==400);
      assert(step(100,0)->lock==(count>=6 ? dir : 0));
    }
  /* 分离黑可投票但不能独立锁向。四黑只能确认已有同侧证据。 */
  for (unsigned n=5;n<=6;n++)
  {
    uint8_t split=right ? 13 : 22, wide=right ? 15 : 30;
    begin_curve(0);
    for (unsigned j=0;j<8;j++) step(j*10,j<n ? split : pair);
    for (unsigned j=8;j<14;j++) step(j*10,wide);
    for (unsigned j=14;j<=34;j++) step(j*10,right ? 8 : 2);
    assert(step(350,0)->lock==(n==6 ? dir : 0));
    begin_curve(0);
    for (unsigned j=0;j<12;j++) step(j*10,split);
    step(120,4);
    assert(!step(130,0)->lock);
  }
  /* 对侧内路与中心同时离线也需确认方向，过期不锁。 */
  for (unsigned n=5;n<=6;n++)
    for (unsigned age=220;age<=230;age+=10)
    {
      begin_curve(0);
      for (unsigned j=0;j<n;j++) step(j*10,band);
      unsigned last=(n-1)*10;
      for (unsigned j=10;j<age;j+=10) step(last+j,IR_BIT_M | (right ? IR_BIT_L2 : IR_BIT_R2));
      assert(step(last+age,0)->lock==(n==6 && age==220 ? dir : 0));
    }
  /* 回中后孤立四黑不能续时。 */
  begin_curve(0);
  for (unsigned i=0;i<6;i++) step(i*10,band);
  for (unsigned i=6;i<42;i++) step(i*10,i==26 ? (right ? 15 : 30) : 4);
  assert(!step(420,0)->lock);
  /* 三票、两帧不再指向原侧、又三票，不能拼成有效方向。 */
  uint8_t interrupted[]={4,14,right ? 12 : 6};
  for (unsigned i=0;i<sizeof interrupted;i++)
  {
    begin_curve(0);
    for (unsigned j=0;j<8;j++) step(j*10,(j==3 || j==4) ? interrupted[i] : band);
    assert(right ? motor_l==700 && motor_r==250 : motor_l==250 && motor_r==700);
    step(80,4);
    assert(!step(90,0)->lock);
  }
  for (unsigned i=0;i<sizeof invalid;i++)
  {
    begin_curve(0);
    for (unsigned j=0;j<6;j++) step(j*10,band);
    step(60,invalid[i]); step(70,4);
    assert(step(80,0)->lock==(invalid[i]==(right ? 15 : 30) ? dir : 0));
    begin_curve(0);
    for (unsigned j=0;j<12;j++) step(j*10,invalid[i]);
    step(120,4);
    assert(step(130,0)->evt!=TRACK_EVT_WIDE_CORNER);
  }
  begin_curve(0);
  step(0,IR_MASK);
  for (unsigned t=10;t<=30;t+=10) step(t,right ? 3 : 24);
  for (unsigned t=40;t<=90;t+=10) step(t,band);
  assert(right ? motor_l==700 && !motor_r : motor_r==700 && !motor_l);
  step(100,right ? 16 : 1);
  assert(right ? motor_l==700 && !motor_r : motor_r==700 && !motor_l);
  step(110,4);
  assert(!step(120,0)->lock);
  /* 横穿后可提前恢复差速，但第 450 ms 内的三黑不能算进锐角。 */
  for (unsigned end=500;end<=510;end+=10)
  {
    begin_curve(0);
    step(0,IR_MASK);
    for (unsigned t=10;t<=30;t+=10) step(t,right ? 3 : 24);
    for (unsigned t=40;t<=end;t+=10) step(t,band);
    step(end+10,4);
    assert(step(end+20,0)->lock==(end==510 ? dir : 0));
  }
  for (unsigned age=210;age<=230;age+=10)
  {
    uint32_t t=UINT32_MAX-100u;
    begin_curve(t);
    for (unsigned j=0;j<6;j++) step(t+j*10,band);
    for (unsigned j=10;j<age;j+=10) step(t+50+j,4);
    assert(step(t+50+age,0)->lock==(age<=220 ? dir : 0));
  }
  /* 两内路夹白时算术偏差同样为零，不能冒充居中。 */
  begin_curve(0);
  for (unsigned j=0;j<6;j++) step(j*10,band);
  step(60,IR_BIT_L2 | IR_BIT_R2);
  assert(!step(70,0)->lock);
  for (unsigned k=0;k<7;k++)
  {
    begin_curve(0);
    if (k==0) Tracking_Init();
    if (k==1) step(0,IR_MASK);
    for (unsigned j=1;j<=6;j++) step(j*10,band);
    if (k==2) begin_curve(70);
    if (k==3) { assert(step(70,0)->evt!=TRACK_EVT_WIDE_CORNER); continue; }
    if (k==4) { step(70,pair); assert(step(80,0)->evt==TRACK_EVT_LOCK && Tracking_GetState()->lock==dir); continue; }
    step(70,4);
    assert(step(k==5 ? 100 : k==6 ? 90 : 80,0)->lock==(k==6 ? dir : 0));
  }
  begin_curve(0);
  for (unsigned j=0;j<6;j++) step(j*10+(j>=3 ? 20 : 0),band);
  step(80,4);
  assert(!step(90,0)->lock);
  begin_curve(0);
  for (unsigned j=0;j<6;j++) step(j*10,band);
  step(60,right ? 1 : 16);
  assert(step(70,0)->evt==TRACK_EVT_LOCK);
}

static void check_pwm_levels(void)
{
  const char *tuning[]={"base300","base750"};
  for (int i=0;i<2;i++)
    for (int j=0;j<2;j++)
    {
      assert(track_tune(tuning[i]) && track_tune(j ? "kp300" : "kp0"));
      for (int p=0;p<2;p++)
        for (uint8_t mask=1;mask<32;mask++)
        {
          Tracking_Init();
          if (p) Tracking_EnableCalibratedCurve(0);
          for (unsigned t=0;t<100;t+=10)
          {
            assert(!step(t,mask)->lock);
            if (p && (mask==IR_BIT_L1 || mask==IR_BIT_R1) && t>=30)
              assert(mask==IR_BIT_R1 ? (motor_l==700 && motor_r==-350) : (motor_l==-350 && motor_r==700));
            else
              assert(motor_l>=0 && motor_r>=0);
          }
        }
    }
  assert(track_tune("base300") && track_tune("kp150"));
  begin_curve(0);
  step(0,2);
  for (unsigned t=10;t<=90;t+=10) step(t,0);
  assert(motor_l==375 && motor_r==300);
  begin_curve(0);
  step(0,1); step(10,0); step(20,4); step(30,7);
  assert(motor_l==375 && motor_r==300);
  Tracking_ResetParams();
  begin_curve(0);
  step(0,6); assert(motor_l==525 && motor_r==275);
  step(5,12); assert(motor_l==275 && motor_r==525);
  step(10,2); assert(motor_l==700 && motor_r==250);
  step(20,3); assert(motor_l==700 && !motor_r);
  step(30,4); assert(motor_l==400 && motor_r==400);
}

static void check_wide_center(uint8_t edge)
{
  const uint8_t wide = IR_BIT_L2 | IR_BIT_M | IR_BIT_R2;
  const uint8_t pair = IR_BIT_M | (edge == IR_BIT_L1 ? IR_BIT_L2 : IR_BIT_R2);
  begin_curve(0);
  step(0,edge);
  assert(step(10,0)->lock);
  step(90,pair);
  step(100,IR_BIT_M);
  assert(step(110,wide)->center_cnt==0 && motor_l>0 && motor_r>0);
  assert(step(120,wide)->lock);
  assert(step(130,IR_BIT_M)->lock);
  assert(step(140,pair)->lock);
  assert(step(150,pair)->evt==TRACK_EVT_UNLOCK);

  begin_curve(0);
  step(0,edge);
  assert(step(10,0)->lock);
  for (unsigned t=20;t<10+TRACK_TURN_MAX_MS;t+=10)
    assert(step(t,wide)->lock && !Tracking_GetState()->stopped);
  assert(step(10+TRACK_TURN_MAX_MS,wide)->evt==TRACK_EVT_STOP_TURN);
  assert(!motor_l && !motor_r);
}

static void check_locked_cross(int right)
{
  const uint8_t edge=right ? IR_BIT_R1 : IR_BIT_L1;
  const uint8_t dir=right ? 2 : 1;
  const uint8_t partial=IR_MASK ^ (right ? IR_BIT_L2 : IR_BIT_R2);
  const unsigned n=TRACK_CROSS_CONFIRM_FRAMES;
  for (unsigned mode=0;mode<2;mode++)
  {
    Tracking_Init();
    if (mode) Tracking_EnableCalibratedCurve(0);
    step(0,edge);
    assert(step(10,0)->lock==dir);
    for (unsigned i=1;i<n;i++) assert(step(10+10*i,IR_MASK)->lock==dir);
    unsigned t=10+10*n;
    if (!mode)
    {
      assert(step(t,partial)->evt==TRACK_EVT_CROSS_CLEAR);
      continue;
    }
    for (unsigned i=0;i<=n;i++,t+=10) assert(step(t,partial)->lock==dir);
    for (unsigned i=1;i<n;i++,t+=10) assert(step(t,IR_MASK)->lock==dir);
    assert(step(t,IR_MASK)->evt==TRACK_EVT_CROSS_CLEAR);
    assert(!Tracking_GetState()->lock);
  }
  begin_curve(0);
  step(0,edge); step(10,0);
  for (unsigned t=20;t<10+TRACK_TURN_MAX_MS;t+=10) assert(step(t,partial)->lock==dir);
  assert(step(10+TRACK_TURN_MAX_MS,partial)->evt==TRACK_EVT_STOP_TURN);
  assert(!motor_l && !motor_r);
}

static void check_outer_pair(int right)
{
  uint8_t pair=right ? 3 : 24, edge=right ? 1 : 16;
  uint8_t opp_pair=right ? 24 : 3, opp_edge=right ? 16 : 1;
  uint8_t partial=right ? 0x1D : 0x17;
  uint8_t dir=right ? 2u : 1u;
  Tracking_ResetParams();
  begin_curve(0);
  for (unsigned t=0;t<80;t+=10)
  {
    const TrackingState_t *st=step(t,(uint8_t)(pair | IR_BIT_M));
    assert(!st->lock && !st->cross);
    if (t<50) assert(right ? motor_l==700 && motor_r==250 : motor_r==700 && motor_l==250);
    else assert(right ? motor_l==700 && !motor_r : motor_r==700 && !motor_l);
  }
  begin_curve(0);
  for (unsigned t=0;t<400;t+=10)
  {
    const TrackingState_t *st=step(t,pair);
    assert(!st->lock && st->error==(right ? 150 : -150));
    assert(right ? motor_l==700 && !motor_r : motor_r==700 && !motor_l);
  }
  /* p 模式单外路：前 3 帧 700/0 消抖，第 4 帧起 700/-350 跨死区快速回拉且不上锁，回双黑立即恢复 700/0。 */
  for (unsigned k=0;k<3;k++)
  {
    assert(!step(400+10*k,edge)->lock);
    assert(right ? motor_l==700 && !motor_r : motor_r==700 && !motor_l);
  }
  assert(!step(430,edge)->lock);
  assert(right ? motor_l==700 && motor_r==-350 : motor_r==700 && motor_l==-350);
  assert(!step(440,pair)->lock);
  assert(right ? motor_l==700 && !motor_r : motor_r==700 && !motor_l);
  step(450,edge);
  assert(step(460,0)->lock==dir);

  /* p 模式外双黑 03/18 持续满 TRACK_CURVE_EDGE_MAX_MS(4500ms) 触发 STOP_EDGE(覆盖 270° 圆环)；
   * 持续单外路 500ms 起收紧为 750/-350，切全白继续急转在 3030ms 触发 STOP_SHARP。 */
  begin_curve(0);
  for (unsigned t=0;t<TRACK_CURVE_EDGE_MAX_MS;t+=10)
  {
    const TrackingState_t *st=step(t,pair);
    assert(!st->stopped && !st->lock);
  }
  assert(step(TRACK_CURVE_EDGE_MAX_MS,pair)->evt==TRACK_EVT_STOP_EDGE && !motor_l && !motor_r);
  begin_curve(0);
  for (unsigned t=0;t<1400;t+=10)
  {
    const TrackingState_t *st=step(t,edge);
    assert(!st->stopped && !st->lock);
    if (t>=30 && t<500) assert(right ? motor_l==700 && motor_r==-350 : motor_r==700 && motor_l==-350);
    if (t>=500) assert(right ? motor_l==750 && motor_r==-350 : motor_r==750 && motor_l==-350);
  }
  assert(step(1400,0)->lock==dir);
  for (unsigned t=1410;t<30u+TRACK_SHARP_MAX_MS;t+=10) assert(!step(t,edge)->stopped);
  assert(step(30u+TRACK_SHARP_MAX_MS,edge)->evt==TRACK_EVT_STOP_SHARP && !motor_l && !motor_r);

  /* 屏蔽窗内持续单外路不进急转；带偏入弯确认横穿后，对侧 3 帧禁止提前解除屏蔽窗，同侧允许。 */
  begin_curve(0);
  assert(step(0,IR_MASK)->cross);
  for (unsigned t=10;t<=80;t+=10)
  {
    const TrackingState_t *st=step(t,edge);
    if (t<30) assert(st->after_cross && (right ? motor_l==700 && motor_r==250 : motor_r==700 && motor_l==250));
  }
  begin_curve(0);
  step(0,pair); step(10,pair); step(20,pair);
  assert(!step(30,partial)->cross);
  assert(step(40,partial)->evt==TRACK_EVT_CROSS_START);
  assert(step(50,partial)->cross);
  const TrackingState_t *st_cross_lock=step(60,opp_pair);
  assert(st_cross_lock->after_cross && st_cross_lock->evt==TRACK_EVT_LOCK &&
         st_cross_lock->lock==dir && !st_cross_lock->used_ir);
  assert(right ? (motor_l==700 && motor_r==-650) : (motor_l==-650 && motor_r==700));
  for (unsigned t=70;t<140;t+=10) assert(step(t,0)->lock==dir);
  assert(step(140,0)->lock==dir);
  assert(right ? (motor_l==700 && motor_r==-650) : (motor_l==-650 && motor_r==700));
  for (unsigned t=150;t<1560;t+=10) assert(!step(t,0)->stopped);
  assert(step(1560,0)->evt==TRACK_EVT_STOP_LOST && !motor_l && !motor_r);

  /* 弯道横穿锁向后回中解锁，s_cross_entry_dir 已清零，屏蔽窗内再遇全白不重锁。 */
  begin_curve(0);
  step(0,pair); step(10,pair); step(20,pair);
  assert(step(30,IR_MASK)->cross);
  assert(step(40,0)->lock==dir);
  step(120,IR_BIT_M); step(130,IR_BIT_M);
  assert(step(140,IR_BIT_M)->evt==TRACK_EVT_UNLOCK);
  for (unsigned t=150;t<=210;t+=10) step(t,IR_BIT_M); /* 超过 60ms 记忆窗，仍在 450ms 屏蔽窗内 */
  assert(!step(220,0)->lock && motor_l==400 && motor_r==400);

  /* 直道十字遇全白不锁向(虚线保持)。 */
  begin_curve(0);
  step(0,IR_BIT_M); step(10,IR_BIT_M); step(20,IR_BIT_M);
  assert(step(30,IR_MASK)->cross);
  assert(!step(40,0)->lock && motor_l==400 && motor_r==400);

  /* p 模式解锁 20ms 内全白报 evt=11 并上锁(前 30ms 保留 700/-100 缓冲后切 700/-600)，1500ms 停；纯 04 满 20ms(共 50ms)清记忆。 */
  begin_curve(0);
  step(0,edge); assert(step(10,0)->lock==dir);
  step(90,IR_BIT_M); step(100,IR_BIT_M);
  assert(step(110,IR_BIT_M)->evt==TRACK_EVT_UNLOCK);
  step(120,IR_BIT_M);
  const TrackingState_t *su=step(130,0);
  assert(su->evt==TRACK_EVT_UNLOCK_LOST && su->evt_val==20 && su->lock==dir);
  assert(right ? (motor_l==700 && motor_r==-100) : (motor_l==-100 && motor_r==700));
  for (unsigned t=140;t<210;t+=10) assert(step(t,0)->lock==dir);
  assert(step(210,0)->lock==dir);
  assert(right ? (motor_l==700 && motor_r==-650) : (motor_l==-650 && motor_r==700));
  for (unsigned t=220;t<1630;t+=10) assert(!step(t,0)->stopped);
  assert(step(1630,0)->evt==TRACK_EVT_STOP_LOST && !motor_l && !motor_r);

  /* 解锁超 300ms 遇虚线全白直行不偏转；60ms 内遇反向偏离清记忆不误锁旧向；单帧全白后回中可解锁。 */
  begin_curve(0);
  step(0,edge); assert(step(10,0)->lock==dir);
  step(90,IR_BIT_M); step(100,IR_BIT_M);
  assert(step(110,IR_BIT_M)->evt==TRACK_EVT_UNLOCK);
  for (unsigned t=120;t<=410;t+=10) step(t,IR_BIT_M);
  assert(!step(420,0)->lock && motor_l==400 && motor_r==400);
  begin_curve(0);
  step(0,edge); assert(step(10,0)->lock==dir);
  step(90,IR_BIT_M); step(100,IR_BIT_M);
  assert(step(110,IR_BIT_M)->evt==TRACK_EVT_UNLOCK);
  step(120,right ? IR_BIT_L2 : IR_BIT_R2);
  const TrackingState_t *sopp=step(130,0);
  assert(!sopp->lock && sopp->evt==TRACK_EVT_LOST_LOCK && sopp->evt_dir==(right ? 1u : 2u));
  begin_curve(0);
  step(0,edge); assert(step(10,0)->lock==dir);
  step(90,IR_BIT_M); step(100,IR_BIT_M);
  assert(step(110,IR_BIT_M)->evt==TRACK_EVT_UNLOCK);
  assert(step(120,0)->evt==TRACK_EVT_UNLOCK_LOST);
  for (unsigned t=130;t<=190;t+=10) step(t,IR_BIT_M);
  assert(step(200,IR_BIT_M)->evt==TRACK_EVT_UNLOCK);
  begin_curve(0);
  step(0,pair); step(10,pair); step(20,pair);
  assert(step(30,IR_MASK)->evt==TRACK_EVT_CROSS_START);
  assert(step(40,pair)->after_cross);
  assert(step(50,pair)->after_cross);
  assert(step(60,pair)->evt==TRACK_EVT_CROSS_EXIT && !Tracking_GetState()->after_cross);

  /* recent 窗内再次遇横穿须按新入弯方向刷新，不残留旧方向。 */
  begin_curve(0);
  step(0,pair); step(10,pair); step(20,pair);
  assert(step(30,IR_MASK)->cross);
  step(40,4); step(50,4); step(60,4);
  assert(step(70,IR_MASK)->cross);
  step(80,opp_edge); step(90,opp_edge);
  assert(step(100,opp_edge)->evt==TRACK_EVT_CROSS_EXIT);

  /* 微偏直道十字(未压外路)不设 s_cross_entry_dir，对侧 3 帧正常解除屏蔽窗。 */
  begin_curve(0);
  uint8_t mild=right ? 6 : 12;
  step(0,mild); step(10,mild); step(20,mild);
  assert(step(30,IR_MASK)->cross);
  step(40,opp_pair); step(50,opp_pair);
  assert(step(60,opp_pair)->evt==TRACK_EVT_CROSS_EXIT);

  /* 弯道入横线后若已真回中(04)，清 s_cross_entry_dir 允许正常接反弯；
   * 未回中时即使扫到对侧内路再见对侧外沿或全白，仍沿入弯方向找线。 */
  begin_curve(0);
  step(0,pair); step(10,pair); step(20,pair);
  assert(step(30,IR_MASK)->cross);
  assert(step(40,IR_BIT_M)->after_cross);
  step(50,opp_pair); step(60,opp_pair);
  assert(step(70,opp_pair)->evt==TRACK_EVT_CROSS_EXIT);

  begin_curve(0);
  uint8_t opp_inner=right ? IR_BIT_L2 : IR_BIT_R2;
  step(0,pair); step(10,pair); step(20,pair);
  assert(step(30,IR_MASK)->cross);
  step(40,opp_inner);
  const TrackingState_t *st_opp=step(50,opp_edge);
  assert(!st_opp->used_ir && st_opp->evt==TRACK_EVT_LOCK && st_opp->lock==dir);
  assert(right ? (motor_l==700 && motor_r==-650) : (motor_l==-650 && motor_r==700));

  /* 侧三黑确认后经 1～2 帧分离单外(05/14)再全白，按直角锁向；直行 04->05->00 不误锁。 */
  uint8_t split_m=(uint8_t)(IR_BIT_M | edge), band=(uint8_t)(pair | IR_BIT_M);
  for (unsigned rep=1;rep<=2;rep++)
  {
    begin_curve(0);
    for (unsigned t=0;t<80;t+=10) step(t,band);
    for (unsigned k=0;k<rep;k++) assert(step(80+10*k,split_m)->used_ir==edge);
    const TrackingState_t *sl=step(80+10*rep,0);
    assert(sl->evt==TRACK_EVT_LOCK && sl->lock==dir);
  }
  begin_curve(0);
  step(0,IR_BIT_M);
  assert(step(10,split_m)->used_ir==IR_BIT_M);
  assert(!step(20,0)->lock && motor_l==400 && motor_r==400);
  /* s 模式下 07x8->05->00 不触发标定专用直角补锁。 */
  Tracking_Init();
  for (unsigned t=0;t<80;t+=10) step(t,band);
  step(80,split_m);
  assert(!step(90,0)->lock);

  /* 弯道入横线前经 0E/对侧四黑前缘(0F/1E)再进 1F，须保持原入弯方向与外路选线。 */
  uint8_t opp_quad=right ? 0x1Eu : 0x0Fu, same_quad=right ? 0x0Fu : 0x1Eu;
  uint8_t split_both=0x1Bu, split_asym=(uint8_t)(pair | opp_edge);
  begin_curve(0);
  step(0,pair); step(10,pair); step(20,pair); step(30,mild);
  step(40,0x0Eu); step(50,0x0Eu);
  for (unsigned t=60;t<=90;t+=10) step(t,opp_quad);
  assert(step(100,IR_MASK)->cross);
  assert(right ? (motor_l==475 && motor_r==325) : (motor_l==325 && motor_r==475));
  assert(step(110,split_both)->used_ir==pair);
  assert(step(120,split_asym)->used_ir==pair);
  assert(step(130,0x11u)->used_ir==edge);
  assert(!step(140,opp_edge)->used_ir && Tracking_GetState()->evt==TRACK_EVT_LOCK &&
         Tracking_GetState()->lock==dir);
  assert(step(150,opp_edge)->lock==dir);
  assert(step(160,0)->lock==dir);

  /* 缓弯末帧同侧四黑首触外路进 1F，仍由 prev 锁存同侧选线。 */
  begin_curve(0);
  step(0,mild); step(10,mild); step(20,mild);
  step(30,same_quad);
  assert(step(40,IR_MASK)->cross);
  assert(step(50,split_both)->used_ir==pair);
  assert(step(60,0x11u)->used_ir==edge);

  /* 曾压外路经 4 帧内路过渡仍保持外路标记(M2 场景)，超 8 帧内路才衰减不误锁。 */
  begin_curve(0);
  step(0,pair);
  for (unsigned k=1;k<=4;k++) step(10*k,mild);
  step(50,0x0Eu); step(60,opp_quad);
  assert(step(70,IR_MASK)->cross);
  assert(step(80,split_both)->used_ir==pair);
  begin_curve(0);
  step(0,pair);
  for (unsigned k=1;k<=TRACK_BIAS_EDGE_MISS_MAX+1u;k++) step(10*k,mild);
  assert(step(10u*(TRACK_BIAS_EDGE_MISS_MAX+2u),IR_MASK)->cross);
  assert(step(10u*(TRACK_BIAS_EDGE_MISS_MAX+3u),split_both)->used_ir==split_both);

  /* 斜横穿弯道十字：持续单侧弯道(>=10帧)经 M 短窗(<=40ms)过渡到对侧外三黑，按原入弯方向上锁；
   * 仅 8 帧短修正或超 40ms 过渡不得误判(图 B B1/B3 阶梯左直角场景)，且双侧镜像对称。 */
  {
    uint8_t opp_band = right ? (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M) : (IR_BIT_M | IR_BIT_R2 | IR_BIT_R1);
    uint8_t opp_mild = right ? (IR_BIT_L2 | IR_BIT_M) : (IR_BIT_M | IR_BIT_R2);
    uint8_t expected_lock = right ? TRACK_DIR_RIGHT : TRACK_DIR_LEFT;
    unsigned t0 = 10u * TRACK_OBLIQUE_CURVE_FRAMES;
    begin_curve(0);
    for (unsigned k=0;k<TRACK_OBLIQUE_CURVE_FRAMES;k++) step(10*k,pair);
    step(t0,band); step(t0+10,mild); step(t0+20,IR_BIT_M); step(t0+30,opp_mild);
    const TrackingState_t *st=step(t0+40,opp_band);
    assert(st->lock==expected_lock && st->evt==TRACK_EVT_LOCK && st->after_cross);
    /* 1 帧未确认的 17/1D 不清掉斜横穿弯道记忆，紧接对侧外三黑立即按入弯方向上锁(M3 场景)。 */
    begin_curve(0);
    for (unsigned k=0;k<TRACK_OBLIQUE_CURVE_FRAMES;k++) step(10*k,pair);
    step(t0,band); step(t0+10,right ? 0x1Du : 0x17u);
    st=step(t0+20,opp_band);
    assert(st->lock==expected_lock && st->evt==TRACK_EVT_LOCK && st->after_cross);
    /* 仅 8 帧短修正经 50ms 过渡到对侧 1C/07(图 B 阶梯直角 B1/B3)不得误触发斜横穿锁向。 */
    begin_curve(0);
    for (unsigned k=0;k<4;k++) step(10*k,pair);
    for (unsigned k=4;k<8;k++) step(10*k,band);
    step(80,mild); step(90,0x0Eu); step(100,0x0Eu); step(110,opp_mild);
    st=step(120,opp_band);
    assert(st->lock==TRACK_DIR_NONE && !st->after_cross);
  }

  /* 分离锐角(16/13->1E 或镜像 0D/19->0F)经顶点单帧 1F 与尖端对侧尾沿(0F/07)不反转向、按原锐角方向 evt=17 锁向。 */
  {
    uint8_t split_a = right ? (IR_BIT_L2 | IR_BIT_M | IR_BIT_R1) : (IR_BIT_L1 | IR_BIT_M | IR_BIT_R2);
    uint8_t split_b = right ? (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_R1) : (IR_BIT_L1 | IR_BIT_R2 | IR_BIT_R1);
    uint8_t wide_in = right ? (IR_BIT_L2 | IR_BIT_M | IR_BIT_R2 | IR_BIT_R1) : (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M | IR_BIT_R2);
    uint8_t wide_opp = right ? (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M | IR_BIT_R2) : (IR_BIT_L2 | IR_BIT_M | IR_BIT_R2 | IR_BIT_R1);
    uint8_t band_opp = right ? (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M) : (IR_BIT_M | IR_BIT_R2 | IR_BIT_R1);
    uint8_t expected_dir = right ? TRACK_DIR_RIGHT : TRACK_DIR_LEFT;
    /* F1 形态：6 帧 16/0D -> 4 帧 1E/0F -> 0E -> 对侧 0F/1E -> 对侧 07/1C -> 04 -> 00。 */
    begin_curve(0);
    unsigned t=0;
    for (int k=0;k<6;k++,t+=10) step(t,split_a);
    for (int k=0;k<4;k++,t+=10) step(t,wide_in);
    for (int k=0;k<3;k++,t+=10) step(t,0x0Eu);
    for (int k=0;k<4;k++,t+=10) step(t,wide_opp);
    for (int k=0;k<10;k++,t+=10)
    {
      step(t,band_opp);
      assert(motor_l==400 && motor_r==400);
    }
    step(t,IR_BIT_M); t+=10;
    const TrackingState_t *st=step(t,0);
    assert(st->lock==expected_dir && st->evt==TRACK_EVT_WIDE_CORNER);
    /* F2 形态：7 帧 13/19 -> 4 帧 1E/0F -> 1 帧 1F 不误触 cross -> 对侧 0F/07 -> 00。 */
    begin_curve(0);
    t=0;
    for (int k=0;k<7;k++,t+=10) step(t,split_b);
    for (int k=0;k<4;k++,t+=10) step(t,wide_in);
    assert(!step(t,IR_MASK)->cross); t+=10;
    for (int k=0;k<4;k++,t+=10) step(t,wide_opp);
    for (int k=0;k<6;k++,t+=10) step(t,band_opp);
    st=step(t,0);
    assert(st->lock==expected_dir && st->evt==TRACK_EVT_WIDE_CORNER);
    /* 图 B 尖锐角形态：7 帧 19/13 -> 3 帧 1B 汇合 -> 4 帧 1F/17(或 1D) 尖端黑块不误判十字 -> 对侧尾沿 1C/18/10 -> 00 仍按原锐角 evt=17 锁向。 */
    begin_curve(0);
    t=0;
    for (int k=0;k<7;k++,t+=10) step(t,split_b);
    for (int k=0;k<3;k++,t+=10) step(t,0x1Bu);
    for (int k=0;k<4;k++,t+=10) assert(!step(t,IR_MASK)->cross);
    for (int k=0;k<5;k++,t+=10)
    {
      step(t,band_opp);
      assert(motor_l==400 && motor_r==400);
    }
    step(t,opp_edge); t+=10;
    st=step(t,0);
    assert(st->lock==expected_dir && st->evt==TRACK_EVT_WIDE_CORNER);
    /* 图 B B1/B3 形态：4 帧 19/13 -> 4 帧 11(L1|R1) -> 3 帧 13/19 汇合 -> 5 帧 17/1D 尖端不误判十字 -> 对侧尾沿 -> 00 触发 evt=17。 */
    {
      uint8_t meet_split = right ? (IR_BIT_L1 | IR_BIT_R2 | IR_BIT_R1) : (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_R1);
      uint8_t apex_part = right ? (IR_BIT_L1 | IR_BIT_M | IR_BIT_R2 | IR_BIT_R1) : (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M | IR_BIT_R1);
      begin_curve(0);
      t=0;
      for (int k=0;k<4;k++,t+=10) step(t,split_b);
      for (int k=0;k<4;k++,t+=10) step(t,0x11u);
      for (int k=0;k<3;k++,t+=10) step(t,meet_split);
      for (int k=0;k<5;k++,t+=10) assert(!step(t,apex_part)->cross);
      for (int k=0;k<5;k++,t+=10)
      {
        step(t,band_opp);
        assert(motor_l==400 && motor_r==400);
      }
      step(t,opp_edge); t+=10;
      st=step(t,0);
      assert(st->lock==expected_dir && st->evt==TRACK_EVT_WIDE_CORNER);
    }
    /* P5.11.36 F1/F2 形态：偏外进分离锐角(12->1A->0A/0B->0F->07->03->02->00，或右镜像)，M 为白仍须确认锐角顶点不反转向。 */
    {
      uint8_t split_c = right ? (IR_BIT_L2 | IR_BIT_R1) : (IR_BIT_L1 | IR_BIT_R2);
      uint8_t meet_c = right ? (IR_BIT_L2 | IR_BIT_R2 | IR_BIT_R1) : (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_R2);
      uint8_t pair_opp = right ? (IR_BIT_L1 | IR_BIT_L2) : (IR_BIT_R2 | IR_BIT_R1);
      uint8_t inner_opp = right ? IR_BIT_L2 : IR_BIT_R2;
      begin_curve(0);
      t=0;
      for (int k=0;k<6;k++,t+=10) step(t,split_c);
      for (int k=0;k<4;k++,t+=10) step(t,meet_c);
      step(t,IR_BIT_L2 | IR_BIT_R2); t+=10;
      for (int k=0;k<5;k++,t+=10) step(t,wide_opp);
      for (int k=0;k<10;k++,t+=10)
      {
        step(t,band_opp);
        assert(motor_l==400 && motor_r==400);
      }
      for (int k=0;k<5;k++,t+=10) step(t,pair_opp);
      step(t,inner_opp); t+=10;
      st=step(t,0);
      assert(st->lock==expected_dir && st->evt==TRACK_EVT_WIDE_CORNER);
    }
  }

  /* 快速直道入直角：3~4 帧纯外三黑(未满 6 票也未见单外路)后直接全白，立即按该侧上锁不走前探。 */
  begin_curve(0);
  for (unsigned k=0;k<4;k++) step(10*k,band);
  {
    const TrackingState_t *sc=step(40,0);
    assert(sc->lock==dir && sc->evt==TRACK_EVT_LOCK);
    assert(right ? (motor_l==700 && motor_r==-650) : (motor_l==-650 && motor_r==700));
    step(120,0);
    assert(right ? (motor_l==700 && motor_r==-650) : (motor_l==-650 && motor_r==700));
  }

  /* 外双黑(03/18)连续 2 帧全白升为锁向原地转，不再进入 evt=7 前探(F2 场景)；单帧全白不误锁。 */
  begin_curve(0);
  step(0,pair); step(10,pair);
  assert(step(20,0)->evt==TRACK_EVT_LOST_LOCK && !Tracking_GetState()->lock);
  {
    const TrackingState_t *sp=step(30,0);
    assert(sp->lock==dir && sp->evt==TRACK_EVT_LOCK);
    step(100,0);
    assert(right ? (motor_l==700 && motor_r==-650) : (motor_l==-650 && motor_r==700));
    /* 外双黑经内路过渡(03->02->00 或镜像 18->08->00)前 420ms 用 700/50 前探跨虚线白隙，满 420ms 仍全白再升锁。 */
    uint8_t inner_side = right ? IR_BIT_R2 : IR_BIT_L2;
    begin_curve(0);
    step(0,pair); step(10,pair); step(20,inner_side);
    assert(step(30,0)->evt==TRACK_EVT_LOST_LOCK && !Tracking_GetState()->lock);
    assert(right ? (motor_l==700 && motor_r==50) : (motor_l==50 && motor_r==700));
    for (unsigned t=40; t<450; t+=10) assert(!step(t,0)->lock);
    assert(step(450,0)->lock==dir && Tracking_GetState()->evt==TRACK_EVT_LOCK);
    /* 外三黑(1C/07)经 1 帧同侧内双黑(0C/06)和 1 帧单内路(08/02)遇全白，首帧全白直接锁向。 */
    begin_curve(0);
    step(0,band); step(10,band); step(20,band); step(30,mild); step(40,inner_side);
    assert(step(50,0)->lock==dir && Tracking_GetState()->evt==TRACK_EVT_LOCK);
    assert(step(60,0)->lock==dir);
    /* 纯内路虚线间隙(04->02->00，无近期外路压线)使用不反转内轮的 700/50 纠偏，兼顾力度与防甩摆。 */
    begin_curve(0);
    step(0,IR_BIT_M); step(10,inner_side);
    assert(step(20,0)->evt==TRACK_EVT_LOST_LOCK && !Tracking_GetState()->lock);
    assert(right ? (motor_l==700 && motor_r==50) : (motor_l==50 && motor_r==700));
    assert(!step(30,0)->lock);
    assert(right ? (motor_l==700 && motor_r==50) : (motor_l==50 && motor_r==700));
    /* p 模式小圆环锁向回正(20..500ms)用 600/-650 微后撤紧转防低电滑出短尾，持续压外沿满 500ms 收紧为 750/-350。 */
    begin_curve(0);
    step(0,edge);
    assert(step(10,0)->lock==dir);
    for (unsigned t=20;t<510;t+=10)
    {
      step(t,edge);
      assert(right ? (motor_l==600 && motor_r==-650) : (motor_l==-650 && motor_r==600));
    }
    step(510,edge);
    assert(right ? (motor_l==750 && motor_r==-350) : (motor_l==-350 && motor_r==750));
    step(520,pair);
    assert(right ? (motor_l==750 && motor_r==-350) : (motor_l==-350 && motor_r==750));
    /* p 模式稳定弯道遇横条未叠出 L1+M+R1 直接经 0D/19(镜像 16/13) 过渡到 11(L1+R1) 再全白：
     * 11 保持原入弯侧外路不归零，随后两帧全白按原方向锁向(图 B B2/B1 场景，左右对称)。 */
    {
      uint8_t split_mid = right ? (IR_BIT_L2 | IR_BIT_M | IR_BIT_R1) : (IR_BIT_L1 | IR_BIT_M | IR_BIT_R2);
      uint8_t split_far = right ? (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_R1) : (IR_BIT_L1 | IR_BIT_R2 | IR_BIT_R1);
      begin_curve(0);
      step(0,pair); step(10,pair); step(20,pair);
      assert(step(30,split_mid)->used_ir==edge);
      assert(step(40,split_far)->used_ir==edge);
      assert(step(50,0x11u)->used_ir==edge);
      assert(step(60,0x11u)->used_ir==edge);
      assert(step(70,0)->evt==TRACK_EVT_LOST_LOCK);
      assert(step(80,0)->lock==dir && Tracking_GetState()->evt==TRACK_EVT_LOCK);
    }
    /* p 模式默认高档居中进入长空白无线直行段：250ms 后 06/0C 回正 400/400 直行，满 TRACK_BLANK_LOST_MS 停机。 */
    {
      begin_curve(0);
      step(0,mild);
      assert(!step(10,0)->stopped && !Tracking_GetState()->lock);
      assert(right ? (motor_l==475 && motor_r==325) : (motor_l==325 && motor_r==475));
      for (unsigned t=20;t<10u+TRACK_BLANK_LOST_MS;t+=10)
      {
        const TrackingState_t *st=step(t,0);
        assert(!st->stopped && !st->lock);
        if (t>=10u+TRACK_DEADEND_WHITE_MS) assert(motor_l==400 && motor_r==400);
      }
      assert(step(10u+TRACK_BLANK_LOST_MS,0)->evt==TRACK_EVT_STOP_LOST && !motor_l && !motor_r);
    }
    /* p 模式高档锁向回中后纯中线 04 稳跑满 30ms 再遇全白(300ms 内)：不误触发 evt=11 原地锁向，
     * 而是以不反转内轮的 700/50(镜像 50/700) 沿原弯向弧探跨过虚线首隙；遇对侧偏离(0C/06)即清记忆。 */
    {
      begin_curve(0);
      step(0,edge);
      assert(step(10,0)->lock==dir);
      for (unsigned t=20;t<90;t+=10) step(t,edge);
      step(90,IR_BIT_M); step(100,IR_BIT_M);
      assert(step(110,IR_BIT_M)->evt==TRACK_EVT_UNLOCK);
      step(120,IR_BIT_M); step(130,IR_BIT_M); step(140,IR_BIT_M);
      const TrackingState_t *sb=step(150,0);
      assert(!sb->lock && sb->evt==TRACK_EVT_LOST_LOCK &&
             (right ? (motor_l==700 && motor_r==50) : (motor_l==50 && motor_r==700)));
    }
  }

  /* 尽头十字对称恢复：直道 1F 后短距断线满 250ms -> 倒车 280ms -> 扫侧1 -> 未见线则翻向扫侧2回中；左右镜像均通。 */
  {
    uint8_t approach = right ? (IR_BIT_M | IR_BIT_R2) : (IR_BIT_L2 | IR_BIT_M);
    uint8_t lead1 = right ? IR_BIT_R1 : IR_BIT_L1;
    uint8_t lead2 = right ? IR_BIT_L1 : IR_BIT_R1;
    /* 场景 A：第一侧即为续行支路。 */
    begin_curve(0);
    unsigned t=0;
    for (int k=0;k<3;k++,t+=10) step(t,approach);
    for (int k=0;k<5;k++,t+=10) assert(step(t,IR_MASK)->cross);
    for (int k=0;k<35;k++,t+=10) step(t,IR_BIT_M);
    for (int k=0;k<25;k++,t+=10) { step(t,0); assert(motor_l==400 && motor_r==400); }
    /* 第 26 帧(250ms)触发倒车 -450/-450。 */
    step(t,0); assert(motor_l==TRACK_DEADEND_REV_SPEED && motor_r==TRACK_DEADEND_REV_SPEED); t+=10;
    for (int k=1;k<28;k++,t+=10) { step(t,IR_BIT_M); assert(motor_l==TRACK_DEADEND_REV_SPEED); }
    /* 280ms 后切第一侧原地扫线，前 300ms 跳过断头 04，之后见 lead1 减速并在连续 3 帧居中后恢复正常循迹。 */
    step(t,IR_BIT_M);
    assert(right ? (motor_l==700 && motor_r==-650) : (motor_l==-650 && motor_r==700));
    for (unsigned k=1;k<30;k++) step(t+10*k,IR_BIT_M);
    step(t+300,lead1);
    assert(right ? (motor_l==700 && motor_r==-100) : (motor_l==-100 && motor_r==700));
    step(t+310,IR_BIT_M); step(t+320,IR_BIT_M);
    assert(step(t+330,IR_BIT_M)->evt==TRACK_EVT_UNLOCK && motor_l==400 && motor_r==400);

    /* 场景 B：第一侧为短假支路/灰砖(1F 不误解锁)，950ms 后自动翻向第二侧跨过断头找到真正支路。 */
    begin_curve(0);
    t=0;
    for (int k=0;k<3;k++,t+=10) step(t,approach);
    for (int k=0;k<5;k++,t+=10) step(t,IR_MASK);
    for (int k=0;k<35;k++,t+=10) step(t,IR_BIT_M);
    for (int k=0;k<25;k++,t+=10) step(t,0);
    for (int k=0;k<28;k++,t+=10) step(t,0);
    for (unsigned k=0;k<95;k++) step(t+10*k,k>40 ? IR_MASK : 0);
    /* 950ms 翻向第二侧！ */
    step(t+950,0);
    assert(right ? (motor_l==-650 && motor_r==700) : (motor_l==700 && motor_r==-650));
    for (unsigned k=1;k<95;k++) step(t+950+10*k,IR_BIT_M); /* 跨过 0° 断头不误解锁 */
    step(t+1900,lead2);
    assert(right ? (motor_l==-100 && motor_r==700) : (motor_l==700 && motor_r==-100));
    step(t+1910,IR_BIT_M); step(t+1920,IR_BIT_M);
    assert(step(t+1930,IR_BIT_M)->evt==TRACK_EVT_UNLOCK && motor_l==400 && motor_r==400);
  }

  /* 直道加速：起步结束后纯 04 满 20 帧升至 500/500，任一偏离/丢线/漏采即刻退回；s 模式不加速。 */
  begin_curve(0);
  step(0,mild); /* 退出起步加速 */
  for (unsigned k=1;k<TRACK_STRAIGHT_CONFIRM_FRAMES;k++)
  {
    step(10*k,IR_BIT_M);
    assert(motor_l==400 && motor_r==400);
  }
  step(10*TRACK_STRAIGHT_CONFIRM_FRAMES,IR_BIT_M);
  assert(motor_l==TRACK_STRAIGHT_SPEED && motor_r==TRACK_STRAIGHT_SPEED);
  step(10*(TRACK_STRAIGHT_CONFIRM_FRAMES+1u),0);
  assert(motor_l==400 && motor_r==400);
  step(10*(TRACK_STRAIGHT_CONFIRM_FRAMES+2u),IR_BIT_M);
  assert(motor_l==400 && motor_r==400);
  assert(track_tune("base550"));
  begin_curve(0);
  step(0,mild);
  for (unsigned k=1;k<=TRACK_STRAIGHT_CONFIRM_FRAMES+2u;k++) step(10*k,IR_BIT_M);
  assert(motor_l==550 && motor_r==550);
  Tracking_ResetParams();
  Tracking_Init();
  for (unsigned k=0;k<=TRACK_STRAIGHT_CONFIRM_FRAMES+5u;k++)
  {
    step(10*k,IR_BIT_M);
    assert(motor_l==400 && motor_r==400);
  }
}

static void check_split_curve(int right)
{
  uint8_t edge=right ? IR_BIT_R1 : IR_BIT_L1;
  uint8_t pair=right ? 3 : 24, opposite=right ? 24 : 3;
  uint8_t split=edge | opposite, near_mid=edge | (right ? 12 : 6);
  const TrackingState_t *s;
  Tracking_ResetParams();
  begin_curve(0);
  step(0,pair); step(10,pair); step(20,pair);
  for (unsigned t=30;t<130;t+=10)
  {
    s=step(t,t<80 ? near_mid : split);
    assert(s->used_ir==edge && !s->cross && !s->lock);
    assert(right ? motor_l>motor_r : motor_l<motor_r);
  }
  assert(step(130,opposite)->used_ir==opposite);
  assert(right ? motor_l<motor_r : motor_l>motor_r);
  begin_curve(0);
  step(0,pair); step(10,pair);
  assert(step(20,split)->used_ir==opposite);
  for (unsigned k=0;k<4;k++)
  {
    begin_curve(0);
    step(0,pair); step(10,pair); step(20,pair);
    if (k==0) step(30,0);
    if (k==1) step(30,IR_BIT_M);
    if (k==2) step(30,IR_MASK);
    unsigned t=k==3 ? 50u : 40u; /* 漏采间隔须大于两个周期 */
    step(t,pair);
    assert(step(t+10,split)->used_ir==opposite);
  }
  begin_curve(0);
  step(0,pair); step(10,pair); step(20,pair);
  assert(step(30,near_mid)->used_ir==edge);
  assert(step(40,IR_MASK)->cross);
  assert(step(50,split)->used_ir==edge); /* 横线出口仍有原侧外路 */
  assert(!step(60,opposite)->used_ir && Tracking_GetState()->lock==(right ? 2u : 1u));

  /* 已确认横线后，两端分离只能贡献一帧；弯道横穿遇全白/对侧残余直接按入弯侧锁向。 */
  for (unsigned n=0;n<=7;n++)
  for (unsigned k=0;k<9;k++)
  {
    begin_curve(0);
    step(0,pair); step(10,pair); step(20,pair);
    assert(step(30,IR_MASK)->cross);
    unsigned end=40+10*n;
    for (unsigned t=40;t<end;t+=10)
      assert(step(t,split)->after_cross);
    if (k==0) { assert(step(end,0)->lock==(right ? 2 : 1)); continue; }
    if (k==1 || k==2)
    {
      assert(step(end,edge)->after_cross);
      assert(step(end+10,k==1 ? 0 : IR_BIT_M)->lock==(k==1 ? (right ? 2 : 1) : 0));
      continue;
    }
    if (k==3)
    {
      assert(step(end,edge)->after_cross);
      assert(step(end+10,edge)->after_cross==(!n));
      if (!n) continue;
      assert(step(end+20,0)->lock==(right ? 2 : 1));
      continue;
    }
    if (k==4) step(end,IR_MASK);
    if (k==5) step(end,right ? IR_BIT_R2 : IR_BIT_L2);
    if (k==6) { assert(step(end,opposite)->lock==(right ? 2 : 1)); continue; }
    if (k==7) { assert(step(end,0)->lock==(right ? 2 : 1)); continue; }
    /* k=8 漏采 */
    unsigned next=end+(k==8 ? 20u : 10u);
    assert(step(next,edge)->after_cross);
    assert(step(next+10,edge)->after_cross);
  }

  begin_curve(0);
  step(0,pair); step(10,pair); step(20,pair);
  assert(!step(30,IR_BIT_L1|IR_BIT_M|IR_BIT_R1)->cross);
  assert(step(40,split)->used_ir==edge);
  assert(step(50,17)->used_ir==edge);
  assert(step(60,27)->used_ir==pair);
  assert(step(70,IR_BIT_M)->used_ir==IR_BIT_M);
  assert(step(80,split)->used_ir==opposite);

  begin_curve(0);
  uint8_t inner=right ? 6 : 12;
  step(0,inner); step(10,inner); step(20,inner);
  assert(step(30,IR_MASK)->cross);
  assert(step(40,split)->used_ir==opposite);
  begin_curve(0);
  step(0,pair); step(10,pair); step(20,pair);
  assert(step(30,IR_MASK)->cross);
  assert(step(60,split)->used_ir==opposite);
  begin_curve(0);
  step(0,pair); step(10,pair); step(20,pair);
  for (unsigned t=30;t<TRACK_CURVE_EDGE_MAX_MS;t+=10)
    assert(!step(t,split)->stopped);
  assert(step(TRACK_CURVE_EDGE_MAX_MS,split)->evt==TRACK_EVT_STOP_EDGE);
  assert(!motor_l && !motor_r);
  use_legacy_params();
}

static void check_curve_cross(void)
{
  Tracking_ResetParams();
  for (int right=0;right<2;++right)
  {
    uint8_t pair=right ? 6 : 12;
    begin_curve(0);
    step(0,pair); step(10,pair); step(20,pair);
    assert(!step(30,right ? 0x17 : 0x1D)->cross);
    for (unsigned ms=40;ms<340;ms+=10)
    {
      assert(step(ms,IR_MASK)->cross);
      assert(motor_l==(right ? 475 : 325) && motor_r==(right ? 325 : 475));
    }
    assert(step(340,IR_MASK)->evt==TRACK_EVT_STOP_CROSS && !motor_l && !motor_r);
    /* 短偏、漏采、居中、换向、丢线、候选取消和离开横线。 */
    for (int mode=0;mode<7;++mode)
    {
      begin_curve(0);
      step(0,pair); step(10,pair);
      unsigned t=20;
      if (mode)
      {
        step(t,pair); t+=10;
        if (mode==1) t+=30;
        if (mode==2) { step(t,4); t+=10; }
        if (mode==3) { step(t,right ? 12 : 6); t+=10; }
        if (mode==4) { step(t,0); t+=10; }
        if (mode>=5)
        {
          assert(step(t,mode==5 ? 0x1D : IR_MASK)->cross==(mode==6));
          t+=10; step(t,pair); t+=10;
        }
      }
      assert(step(t,IR_MASK)->cross && motor_l==420 && motor_r==420);
    }
  }
  use_legacy_params();
}

static void check_cross_limit(void)
{
  uint32_t t=UINT32_MAX-120u;
  begin_curve(t);
  for (unsigned i=0;i<300;i+=10)
  {
    const TrackingState_t *s=step(t+i,i==150 ? 0x17 : IR_MASK);
    assert(s->cross && !s->stopped && motor_l==420 && motor_r==420);
  }
  const TrackingState_t *s=step(t+300,IR_MASK);
  assert(s->stopped && s->evt==TRACK_EVT_STOP_CROSS && s->evt_val==300);
  assert(!motor_l && !motor_r && step(t+310,IR_BIT_M)->stopped);
  begin_curve(0);
  for (unsigned i=0;i<300;i+=10) assert(step(i,IR_MASK)->cross);
  assert(!step(300,IR_BIT_M)->stopped);
  for (unsigned i=310;i<610;i+=10) assert(step(i,IR_MASK)->cross);
  assert(step(610,IR_MASK)->evt==TRACK_EVT_STOP_CROSS);
}

static uint32_t approach_white(uint32_t t, int right, unsigned test)
{
  uint8_t pair=right ? 6 : 12, opposite=right ? 12 : 6;
  uint8_t band=right ? 7 : 28;
  begin_curve(t);
  for (int i=0;i<8;i++,t+=10) step(t,pair);
  for (int i=0;i<10;i++,t+=10) step(t,band);
  if (test==5) t+=20;
  if (test==2) step(t,right ? 30 : 15);
  else if (test==3) step(t,IR_MASK);
  else if (test==4) step(t,right ? 24 : 3);
  else step(t,pair);
  step(t+10,4);
  step(t+20,4);
  step(t+30,test ? opposite : 4);
  step(t+40,test ? opposite : 4);
  step(t+50,4);
  return t+60;
}

static void check_acute(int right)
{
  const uint8_t dir=right ? 2 : 1, edge=right ? 1 : 16;
  assert(track_tune("search-250") && track_tune("lost900") &&
         track_tune("acute1750") && track_tune("boost50"));
  for (unsigned test=0;test<6;test++)
  {
    uint32_t t=approach_white(UINT32_MAX-1300u,right,test);
    const TrackingState_t *s=step(t,0);
    if (test>=2)
    {
      assert(!s->lock && s->evt!=TRACK_EVT_WIDE_CORNER);
      continue;
    }
    assert(s->evt==TRACK_EVT_WIDE_CORNER && s->lock==dir);
    for (unsigned ms=10;ms<1750;ms+=10)
    {
      s=step(t+ms,0);
      int in=ms<80 ? -75 : -250;
      int out=ms<1000 ? 475 : 525;
      assert(!s->stopped && s->lock==dir);
      assert(right ? motor_l==out && motor_r==in : motor_l==in && motor_r==out);
    }
    if (!test)
    {
      s=step(t+1750,0);
      assert(s->evt==TRACK_EVT_STOP_LOST && s->evt_val==1750 && !motor_l && !motor_r);
    }
    else
    {
      /* 在时限处有效见线，立即撤销 boost，并按真实居中读数解锁。 */
      s=step(t+1750,edge);
      assert(s->lock==dir && (right ? motor_l==475 : motor_r==475));
      for (unsigned ms=1760;ms<=1840;ms+=10) s=step(t+ms,IR_BIT_M);
      assert(!s->lock && !s->stopped && motor_l==400 && motor_r==400);
    }
  }

  /* 断续跳黑不能延长总锁向。恢复再丢采用普通 lost。 */
  uint32_t t=approach_white(0,right,0);
  for (unsigned ms=0;ms<2000;ms+=10)
    assert(!step(t+ms,ms==1550 ? edge : 0)->stopped);
  assert(step(t+2000,0)->evt==TRACK_EVT_STOP_TURN && !motor_l && !motor_r);
  t=approach_white(0,right,1);
  for (unsigned ms=0;ms<1100;ms+=10) step(t+ms,ms==190 ? edge : 0);
  assert(step(t+1100,0)->evt==TRACK_EVT_STOP_LOST);

  /* 直角、虚线以及弱证据不能使用锐角时限。 */
  begin_curve(0);
  step(0,edge);
  assert(step(10,0)->evt==TRACK_EVT_LOCK);
  for (unsigned ms=20;ms<910;ms+=10) assert(!step(ms,0)->stopped);
  assert(step(910,0)->evt==TRACK_EVT_STOP_LOST);
  begin_curve(0);
  step(0,4);
  assert(!step(10,0)->lock && step(410,0)->evt==TRACK_EVT_STOP_LOST);
  begin_curve(0);
  for (unsigned i=0;i<4;i++) step(i*10,right ? 7 : 28);
  step(40,4);
  assert(step(50,0)->evt==TRACK_EVT_NONE);
  assert(step(450,0)->evt==TRACK_EVT_STOP_LOST);

  /* 事件 17 也使用专属时限，增量不能超过单轮最高指令。 */
  assert(track_tune("outer730"));
  begin_curve(0);
  for (unsigned i=0;i<8;i++) step(i*10,right ? 7 : 28);
  step(80,4);
  assert(step(90,0)->evt==TRACK_EVT_WIDE_CORNER);
  for (unsigned ms=100;ms<1840;ms+=10) assert(!step(ms,0)->stopped);
  assert(right ? motor_l==750 : motor_r==750);
  assert(step(1840,0)->evt==TRACK_EVT_STOP_LOST);
  use_legacy_params();
}

static void check_extended_acute(int right)
{
  const uint8_t edge=right ? IR_BIT_R1 : IR_BIT_L1;
  const TrackingState_t *s;
  Tracking_ResetParams();
  uint32_t start=approach_white(0,right,0);
  for (unsigned ms=0;ms<2200;ms+=10)
  {
    assert(!step(start+ms,0)->stopped);
    if (ms==0) assert(right ? motor_l==500 && motor_r==-750 : motor_l==-750 && motor_r==500);
  }
  assert(right ? motor_l==575 && motor_r==-750 : motor_l==-750 && motor_r==575);
  s=step(start+2200,0);
  assert(s->evt==TRACK_EVT_STOP_LOST && s->evt_val==2200 && !motor_l && !motor_r);
  assert(track_tune("acute2200"));
  /* 事件 17 持续全白，跨越旧的 2000 ms 保护。 */
  begin_curve(0);
  for (unsigned i=0;i<8;i++) step(i*10,right ? 7 : 28);
  step(80,4);
  assert(step(90,0)->evt==TRACK_EVT_WIDE_CORNER);
  assert(right ? motor_l==500 && motor_r==-750 : motor_l==-750 && motor_r==500);
  for (unsigned ms=10;ms<2200;ms+=10) assert(!step(90+ms,0)->stopped);
  assert(right ? motor_l==575 && motor_r==-750 : motor_l==-750 && motor_r==575);
  s=step(2290,0);
  assert(s->evt==TRACK_EVT_STOP_LOST && s->evt_val==2200 && !motor_l && !motor_r);

  /* 事件 17，刚好碰线、再次丢线及回绕。首次见线后总时限只能缩短。 */
  const unsigned cases[][2]={{1500,2000},{1900,2100},{2200,2400}};
  for (unsigned i=0;i<3;++i)
  {
    uint32_t t=approach_white(UINT32_MAX-1200u,right,0);
    for (unsigned ms=0;ms<cases[i][1];ms+=10)
    {
      s=step(t+ms,ms==cases[i][0] ? edge : 0);
      assert(!s->stopped && s->lock==(right ? 2 : 1));
      if (ms==cases[i][0]) assert(right ? motor_l==600 && motor_r==-650 : motor_l==-650 && motor_r==600);
    }
    s=step(t+cases[i][1],0);
    assert(s->evt==TRACK_EVT_STOP_TURN && s->evt_val==cases[i][1] && !motor_l && !motor_r);
  }
  uint32_t t=approach_white(0,right,0);
  for (unsigned ms=0;ms<2200;ms+=10) assert(!step(t+ms,0)->stopped);
  for (unsigned ms=2200;ms<=2280;ms+=10) s=step(t+ms,IR_BIT_M);
  assert(!s->stopped && !s->lock && motor_l==400 && motor_r==400);
  begin_curve(0);
  step(0,edge);
  assert(step(10,0)->evt==TRACK_EVT_LOCK);
  for (unsigned ms=20;ms<1510;ms+=10) assert(!step(ms,0)->stopped);
  assert(step(1510,0)->evt==TRACK_EVT_STOP_LOST);
  Tracking_ResetParams();
}

static int replay(const char *path, int calibrated)
{
  char line[512];
  unsigned count = 0, expected = 0, t, ir;
  char *end;
  int complete = 0;
  FILE *f = fopen(path, "rb");
  if (!f)
  {
    perror(path);
    return 1;
  }
  while (read_line(f, line, sizeof line))
  {
    if (!expected)
    {
      if (strncmp(line, "TRACE BEGIN ", 12) == 0)
      {
        unsigned long frames = strtoul(line + 12, &end, 10);
        if (*end || !frames || frames > 512) break;
        expected = (unsigned)frames;
        Tracking_Init();
        if (calibrated) Tracking_EnableCalibratedCurve(0);
      }
      continue;
    }
    if (strncmp(line, "TRACE END", 9) == 0)
    {
      complete = 1;
      break;
    }
    if (line[0] < '0' || line[0] > '9') continue;
    t = (unsigned)strtoul(line, &end, 10);
    if (*end != ',') break;
    ir = (unsigned)strtoul(end + 1, &end, 16);
    if (*end == ',' && ir <= 31)
    {
      const TrackingState_t *s = step(t, (uint8_t)ir);
      printf("%u,%02X,%d,%d,%d,%d,%d,%d,%d,%d,%02X\n", t, ir, s->error, s->left,
             s->right, s->lock, s->cross, s->after_cross, s->evt, s->stopped, (unsigned)s->used_ir);
      ++count;
    }
  }
  fclose(f);
  if (!complete || count != expected)
  {
    fprintf(stderr, "%s: TRACE %u/%u, end=%d\n", path, count, expected, complete);
    return 1;
  }
  return 0;
}

int main(int argc, char **argv)
{
  if (argc >= 3 && !strcmp(argv[2], "p"))
  {
    for (int i=3;i<argc;i++) if (!track_tune(argv[i])) return 1;
    return replay(argv[1], 1);
  }
  if (argc == 3 && track_tune(argv[2])) return replay(argv[1], 0);
  if (argc == 2) return replay(argv[1], 0);
  if (argc != 1) return 1;
  check_tuning();
  check_pwm_levels();
  use_legacy_params();
  check_legacy_defaults();
  check_signal();
  check_recovery(IR_BIT_R1,IR_BIT_R2);
  check_recovery(IR_BIT_L1,IR_BIT_L2);
  check_cross();
  check_cross_limit();
  check_curve_cross();
  check_wide_center(IR_BIT_L1);
  check_wide_center(IR_BIT_R1);
  check_locked_cross(0);
  check_locked_cross(1);
  check_outer_pair(0);
  check_outer_pair(1);
  check_split_curve(0);
  check_split_curve(1);
  check_curve(IR_BIT_R1);
  check_curve(IR_BIT_L1);
  check_arc(IR_BIT_R1, IR_BIT_R2);
  check_arc(IR_BIT_L1, IR_BIT_L2);
  check_bend(IR_BIT_R1, IR_BIT_R2, IR_BIT_L1);
  check_bend(IR_BIT_L1, IR_BIT_L2, IR_BIT_R1);
  check_simple_corner(1);
  check_simple_corner(0);
  check_acute(1);
  check_acute(0);
  check_extended_acute(1);
  check_extended_acute(0);
  /* 外双黑经 3 帧内路过渡(18->08x3->00，V2.0 B3 阶梯直角与 V2.7.1 B8 虚线白隙双场景)：
   * 前 410ms 保持 700/50 跨过虚线白隙，满 420ms 仍全白则升锁且见线无下溢误报 evt=9，左右完全对称。 */
  for (int right = 0; right < 2; ++right)
  {
    uint8_t pair = right ? (IR_BIT_R2 | IR_BIT_R1) : (IR_BIT_L1 | IR_BIT_L2);
    uint8_t inner = right ? IR_BIT_R2 : IR_BIT_L2;
    uint8_t dir = right ? 2u : 1u;
    begin_curve(0);
    step(0, pair); step(10, pair);
    step(20, inner); step(30, inner); step(40, inner);
    assert(step(50, 0)->evt == TRACK_EVT_LOST_LOCK && !Tracking_GetState()->lock);
    assert(right ? (motor_l == 700 && motor_r == 50) : (motor_l == 50 && motor_r == 700));
    for (unsigned t = 60; t < 470; t += 10) assert(!step(t, 0)->lock);
    assert(step(470, 0)->lock == dir && Tracking_GetState()->evt == TRACK_EVT_LOCK);
    assert(!step(480, inner)->stopped && Tracking_GetState()->evt == TRACK_EVT_NONE);
  }
  /* V2.4：外三黑经 <=80ms 短尾沿(含 2 帧 04，如 1C->0C×2->04×2->00，V2.3 B1 阶梯直角)立即锁向；
   * 连续 4 帧纯 04 清记忆不误锁；锁向见转向侧 06/0C 输出 700/0(镜像 0/700) 补足对正(第 3 帧见 04 即解，纯 06/0C 第 5 帧兜底解)。 */
  Tracking_ResetParams();
  for (int right = 0; right < 2; ++right)
  {
    uint8_t band = right ? 7u : 28u, mild = right ? 6u : 12u, edge = right ? 1u : 16u;
    uint8_t dir = right ? 2u : 1u;
    begin_curve(0);
    step(0, band); step(10, band); step(20, band);
    step(30, mild); step(40, mild); step(50, IR_BIT_M); step(60, IR_BIT_M);
    assert(step(70, 0)->lock == dir && Tracking_GetState()->evt == TRACK_EVT_LOCK);
    /* 连续 4 帧纯 04 清除 s_band_dir，不误锁直行。 */
    begin_curve(0);
    step(0, band); step(10, band); step(20, band);
    step(30, IR_BIT_M); step(40, IR_BIT_M); step(50, IR_BIT_M); step(60, IR_BIT_M);
    assert(!step(70, 0)->lock && motor_l == 400 && motor_r == 400);
    /* 锁向满 30ms 后短暂摸到外路再全白，立刻保持 700/-600 不再 30ms 700/-100 前冲。 */
    begin_curve(0);
    step(0, edge);
    assert(step(10, 0)->lock == dir);
    step(20, 0); step(30, 0);
    step(40, 0);
    assert(right ? (motor_l == 700 && motor_r == -650) : (motor_l == -650 && motor_r == 700));
    step(50, edge);
    assert(right ? (motor_l == 600 && motor_r == -650) : (motor_l == -650 && motor_r == 600));
    step(60, 0);
    assert(right ? (motor_l == 700 && motor_r == -650) : (motor_l == -650 && motor_r == 700));
    /* V2.6：锁向回中恢复 V2.3 柔和 3 帧解锁防第 4 弯过冲；解锁后 300ms 内经 04/06 入全白用 700/50 沿原弯向温和弧探接虚线，
     * 若解锁后已出现对侧偏离(0C/06)则清原弯记忆直行不反向偏探，左右完全对称。 */
    begin_curve(0);
    step(0, edge);
    assert(step(10, 0)->lock == dir);
    for (unsigned t = 20; t < 100; t += 10) step(t, edge);
    assert(step(100, mild)->lock == dir && motor_l > 0 && motor_r > 0);
    assert(step(110, mild)->lock == dir && motor_l > 0 && motor_r > 0);
    assert(step(120, mild)->evt == TRACK_EVT_UNLOCK);
    for (unsigned t = 130; t <= 280; t += 10) step(t, IR_BIT_M);
    assert(!step(290, 0)->lock && Tracking_GetState()->evt == TRACK_EVT_LOST_LOCK);
    assert(right ? (motor_l == 700 && motor_r == 50) : (motor_l == 50 && motor_r == 700));
    /* 解锁后若仍停在对侧微偏(0C/06)直接入全白，不向原弯向偏探(保 325/475 或 475/325 轻回)；
     * 若短暂对侧回拉(08/02->0C/06)后已回到 04 再遇 300ms 内全白(B6 场景)，仍沿原弯向 700/50(镜像 50/700) 弧探接首段虚线。 */
    {
      uint8_t opp_mild = right ? 12u : 6u;
      uint8_t opp_inner = right ? IR_BIT_L2 : IR_BIT_R2;
      begin_curve(0);
      step(0, edge);
      assert(step(10, 0)->lock == dir);
      for (unsigned t = 20; t < 100; t += 10) step(t, edge);
      step(100, IR_BIT_M); step(110, IR_BIT_M);
      assert(step(120, IR_BIT_M)->evt == TRACK_EVT_UNLOCK);
      for (unsigned t = 130; t <= 180; t += 10) step(t, IR_BIT_M);
      step(190, opp_mild);
      assert(!step(200, 0)->lock && Tracking_GetState()->evt == TRACK_EVT_NONE &&
             (right ? (motor_l == 325 && motor_r == 475) : (motor_l == 475 && motor_r == 325)));

      begin_curve(0);
      step(0, edge);
      assert(step(10, 0)->lock == dir);
      for (unsigned t = 20; t < 100; t += 10) step(t, edge);
      step(100, IR_BIT_M); step(110, IR_BIT_M);
      assert(step(120, IR_BIT_M)->evt == TRACK_EVT_UNLOCK);
      step(130, opp_inner); step(140, opp_mild);
      step(150, IR_BIT_M); step(160, IR_BIT_M); step(170, IR_BIT_M);
      assert(!step(180, 0)->lock && Tracking_GetState()->evt == TRACK_EVT_LOST_LOCK &&
             (right ? (motor_l == 700 && motor_r == 50) : (motor_l == 50 && motor_r == 700)));
    }
    /* V2.7：(1) 连续 12 帧外偏经 0E(内三黑对称回中)再遇对侧 1C/07(B5 场景)清斜横穿记忆不反锁；
     * (2) 连续 >=6 帧外双黑(18/03)经 08/02->0C/06 尾沿 80ms 内入全白(B2 场景)立即锁向；
     * 若仅 5 帧 18/03 或经 04 回中则不急锁，左右完全对称。 */
    {
      uint8_t pair = right ? (IR_BIT_R2 | IR_BIT_R1) : (IR_BIT_L1 | IR_BIT_L2);
      uint8_t inner = right ? IR_BIT_R2 : IR_BIT_L2;
      uint8_t opp_band = right ? 28u : 7u;
      uint8_t opp_mild = right ? 12u : 6u;
      begin_curve(0);
      for (unsigned k = 0; k < 4; ++k) step(10u * k, band);
      for (unsigned k = 4; k < 8; ++k) step(10u * k, pair);
      for (unsigned k = 8; k < 12; ++k) step(10u * k, band);
      step(120, 0x0Eu); step(130, 0x0Eu); step(140, opp_mild);
      const TrackingState_t *st_b5 = step(150, opp_band);
      assert(!st_b5->after_cross && !st_b5->lock);

      begin_curve(0);
      for (unsigned k = 0; k < 6; ++k) step(10u * k, pair);
      step(60, inner); step(70, mild);
      assert(step(80, 0)->lock == dir && Tracking_GetState()->evt == TRACK_EVT_LOCK);

      begin_curve(0);
      for (unsigned k = 0; k < 6; ++k) step(10u * k, pair);
      step(60, IR_BIT_M);
      assert(!step(70, 0)->lock && motor_l == 400 && motor_r == 400);

      begin_curve(0);
      for (unsigned k = 0; k < 5; ++k) step(10u * k, pair);
      step(50, inner);
      assert(!step(60, 0)->lock && Tracking_GetState()->evt == TRACK_EVT_LOST_LOCK);
    }
    /* V2.7.1：锁向转向在弯道横条处扫过同侧外路(10/01->1C/07->1E/0F->1F)并越过中线进入对侧 0F/07(镜像 1E/1C)
     * 连续 3 帧时，立即解锁并按当前偏差温和回线，防 180° 原地打转；未见过同侧外路时不得误解，左右完全对称。 */
    {
      uint8_t opp_quad = right ? 0x1Eu : 0x0Fu;
      uint8_t opp_tri  = right ? 0x1Cu : 0x07u;
      begin_curve(0);
      step(0, edge);
      assert(step(10, 0)->lock == dir);
      for (unsigned t = 20; t <= 90; t += 10) step(t, 0);
      /* 未见过同侧外路直接见对侧 0F/1E×3 不得提前解锁 */
      step(100, opp_quad); step(110, opp_quad);
      assert(step(120, opp_quad)->lock == dir);
      /* 见过同侧外路(edge->band)再扫过 1F 进对侧 0F/1E 满 3 帧立即解锁且不保留原向回锁记忆 */
      step(130, edge); step(140, band); step(150, IR_MASK);
      assert(step(160, opp_quad)->lock == dir);
      assert(step(170, opp_quad)->lock == dir);
      const TrackingState_t *st_u = step(180, opp_tri);
      assert(!st_u->lock && st_u->evt == TRACK_EVT_UNLOCK);
      assert(right ? (motor_l < motor_r) : (motor_l > motor_r));
      /* V2.7.4：锁向经长段全白(500ms)后落地连续 3 帧 04(B2 场景)立即解锁，不被扣除白时的 s_lock_start 卡住；
       * 若紧接 00(evt=11) 或单帧 04 后过冲到纯对侧(08/02)，首帧停甩(400/400)、第 2 帧即解锁反向回拉，
       * 且保留原弯向记忆 s_last_turn_dir 供回 04 后 300ms 内白隙 700/50 接回首段虚线(B1/B2/B3 场景)；
       * 锁向总时长仍不满 80ms 且未触发 evt=11 时不得提前解锁，左右完全对称。 */
      {
        uint8_t opp_inner = right ? IR_BIT_L2 : IR_BIT_R2;
        begin_curve(0);
        step(0, edge);
        assert(step(10, 0)->lock == dir);
        for (unsigned t = 20; t <= 500; t += 10) assert(step(t, 0)->lock == dir);
        assert(step(510, IR_BIT_M)->lock == dir);
        assert(step(520, IR_BIT_M)->lock == dir);
        assert(step(530, IR_BIT_M)->evt == TRACK_EVT_UNLOCK && !Tracking_GetState()->lock);
        assert(step(540, 0)->evt == TRACK_EVT_UNLOCK_LOST && Tracking_GetState()->lock == dir);
        step(550, 0);
        assert(step(560, opp_inner)->lock == dir && motor_l == 400 && motor_r == 400);
        const TrackingState_t *st_b2 = step(570, opp_inner);
        assert(!st_b2->lock && st_b2->evt == TRACK_EVT_UNLOCK);
        assert(right ? (motor_l == 250 && motor_r == 700) : (motor_l == 700 && motor_r == 250));
        /* 回拉回 04 后 300ms 内遇全白仍保留原弯向 700/50 弧探接首段虚线 */
        step(580, IR_BIT_M); step(590, IR_BIT_M); step(600, IR_BIT_M);
        assert(!step(610, 0)->lock && Tracking_GetState()->evt == TRACK_EVT_LOST_LOCK &&
               (right ? (motor_l == 700 && motor_r == 50) : (motor_l == 50 && motor_r == 700)));

        /* 锁向未见过 04 直接落纯对侧 08/02×3 不得误解；仅掠过 1 帧 04 后过冲到 08/02 首帧停甩、第 2 帧解锁回拉。 */
        begin_curve(0);
        step(0, edge);
        assert(step(10, 0)->lock == dir);
        for (unsigned t = 20; t <= 100; t += 10) step(t, 0);
        step(110, opp_inner); step(120, opp_inner);
        assert(step(130, opp_inner)->lock == dir);
        step(140, IR_BIT_M);
        step(150, 0);
        assert(step(160, opp_inner)->lock == dir && motor_l == 400 && motor_r == 400);
        const TrackingState_t *st_ov = step(170, opp_inner);
        assert(!st_ov->lock && st_ov->evt == TRACK_EVT_UNLOCK);
        assert(right ? (motor_l == 250 && motor_r == 700) : (motor_l == 700 && motor_r == 250));
      }

      begin_curve(0);
      step(0, edge);
      assert(step(10, 0)->lock == dir);
      step(20, 0); step(30, 0);
      step(40, IR_BIT_M); step(50, IR_BIT_M);
      assert(step(60, IR_BIT_M)->lock == dir); /* 距锁向 50ms < 80ms，不得解锁 */

      /* V2.7.6：连续 >=6 帧 18/03 经 <=80ms 尾沿(含 4 帧 04，如 A3 双直角二弯 03x12->06x2->04x4->00)入全白：
       * 前 410ms 保持 400/400 跨过虚线白隙，满 420ms 仍全白则在 500ms 停机前升锁补转；
       * 超出 80ms 尾沿(如连续 8 帧纯 04)不误锁、500ms 正常停机，左右完全对称。 */
      {
        uint8_t pair = right ? (IR_BIT_R2 | IR_BIT_R1) : (IR_BIT_L1 | IR_BIT_L2);
        begin_curve(0);
        for (unsigned k = 0; k < 6; ++k) step(10u * k, pair);
        step(60, mild); step(70, mild);
        for (unsigned t = 80; t <= 110; t += 10) step(t, IR_BIT_M); /* 4 帧纯 04，距 50ms 仅 70ms <= 80ms */
        assert(!step(120, 0)->lock && motor_l == 400 && motor_r == 400);
        for (unsigned t = 130; t < 540; t += 10)
          assert(!step(t, 0)->lock && motor_l == 400 && motor_r == 400);
        assert(step(540, 0)->lock == dir && Tracking_GetState()->evt == TRACK_EVT_LOCK);

        begin_curve(0);
        for (unsigned k = 0; k < 6; ++k) step(10u * k, pair);
        for (unsigned t = 60; t < 140; t += 10) step(t, IR_BIT_M); /* 8 帧纯 04，距 50ms 已 90ms > 80ms */
        for (unsigned t = 140; t < 140u + TRACK_BLANK_LOST_MS; t += 10)
          assert(!step(t, 0)->lock && !Tracking_GetState()->stopped);
        assert(step(140u + TRACK_BLANK_LOST_MS, 0)->evt == TRACK_EVT_STOP_LOST);
        /* V2.7.3：内路 02/08 遇长白隙(220~420ms，B1/B4 场景)改为 475/325(镜像 325/475) 顺滑滑行，
         * 避免第 3 轮 700/50 过度拐偏至对侧 08/18/10；0~220ms 保持两轮 700/50，满 420ms 恢复寻线，左右完全对称。 */
        begin_curve(0);
        step(0, IR_BIT_M); step(10, right ? IR_BIT_R2 : IR_BIT_L2);
        assert(step(20, 0)->evt == TRACK_EVT_LOST_LOCK);
        assert(right ? (motor_l == 700 && motor_r == 50) : (motor_l == 50 && motor_r == 700));
        for (unsigned t = 30; t < 240; t += 10) step(t, 0);
        for (unsigned t = 240; t < 440; t += 10)
        {
          assert(!step(t, 0)->lock);
          assert(right ? (motor_l == 475 && motor_r == 325) : (motor_l == 325 && motor_r == 475));
        }
        assert(!step(440, 0)->lock);
        assert(right ? (motor_l == 700 && motor_r == 50) : (motor_l == 50 && motor_r == 700));
        /* V2.7.5：直角新锁(evt=1)首帧全白即切 700/-600 零前冲；解锁后纯 04 满 20ms(连同解锁共 50ms，末端短尾场景)
         * 清 s_unlock_dir，不再触发 evt=11 原地打转，改走 700/50 温和出段，左右完全对称。 */
        begin_curve(0);
        step(0, edge);
        assert(step(10, 0)->lock == dir && (right ? (motor_l == 700 && motor_r == -650) : (motor_l == -650 && motor_r == 700)));
        for (unsigned t = 20; t <= 100; t += 10) step(t, 0);
        step(110, IR_BIT_M); step(120, IR_BIT_M);
        assert(step(130, IR_BIT_M)->evt == TRACK_EVT_UNLOCK);
        step(140, IR_BIT_M); step(150, IR_BIT_M);
        const TrackingState_t *st_tail = step(160, 0);
        assert(!st_tail->lock && st_tail->evt == TRACK_EVT_LOST_LOCK &&
               (right ? (motor_l == 700 && motor_r == 50) : (motor_l == 50 && motor_r == 700)));
      }
    }
  }
  puts("V2.7.7 curve checks passed");
  return 0;
}
