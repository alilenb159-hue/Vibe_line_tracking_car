/* 电脑端用模拟毫秒时钟、串口和轮组执行真实测试主循环，不加入 Keil 工程。
 * 在项目目录运行 TEST/Host/run_tests.ps1。 */
#ifdef NDEBUG
#error Assertions required
#endif
#include <stdint.h>
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
typedef int TIM_HandleTypeDef, UART_HandleTypeDef;
typedef struct { int Pin, Mode, Pull; } GPIO_InitTypeDef;
static struct { uint32_t CSR; } flags;
#define RCC (&flags)
#define RCC_CSR_PORRSTF 1
#define RCC_CSR_PINRSTF 2
#define RCC_CSR_SFTRSTF 4
#define RCC_CSR_IWDGRSTF 8
#define RCC_CSR_WWDGRSTF 16
#define RCC_CSR_LPWRRSTF 32
#define __HAL_RCC_CLEAR_RESET_FLAGS() ((void)0)
#define GPIO_PIN_10 10
#define GPIO_MODE_INPUT 0
#define GPIO_PULLUP 1
#define HAL_GPIO_Init(port,p) ((void)(p))
#define HAL_UART_Transmit(h,p,n,t) ((void)(p))
static jmp_buf end_loop;
static uint32_t tick, finish;
static const char *input;
static int16_t left, right;
static uint32_t HAL_GetTick(void) { return tick; }
static void HAL_Delay(uint32_t ms)
{
  tick += ms ? ms : 1u; /* y 中 HAL_Delay(0) 推进到下一毫秒 */
  if (tick >= finish) longjmp(end_loop, 1);
}
#include "../Src/test_tracking.c"
void Motor_Init(void) {}
void Motor_Set(int16_t l, int16_t r) { left=l; right=r; }
void Motor_Stop(void) { left=right=0; }
void IR_Init(void) {}
static uint8_t sensor = IR_BIT_M;
static uint32_t placed_at;
uint8_t IR_ReadAll(void) { return tick < placed_at ? 0 : sensor; }
static uint32_t fail_at = UINT32_MAX;
static uint32_t sweep_fail_at = UINT32_MAX;
static unsigned sweeps, sweep_tick_cost;
static int noise;
uint8_t IR_ReadPhaseSweep(uint8_t slots[IR_PWM_SLOTS])
{
  ++sweeps;
  if (tick >= sweep_fail_at) return 0;
  for (unsigned i=0; i<IR_PWM_SLOTS; ++i)
    slots[i] = (uint8_t)(sensor | ((noise && i!=3) ? IR_BIT_M : 0));
  tick += sweep_tick_cost;
  return 1;
}
uint8_t IR_ReadBurst(IRBurst *b)
{
  if (tick >= fail_at) return 0;
  for (unsigned j=0;j<IR_BURST_N;++j)
  {
    b->phase[j] = (uint8_t)j;
    b->bits[j] = sensor;
    if (noise && (left || right) && j<3) b->bits[j] |= IR_BIT_R1;
  }
  return 1;
}
void Debug_RxStart(void) {}
static const char *later_input;
static uint32_t later_at;
int Debug_ReadByte(void)
{
  if (later_input && tick >= later_at)
  {
    input=later_input;
    later_input=NULL;
  }
  return *input ? *input++ : -1;
}
static uint8_t s_mock_servo_angle = 90u;
static uint8_t s_mock_ultra_pending;
static uint16_t s_mock_ultra_cm;
void Ultra_Init(void) { s_mock_ultra_pending = 0u; }
void Servo_Init(void) { s_mock_servo_angle = 90u; }
void Servo_SetAngle(uint8_t angle) { s_mock_servo_angle = angle; }
uint16_t Ultra_GetDistanceCm(void) { return s_mock_ultra_cm; }
void Ultra_Trigger(uint32_t now_ms) { (void)now_ms; s_mock_ultra_pending = 1u; }
uint8_t Ultra_PollCm(uint32_t now_ms, uint16_t *cm_out)
{
  (void)now_ms;
  if (!s_mock_ultra_pending) return 0u;
  s_mock_ultra_pending = 0u;
  if (cm_out) *cm_out = s_mock_ultra_cm;
  return 1u;
}

static void check_sequence(char key, unsigned pulse, unsigned gap)
{
  MotorCal c = {0};
  uint32_t now = UINT32_MAX-500u;
  cal_begin(&c,key,5,now);
  assert(cal_tick(&c,now+4999u,-1)==CAL_NO_CHANGE);
  now += 5000u;
  unsigned count = key == 'h' ? 3 : 6;
  assert(c.count == count);
  for (unsigned i=0; i<count; ++i)
  {
    assert(cal_tick(&c,now,-1)==CAL_SET && c.index==i);
    now += pulse;
    assert(cal_tick(&c,now-1u,-1)==CAL_NO_CHANGE);
    if (gap && i+1<count)
    {
      assert(cal_tick(&c,now,-1)==CAL_STOP);
      now += gap;
      assert(cal_tick(&c,now-1u,-1)==CAL_NO_CHANGE);
    }
  }
  assert(cal_tick(&c,now,-1)==CAL_DONE && c.phase==CAL_OFF);
}

static void check_hold(void)
{
  const int pwm[] = {600,500,400,350,300,250,200};
  uint32_t now = UINT32_MAX-10000u;
  dispatch("n30",now);
  assert(s_cal.count==7);
  now += 30000u;
  calibration_tick(now-1u,-1);
  assert(!left && !right);
  for (unsigned i=0; i<7; ++i) {
    calibration_tick(now,-1);
    assert(left==pwm[i] && right==pwm[i] && s_cal.phase==CAL_MOVE);
    now += i==0 ? 300u : 500u;
    calibration_tick(now-1u,-1);
    assert(left==pwm[i] && right==pwm[i]);
  }
  calibration_tick(now,-1);
  assert(!left && !right && s_cal.phase==CAL_OFF);
  dispatch("n1",0);
  calibration_tick(1000,-1);
  calibration_tick(1300,-1);
  calibration_tick(1400,' ');
  calibration_tick(1800,-1);
  assert(!left && !right && s_cal.phase==CAL_OFF);
}

static void check_moving_turn(const char *cmd, int turn_left_pwm, int turn_right_pwm)
{
  const unsigned start[] = {0,300,700,1500,2000};
  const int l[] = {600,400,turn_left_pwm,400}, r[] = {600,400,turn_right_pwm,400};
  assert(cal_parse("f30")==30 && !cal_parse("f") && !cal_parse("f0") &&
         !cal_parse("f121") && !cal_parse("f30x"));
  for (int cancel=4; cancel>=0; --cancel) {
    dispatch(cmd,0);
    calibration_tick(29999,-1);
    assert(!left && !right && s_cal.count==4);
    for (int i=0; i<4; ++i) {
      calibration_tick(30000+start[i],-1);
      assert(left==l[i] && right==r[i]);
      if (i==cancel) {
        calibration_tick(30001+start[i],' ');
        assert(!left && !right && s_cal.phase==CAL_OFF);
        break;
      }
      calibration_tick(30000+start[i+1]-1,-1);
      assert(left==l[i] && right==r[i]);
    }
    calibration_tick(32000,-1);
    assert(!left && !right && s_cal.phase==CAL_OFF);
  }
}

static void simulate(const char *cmd, uint32_t ms)
{
  tick=0;
  input=cmd;
  finish=ms;
  if (!setjmp(end_loop)) Test_Track_Run();
  assert(!left && !right && s_mode==ST_IDLE && s_cal.phase==CAL_OFF);
}

static void check_turn_command(void)
{
  /* 同一次启动内复现保护停车、导出、无换行 t15。 */
  sensor=0;
  later_at=2200;
  later_input="d\r\nt15";
  simulate("p1,8\r",3000);
  assert(s_trace_frozen && s_trace_count && s_turn_phase==TURN_WAIT);
  assert(s_trace[s_trace_count-1].evt==TRACK_EVT_STOP_LOST);
  unsigned count=s_trace_count;
  uint32_t start=s_turn_test_start;
  assert(start==later_at+5+150 && s_turn_wait_ms==15000);
  tick=start+14999; turn_tick(tick,-1);
  assert(!left && !right);
  ++tick; turn_tick(tick,-1);
  assert(left==475 && right==-220);
  tick+=350; turn_tick(tick,-1);
  assert(!left && !right && s_turn_phase==TURN_GAP);
  tick+=1999; turn_tick(tick,-1);
  assert(!left && !right);
  ++tick; turn_tick(tick,-1);
  assert(left==475 && right==-400);
  tick+=350; turn_tick(tick,-1);
  assert(!left && !right && s_turn_phase==TURN_OFF);
  assert(s_trace_frozen && s_trace_count==count && s_trace[count-1].evt==TRACK_EVT_STOP_LOST);
  simulate("T10\r\n ",30);
  assert(s_turn_wait_ms==10000 && s_turn_phase==TURN_OFF);
  simulate("t\rt0\rt121\rt1,2\rj\rk\rold1,1\r",100);
  assert(s_turn_phase==TURN_OFF && s_trace_count==count);
  simulate("p1,1\rt15\r ",100);
  assert(s_turn_phase==TURN_OFF);
  sensor=IR_BIT_M;
  later_at=1100;
  later_input="t15\r";
  simulate("p1,1\r",2200);
  assert(s_turn_phase==TURN_OFF && s_trace_frozen);
  dispatch("t1",tick);
  tick+=1000; turn_tick(tick,-1);
  assert(left==475 && right==-220);
  turn_tick(tick,' ');
  assert(s_turn_phase==TURN_OFF && !left && !right);
}

static void check_vote(void)
{
  IRBurst b = {0};
  for (unsigned v=0;v<32;v++)
  {
    for(unsigned n=0;n<=9;n++)
    {
      for (unsigned j=0;j<9;j++) b.bits[j]=j<n?(uint8_t)v:0;
      IRFilter h = {0};
      IRFrame f = IR_FilterBurst(&h,&b,123);
      assert(f.raw==(n?v:0) && f.vote==(n>=5?v:0));
      assert(f.filtered==(n>=7?v:0) && f.mixed==(n && n<9?v:0));
      h.prior=31;
      f = IR_FilterBurst(&h,&b,133);
      assert(f.filtered==(n>=5?v:0));
      f = IR_FilterBurst(&h,&b,170);
      assert(f.filtered==(n>=7?v:0));
    }
  }
  for(unsigned j=0;j<9;j++) b.bits[j]=4 | (j<5?1:0) | (j<7?8:0);
  IRFilter h = {0};
  IRFrame f=IR_FilterBurst(&h,&b,10);
  assert(f.raw==13 && f.filtered==12 && f.vote==13 && f.mixed==9);
}

static void check_ir_diagnostics(void)
{
  IRMotion m = {0};
  IRFilter h = {0};
  IRBurst b = {0};
  uint8_t slots[IR_PWM_SLOTS] = {0};
  slots[3] = IR_BIT_M | IR_BIT_R1;
  uint32_t now = UINT32_MAX-15u;
  const uint8_t m_votes[]  = {7,8,9,9,9,5,0};
  const uint8_t r1_votes[] = {0,9,8,7,9,0,0};
  for (unsigned i=0; i<7; ++i)
  {
    unsigned gap = i==4 ? 21u : 10u;
    for (unsigned j=0; j<9; ++j)
    {
      b.phase[j]=(uint8_t)(j<3 ? j : j+1);
      b.bits[j]=(uint8_t)((j<m_votes[i] ? IR_BIT_M : 0) | (j<r1_votes[i] ? IR_BIT_R1 : 0));
    }
    now += gap;
    IRFrame f=IR_FilterBurst(&h,&b,now);
    assert(ir_record_motion(&m, i/2, now, gap, &b, &f, slots));
    assert(m.votes[i][2]==m_votes[i] && m.votes[i][4]==r1_votes[i]);
    if (i==5) assert(f.filtered==IR_BIT_M && !m.strict[0].runs.streak[2]);
  }
  const IRStrict *a=&m.strict[IR_TEST_8], *z=&m.strict[IR_TEST_9];
  assert(a->any==4 && a->black[2]==4 && a->black[4]==3);
  assert(a->stage[0]==1 && a->stage[1]==2 && a->stage[2]==1 && !a->stage[3]);
  assert(z->any==4 && z->black[2]==3 && z->black[4]==2);
  assert(a->runs.longest[2]==3 && a->runs.span_ms[2]==20);
  assert(z->runs.longest[2]==2 && z->runs.span_ms[2]==10);
  assert(a->runs.longest[4]==2 && z->runs.longest[4]==1 && !z->runs.span_ms[4]);
  assert(m.max_gap==21 && m.frames==7 && !m.phase_total[3]);
  assert(m.sweep[3].any==7 && m.sweep[3].longest==4 && m.sweep[3].black[2]==7);
  assert(m.sweep[3].stage_m[2]==2 && m.sweep[3].stage_r1[2]==2 && m.sweep[3].stage_any[2]==2);
  assert(ir_quiet_slot(&m)==0);
  m.sweep[0].any=1;
  assert(ir_quiet_slot(&m)==1);
  for (unsigned i=0; i<IR_PWM_SLOTS; ++i)
  {
    m.sweep[i].any=4;
    m.sweep[i].longest=i==7 ? 1 : 2;
  }
  assert(ir_quiet_slot(&m)==7);
  IRFrame f={0};
  assert(!ir_record_motion(&m,4,now,10,&b,&f,slots));
  m.frames=IR_MOVE_CAP;
  assert(!ir_record_motion(&m,0,now,10,&b,&f,slots));
}

static void check_new_commands(void)
{
  assert(sizeof(TraceFrame)==20);
  noise=1;
  sensor=0;
  simulate("y1\r",4100);
  assert(s_white_ready && !s_white_after);
  for(unsigned j=1;j<=4;j++)
    assert(s_white[j].any_black==s_white[j].samples && !s_white[j].filtered_any);
  assert(s_motion.raw.longest[4]==200 && s_motion.filtered.longest[4]==0);
  assert(s_motion.raw.span_ms[4]==1990 && s_motion.filtered.span_ms[4]==0);
  assert(sweeps==200 && s_motion.frames==200 && ir_quiet_slot(&s_motion)==3);
  assert(!s_motion.strict[0].any && !s_motion.strict[1].any && s_motion.votes[199][4]==3);
  assert(s_motion.sweep[0].any==200 && !s_motion.sweep[3].any);
  dispatch("irlog",tick);
  sensor=IR_BIT_M;
  simulate("p1,1\r",2200);
  assert(sweeps==200 && s_motion.frames==200); /* p 不额外扫描 */
  const TraceFrame *f=&s_trace[3];
  assert(s_run_curve && f->ir==4);
  assert(f->used_ir==4 && f->left==600 && f->right==600);
  noise=0;
  sweep_fail_at=1500;
  simulate("y1\r",2100);
  assert(s_white_fault && !s_white_ready && !s_white_after);
  assert(s_trace[3].used_ir==4 && s_trace[3].ir==4 && s_trace_frozen);
  sweep_fail_at=UINT32_MAX;
  sensor=0;
  for (sweep_tick_cost=1; sweep_tick_cost<=2; ++sweep_tick_cost)
  {
    simulate("y1\r",4100);
    assert(s_white_ready && !s_white_after && s_motion.frames==200 && s_motion.max_gap==10);
    assert(!s_motion.sweep[3].any && !s_motion.strict[0].any && !s_motion.strict[1].any);
  }
  sweep_tick_cost=0;
  sensor=IR_BIT_M;
  simulate("p1,1\r",2200);
  assert(s_run_curve && s_trace[0].left==600 && s_limit_ms==1000);
  assert(!limited_run("old1,1",&s_count_secs,&s_limit_ms));
  simulate("old1,1\r",100);
  simulate("p1,1\r ",100);
  fail_at=100;
  simulate("p1,1\r",2200);
  assert(s_trace_frozen && s_trace[0].ir==4); /* p 不依赖多点采样 */
  simulate("y1\r",2000);
  assert(!s_white_ready && s_white_fault);
  fail_at=1500;
  simulate("y1\r",2000);
  assert(!s_white_ready && s_white_fault);
  fail_at=UINT32_MAX;
  dispatch("d",tick);
  assert(track_tune("reset"));
}

static void assert_first_round(const TrackingParams *p)
{
  assert(p->base==400 && p->kp==150 && p->outer==700 && p->inner==-100);
  assert(p->search==-650 && p->lost_ms==1500 && p->memory_ms==60);
  assert(p->acute_ms==2200 && p->boost==75);
}

static void check_avoidance(void)
{
  /* 默认上电 obs=off，避免纯循迹回归误触避障 */
  assert(Avoid_GetMode() == AVOID_MODE_OFF);
  /* 1) 超时(0)与单次毛刺不触发避障 */
  Avoid_SetMode(AVOID_MODE_AUTO);
  Avoid_Reset(0u);
  assert(!Avoid_CheckTrigger(60u, 1u, 0u, 1u).active);
  assert(!Avoid_CheckTrigger(120u, 1u, 15u, 1u).active);
  assert(!Avoid_CheckTrigger(180u, 1u, 50u, 1u).active);
  assert(!Avoid_CheckTrigger(240u, 1u, 15u, 1u).active);
  assert(!Avoid_CheckTrigger(300u, 1u, 15u, 1u).active);
  assert(!Avoid_IsActive());
  /* 锁向或横穿时清零计数，不误触发 */
  assert(!Avoid_CheckTrigger(360u, 1u, 15u, 0u).active);
  assert(!Avoid_CheckTrigger(420u, 1u, 15u, 1u).active);

  /* 2) 左/右绕行全流程严格左右镜像对称校验 */
  int16_t rec_l[450], rec_r[450];
  unsigned rec_n = 0u;
  const uint32_t pre_seek_ms = (uint32_t)(AVOID_STOP_MS + AVOID_TURN_OUT_MS +
      AVOID_FWD_OUT_MS + AVOID_TURN_PAR_MS + AVOID_FWD_PASS_MS + AVOID_TURN_IN_MS);
  for (int pass = 0; pass < 2; ++pass)
  {
    uint8_t mode = pass == 0 ? AVOID_MODE_LEFT : AVOID_MODE_RIGHT;
    uint8_t dir  = pass == 0 ? TRACK_DIR_LEFT : TRACK_DIR_RIGHT;
    uint8_t first_ir = pass == 0 ? IR_BIT_R1 : IR_BIT_L1;
    unsigned idx = 0u;
    Avoid_SetMode(mode);
    Avoid_Reset(0u);
    assert(!Avoid_CheckTrigger(60u, 1u, 18u, 1u).active);
    assert(!Avoid_CheckTrigger(120u, 1u, 17u, 1u).active);
    AvoidOut t = Avoid_CheckTrigger(180u, 1u, 16u, 1u);
    assert(t.active && t.side == dir && t.evt == TRACK_EVT_OBS_START && t.evt_val == 16u);
    uint32_t now = 180u;
    unsigned seek_ms = 0u, align_ms = 0u;
    int seen_line = 0, finished = 0;
    for (unsigned step = 0u; step < 450u; ++step)
    {
      now += 10u;
      uint8_t ir = 0u;
      /* 寻线初期若车身短暂踩在灰砖杂波(1D/1C/0D)上，须先回白底(00>=3帧)并见窄黑线才进对正 */
      if (now >= 180u + pre_seek_ms && now < 180u + pre_seek_ms + 100u)
      {
        ir = pass == 0 ? 0x1Du : 0x17u;
      }
      else if (now >= 180u + pre_seek_ms + 400u)
      {
        if (!seen_line) { ir = first_ir; seen_line = 1; }
        else { align_ms += 10u; ir = (align_ms >= 150u) ? IR_BIT_M : first_ir; }
      }
      else if (now >= 180u + pre_seek_ms) seek_ms += 10u;
      AvoidOut ao = Avoid_Step(now, ir, 0u, 0u);
      if (pass == 0) { rec_l[step] = ao.left; rec_r[step] = ao.right; idx = step + 1u; }
      else { assert(ao.left == rec_r[step] && ao.right == rec_l[step]); }
      if (ao.done)
      {
        assert(ao.evt == TRACK_EVT_OBS_DONE && !ao.active && !ao.stopped);
        if (pass == 0) rec_n = step + 1u;
        else assert(step + 1u == rec_n);
        finished = 1;
        break;
      }
    }
    assert(finished && seek_ms > 0u && idx <= 450u);
    /* 完成后冷却期内不二次触发 */
    assert(!Avoid_CheckTrigger(now + 60u, 1u, 15u, 1u).active);
    assert(!Avoid_CheckTrigger(now + 120u, 1u, 15u, 1u).active);
    assert(!Avoid_CheckTrigger(now + 180u, 1u, 15u, 1u).active);
  }

  /* 3) AUTO 模式舵机扫测左右选较空一侧（左宽 vs 右宽镜像一致） */
  for (int pass = 0; pass < 2; ++pass)
  {
    uint16_t dl = pass == 0 ? 180u : 25u;
    uint16_t dr = pass == 0 ? 25u  : 180u;
    uint8_t want = pass == 0 ? TRACK_DIR_LEFT : TRACK_DIR_RIGHT;
    Avoid_SetMode(AVOID_MODE_AUTO);
    Avoid_Reset(0u);
    assert(!Avoid_CheckTrigger(60u, 1u, 20u, 1u).active);
    assert(!Avoid_CheckTrigger(120u, 1u, 19u, 1u).active);
    AvoidOut t = Avoid_CheckTrigger(180u, 1u, 18u, 1u);
    assert(t.active && t.servo_set && t.servo_angle == AVOID_SERVO_LEFT);
    AvoidOut a1 = Avoid_Step(180u + AVOID_SCAN_WAIT_MS, 0u, 0u, 0u);
    assert(a1.trigger_ultra);
    AvoidOut a2 = Avoid_Step(180u + AVOID_SCAN_WAIT_MS + 10u, 0u, 1u, dl);
    assert(a2.servo_set && a2.servo_angle == AVOID_SERVO_RIGHT);
    uint32_t t_r = 180u + AVOID_SCAN_WAIT_MS + 10u + AVOID_SCAN_WAIT_MS;
    AvoidOut a3 = Avoid_Step(t_r, 0u, 0u, 0u);
    assert(a3.trigger_ultra);
    AvoidOut a4 = Avoid_Step(t_r + 10u, 0u, 1u, dr);
    assert(a4.servo_set && a4.servo_angle == AVOID_SERVO_CENTER && a4.side == want);
  }

  /* 4) 寻线超时保护停车 */
  Avoid_SetMode(AVOID_MODE_LEFT);
  Avoid_Reset(0u);
  (void)Avoid_CheckTrigger(60u, 1u, 15u, 1u);
  (void)Avoid_CheckTrigger(120u, 1u, 15u, 1u);
  assert(Avoid_CheckTrigger(180u, 1u, 15u, 1u).active);
  int stopped = 0;
  for (uint32_t now = 190u; now < 7000u; now += 10u)
  {
    AvoidOut ao = Avoid_Step(now, 0u, 0u, 0u);
    if (ao.stopped)
    {
      assert(ao.evt == TRACK_EVT_OBS_STOP && !ao.left && !ao.right);
      stopped = 1;
      break;
    }
  }
  assert(stopped);

  /* 5) 串口指令 obs0/obs1/obsl/obsr 与主循环联调 */
  simulate("obs0\r", 100);
  assert(Avoid_GetMode() == AVOID_MODE_OFF);
  simulate("obsL\r", 100);
  assert(Avoid_GetMode() == AVOID_MODE_LEFT);
  simulate("obsR\r", 100);
  assert(Avoid_GetMode() == AVOID_MODE_RIGHT);
  simulate("obs1\r", 100);
  assert(Avoid_GetMode() == AVOID_MODE_AUTO);
  /* 全程实机模拟：障碍物触发 → 绕行回线 → 恢复循迹直到限时停车 */
  sensor = IR_BIT_M;
  s_mock_ultra_cm = 15u;
  simulate("obsL\rp1,5\r", 6100);
  assert(s_trace_frozen);
  int saw_obs_start = 0, saw_obs_done = 0;
  for (unsigned i = 0; i < s_trace_count; ++i)
  {
    if (s_trace[i].evt == TRACK_EVT_OBS_START) saw_obs_start = 1;
    if (s_trace[i].evt == TRACK_EVT_OBS_DONE) saw_obs_done = 1;
  }
  assert(saw_obs_start && saw_obs_done);
  s_mock_ultra_cm = 0u;
  Avoid_SetMode(AVOID_MODE_OFF);
}

int main(void)
{
  assert_first_round(Tracking_GetParams());
  check_avoidance();
  check_vote();
  assert(!track_tune("ki0") && !track_tune("kd60"));
  check_ir_diagnostics();
  check_new_commands();
  simulate("base350\rkp100\rlost300\rmemory0\rSET14\r",500);
  const TrackingParams *batch = Tracking_GetParams();
  assert(batch->base==400 && batch->kp==150 && batch->lost_ms==1500 && batch->memory_ms==60);
  assert(batch->search==-350 && batch->acute_ms==2000 && batch->boost==50);
  simulate("set3\r",100);
  assert_first_round(batch);
  int delay;
  uint32_t limit;
  assert(limited_run("s20,15",&delay,&limit) && delay==20 && limit==15000);
  assert(!limited_run("s2,0",&delay,&limit) && !limited_run("s1,2,3",&delay,&limit));
  assert(!cal_parse("memory60") && !cal_parse("q121") && !cal_parse("m0"));
  check_sequence('m',300,1500);
  check_sequence('h',300,1500);
  assert(cal_parse("h20")==20 && !cal_parse("h") && !cal_parse("h0") && !cal_parse("h121") && !cal_parse("h5x"));
  simulate("h1\r",5000);
  dispatch("h5",0);
  for (int i=0; i<3; ++i) {
    calibration_tick(5000+i*1800,-1);
    assert(left==500+i*100 && right==left);
    calibration_tick(5300+i*1800,-1);
    assert(!left && !right);
  }
  assert(s_cal.phase==CAL_OFF);
  dispatch("h1",0);
  calibration_tick(1000,-1);
  calibration_tick(1001,' ');
  assert(!left && !right && s_cal.phase==CAL_OFF);
  check_hold();
  assert(cal_parse("u30")==30 && !cal_parse("u") && !cal_parse("u0") && !cal_parse("u121"));
  dispatch("u30",0);
  assert(s_cal.count==2);
  calibration_tick(29999,-1);
  assert(!left && !right);
  calibration_tick(30000,-1);
  calibration_tick(30299,-1);
  assert(left==600 && right==600);
  calibration_tick(30300,-1);
  assert(left==250 && right==250);
  calibration_tick(31799,-1);
  assert(left==250 && right==250);
  calibration_tick(31800,-1);
  assert(!left && !right && s_cal.phase==CAL_OFF);
  dispatch("u1",0);
  calibration_tick(1000,-1);
  calibration_tick(1300,-1);
  calibration_tick(1500,' ');
  assert(!left && !right && s_cal.phase==CAL_OFF);
  simulate("u1\r",2900);
  assert(cal_parse("g30")==30 && !cal_parse("g") && !cal_parse("g0") &&
         !cal_parse("g121") && !cal_parse("g30x"));
  check_moving_turn("f30",550,250);
  check_moving_turn("g30",700,250);
  assert(cal_parse("w20")==20 && !cal_parse("w") && !cal_parse("w0") &&
         !cal_parse("w121") && !cal_parse("w20x"));
  check_moving_turn("w30",700,0);
  assert(cal_parse("y20")==20 && !cal_parse("y") && !cal_parse("y0") &&
         !cal_parse("y121") && !cal_parse("y20x"));
  check_moving_turn("y30",0,700);
  sensor=IR_BIT_R1 | IR_BIT_M;
  simulate("y20\r",23100);
  assert(s_white_ready && !s_white_after);
  const unsigned expected_samples[] = {100,30,40,80,50,100};
  for(unsigned j=0;j<6;j++){
    assert(s_white[j].samples==expected_samples[j]);
    assert(s_white[j].any_black==s_white[j].samples);
    assert(s_white[j].black[2]==s_white[j].samples && s_white[j].black[4]==s_white[j].samples);
    assert(!s_white[j].black[0] && !s_white[j].black[1] && !s_white[j].black[3]);
  }
  assert(s_motion.strict[1].any==200 && s_motion.strict[1].runs.longest[2]==200);
  assert(s_motion.strict[1].runs.span_ms[4]==1990);
  dispatch("irlog",tick);
  sensor=0;
  simulate("y1\r",4100);
  for(unsigned j=0;j<6;j++) assert(!s_white[j].any_black);
  assert(!s_motion.strict[0].any && !s_motion.sweep[0].any && !s_motion.votes[0][2]);
  sensor=IR_BIT_M;
  simulate("y20\r ",10);
  assert(!s_white_ready);
  simulate("w20\r",22100);
  simulate("w20\r ",10);
  simulate("g1\r",3100);
  simulate("g30\r ",10);
  simulate("f1\r",3100);
  simulate("f30\r ",10);
  check_sequence('q',350,1500);
  simulate("m1\r",10500);
  simulate("n1\r",4400);
  simulate("n5\r ",10);
  simulate("q1\r",10700);
  simulate("m5\r ",10);
  dispatch("q1",0);
  calibration_tick(1000,-1);
  assert(left==475 && right==325);
  calibration_tick(1001,' ');
  assert(!left && !right && s_cal.phase==CAL_OFF);
  simulate("p1\r ",10);
  simulate("p20,121\r",100);
  simulate("p120,120\r ",100);
  simulate("p30,10\r",40100);
  assert(s_run_curve && s_limit_ms==10000 && s_trace_frozen);
  assert(s_trace[(s_trace_next+TRACE_CAP-1)%TRACE_CAP].ms==10000);
  simulate("p20,0\r",100);
  simulate("p20,8x\r",100);
  simulate("p20,8\r ",50);
  simulate("p15,8\r",23100);
  assert_first_round(&s_run_params);
  assert(s_run_curve && s_limit_ms==8000 && s_count_secs==15);
  simulate("p20,8\r",28100);
  assert(s_run_curve && s_trace_count==TRACE_CAP && s_trace_frozen);
  const TraceFrame *end8=&s_trace[(s_trace_next+TRACE_CAP-1)%TRACE_CAP];
  assert(end8->ms==8000 && end8->evt==13 && end8->stopped && !end8->left && !end8->right);
  /* 桌面发指令时全白，放到赛道后 M 和 R2 同时压线。到时无需等待单黑。 */
  sensor=IR_BIT_M | IR_BIT_R2;
  placed_at=18000;
  simulate("p20,15\r",35100);
  assert(s_trace_start==s_count_start+20000u && s_limit_ms==15000u);
  assert(s_trace[(s_trace_next+TRACE_CAP-1)%TRACE_CAP].ms==15000u);
  simulate("p40,20\r",60100);
  assert(s_trace_start==s_count_start+40000u && s_limit_ms==20000u);
  assert(s_trace[(s_trace_next+TRACE_CAP-1)%TRACE_CAP].ms==20000u);
  assert(s_trace[(s_trace_next+TRACE_CAP-1)%TRACE_CAP].evt==TEST_EVT_LIMIT);
  /* 全白也进入循迹，随后触发原有丢线保护。 */
  placed_at=0;
  sensor=0;
  tick=0; input="p1\r"; finish=2100;
  if (!setjmp(end_loop)) Test_Track_Run();
  assert(s_trace_start==s_count_start+1000u && s_trace_frozen && s_trace_count>1);
  assert(s_trace[0].ir==0 && s_trace[0].ms==TRACK_LOOP_MS);
  assert(s_trace[s_trace_count-1].evt==TRACK_EVT_STOP_LOST && !left && !right);
  /* 已保护停车允许改下一趟参数，不得覆盖已经冻结的发车参数。 */
  dispatch("acute1750",tick);
  dispatch("boost25",tick);
  assert(Tracking_GetParams()->acute_ms==1750 && Tracking_GetParams()->boost==25);
  dispatch("set3",tick);
  assert(Tracking_GetParams()->acute_ms==2200);
  assert_first_round(&s_run_params);
  assert(!left && !right);
  dispatch("acute1750",tick);
  dispatch("boost25",tick);
  dispatch("d",tick);
  assert(s_mode==ST_IDLE);
  check_turn_command();
  sensor=IR_BIT_M;
  simulate("p1\r",6100);
  assert(s_trace_start==s_count_start+1000u);
  assert(s_run_curve && s_trace_frozen && s_trace_count>0);
  assert(s_run_params.acute_ms==1750 && s_run_params.boost==25 && !s_corner_count);
  assert(track_tune("reset"));
  assert_first_round(Tracking_GetParams());
  assert(s_trace[0].left==600 && s_trace[0].right==600);
  assert(s_trace[s_trace_count-1].ms==5000 && s_trace[s_trace_count-1].evt==13);
  Tracking_Init();
  Tracking_EnableCalibratedCurve(0);
  Tracking_Step(10);
  assert(left==600 && right==600);
  sensor=IR_BIT_R2;
  Tracking_Step(20);
  assert(left==700 && right==250);
  sensor=IR_BIT_M;
  Tracking_Step(30);
  assert(left==400 && right==400);
  sensor=IR_BIT_L2|IR_BIT_L1;
  Tracking_Step(40);
  assert(left==0 && right==700);
  sensor=IR_BIT_R2|IR_BIT_R1;
  Tracking_Step(50);
  assert(left==700 && right==0);
  sensor=IR_BIT_M;
  Tracking_Init();
  Tracking_EnableCalibratedCurve(0);
  const uint8_t sample[]={0x0C,0x1C,0x1C,0x1C,0x1C,0x14,0x10,0x14,0x14,0x14,0x14,0x14,4,1,0};
  for(unsigned i=0;i<sizeof sample;i++){
    sensor=sample[i]; Tracking_Step(10+i*10);
    if(i==3 || i==4) assert(left==250 && right==700);
    if(i==13) assert(left==0 && right==700);
  }
  assert(left<right);
  Tracking_Init();
  Tracking_EnableCalibratedCurve(0);
  sensor=7;
  for(int i=1;i<=5;i++) Tracking_Step(i*10);
  assert(left==700 && right==250);
  Tracking_Step(60);
  assert(left==700 && right==0);
  sensor=16;
  Tracking_Step(70);
  assert(left==700 && right==0);
  Tracking_Step(80);
  assert(left==0 && right==700);
  sensor=IR_BIT_M;
  simulate("s1,6\r",7100);
  assert(!s_run_curve);
  assert(s_trace_frozen && s_trace_count==TRACE_CAP);
  const TraceFrame *last=&s_trace[(s_trace_next+TRACE_CAP-1)%TRACE_CAP];
  assert(last->ms==6000 && last->evt==13 && last->stopped && !last->left && !last->right);
  dispatch("d",tick);
  dispatch("s20",tick);
  assert(s_mode==ST_COUNTDOWN && !s_limit_ms);
  dispatch("boost25",tick);
  dispatch("set14",tick);
  assert_first_round(Tracking_GetParams());
  /* 完整跑图后，首个锐角的回线时间仍可用 d 查看。 */
  s_trace_next=s_trace_count=s_trace_frozen=0;
  s_run_curve=1;
  s_trace_start=100;
  TrackingState_t st={0};
  st.evt=TRACK_EVT_WIDE_CORNER; st.lock=2;
  trace_push(15100,&st);
  st.evt=0;
  st.ir=st.used_ir=1;
  trace_push(16700,&st);
  st.evt=TRACK_EVT_UNLOCK; st.lock=0; st.ir=st.used_ir=4;
  trace_push(16800,&st);
  st.evt=0;
  for(unsigned i=1;i<=600;i++) trace_push(16800+10*i,&st);
  assert(s_trace_count==512 && s_corner_count==1 && s_corners[0].start==15000 &&
         s_corners[0].seen==1600 && s_corners[0].end==1700 && s_corners[0].result==2);
  st.evt=TRACK_EVT_WIDE_CORNER; st.lock=1; st.ir=st.used_ir=0;
  trace_push(23000,&st);
  st.evt=TRACK_EVT_STOP_LOST; st.lock=0; st.stopped=1;
  trace_push(24750,&st);
  assert(s_corner_count==2 && s_corners[1].seen==-1 && s_corners[1].end==1750 &&
         s_corners[1].result==8);
  trace_dump();
  s_trace_next=s_trace_count=s_trace_frozen=0;
  s_corner_count=0;
  puts("V2.7.7 checks passed");
  return 0;
}
