/*
 * 电脑端离线单元测试（MSVC /W4 /WX，不加入 Keil 工程）：
 *   1. 验证整车脱机状态机（上电待机、31 种非 0x04 拒绝、精确 2000ms 对线发车、
 *      偏离清零、空白/抬车停机自动回待机、防原地误重启互锁、32 位时钟回绕）；
 *   2. 验证全部核心路况的左右完全镜像对称性（直角、锐角、虚线、圆环、斜横穿、过冲、尽头十字）。
 */
#ifdef NDEBUG
#error Assertions required
#endif
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "app_car.h"
#include "track_config.h"
#include "track_controller.h"
#include "bsp_ir.h"
#include "bsp_motor.h"

/* 电脑上没有实际 GPIO。测试程序给 s_mock_ir 赋值，替代板上的传感器输入；
 * 控制器仍调用 IR_ReadBitmap 和 Motor_SetSpeed，输出由 s_mock_left/right 接住。
 * 读一个用例时，先看 Init 初始化了什么，再按时间读每次 tick，最后看 assert
 * 要求发生什么。car_tick 经过整车发车流程，track_tick 直接测循迹控制器。 */
static uint8_t s_mock_ir;
static int16_t s_mock_left;
static int16_t s_mock_right;

void IR_Init(void) {}
uint8_t IR_ReadBitmap(void) { return s_mock_ir; }
void Motor_Init(void) { s_mock_left = 0; s_mock_right = 0; }
void Motor_SetSpeed(int16_t left, int16_t right) { s_mock_left = left; s_mock_right = right; }
void Motor_Stop(void) { s_mock_left = 0; s_mock_right = 0; }
void Motor_Brake(void) { s_mock_left = 0; s_mock_right = 0; }

static uint8_t mirror_ir(uint8_t ir)
{
  uint8_t out = (uint8_t)(ir & IR_BIT_M);
  if (ir & IR_BIT_L1) out |= IR_BIT_R1;
  if (ir & IR_BIT_L2) out |= IR_BIT_R2;
  if (ir & IR_BIT_R2) out |= IR_BIT_L2;
  if (ir & IR_BIT_R1) out |= IR_BIT_L1;
  return out;
}

static const CarState_t *car_tick(uint32_t now_ms, uint8_t ir)
{
  s_mock_ir = ir;
  Car_Step(now_ms);
  return Car_GetState();
}

static const TrackContext_t *track_tick(uint32_t now_ms, uint8_t ir)
{
  s_mock_ir = ir;
  TrackCtrl_Step(now_ms);
  return TrackCtrl_GetContext();
}

static void test_car_standby_and_release_flow(void)
{
  /* 1. 上电待机：除纯 0x04 外其余 31 种红外组合持续 2.5 秒绝不误发车 */
  for (unsigned pat = 0u; pat < 32u; ++pat)
  {
    if (pat == IR_BIT_M) continue;
    Car_Init();
    assert(Car_GetState()->mode == CAR_MODE_STANDBY);
    assert(s_mock_left == 0 && s_mock_right == 0);
    for (uint32_t t = 0u; t <= 2500u; t += 10u)
    {
      const CarState_t *st = car_tick(t, (uint8_t)pat);
      assert(st->mode == CAR_MODE_STANDBY && !st->aligning && st->align_ms == 0u);
      assert(s_mock_left == 0 && s_mock_right == 0);
    }
  }

  /* 2. 精确 2000ms 对线门槛 + 左右镜像偏离 1 帧清零重计 + 起步 600/600 验证 */
  for (unsigned right = 0u; right < 2u; ++right)
  {
    uint8_t glitch = right ? (IR_BIT_M | IR_BIT_R2) : (IR_BIT_M | IR_BIT_L2);
    Car_Init();
    for (uint32_t t = 0u; t < 1500u; t += 10u)
    {
      assert(car_tick(t, IR_BIT_M)->mode == CAR_MODE_STANDBY);
    }
    assert(!car_tick(1500u, glitch)->aligning);
    assert(Car_GetState()->align_ms == 0u);

    for (uint32_t t = 1510u; t < 3510u; t += 10u)
    {
      const CarState_t *st = car_tick(t, IR_BIT_M);
      assert(st->mode == CAR_MODE_STANDBY && st->aligning);
      assert(s_mock_left == 0 && s_mock_right == 0);
    }
    const CarState_t *launched = car_tick(3510u, IR_BIT_M);
    assert(launched->mode == CAR_MODE_RUNNING && launched->run_count == 1u);

    /* 起步首帧 600/600，满 300ms 后平稳切回 400/400 */
    car_tick(3520u, IR_BIT_M);
    assert(s_mock_left == 600 && s_mock_right == 600);
    for (uint32_t t = 3530u; t < 3810u; t += 10u)
    {
      car_tick(t, IR_BIT_M);
      assert(s_mock_left == 600 && s_mock_right == 600);
    }
    car_tick(3810u, IR_BIT_M);
    assert(s_mock_left == 400 && s_mock_right == 400);
  }

  /* 3. 赛道末端空白停机(0x00 满 500ms) -> 自动回待机 -> 防原地误重启 -> 二次发车 */
  Car_Init();
  for (uint32_t t = 0u; t <= 2000u; t += 10u) car_tick(t, IR_BIT_M);
  assert(Car_GetState()->mode == CAR_MODE_RUNNING);
  car_tick(2010u, IR_BIT_M);
  for (uint32_t t = 2020u; t < 2520u; t += 10u)
    assert(car_tick(t, 0u)->mode == CAR_MODE_RUNNING);
  assert(car_tick(2520u, 0u)->mode == CAR_MODE_STANDBY);
  assert(Car_GetState()->need_leave == 1u && s_mock_left == 0 && s_mock_right == 0);

  /* 停在纯 0x04 上持续 5 秒绝不自行重启 */
  for (uint32_t t = 2530u; t <= 7530u; t += 10u)
  {
    const CarState_t *st = car_tick(t, IR_BIT_M);
    assert(st->mode == CAR_MODE_STANDBY && st->need_leave == 1u && !st->aligning);
    assert(s_mock_left == 0 && s_mock_right == 0);
  }
  /* 离开纯 0x04 满 200ms 解锁，再对线 2000ms 进入第 2 趟 */
  for (uint32_t t = 7540u; t < 7740u; t += 10u)
    assert(car_tick(t, 0u)->need_leave == 1u);
  assert(car_tick(7740u, 0u)->need_leave == 0u);
  for (uint32_t t = 7750u; t < 9750u; t += 10u)
    assert(car_tick(t, IR_BIT_M)->mode == CAR_MODE_STANDBY);
  assert(car_tick(9750u, IR_BIT_M)->mode == CAR_MODE_RUNNING &&
         Car_GetState()->run_count == 2u);

  /* 4. 抬车悬空全黑(0x1F 满 300ms) -> 自动停机回待机 -> 保持悬空 200ms 解锁 -> 第 3 趟 */
  car_tick(9760u, IR_BIT_M);
  for (uint32_t t = 9770u; t < 10070u; t += 10u)
    assert(car_tick(t, IR_MASK_ALL)->mode == CAR_MODE_RUNNING);
  assert(car_tick(10070u, IR_MASK_ALL)->mode == CAR_MODE_STANDBY);
  assert(Car_GetState()->need_leave == 1u && s_mock_left == 0 && s_mock_right == 0);
  for (uint32_t t = 10080u; t < 10280u; t += 10u)
    assert(car_tick(t, IR_MASK_ALL)->need_leave == 1u);
  assert(car_tick(10280u, IR_MASK_ALL)->need_leave == 0u);
  for (uint32_t t = 10290u; t < 12290u; t += 10u)
    assert(car_tick(t, IR_BIT_M)->mode == CAR_MODE_STANDBY);
  assert(car_tick(12290u, IR_BIT_M)->mode == CAR_MODE_RUNNING &&
         Car_GetState()->run_count == 3u);

  /* 5. 32 位毫秒时钟跨越 0xFFFFFFFF 回绕正常发车 */
  Car_Init();
  uint32_t wrap_base = 0xFFFFFC00u;
  for (uint32_t dt = 0u; dt < 2000u; dt += 10u)
    assert(car_tick(wrap_base + dt, IR_BIT_M)->mode == CAR_MODE_STANDBY);
  assert(car_tick(wrap_base + 2000u, IR_BIT_M)->mode == CAR_MODE_RUNNING);
}

static void test_symmetric_tracking_scenarios(void)
{
  /* 1. 全部 32 种静态位图左右严格镜像对称 */
  for (unsigned pat = 0u; pat < 32u; ++pat)
  {
    uint8_t m = mirror_ir((uint8_t)pat);
    TrackCtrl_Init(0u);
    track_tick(10u, IR_BIT_M);
    const TrackContext_t *a = track_tick(20u, (uint8_t)pat);
    /* a 和下方的 b 指向同一个静态控制器。先把第一遍的三个值复制出来，
     * 否则第二次初始化会覆盖对照结果。镜像后的误差应反号，左右 PWM 应交换。 */
    int16_t al = a->left_pwm, ar = a->right_pwm, ae = a->error;

    TrackCtrl_Init(0u);
    track_tick(10u, IR_BIT_M);
    const TrackContext_t *b = track_tick(20u, m);
    assert(al == b->right_pwm && ar == b->left_pwm && ae == -b->error);
  }

  /* 2. 典型路况左右镜像逐一校验 */
  for (unsigned right = 0u; right < 2u; ++right)
  {
    uint8_t dir       = right ? TRACK_DIR_RIGHT : TRACK_DIR_LEFT;
    uint8_t edge      = right ? IR_BIT_R1 : IR_BIT_L1;
    uint8_t pair      = right ? (IR_BIT_R2 | IR_BIT_R1) : (IR_BIT_L1 | IR_BIT_L2);
    uint8_t inner     = right ? IR_BIT_R2 : IR_BIT_L2;
    uint8_t band      = right ? (IR_BIT_M | IR_BIT_R2 | IR_BIT_R1)
                              : (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M);
    uint8_t opp_inner = right ? IR_BIT_L2 : IR_BIT_R2;

    /* 2a. 直角锁向：首帧即 700/-650，见线回正 600/-650，居中 3 帧解锁，纯 04 满 20ms 清回锁 */
    TrackCtrl_Init(0u);
    track_tick(10u, edge);
    assert(track_tick(20u, 0u)->turn.lock_dir == dir);
    assert(right ? (s_mock_left == 700 && s_mock_right == -650)
                 : (s_mock_left == -650 && s_mock_right == 700));
    track_tick(30u, edge);
    assert(right ? (s_mock_left == 600 && s_mock_right == -650)
                 : (s_mock_left == -650 && s_mock_right == 600));
    for (uint32_t t = 40u; t <= 100u; t += 10u) track_tick(t, 0u);
    track_tick(110u, IR_BIT_M);
    track_tick(120u, IR_BIT_M);
    assert(track_tick(130u, IR_BIT_M)->turn.lock_dir == TRACK_DIR_NONE);
    track_tick(140u, IR_BIT_M);
    track_tick(150u, IR_BIT_M);
    assert(track_tick(160u, 0u)->turn.lock_dir == TRACK_DIR_NONE);
    assert(right ? (s_mock_left == 700 && s_mock_right == 50)
                 : (s_mock_left == 50 && s_mock_right == 700));

    /* 2b. 过冲纯对侧刹车解锁：首帧 400/400，第 2 帧解锁回拉且保留原弯向记忆 */
    TrackCtrl_Init(0u);
    track_tick(10u, edge);
    assert(track_tick(20u, 0u)->turn.lock_dir == dir);
    for (uint32_t t = 30u; t <= 100u; t += 10u) track_tick(t, 0u);
    track_tick(110u, IR_BIT_M);
    track_tick(120u, opp_inner);
    assert(TrackCtrl_GetContext()->turn.lock_dir == dir && s_mock_left == 400 && s_mock_right == 400);
    track_tick(130u, opp_inner);
    assert(TrackCtrl_GetContext()->turn.lock_dir == TRACK_DIR_NONE);
    assert(right ? (s_mock_left == 250 && s_mock_right == 700)
                 : (s_mock_left == 700 && s_mock_right == 250));

    /* 2c. 270° 圆环外沿 4500ms 保护 + 500ms 后 750/-350 收弯 */
    TrackCtrl_Init(0u);
    for (uint32_t t = 10u; t < 510u; t += 10u) track_tick(t, edge);
    track_tick(510u, edge);
    assert(right ? (s_mock_left == 750 && s_mock_right == -350)
                 : (s_mock_left == -350 && s_mock_right == 750));
    TrackCtrl_Init(0u);
    for (uint32_t t = 10u; t < 10u + TRACK_CURVE_EDGE_MAX_MS; t += 10u)
      assert(!track_tick(t, pair)->is_stopped);
    assert(track_tick(10u + TRACK_CURVE_EDGE_MAX_MS, pair)->is_stopped);

    /* 2d. 锐角 8 帧投票触发 500/-750 与 1s 加力 575/-750 */
    TrackCtrl_Init(0u);
    for (uint32_t t = 10u; t <= 60u; t += 10u) track_tick(t, band);
    track_tick(70u, inner);
    assert(track_tick(80u, 0u)->turn.lock_dir == dir);
    assert(right ? (s_mock_left == 500 && s_mock_right == -750)
                 : (s_mock_left == -750 && s_mock_right == 500));
    for (uint32_t t = 90u; t < 1080u; t += 10u) track_tick(t, 0u);
    track_tick(1080u, 0u);
    assert(right ? (s_mock_left == 575 && s_mock_right == -750)
                 : (s_mock_left == -750 && s_mock_right == 575));

    /* 2e. 长虚线白隙 220~420ms 平滑滑行 475/325 */
    TrackCtrl_Init(0u);
    track_tick(10u, IR_BIT_M);
    track_tick(20u, inner);
    track_tick(30u, 0u);
    assert(right ? (s_mock_left == 700 && s_mock_right == 50)
                 : (s_mock_left == 50 && s_mock_right == 700));
    for (uint32_t t = 40u; t < 250u; t += 10u) track_tick(t, 0u);
    for (uint32_t t = 250u; t < 450u; t += 10u)
    {
      track_tick(t, 0u);
      assert(right ? (s_mock_left == 475 && s_mock_right == 325)
                   : (s_mock_left == 325 && s_mock_right == 475));
    }

    /* 2f. V3.1 对称分离双线锐角顶点（17x4->13->1B->0F->07->03->01->00 与镜像）
     *     须锁向正确锐角方向(-750/500 <-> 500/-750)，且不被尖端反侧单外路反劫持 */
    {
      uint8_t sp_a  = right ? (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M | IR_BIT_R1)
                            : (IR_BIT_L1 | IR_BIT_M | IR_BIT_R2 | IR_BIT_R1);
      uint8_t sp_b  = right ? (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_R1)
                            : (IR_BIT_L1 | IR_BIT_R2 | IR_BIT_R1);
      uint8_t apex  = IR_BIT_L1 | IR_BIT_L2 | IR_BIT_R2 | IR_BIT_R1;
      uint8_t tip4  = right ? (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M | IR_BIT_R2)
                            : (IR_BIT_L2 | IR_BIT_M | IR_BIT_R2 | IR_BIT_R1);
      uint8_t tip3  = right ? (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M)
                            : (IR_BIT_M | IR_BIT_R2 | IR_BIT_R1);
      uint8_t tip2  = right ? (IR_BIT_L1 | IR_BIT_L2) : (IR_BIT_R2 | IR_BIT_R1);
      uint8_t tip1  = right ? IR_BIT_L1 : IR_BIT_R1;

      TrackCtrl_Init(0u);
      track_tick(10u, IR_BIT_M);
      for (uint32_t t = 20u; t <= 50u; t += 10u) track_tick(t, sp_a);
      track_tick(60u, sp_b);
      track_tick(70u, apex);
      track_tick(80u, IR_MASK_ALL);
      track_tick(90u, tip4);
      track_tick(100u, tip3);
      track_tick(110u, tip2);
      track_tick(120u, tip1);
      assert(track_tick(130u, 0u)->turn.lock_dir == dir);
      assert(right ? (s_mock_left == 500 && s_mock_right == -750)
                   : (s_mock_left == -750 && s_mock_right == 500));
    }

    /* 2g. V3.1 锁向中遇斜切宽线 0x0E 保持 600/-650 继续旋转，禁止降为 400/400 */
    TrackCtrl_Init(0u);
    track_tick(10u, edge);
    assert(track_tick(20u, 0u)->turn.lock_dir == dir);
    track_tick(30u, IR_BIT_L2 | IR_BIT_M | IR_BIT_R2);
    assert(TrackCtrl_GetContext()->turn.lock_dir == dir);
    assert(right ? (s_mock_left == 600 && s_mock_right == -650)
                 : (s_mock_left == -650 && s_mock_right == 600));

    /* 2h. V3.1 侧带 3 帧消抖（含四黑 0F/1E）与单帧毛刺免疫 + 同侧轻偏虚线尾沿不误锁 */
    {
      uint8_t mild  = right ? (IR_BIT_M | IR_BIT_R2) : (IR_BIT_L2 | IR_BIT_M);
      uint8_t band4 = right ? (IR_BIT_L2 | IR_BIT_M | IR_BIT_R2 | IR_BIT_R1)
                            : (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M | IR_BIT_R2);
      /* 单帧 07/1C 毛刺 -> 全白不得立即锁向 */
      TrackCtrl_Init(0u);
      track_tick(10u, IR_BIT_M);
      track_tick(20u, band);
      track_tick(30u, inner);
      assert(track_tick(40u, 0u)->turn.lock_dir == TRACK_DIR_NONE);

      /* 连续 3 帧四黑侧带 0F/1E -> 全白立即锁向 */
      TrackCtrl_Init(0u);
      track_tick(10u, IR_BIT_M);
      track_tick(20u, band4);
      track_tick(30u, band4);
      track_tick(40u, band4);
      assert(track_tick(50u, 0u)->turn.lock_dir == dir);

      /* 圆环出口直道 07x6 -> 06x3 -> 02 -> 00（与镜像）-> 温和前探不误锁 */
      TrackCtrl_Init(0u);
      for (uint32_t t = 10u; t <= 60u; t += 10u) track_tick(t, band);
      for (uint32_t t = 70u; t <= 90u; t += 10u) track_tick(t, mild);
      track_tick(100u, inner);
      assert(track_tick(110u, 0u)->turn.lock_dir == TRACK_DIR_NONE);
      assert(right ? (s_mock_left == 700 && s_mock_right == 50)
                   : (s_mock_left == 50 && s_mock_right == 700));
    }

    /* 2i. V3.2 虚线巡航态：跨过短白隙后擦边(03/18)出隙保持 700/50 温和前探 + 220~420ms 滑行，
     *     低电 700ms 虚线段 + 650ms 宽隙不早停；到达末端 90° 侧带(07/1Cx3) 立即退出虚线态并锁向 */
    TrackCtrl_Init(0u);
    track_tick(10u, IR_BIT_M);
    for (uint32_t t = 20u; t <= 130u; t += 10u) track_tick(t, 0u);
    for (uint32_t t = 140u; t <= 210u; t += 10u) track_tick(t, pair);
    assert(track_tick(220u, 0u)->turn.lock_dir == TRACK_DIR_NONE);
    assert(right ? (s_mock_left == 700 && s_mock_right == 50)
                 : (s_mock_left == 50 && s_mock_right == 700));
    /* 持续 600ms 居中虚线 -> 650ms 宽白隙仍不停机（gap_start_ms 不在隙内过期） */
    TrackCtrl_Init(0u);
    track_tick(10u, IR_BIT_M);
    for (uint32_t t = 20u; t <= 420u; t += 10u) track_tick(t, 0u);
    for (uint32_t t = 430u; t <= 1030u; t += 10u) track_tick(t, IR_BIT_M);
    for (uint32_t t = 1040u; t < 1040u + 680u; t += 10u) assert(!track_tick(t, 0u)->is_stopped);
    /* 再回到黑线后遇连续 3 帧 90° 侧带(07/1C) -> 立即清 dash_active 并锁向 */
    track_tick(1720u, band);
    track_tick(1730u, band);
    track_tick(1740u, band);
    assert(TrackCtrl_GetContext()->turn.dash_active == 0u);
    assert(track_tick(1750u, 0u)->turn.lock_dir == dir);

    /* 2j. V3.1 抬车 1D/17 接 1F 仍在 300ms 停机（不被分离双线锐角误延迟） */
    {
      uint8_t sp = right ? (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M | IR_BIT_R1)
                         : (IR_BIT_L1 | IR_BIT_M | IR_BIT_R2 | IR_BIT_R1);
      TrackCtrl_Init(0u);
      track_tick(10u, IR_BIT_M);
      for (uint32_t t = 20u; t <= 120u; t += 10u) track_tick(t, sp);
      for (uint32_t t = 130u; t < 330u; t += 10u) assert(!track_tick(t, IR_MASK_ALL)->is_stopped);
      assert(track_tick(330u, IR_MASK_ALL)->is_stopped);
    }

    /* 2k. V3.2 锁向对侧横条(opp_crossbar)解锁：不反打舵、保留原弯向 last_turn_dir，
     *     若 150ms 内随即入白沿原弯向找线不倒搜出图 */
    {
      uint8_t opp_band = right ? (IR_BIT_L1 | IR_BIT_L2 | IR_BIT_M)
                               : (IR_BIT_M | IR_BIT_R2 | IR_BIT_R1);
      TrackCtrl_Init(0u);
      track_tick(10u, edge);
      assert(track_tick(20u, 0u)->turn.lock_dir == dir);
      for (uint32_t t = 30u; t <= 100u; t += 10u) track_tick(t, edge);
      track_tick(110u, opp_band);
      track_tick(120u, opp_band);
      track_tick(130u, opp_band);
      assert(TrackCtrl_GetContext()->turn.lock_dir == TRACK_DIR_NONE);
      assert(TrackCtrl_GetContext()->turn.last_turn_dir == dir);
      assert(s_mock_left == 400 && s_mock_right == 400);
      track_tick(140u, opp_band);
      assert(track_tick(150u, 0u)->turn.lock_dir == TRACK_DIR_NONE);
      assert(TrackCtrl_GetContext()->lost.search_dir == dir);
    }

    /* 2l. V3.2 出直角后 300ms 内抑制 1~2 帧单外路(01/10)擦边毛刺误锁（虚线首隙防打转） */
    TrackCtrl_Init(0u);
    track_tick(10u, edge);
    assert(track_tick(20u, 0u)->turn.lock_dir == dir);
    for (uint32_t t = 30u; t <= 100u; t += 10u) track_tick(t, 0u);
    track_tick(110u, IR_BIT_M);
    track_tick(120u, IR_BIT_M);
    track_tick(130u, IR_BIT_M);
    assert(TrackCtrl_GetContext()->turn.lock_dir == TRACK_DIR_NONE);
    for (uint32_t t = 140u; t <= 220u; t += 10u) track_tick(t, IR_BIT_M);
    track_tick(230u, edge);
    track_tick(240u, edge);
    assert(track_tick(250u, 0u)->turn.lock_dir == TRACK_DIR_NONE);

    /* 上面只验证入白瞬间。此前的故障发生在下一次调用，所以这里继续每隔
     * 10 ms 喂一次 0。到 1060 ms 见线，距 250 ms 入白已过 810 ms，
     * 超过普通跨隙上限 780 ms，可检验出弯主动找线分支是否真正接管。 */
    /* V3.3 同一白隙第二帧不能绕开出弯保护；过了原出弯窗仍可找回虚线。 */
    for (uint32_t t = 260u; t <= 1050u; t += 10u)
    {
      const TrackContext_t *gap = track_tick(t, 0u);
      assert(!gap->is_stopped && gap->turn.lock_dir == TRACK_DIR_NONE);
      assert(s_mock_left >= 0 && s_mock_right >= 0);
    }
    assert(track_tick(1060u, IR_BIT_M)->turn.dash_active);
    assert(TrackCtrl_GetContext()->turn.last_turn_dir == TRACK_DIR_NONE);
    track_tick(1070u, edge);
    assert(track_tick(1080u, 0u)->turn.lock_dir == TRACK_DIR_NONE);
    assert(track_tick(1090u, 0u)->turn.lock_dir == TRACK_DIR_NONE);
    assert(s_mock_left >= 0 && s_mock_right >= 0);

    /* 出弯首隙一直未见线，仍按原偏侧找线时限停车。 */
    TrackCtrl_Init(0u);
    track_tick(10u, edge);
    assert(track_tick(20u, 0u)->turn.lock_dir == dir);
    for (uint32_t t = 30u; t <= 100u; t += 10u) track_tick(t, 0u);
    for (uint32_t t = 110u; t <= 220u; t += 10u) track_tick(t, IR_BIT_M);
    track_tick(230u, edge);
    for (uint32_t t = 240u; t < 240u + TRACK_SHARP_LOST_MS; t += 10u)
      assert(!track_tick(t, 0u)->is_stopped);
    assert(track_tick(240u + TRACK_SHARP_LOST_MS, 0u)->is_stopped);
    assert(s_mock_left == 0 && s_mock_right == 0);

    /* 连续外双黑的证据不丢，普通延时到期仍能锁向。 */
    TrackCtrl_Init(0u);
    track_tick(10u, edge);
    assert(track_tick(20u, 0u)->turn.lock_dir == dir);
    for (uint32_t t = 30u; t <= 100u; t += 10u) track_tick(t, 0u);
    for (uint32_t t = 110u; t <= 150u; t += 10u) track_tick(t, IR_BIT_M);
    for (uint32_t t = 160u; t <= 250u; t += 10u) track_tick(t, pair);
    for (uint32_t t = 260u; t < 680u; t += 10u)
      assert(track_tick(t, 0u)->turn.lock_dir == TRACK_DIR_NONE);
    assert(track_tick(680u, 0u)->turn.lock_dir == dir);
  }
}

int main(void)
{
  test_car_standby_and_release_flow();
  test_symmetric_tracking_scenarios();
  puts("Release V3.3 unit + symmetry tests passed");
  return 0;
}
