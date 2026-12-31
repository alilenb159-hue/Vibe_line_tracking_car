#include "app_car.h"
#include "track_config.h"
#include "track_controller.h"
#include "bsp_ir.h"
#include "bsp_motor.h"

#ifndef HOST_TEST
#include "main.h"
#endif

/*
 * 整车只关心“现在能不能跑”。至于该左转还是右转，运行态再交给循迹控制器。
 * 文件作用域的 static 让这几项数据跨调用保存，又把名字限制在本文件。
 * 两个计时器都拆成“是否已开始”和“从何时开始”。上电第 0 ms 也是合法时刻，
 * 单靠时间戳等于 0 无法区分“还没开始”和“恰好从 0 开始”。
 */
static CarState_t s_car;
static uint8_t    s_leave_counting;
static uint32_t   s_leave_since_ms;
static uint8_t    s_align_counting;
static uint32_t   s_align_since_ms;

void Car_Init(void)
{
  s_car            = (CarState_t){0};
  s_leave_counting = 0u;
  s_leave_since_ms = 0u;
  s_align_counting = 0u;
  s_align_since_ms = 0u;
  Motor_Stop();
}

const CarState_t *Car_GetState(void)
{
  return &s_car;
}

/*
 * 整车每 10ms 执行一次状态机推进：
 *   - CAR_MODE_STANDBY：
 *       1) 若刚从运行态停机返回，须先离开纯 0x04 连续满 200ms 才允许再次计时（防原地误重启）；
 *       2) 识别到仅中间探头 M 压黑、其余四路全白（IR == IR_BIT_M = 0x04）连续满 2000ms，
 *          自动初始化循迹控制器并切入 CAR_MODE_RUNNING 发车；任一帧偏离立即清零重计。
 *   - CAR_MODE_RUNNING：
 *       调用 TrackCtrl_Step(now_ms)；一旦触发保护停机（赛道末端空白停机或抬车全黑停机），
 *       立刻停电机回到 CAR_MODE_STANDBY。
 */
void Car_Step(uint32_t now_ms)
{
  if (s_car.mode == (uint8_t)CAR_MODE_STANDBY)
  {
    uint8_t ir = IR_ReadBitmap();
    s_car.last_ir = ir;

    /* 停车防误重启互锁：停在空白(0x00)或抬车悬空(0x1F)会在 200ms 内自动解除 */
    if (s_car.need_leave)
    {
      s_align_counting = 0u;
      s_car.aligning   = 0u;
      s_car.align_ms   = 0u;

      /* 比较整个五位数。0x06 虽然 M 也为黑，但还有 R2，属于已离开纯中线。
       * 任意一帧回到 0x04 都会中断离开计时。解除互锁后本次调用直接返回，
       * 下次重新检测到 0x04 才会开始新的 2 秒对线计时。 */
      if (ir != IR_BIT_M)
      {
        if (!s_leave_counting)
        {
          s_leave_counting = 1u;
          s_leave_since_ms = now_ms;
        }
        else if ((uint32_t)(now_ms - s_leave_since_ms) >= CAR_STANDBY_LEAVE_MS)
        {
          s_car.need_leave = 0u;
          s_leave_counting = 0u;
        }
      }
      else
      {
        s_leave_counting = 0u;
      }
      return;
    }

    /* 仅中间 M 压黑且其余四路均为白（0x04）连续保持满 2 秒 -> 自动发车 */
    if (ir == IR_BIT_M)
    {
      if (!s_align_counting)
      {
        s_align_counting = 1u;
        s_align_since_ms = now_ms;
        s_car.aligning   = 1u;
        s_car.align_ms   = 0u;
      }
      else
      {
        /* 例如 120 ms 首次对准，2110 ms 时只过了 1990 ms，2120 ms 才满足。
         * align_ms 供观察，存入 16 位字段时限幅。发车比较用完整的 32 位 held_ms。 */
        uint32_t held_ms = (uint32_t)(now_ms - s_align_since_ms);
        s_car.aligning   = 1u;
        s_car.align_ms   = (held_ms > 65535u) ? 65535u : (uint16_t)held_ms;

        if (held_ms >= CAR_STANDBY_ALIGN_MS)
        {
          s_car.mode       = (uint8_t)CAR_MODE_RUNNING;
          s_align_counting = 0u;
          s_car.aligning   = 0u;
          s_car.align_ms   = 0u;
          if (s_car.run_count < 65535u) ++s_car.run_count;
          /* 这一帧只完成切换，初始化会把上一趟的转弯记忆清空、让电机停下。
           * 下次 Car_Step 才会进入下面的运行分支，第一次按线给出 PWM。 */
          TrackCtrl_Init(now_ms);
        }
      }
    }
    else
    {
      s_align_counting = 0u;
      s_car.aligning   = 0u;
      s_car.align_ms   = 0u;
    }
    return;
  }

  /* 运行态：每 10ms 执行一帧循迹控制 */
  TrackCtrl_Step(now_ms);
  if (TrackCtrl_GetContext()->is_stopped)
  {
    Motor_Stop();
    s_car.mode       = (uint8_t)CAR_MODE_STANDBY;
    s_car.need_leave = 1u;
    s_leave_counting = 0u;
    s_align_counting = 0u;
    s_car.aligning   = 0u;
    s_car.align_ms   = 0u;
  }
}

#ifndef HOST_TEST
/* 主机测试定义 HOST_TEST 后会跳过这段硬件循环，由测试代码传入模拟时间和红外。
 * 板上运行时，HAL_GetTick 给出毫秒计数。循环每次只检查一次是否到点，
 * 即使某次间隔达 25 ms，也只采一帧，随后从新的时刻开始计时。
 * 无符号减法允许计数器回绕，例如 0xFFFFFFFC 到 0x00000006 之差仍是 10。
 * HAL_Delay(1) 让循环稍等，真正决定采样间隔的是 TRACK_LOOP_MS。 */
void Car_Run(void)
{
  uint32_t last_tick;

  Motor_Init();
  IR_Init();
  Car_Init();
  last_tick = HAL_GetTick();

  for (;;)
  {
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - last_tick) >= TRACK_LOOP_MS)
    {
      last_tick = now;
      Car_Step(now);
    }
    HAL_Delay(1);
  }
}
#endif
