#include "test_sel.h"
#include "bsp_debug.h"
#include "bsp_ultrasonic.h"

/*
 * P2 验收：确认 3.3V 供电下能否稳定测距、10~200cm 误差与失败率、
 * 记录超时行为（连续无回波时返回 0 而不是卡死）。
 *
 * 用法：探头对着平整墙面或手掌，从近到远逐点放，对照卷尺/估算。
 * 若一直显示「超时」或读数明显偏小：先怀疑 3.3V 下发射电流不足，
 * PB15 是 FT 数字输入。先确认模块规格并检查供电，红外对照期间保持超声波原接法。
 * 打印格式按人读：距离: xx cm / 距离: 超时，附累计成功、失败次数。
 * 注意 MicroLIB 不支持 %f，距离按整数 cm 打印。
 */

#define ULTRA_PRINT_MS  300

void Test_Ultra_Run(void)
{
  uint16_t d;
  uint32_t ok = 0;
  uint32_t fail = 0;

  printf("\r\n=== P2 超声波测距测试启动 ===\r\n");
  printf("Trig=PB14  Echo=PB15  TIM4=1us 时基；VCC 当前接 3.3V\r\n");
  printf("操作：探头对着平整墙面或手掌，10~200cm 逐点测，对照卷尺。\r\n");
  printf("判读：距离: xx cm 为有效值；距离: 超时 为无回波/超时。\r\n");
  printf("若持续超时或读数偏小：先怀疑 3.3V 供电发射不足，再改 5V+分压。\r\n");

  Ultra_Init();

  for (;;)
  {
    d = Ultra_GetDistanceCm();
    if (d == ULTRA_FAIL_CM)
    {
      fail++;
      printf("距离: 超时  成功=%lu 失败=%lu\r\n",
             (unsigned long)ok, (unsigned long)fail);
    }
    else
    {
      ok++;
      printf("距离: %d cm  成功=%lu 失败=%lu\r\n",
             (int)d, (unsigned long)ok, (unsigned long)fail);
    }
    HAL_Delay(ULTRA_PRINT_MS);
  }
}
