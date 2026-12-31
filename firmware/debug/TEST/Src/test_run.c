#include "test_sel.h"

/*
 * 分发器放在 TEST/ 内，切换阶段完全不碰 main.c、BSP 驱动和 CubeMX 配置。
 * 阶段入口通常自带主循环（不会返回）。
 */
void Test_Run(void)
{
#if TEST_TARGET == TEST_UART
  Test_UART_Run();
#elif TEST_TARGET == TEST_MOTOR
  Test_Motor_Run();
#elif TEST_TARGET == TEST_IR
  Test_IR_Run();
#elif TEST_TARGET == TEST_ULTRA
  Test_Ultra_Run();
#elif TEST_TARGET == TEST_SERVO
  Test_Servo_Run();
#elif TEST_TARGET == TEST_TRACK
  Test_Track_Run();
#endif

  /* TEST_NONE 或未知编号：返回 main 的空循环，什么也不做。 */
}
