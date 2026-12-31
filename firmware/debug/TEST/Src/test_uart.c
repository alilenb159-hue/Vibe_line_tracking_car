#include "test_sel.h"
#include "bsp_debug.h"

/*
 * P-1 验收标准：
 *   - ComTool（115200 / 8 数据位 / 奇校验 / 1 停止位，UTF-8 显示）
 *     先看到启动提示，随后每 500ms 收到一条心跳。
 *   - 能稳定读出内容，即证明 CH340 与 MCU 共地成立，
 *     且整条奇校验链路打通。
 *   - 若中文显示为乱码但数值正常，说明串口已通，
 *     只是 ComTool 未切到 UTF-8 解码，不影响验收。
 */
void Test_UART_Run(void)
{
  uint32_t cnt = 0;

  printf("\r\n=== P-1 串口测试启动 ===\r\n");
  printf("USART1 115200 8-O-1（奇校验）\r\n");
  printf("能读到这一行，说明共地正常。\r\n");

  for (;;)
  {
    printf("计时=%lu 次数=%lu\r\n",
           (unsigned long)HAL_GetTick(),
           (unsigned long)cnt++);
    HAL_Delay(500);
  }
}
