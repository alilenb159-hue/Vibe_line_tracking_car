#include "test_sel.h"
#include "bsp_debug.h"
#include "bsp_ir.h"

/*
 * P1 验收：用白纸 + 黑线逐路遮挡，按规定的从左到右顺序打印人读状态
 * 「L1:白 L2:白 M:黑 R2:白 R1:白」，实测确定 IR_ACTIVE_LEVEL
 * （检测到黑线时 DO 是高还是低），并观察黑白切换是否干净、有无虚接与抖动。
 *
 * 操作：把车架空或把五路探头朝下悬在白纸上方，逐一把单个探头
 *       移到黑线上，看对应位置是否由「白」变「黑」。
 * 判定：白纸上应全部显示「白」；若白纸上显示「黑」，说明 IR_ACTIVE_LEVEL
 *       设反了 —— 把 bsp_ir.h 的宏 0/1 互换后 Rebuild 重烧。
 *       若某一路始终不变或频繁跳变，检查该路接线（15 根线虚接）与纸板固定。
 *
 * 每行末尾保留 [原始=xxxxx 归一化=xxxxx] 位图附注（bit4..bit0 = L1..R1），
 * 方便在宏还没设对时对照；MicroLIB 不支持 %f / %b，位图字符串自己拼。
 */

#define IR_POLL_MS     20
#define IR_HEARTBEAT   1000

static void bits5_to_str(uint8_t v, char *buf)
{
  uint8_t i;

  for (i = 0; i < 5; i++)
  {
    buf[i] = (v & (uint8_t)(IR_BIT_L1 >> i)) ? '1' : '0';
  }
  buf[5] = '\0';
}

static void print_intro(void)
{
  printf("\r\n=== P1 五路红外标定测试启动 ===\r\n");
  printf("位序（从左到右）：L1 L2 M R2 R1\r\n");
  printf("引脚：L1=PB7  L2=PB9  M=PB5  R2=PB6  R1=PB8\r\n");
#if IR_ACTIVE_LEVEL == 1
  printf("当前 IR_ACTIVE_LEVEL = 1（假设黑线时 DO 为高）\r\n");
#else
  printf("当前 IR_ACTIVE_LEVEL = 0（假设黑线时 DO 为低）\r\n");
#endif
  printf("\r\n操作：逐一将单个探头移到黑线上，看对应位置是否由「白」变「黑」。\r\n");
  printf("判定：白纸上应全部显示「白」；若白纸上显示「黑」，宏设反了。\r\n");
  printf("静止状态每 1 秒刷新一次，任一探头状态变化立即打印。\r\n");
  printf("若静止时频繁跳变：检查纸板固定、1~2mm 水平误差与 15 根线的虚接。\r\n");
  printf("\r\n--- 以下为实时采样 ---\r\n");
}

void Test_IR_Run(void)
{
  char raw_str[6];
  char norm_str[6];
  uint8_t prev = 0xFF;
  uint32_t last = 0;

  IR_Init();
  print_intro();

  for (;;)
  {
    uint8_t raw = IR_ReadRaw();
    uint8_t norm = IR_ReadAll();
    uint32_t now = HAL_GetTick();

    if ((raw != prev) || ((now - last) >= IR_HEARTBEAT))
    {
      bits5_to_str(raw, raw_str);
      bits5_to_str(norm, norm_str);
      printf("L1:%s L2:%s M:%s R2:%s R1:%s  [原始=%s 归一化=%s]\r\n",
             (norm & IR_BIT_L1) ? "黑" : "白",
             (norm & IR_BIT_L2) ? "黑" : "白",
             (norm & IR_BIT_M)  ? "黑" : "白",
             (norm & IR_BIT_R2) ? "黑" : "白",
             (norm & IR_BIT_R1) ? "黑" : "白",
             raw_str, norm_str);
      prev = raw;
      last = now;
    }
    HAL_Delay(IR_POLL_MS);
  }
}
