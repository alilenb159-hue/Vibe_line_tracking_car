#include "bsp_ir.h"
#include "main.h"

/*
 * 五路红外全部位于 GPIOB，单次读取 GPIOB->IDR 即可获取同一时刻的五路快照，
 * 避免分五次读脚在黑线边缘产生不同步毛刺。
 */
void IR_Init(void)
{
  /* 引脚已在 CubeMX 的 MX_GPIO_Init() 中配置为输入模式，无需重复初始化 */
}

/* 左右镜像：L1 <-> R1，L2 <-> R2，M 不变 */
static uint8_t ir_mirror_left_right(uint8_t bitmap)
{
  uint8_t out = (uint8_t)(bitmap & IR_BIT_M);

  if ((bitmap & IR_BIT_L1) != 0u) out |= IR_BIT_R1;
  if ((bitmap & IR_BIT_L2) != 0u) out |= IR_BIT_R2;
  if ((bitmap & IR_BIT_R2) != 0u) out |= IR_BIT_L2;
  if ((bitmap & IR_BIT_R1) != 0u) out |= IR_BIT_L1;

  return out;
}

/*
 * 例：只有 PB5、PB9 为高。对照 Core/Inc/main.h，原标签是 M、L2。
 *   ① pins & IR_L2_Pin 取出第 9 位。结果可能是 0x0200，所以用 != 0 判断。
 *   ② raw |= IR_BIT_L2 把该位映射到紧凑位图，保留已经置 1 的 M，得到 01100。
 *   ③ 本车 IR_SWAP_LR=1，镜像后得到 00110，即车体的 M 和 R2 压黑。
 *   ④ IR_ACTIVE_LEVEL=1，低五位直接作为 0x06 返回。低电平有效的接法才取反，
 *      取反后再与 0x1F 相与，避免高位也被当成探头。
 * 下游的 raw_ir 已经做完接线校正，后续所有“左、右”都按车头朝前来读。
 */
uint8_t IR_ReadBitmap(void)
{
  uint32_t pins = GPIOB->IDR;
  uint8_t raw = 0u;

  if ((pins & IR_L1_Pin) != 0u) raw |= IR_BIT_L1;
  if ((pins & IR_L2_Pin) != 0u) raw |= IR_BIT_L2;
  if ((pins & IR_M_Pin)  != 0u) raw |= IR_BIT_M;
  if ((pins & IR_R2_Pin) != 0u) raw |= IR_BIT_R2;
  if ((pins & IR_R1_Pin) != 0u) raw |= IR_BIT_R1;

#if IR_SWAP_LR
  raw = ir_mirror_left_right(raw);
#endif

#if IR_ACTIVE_LEVEL == 1
  return (uint8_t)(raw & IR_MASK_ALL);
#else
  return (uint8_t)((~raw) & IR_MASK_ALL);
#endif
}
