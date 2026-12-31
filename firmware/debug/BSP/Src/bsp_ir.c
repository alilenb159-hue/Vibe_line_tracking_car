#include "bsp_ir.h"
#include "bsp_board.h"

/*
 * 五路红外驱动。
 *
 * 五个 DO 全在 GPIOB，单次读 IDR，同一份快照取出五位。
 * IR_ReadRaw 返回「原始电平」位图，供 P1 实测判断 IR_ACTIVE_LEVEL；
 * IR_ReadAll 把原始位图按 IR_ACTIVE_LEVEL 翻转成「1=压在黑线上」的
 * 归一化位图，后续 APP 层只认这一种语义，硬件极性变化不影响控制逻辑。
 *
 * 位序（从左到右，高位到低位）：L1 L2 M R2 R1 → bit4..bit0
 * IR_SWAP_LR=1 时先做左右镜像再返回，使 L1 代表车体左侧（原因见 bsp_ir.h）。
 * 原始读数仍可用于调电位器。投票与阈值由 APP 层处理。
 */
void IR_Init(void)
{
  /* GPIO 已由 MX_GPIO_Init() 配成 Input / No pull，这里无需重复初始化。
   * 留此函数是为了给后续加去抖、校准或上拉调整留统一入口。 */
}

/* 左右镜像：L1↔R1、L2↔R2、M 不变 */
static uint8_t ir_mirror_lr(uint8_t bm)
{
  uint8_t out = (uint8_t)(bm & IR_BIT_M);

  if ((bm & IR_BIT_L1) != 0u) out |= IR_BIT_R1;
  if ((bm & IR_BIT_L2) != 0u) out |= IR_BIT_R2;
  if ((bm & IR_BIT_R2) != 0u) out |= IR_BIT_L2;
  if ((bm & IR_BIT_R1) != 0u) out |= IR_BIT_L1;

  return out;
}

/* bitmap（缩写 bm）用一个字节装五个开关。raw |= IR_BIT_M 等价于
 * raw = raw | IR_BIT_M，只把中间那位置 1，保留前面已经读到的其他位。
 * 反过来，(raw & IR_BIT_M) != 0u 可以单独检查 M 是否为 1。 */
static uint8_t ir_read_raw_bitmap(void)
{
  uint8_t raw = 0;

  uint32_t pins = GPIOB->IDR;
  if (pins & IR_L1_Pin) raw |= IR_BIT_L1;
  if (pins & IR_L2_Pin) raw |= IR_BIT_L2;
  if (pins & IR_M_Pin)  raw |= IR_BIT_M;
  if (pins & IR_R2_Pin) raw |= IR_BIT_R2;
  if (pins & IR_R1_Pin) raw |= IR_BIT_R1;

  if (IR_SWAP_LR != 0)
  {
    raw = ir_mirror_lr(raw);
  }

  return raw;
}

uint8_t IR_ReadRaw(void)
{
  return ir_read_raw_bitmap();
}

uint8_t IR_ReadAll(void)
{
  uint8_t raw = ir_read_raw_bitmap();

  if (IR_ACTIVE_LEVEL == 1)
  {
    return (uint8_t)(raw & IR_MASK);
  }
  else
  {
    /* 黑线=低电平：原始位取反才是「压在黑线上」 */
    return (uint8_t)((~raw) & IR_MASK);
  }
}

static uint8_t ir_timer_ready(void)
{
  return (htim2.Instance->CR1 & TIM_CR1_CEN) && htim2.Instance->ARR == 999u &&
         htim2.Instance->PSC == 71u;
}

/* TIM2 每微秒加 1，999 后回到 0。以首样本为基准，在 0、111、222…
 * 888 us 取样，不修改计数器，不关中断。遇到计时器停转或严重延迟，
 * 放弃整帧，不能把同一时刻补读的几个点当作独立证据。 */
uint8_t IR_ReadBurst(IRBurst *out)
{
  if (!ir_timer_ready()) return 0;
  uint32_t start = HAL_GetTick();
  uint32_t first = __HAL_TIM_GET_COUNTER(&htim2);
  out->bits[0] = IR_ReadAll();
  out->phase[0] = (uint8_t)(first / 100u);
  for (unsigned i = 1; i < IR_BURST_N; ++i)
  {
    uint32_t cnt, elapsed, target = i * 1000u / IR_BURST_N;
    do {
      if (HAL_GetTick() - start >= 2u) return 0;
      cnt = __HAL_TIM_GET_COUNTER(&htim2);
      elapsed = cnt >= first ? cnt - first : cnt + 1000u - first;
    } while (elapsed < target);
    if (elapsed > target + 55u) return 0;
    out->bits[i] = IR_ReadAll();
    out->phase[i] = (uint8_t)(cnt / 100u);
  }
  return 1;
}

/* y 在原 9 个样本之后另扫一个周期。目标是 50、150…950 us，先从
 * 即将到来的中点开始，跨 999 回绕后补齐前面的时段。全程不改 PWM。
 * 若中断导致采样错过目标时段，整次作废，不能将漏读算作白底。 */
uint8_t IR_ReadPhaseSweep(uint8_t slots[IR_PWM_SLOTS])
{
  if (!ir_timer_ready()) return 0;
  uint32_t start = HAL_GetTick();
  uint32_t prev = __HAL_TIM_GET_COUNTER(&htim2);
  /* 由当前相位算到下一个中点的等待时间。例 345 等 5 us，360 等 90 us。 */
  uint32_t target = (1050u - prev) % 100u;
  uint32_t elapsed = 0;
  for (unsigned i=0; i<IR_PWM_SLOTS; ++i)
  {
    do {
      if (HAL_GetTick() - start >= 2u) return 0;
      uint32_t cnt = __HAL_TIM_GET_COUNTER(&htim2);
      elapsed += cnt >= prev ? cnt - prev : cnt + 1000u - prev;
      prev = cnt;
    } while (elapsed < target);
    if (elapsed >= target + 50u) return 0;
    unsigned slot = prev / 100u;
    slots[slot] = IR_ReadAll();
    if (__HAL_TIM_GET_COUNTER(&htim2) / 100u != slot) return 0;
    target += 100u;
  }
  return 1;
}
