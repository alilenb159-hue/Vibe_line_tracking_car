/* 用模拟计数器跑实际 BSP。验证接线位序、计数器回绕和停表时退出。 */
#include <stdio.h>
#include <stdint.h>
#include <assert.h>
typedef int UART_HandleTypeDef;
typedef struct { unsigned CR1, PSC, ARR; } FakeTimer;
typedef struct { FakeTimer *Instance; } TIM_HandleTypeDef;
static FakeTimer timer = {1,71,999};
TIM_HandleTypeDef htim2 = {&timer};
#define TIM_CR1_CEN 1u
static struct { uint32_t IDR; } port;
#define GPIOB (&port)
#define IR_L1_Pin (1u << 7)
#define IR_L2_Pin (1u << 9)
#define IR_M_Pin  (1u << 5)
#define IR_R2_Pin (1u << 6)
#define IR_R1_Pin (1u << 8)
static uint32_t micros, stalled, tick_base;
static uint32_t HAL_GetTick(void) { return tick_base + micros/1000u; }
static unsigned phase_pattern, skip_at=UINT32_MAX;
static uint32_t read_counter(void)
{
  if (micros==skip_at) micros+=60u;
  uint32_t cnt=(micros++ % 1000u) * (1u-stalled);
  if (phase_pattern)
  {
    /* 每个时段用不同的五路图案。只有在中点附近取样才读到正确图案。 */
    uint32_t slot=cnt/100u;
    port.IDR = cnt%100u<50u || cnt%100u>52u ? 0u :
        ((slot&8u) ? IR_R2_Pin : 0u) | ((slot&4u) ? IR_M_Pin : 0u) |
        ((slot&2u) ? IR_L2_Pin : 0u) | ((slot&1u) ? IR_L1_Pin : 0u) | IR_R1_Pin;
  }
  return cnt;
}
#define __HAL_TIM_GET_COUNTER(t) read_counter()
#include "../../BSP/Src/bsp_ir.c"

int main(void)
{
  const uint32_t pins[] = {8,6,5,9,7};
  IRBurst b;
  IR_Init();
  for (unsigned v=0;v<32;v++) {
    port.IDR = 0xC000; /* 超声波引脚变化不影响五路 */
    for (unsigned i=0;i<5;i++)
      if (v & (16u>>i)) port.IDR |= 1u<<pins[i];
    assert(IR_ReadAll()==v);
  }
  tick_base=UINT32_MAX;
  for (unsigned first=0;first<1000;first++) {
    micros=first;
    assert(IR_ReadBurst(&b));
    assert(micros==first+889u);
    for (unsigned i=0;i<9;i++) {
      assert(b.bits[i]==31);
      assert(b.phase[i]==((first+i*1000u/9u)%1000u)/100u);
    }
  }
  uint8_t slots[IR_PWM_SLOTS];
  phase_pattern=1;
  for (unsigned first=0;first<1000;first++) {
    micros=first;
    for (unsigned i=0;i<IR_PWM_SLOTS;++i) slots[i]=0;
    assert(IR_ReadPhaseSweep(slots));
    assert(micros<=first+1002u);
    for (unsigned i=0;i<IR_PWM_SLOTS;++i) assert(slots[i]==(16u|i));
  }
  micros=0;
  skip_at=49; /* 等待中错过 50 us 中点，跳到下一个时段 */
  assert(!IR_ReadPhaseSweep(slots));
  micros=0;
  skip_at=51; /* 读取 GPIO 时跨过了时段边界 */
  assert(!IR_ReadPhaseSweep(slots));
  skip_at=UINT32_MAX;
  timer.CR1=0;
  assert(!IR_ReadBurst(&b));
  assert(!IR_ReadPhaseSweep(slots));
  timer.CR1=1;
  timer.PSC=0;
  assert(!IR_ReadPhaseSweep(slots));
  timer.PSC=71;
  stalled=1;
  micros=0;
  assert(!IR_ReadBurst(&b) && micros<=2001u);
  micros=0;
  assert(!IR_ReadPhaseSweep(slots) && micros<=2001u);
  puts("BSP burst tests passed");
}
