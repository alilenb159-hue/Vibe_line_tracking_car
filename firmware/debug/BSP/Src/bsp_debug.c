#include "bsp_debug.h"
#include "bsp_board.h"

/*
 * printf 重定向到 USART1（轮询发送，不用中断/DMA）。
 *
 * 已勾选 MicroLIB：printf 逐字符调用 fputc，此处把每个字符发到串口。
 * USART1 为 9B 字长 + 奇校验，线上的实际含义是「8 数据位 + 1 校验位」，
 * 这种情况下 HAL 仍把 pData 当作 uint8_t*，校验位由硬件自动生成；
 * 每次发 1 字节即可，中文 UTF-8 的多字节会被逐字节正确送出。
 * PC 端 ComTool：115200 / 8 数据位 / Odd / 1 停止位，按 UTF-8 解码。
 *
 * 注意：MicroLIB 的 stdout 无缓冲，每个字符都要一次 HAL_UART_Transmit，
 * 长字符串会占用毫秒级时间，调试打印不要放进高频控制循环。
 */
int fputc(int ch, FILE *f)
{
#if DEBUG_ENABLE
  uint8_t c = (uint8_t)ch;

  if (HAL_UART_Transmit(&huart1, &c, 1, DEBUG_TX_TIMEOUT) != HAL_OK)
  {
    return EOF;
  }
#else
  (void)ch;
#endif
  (void)f;
  return ch;
}

/* 115200 下每毫秒可收到约 10 字节。中断只收字节，主循环解析。 */
/* RX 表示接收，TX 表示发送。USART1_IRQHandler 收到字符后写入环形缓冲区，
 * head 指下一写入位置，tail 指下一读取位置。volatile 提醒编译器这些值可能被中断修改。 */
#define RX_SIZE 128u
static volatile uint8_t rx_buf[RX_SIZE], rx_head, rx_tail, rx_error;

void USART1_IRQHandler(void)
{
  uint32_t status = USART1->SR;
  uint8_t byte = (uint8_t)USART1->DR;
  uint8_t next = (uint8_t)((rx_head + 1u) % RX_SIZE);
  if ((status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) ||
      next == rx_tail)
    rx_error = 1u;
  else if (status & USART_SR_RXNE)
  {
    rx_buf[rx_head] = byte;
    rx_head = next;
  }
}

void Debug_RxStart(void)
{
  __HAL_UART_CLEAR_OREFLAG(&huart1);
  HAL_NVIC_SetPriority(USART1_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(USART1_IRQn);
  __HAL_UART_ENABLE_IT(&huart1, UART_IT_RXNE);
}

int Debug_ReadByte(void)
{
  int byte;
  if (rx_error)
  {
    rx_tail = rx_head;
    rx_error = 0u;
    return -2;
  }
  if (rx_tail == rx_head) return -1;
  byte = rx_buf[rx_tail];
  rx_tail = (uint8_t)((rx_tail + 1u) % RX_SIZE);
  return byte;
}
