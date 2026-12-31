#ifndef __BSP_DEBUG_H
#define __BSP_DEBUG_H

#include "main.h"
#include <stdio.h>

/* 置 0 可一键关闭发送（fputc 仍存在，printf 链接不受影响）。 */
#ifndef DEBUG_ENABLE
#define DEBUG_ENABLE 1
#endif

/* 单字节发送超时（ms），115200 下 1 字节约 0.09ms，100ms 很宽裕。 */
#define DEBUG_TX_TIMEOUT 100

/*
 * printf 重定向：fputc 实现在 BSP/Src/bsp_debug.c。
 * 前提：Keil 勾选 Use MicroLIB（用户已打开），否则 ARM 标准库默认
 * 走半主机、脱离调试器后 printf 会卡死。
 * 包含本头文件后即可直接使用 printf。
 */

/* TEST_TRACK 启用。读返回 -1 表示空，-2 表示接收错误。 */
void Debug_RxStart(void);
int Debug_ReadByte(void);

#endif /* __BSP_DEBUG_H */
