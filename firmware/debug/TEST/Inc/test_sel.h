#ifndef __TEST_SEL_H
#define __TEST_SEL_H

#include "main.h"

/* SEL = select（选择），TARGET 是当前编译目标。test_run.c 的 #if / #elif
 * 在编译前决定保留哪个入口。TEST_TRACK 为 6，只是编号，与速度和引脚无关。
 * UART 串口，MOTOR 电机，IR 红外，ULTRA 超声波，SERVO 舵机，TRACK 循迹。
 * AVOID 避障和 LAP 跑圈目前只预留编号，尚未接到 Test_Run。 */
#define TEST_NONE   0
#define TEST_UART   1   /* P-1 */
#define TEST_MOTOR  2   /* P0  */
#define TEST_IR     3   /* P1  */
#define TEST_ULTRA  4   /* P2  */
#define TEST_SERVO  5   /* P3  */
#define TEST_TRACK  6   /* P4/P5 */
#define TEST_AVOID  7   /* P6  */
#define TEST_LAP    8   /* P7  */

#define TEST_TARGET  TEST_TRACK

/* 唯一入口，由 main.c 的 USER CODE BEGIN 2 调用。 */
void Test_Run(void);

/* 各阶段入口，随阶段实现逐个补充声明。 */
void Test_UART_Run(void);
void Test_Motor_Run(void);
void Test_IR_Run(void);
void Test_Ultra_Run(void);
void Test_Servo_Run(void);
void Test_Track_Run(void);

#endif /* __TEST_SEL_H */
