#include "test_sel.h"
#include "bsp_debug.h"
#include "bsp_motor.h"

/*
 * P0 验收：确认共地、六脚初始确定电平、A/B 通道各自正/反/停/刹、
 * 左右同向前进、PWM 线性；上电不再乱转。
 *
 * 用法：把车架空（车轮离地），打开 ComTool 对照每一步的「期望」观察轮子。
 * 每一步都打印名称、左右速度值与该步期望现象，便于逐条追问细节。
 * 若「前进」实际是后退或左右不同向，只需改 bsp_motor.c 顶部
 * 四个 DIR_*_FWD_IN* 宏，Rebuild 重烧即可。
 * 注意 MicroLIB 不支持 %f，本文件只用 %d / %s。
 *
 * 2026-12-14 首轮实测：右通道前进/后退整体反向，其余步骤正常；
 * 已把 bsp_motor.c 的 DIR_A_FWD_IN1/IN2 取反并复验通过。
 * 2026-12-14 补充：低档 100 时个别轮不转（只在 100 档、不转的轮子不固定）
 * 属静摩擦死区，非故障；序列末尾新增 start_threshold_scan() 测
 * 四轮全部起转的最小档位 MOTOR_START_PWM。
 */

#define STEP_MS   2000
#define SCAN_MS   1500

static void step(const char *name, const char *expect, int16_t left, int16_t right)
{
  printf("\r\n【%s】左=%d 右=%d\r\n  期望：%s\r\n", name, left, right, expect);
  Motor_Set(left, right);
  HAL_Delay(STEP_MS);
  Motor_Stop();
  HAL_Delay(500);
}

static void print_config(void)
{
  printf("\r\n--- 本次测试配置 ---\r\n");
  printf("A 通道 = 右侧两轮，PWMA/PA1 = TIM2_CH2，AIN1/PA5、AIN2/PA4\r\n");
  printf("B 通道 = 左侧两轮，PWMB/PA2 = TIM2_CH3，BIN1/PA6、BIN2/PA7\r\n");
  printf("PWM 1kHz（PSC=71、ARR=999），速度参数 -999 ~ +999\r\n");
  printf("方向表：A 前进 AIN1=1/AIN2=0；B 前进 BIN1=0/BIN2=1\r\n");
  printf("方向表位置：bsp_motor.c 顶部 DIR_*_FWD_IN* 宏\r\n");
}

static void print_checklist(void)
{
  printf("\r\n=== P0 验收清单（逐条对照）===\r\n");
  printf("  1 上电瞬间轮子不乱转（六脚确定停止态）\r\n");
  printf("  2 右通道单独前进/后退方向正确\r\n");
  printf("  3 左通道单独前进/后退方向正确\r\n");
  printf("  4 两侧同时前进时整车同向、不原地打转\r\n");
  printf("  5 刹车能明显停住，PWM 四档转速递增\r\n");
  printf("  6 驱动 GND 与 MCU GND 共地（电机按指令动作即成立）\r\n");
  printf("任一条不符：记下步骤名称与现象，再向助手提问细节。\r\n");
}

static void pwm_scan(void)
{
  static const int16_t tbl[] = {100, 300, 600, 900};
  uint8_t i;

  printf("\r\n【PWM 线性观察】两侧同速，逐档提速\r\n");
  printf("  期望：转速随占空比递增；低档可能因静摩擦有个别轮不转\r\n");
  for (i = 0; i < sizeof(tbl) / sizeof(tbl[0]); i++)
  {
    printf("  占空比 = %d / 999\r\n", tbl[i]);
    Motor_Set(tbl[i], tbl[i]);
    HAL_Delay(SCAN_MS);
  }
  Motor_Stop();
  HAL_Delay(500);
}

/*
 * 四轮最低起转档位测定（2026-12-14 新增）。
 * 每档都先停稳再从静止起步，因为已转起来的电机维持转动所需占空比
 * 低于静止起转所需（静摩擦死区）；连续递增会低估阈值。
 * 用户观察「四轮全部刚能转起来」的最小档位，回填 MOTOR_START_PWM。
 */
static void start_threshold_scan(void)
{
  static const int16_t from = 50;
  static const int16_t to = 375;
  static const int16_t step_pwm = 25;
  int16_t v;

  printf("\r\n【四轮最低起转档位测定】每档先停稳再起步，档位 +25\r\n");
  printf("  观察：四轮全部转起来的最小档位，记下来作为 MOTOR_START_PWM\r\n");
  for (v = from; v <= to; v += step_pwm)
  {
    Motor_Stop();
    HAL_Delay(500);
    printf("  起始档位 = %d / 999（约 %d%%）\r\n", v, (int)((v * 100) / 999));
    Motor_Set(v, v);
    HAL_Delay(1500);
  }
  Motor_Stop();
  HAL_Delay(500);
  printf("  测定结束，已停止。\r\n");
}

void Test_Motor_Run(void)
{
  printf("\r\n=== P0 电机方向标定测试启动 ===\r\n");
  printf("请先架空车轮，确认 VM=6V 已接、各路 GND 已共地。\r\n");
  print_config();

  Motor_Init();
  printf("\r\n六脚已置停止态，TIM2 CH2/CH3 已启动且占空比为 0。\r\n");
  printf("若此刻轮子仍乱转：立刻断电，回到 project.md 4.4 节查共地。\r\n");
  print_checklist();
  HAL_Delay(3000);

  for (;;)
  {
    step("右通道单独前进 300", "只有右侧两轮向前转", 0, 300);
    step("右通道单独后退 300", "只有右侧两轮向后转", 0, -300);
    step("左通道单独前进 300", "只有左侧两轮向前转", 300, 0);
    step("左通道单独后退 300", "只有左侧两轮向后转", -300, 0);
    step("两侧同时前进 300", "四轮同时向前，车体直行", 300, 300);
    step("两侧同时后退 300", "四轮同时向后，不原地打转", -300, -300);

    printf("\r\n【刹车测试】先跑 1 秒再短路制动 0.5 秒\r\n");
    printf("  期望：制动瞬间轮子明显停住，不是自由滑行\r\n");
    Motor_Set(300, 300);
    HAL_Delay(1000);
    Motor_Brake();
    HAL_Delay(500);
    Motor_Stop();
    HAL_Delay(500);

    pwm_scan();
    start_threshold_scan();

    printf("\r\n=== 复验提示 ===\r\n");
    printf("若右通道仍反向，或出现其他不符项：记下【步骤名】与实际现象。\r\n");
    printf("方向表只在 bsp_motor.c 顶部四个 DIR_*_FWD_IN* 宏，改完 Rebuild 重烧。\r\n");
    printf("本序列 3 秒后从头再来；不需要观察时可断电结束。\r\n");
    HAL_Delay(3000);
  }
}
