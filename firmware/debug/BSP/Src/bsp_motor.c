#include "bsp_motor.h"
#include "bsp_board.h"

/* 下文左右均采用早期接线视角，车体左右映射见 s_right 上方。 */
/* ===== 方向标定表（2026-12-14 P0 实测回填，改这里即可全局翻转） =====
 *
 * 实测结论：右通道(A) 前进 = AIN1=1 / AIN2=0 → AO1=H、AO2=L；
 *           左通道(B) 前进 = BIN1=0 / BIN2=1 → BO1=L、BO2=H。
 * 也就是说两侧「前进」的 IN 逻辑相反，原因在接线极性：
 *   右轮黑→AO1、红→AO2 → 黑线为正时前进；
 *   左轮红→BO2、黑→BO1 → 红线为正时前进。
 * 两个电机物理镜像安装，同样「红正黑负」会让一侧前进一侧后退，
 * 所以右侧做了反接；驱动输出要两侧同向，A/B 极性就必须相反。
 *
 * P0 首轮按「两侧同逻辑」推断配置，实测发现右通道前进/后退整体反向、
 * 左通道与双侧组合均正常，故只把下面 A 通道两行取反。
 */
#define DIR_A_FWD_IN1  GPIO_PIN_SET    /* AIN1 / PA5，右通道前进（P0 实测取反） */
#define DIR_A_FWD_IN2  GPIO_PIN_RESET  /* AIN2 / PA4 */
#define DIR_B_FWD_IN1  GPIO_PIN_RESET  /* BIN1 / PA6，左通道前进（P0 实测正确） */
#define DIR_B_FWD_IN2  GPIO_PIN_SET    /* BIN2 / PA7 */

typedef struct
{
  GPIO_TypeDef *in1_port;
  uint16_t      in1_pin;
  GPIO_TypeDef *in2_port;
  uint16_t      in2_pin;
  uint32_t      tim_ch;
  GPIO_PinState fwd_in1;
  GPIO_PinState fwd_in2;
} motor_ch_t;

/* s_right 和 s_left 沿用早期面对车头时的命名，分别绑定 A 和 B 通道。
 * MOTOR_SWAP_LR=1 时 Motor_Set 会交换参数，按车前进方向看，
 * 车体左轮最终用 A（PA1），车体右轮用 B（PA2）。上层仍按左、右传参。 */
static const motor_ch_t s_right =
{
  AIN1_GPIO_Port, AIN1_Pin, AIN2_GPIO_Port, AIN2_Pin,
  TIM_CHANNEL_2, DIR_A_FWD_IN1, DIR_A_FWD_IN2
};
static const motor_ch_t s_left =
{
  BIN1_GPIO_Port, BIN1_Pin, BIN2_GPIO_Port, BIN2_Pin,
  TIM_CHANNEL_3, DIR_B_FWD_IN1, DIR_B_FWD_IN2
};

/* ch = channel（驱动通道），FWD = forward（前进），IN1/IN2 是方向输入脚。
 * v 的符号选方向，绝对值写入 CCR（捕获比较寄存器）。ch->tim_ch 选择 TIM2 通道。
 * 在 Core/Src/main.c 查看 MX_TIM2_Init。PSC=71，ARR=999，向上计数、PWM1 高有效。
 * 计数器每周期走 0 到 999 共 1000 步，CNT < CCR 时输出高电平。
 * 例如 Motor_Set(475,325) 对应左轮 47.5%、右轮 32.5% 占空比，不代表实际转速。 */
static void motor_ch_set(const motor_ch_t *ch, int16_t v)
{
  GPIO_PinState in1, in2;
  uint16_t ccr;

  if (v > MOTOR_PWM_MAX)
  {
    v = MOTOR_PWM_MAX;
  }
  if (v < -MOTOR_PWM_MAX)
  {
    v = -MOTOR_PWM_MAX;
  }

  if (v > 0)
  {
    in1 = ch->fwd_in1;
    in2 = ch->fwd_in2;
    ccr = (uint16_t)v;
  }
  else if (v < 0)
  {
    /* 后退 = 前进方向的 IN 组合取反 */
    in1 = ch->fwd_in2;
    in2 = ch->fwd_in1;
    ccr = (uint16_t)(-v);
  }
  else
  {
    /* 指令为零，方向脚均置低，PWM 比较值清零。 */
    in1 = GPIO_PIN_RESET;
    in2 = GPIO_PIN_RESET;
    ccr = 0;
  }

  /* 先定方向再给占空比，避免换向瞬间的误驱动 */
  HAL_GPIO_WritePin(ch->in1_port, ch->in1_pin, in1);
  HAL_GPIO_WritePin(ch->in2_port, ch->in2_pin, in2);
  __HAL_TIM_SET_COMPARE(&htim2, ch->tim_ch, ccr);
}

void Motor_Init(void)
{
  /* 上电第一件事：六个控制脚全部拉到确定停止态，不留浮空窗口
   * （对应 project.md 第 4 节「无代码通电左侧乱转」的处理） */
  Motor_Stop();
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  Motor_Stop();
}

void Motor_Set(int16_t left, int16_t right)
{
#if MOTOR_SWAP_LR
  /* 左右通道与车体左右相反（P4 实测），交换后 left=车体左、right=车体右 */
  int16_t tmp = left;

  left = right;
  right = tmp;
#endif
  motor_ch_set(&s_left, left);
  motor_ch_set(&s_right, right);
}

void Motor_Stop(void)
{
  HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 0);
}

void Motor_Brake(void)
{
  /* TB6612：IN1=IN2=High 且 PWM 有效时两输出端短路制动 */
  HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_SET);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, MOTOR_PWM_MAX);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, MOTOR_PWM_MAX);
}
