#include "bsp_motor.h"
#include "bsp_board.h"

/*
 * ===== TB6612 方向引脚标定表 =====
 * 两侧电机物理镜像安装，因此前进时 A/B 通道的 IN1/IN2 电平相反：
 *   - A 通道（PWMA=PA1, AIN1=PA5, AIN2=PA4）：前进 = AIN1 高、AIN2 低
 *   - B 通道（PWMB=PA2, BIN1=PA6, BIN2=PA7）：前进 = BIN1 低、BIN2 高
 * 若以后更换接线导致某侧反转，只需对调对应通道的 FWD_IN1 / FWD_IN2。
 */
#define MOTOR_CH_A_FWD_IN1  GPIO_PIN_SET
#define MOTOR_CH_A_FWD_IN2  GPIO_PIN_RESET
#define MOTOR_CH_B_FWD_IN1  GPIO_PIN_RESET
#define MOTOR_CH_B_FWD_IN2  GPIO_PIN_SET

/* 把 A、B 两个通道的差异装进结构体。motor_apply_channel 只写一次，
 * ch->tim_channel 等价于 (*ch).tim_channel，指向哪个通道就使用哪组接线。
 * 指针前的 const 表示函数只读这张表，仍然可以通过 HAL 写外设寄存器。 */
typedef struct
{
  GPIO_TypeDef *in1_port;
  uint16_t      in1_pin;
  GPIO_TypeDef *in2_port;
  uint16_t      in2_pin;
  uint32_t      tim_channel;
  GPIO_PinState fwd_in1;
  GPIO_PinState fwd_in2;
} MotorChannel_t;

/*
 * 物理驱动通道描述：
 *   - A 通道挂 TIM2_CH2（PA1），B 通道挂 TIM2_CH3（PA2）
 *   - 当 MOTOR_SWAP_LR=1 时，Motor_SetSpeed() 会交换 left/right，
 *     使上层调用始终满足 left=车体左侧、right=车体右侧。
 */
static const MotorChannel_t s_channel_a = {
  AIN1_GPIO_Port, AIN1_Pin, AIN2_GPIO_Port, AIN2_Pin,
  TIM_CHANNEL_2, MOTOR_CH_A_FWD_IN1, MOTOR_CH_A_FWD_IN2
};

static const MotorChannel_t s_channel_b = {
  BIN1_GPIO_Port, BIN1_Pin, BIN2_GPIO_Port, BIN2_Pin,
  TIM_CHANNEL_3, MOTOR_CH_B_FWD_IN1, MOTOR_CH_B_FWD_IN2
};

/*
 * 单通道输出：先设置方向引脚，再写入 TIM2 捕获比较寄存器（CCR）。
 * TIM2 配置为 PSC=71、ARR=999（1 MHz 计数、1 kHz PWM），CCR 即千分比占空比。
 */
/* 计数频率 = 72 MHz / (71 + 1) = 1 MHz，向上数 0..999 共 1000 个计数。
 * PWM1 高有效时 CCR=525 表示每周期约 525 µs 有效，占空比 52.5%。
 * 负指令如 -650 把 IN1、IN2 对调，CCR 仍写正的 650。先限幅再取相反数。
 * 占空比表示驱动指令，实际转速还受电池、摩擦和负载影响。 */
static void motor_apply_channel(const MotorChannel_t *ch, int16_t speed)
{
  GPIO_PinState in1;
  GPIO_PinState in2;
  uint16_t ccr;

  if (speed > MOTOR_PWM_MAX)
  {
    speed = MOTOR_PWM_MAX;
  }
  else if (speed < -MOTOR_PWM_MAX)
  {
    speed = -MOTOR_PWM_MAX;
  }

  if (speed > 0)
  {
    in1 = ch->fwd_in1;
    in2 = ch->fwd_in2;
    ccr = (uint16_t)speed;
  }
  else if (speed < 0)
  {
    in1 = ch->fwd_in2;
    in2 = ch->fwd_in1;
    ccr = (uint16_t)(-speed);
  }
  else
  {
    in1 = GPIO_PIN_RESET;
    in2 = GPIO_PIN_RESET;
    ccr = 0u;
  }

  /* 先定方向再给占空比，避免换向瞬间输出错误方向 */
  HAL_GPIO_WritePin(ch->in1_port, ch->in1_pin, in1);
  HAL_GPIO_WritePin(ch->in2_port, ch->in2_pin, in2);
  __HAL_TIM_SET_COMPARE(&htim2, ch->tim_channel, ccr);
}

void Motor_Init(void)
{
  /* 上电第一时间拉低全部方向脚并清零占空比，再开启 TIM2 PWM 输出 */
  Motor_Stop();
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  Motor_Stop();
}

/* 按本车的 MOTOR_SWAP_LR=1，左侧用 A，右侧用 B。举例跟踪一次右修正：
 * Motor_SetSpeed(525, 275) → CH2=525、CH3=275，两边都前进，左快右慢。
 * 同侧前后轮共用一个通道。TIM2 自己重复产生脉冲，主循环只在控制帧更新指令。
 * 1 kHz 的 PWM 周期为 1 ms，所以一个典型的 10 ms 控制周期约含 10 个脉冲周期。 */
void Motor_SetSpeed(int16_t left, int16_t right)
{
#if MOTOR_SWAP_LR
  motor_apply_channel(&s_channel_a, left);
  motor_apply_channel(&s_channel_b, right);
#else
  motor_apply_channel(&s_channel_b, left);
  motor_apply_channel(&s_channel_a, right);
#endif
}

void Motor_Stop(void)
{
  HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0u);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 0u);
}

void Motor_Brake(void)
{
  /* TB6612 短路制动：IN1 = IN2 = High */
  HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_SET);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, MOTOR_PWM_MAX);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, MOTOR_PWM_MAX);
}
