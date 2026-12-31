#ifndef MOTOR_CAL_H
#define MOTOR_CAL_H
#include <stdint.h>

/* 仅供测试层和电脑测试使用。每行是左右 PWM 指令，单位同 Motor_Set。
 * m 从静止升档，n 连续降档，q 比较右转。档号从 1 开始，数组从 0 开始。 */
typedef struct { int16_t left, right; } CalPair;
static const CalPair cal_start[] = {
  {150,150},{200,200},{250,250},{300,300},{350,350},{400,400}
};
/* h 延续 m 的起步测试，只提高占空比，仍从静止起步。 */
static const CalPair cal_high[] = {{500,500},{600,600},{700,700}};
/* n 用落地已验证的 600 起步 300ms，再连续降档，每档观察 500ms。
 * 不插入停车，避免把重新起步误当作维持运动。 */
static const CalPair cal_hold[] = {
  {600,600},{500,500},{400,400},{350,350},{300,300},{250,250},{200,200}
};
/* u 单独复测 250，跳过中间档，观察低速段后半程。 */
static const CalPair cal_hold_250[] = {{600,600},{250,250}};
/* f 在行进中右转。转弯前后同为 400/400，差速时保持左右平均指令为 400。
 * 两组数按下标一一对应，时长单位为毫秒。 */
static const CalPair cal_moving_right[] = {
  {600,600}, {400,400}, {550,250}, {400,400}
};
/* g 与 f 共用时序，仅把转弯外轮从 550 提到 700。 */
static const CalPair cal_stronger_right[] = {
  {600,600}, {400,400}, {700,250}, {400,400}
};
/* w 只改变 g 的内轮指令。0 指 Motor_Set 的参数，不代表实测轮速。 */
static const CalPair cal_zero_right[] = {
  {600,600}, {400,400}, {700,0}, {400,400}
};
/* y 是 w 的镜像，只有转弯段左右对调。 */
static const CalPair cal_zero_left[] = {
  {600,600}, {400,400}, {0,700}, {400,400}
};
static const uint16_t cal_moving_ms[] = {300, 400, 800, 500};
static const CalPair cal_right[] = {
  {475,325},{550,250},{575,125},{600,0},{475,-150},{475,-220}
};
enum { CAL_OFF, CAL_WAIT, CAL_MOVE, CAL_GAP };
enum { CAL_NO_CHANGE, CAL_SET, CAL_STOP, CAL_DONE, CAL_CANCEL };
typedef struct {
  const CalPair *steps;
  uint32_t since, duration;
  uint8_t phase, index, count;
  char key;
} MotorCal;

/* 只接受完整命令。显式给出标定倒计时，避免误把 memory 等调参当作发车。 */
static int cal_parse(const char *cmd)
{
  int seconds = 0;
  if (*cmd != 'm' && *cmd != 'n' && *cmd != 'q' && *cmd != 'h' &&
      *cmd != 'u' && *cmd != 'f' && *cmd != 'g' && *cmd != 'w' && *cmd != 'y') return 0;
  while (*++cmd)
  {
    if (*cmd < '0' || *cmd > '9') return 0;
    seconds = seconds * 10 + (*cmd - '0');
    if (seconds > 120) return 0;
  }
  return seconds;
}

/* s20,15 / p20,8 分为两段正整数。格式错误时整条拒绝。 */
static int limited_run(const char *cmd, int *delay, uint32_t *limit)
{
  int value = 0, first = 0;
  if (*cmd != 's' && *cmd != 'p') return 0;
  while (*++cmd)
  {
    if (*cmd == ',' && !first && value)
    {
      first = value;
      value = 0;
      continue;
    }
    if (*cmd < '0' || *cmd > '9') return 0;
    value = value * 10 + (*cmd - '0');
    if (value > 120) return 0;
  }
  if (!first || !value) return 0;
  *delay = first;
  *limit = (uint32_t)value * 1000u;
  return 1;
}

static void cal_begin(MotorCal *c, char key, int seconds, uint32_t now)
{
  c->key = key;
  switch (key)
  {
    case 'm': c->steps = cal_start; c->count = sizeof cal_start / sizeof(CalPair); break;
    case 'h': c->steps = cal_high;  c->count = sizeof cal_high / sizeof(CalPair); break;
    case 'n': c->steps = cal_hold;  c->count = sizeof cal_hold / sizeof(CalPair); break;
    case 'u': c->steps = cal_hold_250; c->count = sizeof cal_hold_250 / sizeof(CalPair); break;
    case 'f': c->steps = cal_moving_right; c->count = sizeof cal_moving_right / sizeof(CalPair); break;
    case 'g': c->steps = cal_stronger_right; c->count = sizeof cal_stronger_right / sizeof(CalPair); break;
    case 'w': c->steps = cal_zero_right; c->count = sizeof cal_zero_right / sizeof(CalPair); break;
    case 'y': c->steps = cal_zero_left; c->count = sizeof cal_zero_left / sizeof(CalPair); break;
    case 'q': c->steps = cal_right; c->count = sizeof cal_right / sizeof(CalPair); break;
    default: c->phase = CAL_OFF; return;
  }
  c->index = 0;
  c->since = now;
  c->duration = (uint32_t)seconds * 1000u;
  c->phase = CAL_WAIT;
}

/* 每次主循环检查一次，空格可中断任意阶段。用无符号时间差兼容计时回绕。 */
static int cal_tick(MotorCal *c, uint32_t now, int ch)
{
  if (c->phase == CAL_OFF) return CAL_NO_CHANGE;
  if (ch == ' ')
  {
    c->phase = CAL_OFF;
    return CAL_CANCEL;
  }
  if (now - c->since < c->duration) return CAL_NO_CHANGE;
  c->since = now;
  if (c->phase == CAL_MOVE)
  {
    if (++c->index == c->count)
    {
      c->phase = CAL_OFF;
      return CAL_DONE;
    }
    if (c->key == 'm' || c->key == 'h' || c->key == 'q')
    {
      c->phase = CAL_GAP;
      c->duration = 1500u;
      return CAL_STOP;
    }
  }
  c->phase = CAL_MOVE;
  if (c->key == 'f' || c->key == 'g' || c->key == 'w' || c->key == 'y')
    c->duration = cal_moving_ms[c->index];
  else if (c->key == 'n' && c->index > 0) c->duration = 500u;
  else if (c->key == 'u' && c->index > 0) c->duration = 1500u;
  else if (c->key == 'q') c->duration = 350u;
  else c->duration = 300u;
  return CAL_SET;
}
#endif
