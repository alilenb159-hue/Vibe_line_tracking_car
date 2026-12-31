#ifndef TRACK_COMMAND_H
#define TRACK_COMMAND_H
#include <string.h>
#include "app_tracking.h"

/* 一次接收一整条，防止 reset、inner、kp 等被误认为单字符动作。 */
typedef struct { char text[24]; uint8_t len, bad; uint32_t last; } TrackLine;
enum { CMD_WAIT, CMD_READY, CMD_CANCEL, CMD_BAD };

/* feed 每次只接收一个字节。ch=-1 表示本轮没收到字节。
 * 发送 s40 时依次收下 s、4、0。遇到换行或静默满 150 ms，返回 CMD_READY。
 * len 是已收长度，last 是最近接收时刻，bad 标记无效输入，空格直接取消。 */
static int track_feed(TrackLine *line, int ch, uint32_t now)
{
  if (ch == ' ')
  {
    line->bad = line->len = 0;
    return CMD_CANCEL;
  }
  if (ch == -1 && (uint32_t)(now - line->last) < 150u) return CMD_WAIT;
  if (ch == -1 || ch == '\r' || ch == '\n')
  {
    int result = line->bad ? CMD_BAD : line->len ? CMD_READY : CMD_WAIT;
    line->text[line->len] = 0;
    line->len = line->bad = 0;
    return result;
  }
  line->last = now;
  if (ch < 33 || ch > 126 || line->len >= sizeof(line->text)-1u)
    line->bad = 1;
  else
    line->text[line->len++] = (char)((ch >= 'A' && ch <= 'Z') ? ch + 32 : ch);
  return CMD_WAIT;
}

static int track_digits(const char *s)
{
  int value = 0;
  if (!*s) return -1;
  while (*s)
  {
    if (*s < '0' || *s > '9' || value > 999) return -1;
    value = value * 10 + (*s++ - '0');
  }
  return value;
}

/* 待机整组覆盖，避免继承上一组的手调值。顺序同 TrackingParams。
 * base, kp, outer, inner, search, lost, memory, acute, boost */
static const TrackingParams track_sets[] = {
  {400, 150, 600, -100, -400, 1500, 60, 2000, 50}, /* set1 */
  {400, 150, 600, -100, -400, 1500, 60, 2100, 50}, /* set2 */
  {400, 150, 700, -100, -650, 1500, 60, 2200, 75}, /* set3 */
  {400, 150, 600, -100, -400, 1500, 60, 1900, 50}, /* set4 */
  {400, 150, 600, -100, -400, 1500, 60, 2000, 25}, /* set5 */
  {400, 150, 600, -100, -400, 1500, 60, 2000, 75}, /* set6 */
  {400, 150, 600, -100, -400, 1500, 60, 2000, 0}, /* set7 */
  {400, 150, 600, -100, -400, 1500, 60, 2000, 100}, /* set8 */
  {400, 150, 600, -75, -400, 1500, 60, 2000, 50}, /* set9 */
  {400, 150, 600, -125, -400, 1500, 60, 2000, 50}, /* set10 */
  {400, 150, 575, -100, -400, 1500, 60, 2000, 50}, /* set11 */
  {400, 150, 625, -100, -400, 1500, 60, 2000, 50}, /* set12 */
  {400, 150, 600, -100, -375, 1500, 60, 2000, 50}, /* set13 */
  {400, 150, 600, -100, -350, 1500, 60, 2000, 50}, /* set14 */
};

static uint8_t track_select_set(const char *s)
{
  int index = track_digits(s);
  if (*s == '0' || index < 1 || (unsigned)index > sizeof track_sets / sizeof track_sets[0])
    return 0u;
  return Tracking_SetParams(&track_sets[index-1]);
}

/* 以 inner-150 为例，strncmp 比较前 5 个字符，相同返回 0，所以 !strncmp 成立。
 * field 指向副本 p 的 inner 字段，s += 5 跳过名字。neg=1 表示看到了负号，
 * track_digits(s + neg) 从 150 开始读。最后统一校验，失败时原参数保持不变。 */
static uint8_t track_tune(const char *s)
{
  TrackingParams p = *Tracking_GetParams();
  int16_t *field;
  int value, neg;
  if (!strncmp(s,"set",3)) return track_select_set(s+3);
  if (!strcmp(s,"reset")) { Tracking_ResetParams(); return 1u; }
  if (!strncmp(s,"base",4)) { field=&p.base; s+=4; }
  else if (!strncmp(s,"kp",2)) { field=&p.kp; s+=2; }
  else if (!strncmp(s,"outer",5)) { field=&p.outer; s+=5; }
  else if (!strncmp(s,"inner",5)) { field=&p.inner; s+=5; }
  else if (!strncmp(s,"search",6)) { field=&p.search; s+=6; }
  else if (!strncmp(s,"lost",4)) { field=&p.lost_ms; s+=4; }
  else if (!strncmp(s,"memory",6)) { field=&p.memory_ms; s+=6; }
  else if (!strncmp(s,"acute",5)) { field=&p.acute_ms; s+=5; }
  else if (!strncmp(s,"boost",5)) { field=&p.boost; s+=5; }
  else return 0u;
  neg = *s == '-';
  if (neg && field != &p.inner && field != &p.search) return 0u;
  value = track_digits(s + neg);
  if (value < 0) return 0u;
  *field = (int16_t)(neg ? -value : value);
  return Tracking_SetParams(&p);
}
#endif
