/*
 * 黄金日志逐帧等价回归验证工具（不加入 Keil 工程）：
 * 按第一段 TRACE 给出的时间和原始位图调用 TrackCtrl_Step。下一帧来自历史记录，
 * 即使本帧输出改变，输入轨迹也固定。因此回放只验证这批输入上的控制结果。
 * 只给日志时输出 10 列：ms, raw, err, L, R, lock, cross, lost, stop, used。
 * 另给参考文件时按 11 列读取：ms, raw, err, L, R, lock, cross, after, evt, stop, used。
 * after 对应出口保护窗，evt 读取后不参与比较。两种列格式不能直接互换。
 * 比较模式累计差异并打印前 10 处，解析失败或行数不一致也会返回非零。
 */
#define _CRT_SECURE_NO_WARNINGS
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "track_controller.h"
#include "track_sensor.h"
#include "bsp_ir.h"
#include "bsp_motor.h"

static uint8_t s_ir;
static int16_t s_left;
static int16_t s_right;

void IR_Init(void) {}
uint8_t IR_ReadBitmap(void) { return s_ir; }
void Motor_Init(void) { s_left = 0; s_right = 0; }
void Motor_SetSpeed(int16_t left, int16_t right) { s_left = left; s_right = right; }
void Motor_Stop(void) { s_left = 0; s_right = 0; }
void Motor_Brake(void) { s_left = 0; s_right = 0; }

static int read_clean_line(FILE *fp, char *buf, size_t size)
{
  size_t len = 0u;
  int ch;

  while ((ch = fgetc(fp)) != EOF)
  {
    if (ch == 0) continue;
    if (ch == '\r' || ch == '\n')
    {
      if (len == 0u) continue;
      break;
    }
    if (len + 1u < size) buf[len++] = (char)ch;
  }
  buf[len] = '\0';
  return (len > 0u) ? 1 : 0;
}

int main(int argc, char **argv)
{
  FILE *log_fp;
  FILE *gold_fp = NULL;
  char log_line[256];
  char gold_line[256];
  int in_trace = 0;
  int started  = 0;
  unsigned long frames = 0ul;
  unsigned long diffs  = 0ul;

  if (argc < 2 || argc > 3)
  {
    fprintf(stderr, "Usage: golden_replay <comtool.log> [golden_v277.csv]\n");
    return 2;
  }

  log_fp = fopen(argv[1], "rb");
  if (!log_fp)
  {
    fprintf(stderr, "Cannot open log: %s\n", argv[1]);
    return 2;
  }
  if (argc == 3)
  {
    gold_fp = fopen(argv[2], "r");
    if (!gold_fp)
    {
      fclose(log_fp);
      fprintf(stderr, "Cannot open golden csv: %s\n", argv[2]);
      return 2;
    }
  }

  while (read_clean_line(log_fp, log_line, sizeof(log_line)))
  {
    unsigned long ms;
    unsigned raw;

    if (!in_trace)
    {
      if (strncmp(log_line, "TRACE BEGIN ", 12) == 0 || strstr(log_line, "TRACE BEGIN "))
      {
        in_trace = 1;
        TrackCtrl_Init(0u);
        started = 1;
      }
      continue;
    }
    if (strncmp(log_line, "TRACE END", 9) == 0) break;
    if (log_line[0] < '0' || log_line[0] > '9') continue;
    if (sscanf(log_line, "%lu,%x", &ms, &raw) != 2) continue;

    (void)started;
    s_ir = (uint8_t)(raw & IR_MASK_ALL);
    TrackCtrl_Step((uint32_t)ms);
    {
      const TrackContext_t *c = TrackCtrl_GetContext();
      unsigned after_cross = TrackSensor_InCrossGuard(c, (uint32_t)ms);
      ++frames;
      if (gold_fp)
      {
        unsigned long g_ms;
        unsigned g_raw, g_lock, g_cross, g_after, g_evt, g_stop, g_used;
        int g_err, g_left, g_right;
        if (!fgets(gold_line, sizeof(gold_line), gold_fp) ||
            sscanf(gold_line, "%lu,%x,%d,%d,%d,%u,%u,%u,%u,%u,%x",
                   &g_ms, &g_raw, &g_err, &g_left, &g_right,
                   &g_lock, &g_cross, &g_after, &g_evt, &g_stop, &g_used) != 11)
        {
          fprintf(stderr, "Golden CSV EOF/parse mismatch at frame %lu (ms=%lu)\n", frames, ms);
          fclose(log_fp);
          fclose(gold_fp);
          return 1;
        }
        if (g_ms != ms || g_raw != (raw & IR_MASK_ALL) ||
            g_err != (int)c->error || g_left != (int)c->left_pwm || g_right != (int)c->right_pwm ||
            g_lock != (unsigned)c->turn.lock_dir || g_cross != (unsigned)c->is_cross ||
            g_after != after_cross || g_stop != (unsigned)c->is_stopped ||
            g_used != (unsigned)c->used_ir)
        {
          if (diffs < 10ul)
          {
            fprintf(stderr,
                    "DIFF ms=%lu raw=%02X | gold(err=%d L=%d R=%d lk=%u cr=%u af=%u st=%u us=%02X)"
                    " != new(err=%d L=%d R=%d lk=%u cr=%u af=%u st=%u us=%02X)\n",
                    ms, raw & IR_MASK_ALL,
                    g_err, g_left, g_right, g_lock, g_cross, g_after, g_stop, g_used,
                    (int)c->error, (int)c->left_pwm, (int)c->right_pwm,
                    (unsigned)c->turn.lock_dir, (unsigned)c->is_cross,
                    after_cross, (unsigned)c->is_stopped, (unsigned)c->used_ir);
          }
          ++diffs;
        }
      }
      else
      {
        printf("%lu,%02X,%d,%d,%d,%u,%u,%u,%u,%02X\n",
               ms, (unsigned)c->raw_ir, (int)c->error,
               (int)c->left_pwm, (int)c->right_pwm,
               (unsigned)c->turn.lock_dir, (unsigned)c->is_cross,
               (unsigned)c->is_lost, (unsigned)c->is_stopped,
               (unsigned)c->used_ir);
      }
    }
  }

  fclose(log_fp);
  if (gold_fp)
  {
    if (fgets(gold_line, sizeof(gold_line), gold_fp))
    {
      fprintf(stderr, "Golden CSV has extra trailing lines!\n");
      fclose(gold_fp);
      return 1;
    }
    fclose(gold_fp);
  }

  if (frames == 0ul || diffs > 0ul)
  {
    fprintf(stderr, "FAILED: frames=%lu diffs=%lu\n", frames, diffs);
    return 1;
  }
  return 0;
}
