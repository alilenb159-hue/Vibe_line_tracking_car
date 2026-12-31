/*
 * =============================================================================
 * 2D 闭环刚体物理仿真器（MSVC /W4 /WX /DHOST_TEST，不加入 Keil 工程）
 * =============================================================================
 * 直接链接真实固件 APP/Src/track_*.c（每 10ms 调一次 TrackCtrl_Step），
 * 在 1ms 子步长下模拟四驱滑移转向小车 + 前伸五路红外探头阵，在：
 *   - 参考赛道 A（闭环全图：起点->底波/十字->WP1->锐角1->WP2->双直角->锐角2(WP3)->
 *                 X十字/270°圆环->斜虚线->WP4->右上尽头十字->WP5->回到起点）
 *   - 参考赛道 B（起点->四连S弯/弯道十字->WP1->锐角1->曲面锐角2->WP2->五连直角阶梯->
 *                 WP3->X十字/270°圆环->虚线前直角->四段虚线->WP4->虚线后直角+短尾->空白停机）
 *   - 图 A 镜像（A-Mirror）与 图 B 镜像（B-Mirror）——严格检验左右完全对称性
 *
 * 阅读闭环可从 run_trial 开始。每帧用车身位置和角度算出五路位图，调用固件，
 * 把左右 PWM 换算成目标轮速，积分更新位置。下一帧的红外由新的位置决定。
 * 地图几何和检查点只存在于这台模拟器中。控制器只收到时间和五路红外。
 * nominal_params 给出标称车，random_params 生成带偏差的车，stress 另覆盖
 * 供电系数、左右增益差和探头横向偏置。固定种子方便用同一批车比较版本。
 *
 * 注意：虚拟闭环仿真用于系统性暴露控制状态机盲区与验证改进方向，不能替代实车场地验证。
 */
#define _CRT_SECURE_NO_WARNINGS
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "track_config.h"
#include "track_controller.h"
#include "bsp_ir.h"
#include "bsp_motor.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ------------------------ 1. BSP 仿真桩 ------------------------ */
static uint8_t s_sim_ir;
static int16_t s_sim_left;
static int16_t s_sim_right;

void IR_Init(void) {}
uint8_t IR_ReadBitmap(void) { return s_sim_ir; }
void Motor_Init(void) { s_sim_left = 0; s_sim_right = 0; }
void Motor_SetSpeed(int16_t left, int16_t right) { s_sim_left = left; s_sim_right = right; }
void Motor_Stop(void) { s_sim_left = 0; s_sim_right = 0; }
void Motor_Brake(void) { s_sim_left = 0; s_sim_right = 0; }

/* ------------------------ 2. 确定性伪随机数 ------------------------ */
static uint32_t s_rng = 0x12345678u;

static uint32_t rng_u32(void)
{
  uint32_t x = s_rng;
  x ^= x << 13;
  x ^= x >> 17;
  x ^= x << 5;
  s_rng = x;
  return x;
}

static double rng_unit(void)
{
  return (double)(rng_u32() & 0x00FFFFFFu) / (double)0x01000000u;
}

static double rng_range(double lo, double hi)
{
  return lo + (hi - lo) * rng_unit();
}

/* ------------------------ 3. 赛道几何图元 ------------------------ */
typedef enum
{
  PRIM_SEG = 0,
  PRIM_ARC = 1
} PrimKind_t;

typedef struct
{
  PrimKind_t kind;
  double x0, y0, x1, y1; /* SEG: 端点; ARC: (x0,y0)=圆心, x1=半径 */
  double a0, da;         /* ARC: 起始角(rad), 扫角(rad, >0 CCW, <0 CW) */
} TrackPrim_t;

typedef struct
{
  const char *name;
  double x, y;
  double r;
  double heading_deg; /* 期望航向(deg); 若 >= 999.0 则不限制航向 */
} Checkpoint_t;

#define MAX_PRIMS 64
#define MAX_CPS   20

typedef struct
{
  const char  *name;
  int          is_map_b;
  int          mirrored;
  double       start_x, start_y, start_theta;
  double       min_x, max_x, min_y, max_y; /* 白纸外接灰砖边界 */
  int          n_prims;
  TrackPrim_t  prims[MAX_PRIMS];
  int          n_cps;
  int          dash_begin, dash_end; /* 仅用于统计，按已通过的检查点数划定区间 */
  Checkpoint_t cps[MAX_CPS];
} TrackMap_t;

static void map_add_seg(TrackMap_t *m, double x0, double y0, double x1, double y1)
{
  TrackPrim_t *p = &m->prims[m->n_prims++];
  p->kind = PRIM_SEG;
  p->x0 = x0; p->y0 = y0; p->x1 = x1; p->y1 = y1;
  p->a0 = 0.0; p->da = 0.0;
}

static void map_add_arc_deg(TrackMap_t *m, double cx, double cy, double r,
                            double start_deg, double sweep_deg)
{
  TrackPrim_t *p = &m->prims[m->n_prims++];
  p->kind = PRIM_ARC;
  p->x0 = cx; p->y0 = cy; p->x1 = r; p->y1 = 0.0;
  p->a0 = start_deg * M_PI / 180.0;
  p->da = sweep_deg * M_PI / 180.0;
}

static void map_add_cp(TrackMap_t *m, const char *name, double x, double y,
                       double r, double heading_deg)
{
  Checkpoint_t *c = &m->cps[m->n_cps++];
  c->name = name;
  c->x = x; c->y = y; c->r = r;
  c->heading_deg = heading_deg;
}

static double wrap_pi(double a)
{
  while (a >  M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

/* 构建参考赛道 A（复合闭环赛道） */
static void build_map_a(TrackMap_t *m)
{
  memset(m, 0, sizeof(*m));
  m->name        = "MapA";
  m->is_map_b    = 0;
  m->mirrored    = 0;
  m->start_x     = 200.0;
  m->start_y     = 94.0;
  m->start_theta = -M_PI / 2.0; /* 车头朝下出发，先经起点横线 */
  m->min_x = -16.0; m->max_x = 222.0;
  m->min_y = -18.0; m->max_y = 162.0;

  /* 1. 右侧竖直段 + 起点横线 + 右上尽头十字延伸头 */
  map_add_seg(m, 200.0, 148.0, 200.0, 20.0);
  map_add_seg(m, 191.0,  78.0, 209.0, 78.0); /* 起点横线 */
  map_add_seg(m, 200.0, 140.0, 208.0, 140.0); /* 右上尽头十字右伸 8cm 断头 */

  /* 2. 底部波浪段（全部 G1 切线连续）+ 底部中间竖十字 */
  map_add_arc_deg(m, 184.0, 20.0, 16.0,   0.0, -180.0); /* 右下谷 */
  map_add_arc_deg(m, 150.0, 20.0, 18.0,   0.0, +180.0); /* 中右峰 */
  map_add_arc_deg(m, 114.0, 20.0, 18.0,   0.0, -180.0); /* 底中谷 */
  map_add_seg(m, 114.0, -6.0, 114.0, 11.0);             /* 底中竖十字 */
  map_add_arc_deg(m,  68.0, 20.0, 28.0,   0.0, +180.0); /* WP1 大峰 */
  map_add_arc_deg(m,  20.0, 20.0, 20.0,   0.0, -180.0); /* 左下谷 */

  /* 3. 左侧竖墙 -> 锐角 1（右转约 130°）-> WP2 大弧 -> 左上折角 -> 左上直角 */
  map_add_seg(m,   0.0, 20.0,   0.0, 75.30);
  map_add_seg(m,   0.0, 75.30, 16.86, 61.15);           /* 锐角 1 切线段(-40°) */
  map_add_arc_deg(m, 31.0, 78.0, 22.0, -130.0, +205.0); /* WP2 右凸圆弧 */
  map_add_seg(m,  36.69, 99.25,  0.0, 109.08);          /* 回左墙(+165°) */
  map_add_seg(m,   0.0, 109.08,  0.0, 140.0);
  map_add_seg(m,   0.0, 140.0, 105.0, 140.0);           /* 顶部横直道 */

  /* 4. 双直角（右转下 16cm -> 右转左 31.3cm）-> 锐角 2(WP3, 左转 145°) */
  map_add_seg(m, 105.0, 140.0, 105.0, 124.0);
  map_add_seg(m, 105.0, 124.0,  73.69, 124.0);
  map_add_seg(m,  73.69, 124.0, 118.32, 92.75);         /* -35° 过 X(105.95,101.41) 入圆 */

  /* 5. 270°(280°) 顺时针圆环 + 经同一点 X 沿 +45° 出圆 */
  map_add_arc_deg(m, 108.0, 78.0, 18.0,  55.0, -280.0);
  /* 出圆切点 P2=(95.27,90.73) -> 过 X(105.95,101.41) -> 实线短桩 13cm */
  {
    const double ux = cos(M_PI / 4.0);
    const double uy = sin(M_PI / 4.0);
    const double xx = 105.95, xy = 101.41;
    const double stub_end = 13.0;
    const double dashes[5][2] = {
      {17.5, 21.8}, {26.3, 30.6}, {35.1, 39.4}, {43.9, 48.2}, {52.0, 54.57}
    };
    map_add_seg(m, 95.27, 90.73, xx + stub_end * ux, xy + stub_end * uy);
    for (int i = 0; i < 5; ++i)
    {
      map_add_seg(m,
                  xx + dashes[i][0] * ux, xy + dashes[i][0] * uy,
                  xx + dashes[i][1] * ux, xy + dashes[i][1] * uy);
    }
  }

  /* 6. 右上横线(WP4) 至右上尽头十字 */
  map_add_seg(m, 144.54, 140.0, 200.0, 140.0);

  /* 顺序路径检查点（覆盖每一处易错路况） */
  map_add_cp(m, "A_StartCross",  200.0,  65.0, 14.0, -90.0);
  map_add_cp(m, "A_BottomCross", 114.0,   2.0, 15.0, 180.0);
  map_add_cp(m, "A_WP1_Wave",     68.0,  48.0, 16.0, 180.0);
  map_add_cp(m, "A_LeftWall",      0.0,  55.0, 14.0,  90.0);
  map_add_cp(m, "A_Acute1_WP2",   53.0,  78.0, 18.0,  90.0);
  map_add_cp(m, "A_TopStraight",  55.0, 140.0, 16.0,   0.0);
  map_add_cp(m, "A_DoubleRight",  88.0, 124.0, 14.0, 180.0);
  map_add_cp(m, "A_Acute2_WP3",   92.0, 111.0, 15.0, -35.0);
  map_add_cp(m, "A_Circle270",   108.0,  60.0, 18.0, 180.0);
  map_add_cp(m, "A_DiagDash",    128.0, 123.5, 16.0,  45.0);
  map_add_cp(m, "A_WP4_TopRight",175.0, 140.0, 16.0,   0.0);
  map_add_cp(m, "A_WP5_Finish",  200.0,  86.0, 15.0, -90.0);
}

/* 构建参考赛道 B（含连续 S 弯、阶梯直角、270° 圆环与虚线段） */
static void build_map_b(TrackMap_t *m)
{
  memset(m, 0, sizeof(*m));
  m->name        = "MapB";
  m->is_map_b    = 1;
  m->mirrored    = 0;
  m->start_x     = 84.0;
  m->start_y     = 10.0;
  m->start_theta = M_PI; /* 车头朝左出发，先经起点横线 */
  m->min_x = 0.0;   m->max_x = 232.0;
  m->min_y = -10.0; m->max_y = 180.0;

  /* 1. 底部起点直道 + 起点竖十字 */
  map_add_seg(m, 86.0, 10.0, 35.0, 10.0);
  map_add_seg(m, 68.0,  0.0, 68.0, 21.0);

  /* 2. 左侧四连 S 弯 + 弯道十字 + WP1 */
  map_add_arc_deg(m, 35.0,  32.0, 22.0, -90.0, -180.0); /* 左下大 C */
  map_add_arc_deg(m, 35.0,  70.0, 16.0, -90.0, +180.0); /* 中下右凸 */
  map_add_arc_deg(m, 35.0, 102.0, 16.0, -90.0, -180.0); /* 中左凸 + 弯道十字 */
  map_add_seg(m,  9.0, 102.0, 29.0, 102.0);             /* 弯道十字横条 */
  map_add_arc_deg(m, 35.0, 132.0, 14.0, -90.0, +145.0); /* WP1 弧至(43.03,143.47) */

  /* 3. 锐角 1 -> 顶横直 -> 曲面锐角 2 -> U 形大弯 -> WP2 斜直道 */
  map_add_seg(m, 43.03, 143.47, 16.57, 162.0);
  map_add_seg(m, 16.57, 162.0,  82.0,  162.0);
  map_add_arc_deg(m, 98.0, 139.0, 28.02, 124.8, +200.2); /* 曲面锐角尖点至 -35° */
  map_add_seg(m, 120.95, 122.93, 148.29, 162.0);         /* WP2 斜线(+55°) */

  /* 4. 五连直角阶梯 -> WP3 竖直入 X 十字 -> 270° 圆环 -> 过 X 横向至虚线前直角 */
  map_add_seg(m, 148.29, 162.0, 215.0, 162.0);
  map_add_seg(m, 215.0,  162.0, 215.0, 118.0);           /* 阶梯 1: 90°R */
  map_add_seg(m, 215.0,  118.0, 192.0, 118.0);           /* 阶梯 2: 90°R */
  map_add_seg(m, 192.0,  118.0, 192.0, 144.0);           /* 阶梯 3: 90°R */
  map_add_seg(m, 192.0,  144.0, 156.0, 144.0);           /* 阶梯 4: 90°L */
  map_add_seg(m, 156.0,  144.0, 156.0,  86.0);           /* 阶梯 5: 90°L + WP3 + X(156,102) */
  map_add_arc_deg(m, 140.0, 86.0, 16.0, 0.0, -270.0);    /* 270° 顺时针环 */
  map_add_seg(m, 140.0,  102.0, 215.0, 102.0);           /* 过 X(156,102) 横直道 */

  /* 5. 虚线前 90° 右转 + 实线短桩 + 3 段独立虚线(4 个间隙) + 末端竖直段 + 后直角 + 短尾 */
  map_add_seg(m, 215.0, 102.0, 215.0, 92.5);             /* 转角后短桩 9.5cm */
  map_add_seg(m, 215.0,  86.5, 215.0, 79.5);             /* 虚线 2 (隙1=6cm) */
  map_add_seg(m, 215.0,  73.5, 215.0, 66.5);             /* 虚线 3 (隙2=6cm) */
  map_add_seg(m, 215.0,  59.5, 215.0, 52.5);             /* 虚线 4 (隙3=7cm) */
  map_add_seg(m, 215.0,  44.5, 215.0, 22.0);             /* 末端竖实线 22.5cm (隙4=8cm) */
  map_add_seg(m, 215.0,  22.0, 205.5, 22.0);             /* 末端直角 + 9.5cm 短尾 */

  map_add_cp(m, "B_StartCross",   52.0,  10.0, 14.0, 180.0);
  map_add_cp(m, "B_CurvedCross",  20.0, 106.0, 16.0,  90.0);
  map_add_cp(m, "B_WP1_TopArc",   48.0, 132.0, 16.0,  90.0);
  map_add_cp(m, "B_Acute1_Top",   52.0, 162.0, 16.0,   0.0);
  map_add_cp(m, "B_Acute2_U",     98.0, 111.0, 18.0,   0.0);
  map_add_cp(m, "B_WP2_Diag",    136.0, 145.0, 16.0,  55.0);
  map_add_cp(m, "B_Stair12",     204.0, 118.0, 14.0, 180.0);
  map_add_cp(m, "B_Stair34",     174.0, 144.0, 14.0, 180.0);
  map_add_cp(m, "B_WP3_Drop",    156.0, 122.0, 14.0, -90.0);
  map_add_cp(m, "B_Circle270",   124.0,  86.0, 18.0,  90.0);
  map_add_cp(m, "B_PreDash",     192.0, 102.0, 15.0,   0.0);
  m->dash_begin = m->n_cps;
  map_add_cp(m, "B_MidDash",     215.0,  69.0, 14.0, -90.0);
  map_add_cp(m, "B_WP4_Leg",     215.0,  34.0, 14.0, -90.0);
  m->dash_end = m->n_cps;
  map_add_cp(m, "B_WP4_Tail",    205.5,  22.0, 14.0, 180.0);
}

/* 精确左右镜像：x' = -x, theta' = pi - theta, 圆弧扫角取反 */
static void mirror_map(const TrackMap_t *src, TrackMap_t *dst, const char *name)
{
  *dst = *src;
  dst->name        = name;
  dst->mirrored    = 1;
  dst->start_x     = -src->start_x;
  dst->start_theta = wrap_pi(M_PI - src->start_theta);
  dst->min_x       = -src->max_x;
  dst->max_x       = -src->min_x;

  for (int i = 0; i < dst->n_prims; ++i)
  {
    TrackPrim_t *p = &dst->prims[i];
    if (p->kind == PRIM_SEG)
    {
      p->x0 = -p->x0;
      p->x1 = -p->x1;
    }
    else
    {
      p->x0 = -p->x0;
      p->a0 = wrap_pi(M_PI - p->a0);
      p->da = -p->da;
    }
  }
  for (int i = 0; i < dst->n_cps; ++i)
  {
    dst->cps[i].x = -dst->cps[i].x;
    if (dst->cps[i].heading_deg < 900.0)
    {
      double rad = wrap_pi(M_PI - dst->cps[i].heading_deg * M_PI / 180.0);
      dst->cps[i].heading_deg = rad * 180.0 / M_PI;
    }
  }
}

/* 点到单图元的平方距离 */
static double point_prim_dist2(const TrackPrim_t *p, double px, double py)
{
  if (p->kind == PRIM_SEG)
  {
    double vx = p->x1 - p->x0;
    double vy = p->y1 - p->y0;
    double len2 = vx * vx + vy * vy;
    double t = (len2 > 1e-12) ? (((px - p->x0) * vx + (py - p->y0) * vy) / len2) : 0.0;
    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;
    double dx = px - (p->x0 + t * vx);
    double dy = py - (p->y0 + t * vy);
    return dx * dx + dy * dy;
  }
  else
  {
    double dx = px - p->x0;
    double dy = py - p->y0;
    double ang = atan2(dy, dx);
    double rel;
    int in_arc;

    if (p->da >= 0.0)
    {
      rel = fmod(ang - p->a0, 2.0 * M_PI);
      if (rel < 0.0) rel += 2.0 * M_PI;
      in_arc = (rel <= p->da);
    }
    else
    {
      rel = fmod(p->a0 - ang, 2.0 * M_PI);
      if (rel < 0.0) rel += 2.0 * M_PI;
      in_arc = (rel <= -p->da);
    }

    if (in_arc)
    {
      double d = sqrt(dx * dx + dy * dy) - p->x1;
      return d * d;
    }
    else
    {
      double ex0 = p->x0 + p->x1 * cos(p->a0);
      double ey0 = p->y0 + p->x1 * sin(p->a0);
      double ex1 = p->x0 + p->x1 * cos(p->a0 + p->da);
      double ey1 = p->y0 + p->x1 * sin(p->a0 + p->da);
      double d0 = (px - ex0) * (px - ex0) + (py - ey0) * (py - ey0);
      double d1 = (px - ex1) * (px - ex1) + (py - ey1) * (py - ey1);
      return (d0 < d1) ? d0 : d1;
    }
  }
}

static int point_on_black(const TrackMap_t *m, double px, double py, double half_w)
{
  /* 冲出白纸进入灰砖边界：灰砖在实车上反光低 -> 判黑 */
  if (px < m->min_x || px > m->max_x || py < m->min_y || py > m->max_y)
  {
    return 1;
  }
  double hw2 = half_w * half_w;
  for (int i = 0; i < m->n_prims; ++i)
  {
    if (point_prim_dist2(&m->prims[i], px, py) <= hw2)
    {
      return 1;
    }
  }
  return 0;
}

/* ------------------------ 4. 车辆动力学参数与采样 ------------------------ */
typedef struct
{
  double batt_scale;   /* 电池压降系数 (0.74 ~ 1.12) */
  double motor_asym;   /* 左右电机增益差 (-0.08 ~ +0.08) */
  double deadzone;     /* 静摩擦死区 PWM (160 ~ 205) */
  double kv;           /* 速度比例系数 (~0.145) */
  double eff_track;    /* 四驱滑移等效轮距 (33 ~ 38.5 cm) */
  double tau_ms;       /* 电机一阶响应时间常数 (24 ~ 46 ms) */
  double ir_arm;       /* 红外条前伸距离 (10.2 ~ 12.6 cm) */
  double ir_pitch;     /* 相邻探头间距 (1.45 ~ 1.68 cm) */
  double ir_y_off;     /* 整体横向安装偏置 (-0.42 ~ +0.42 cm) */
  double ir_skew_rad;  /* 探头横条安装偏角 */
  double ir_jx[5];     /* 各路前后错位 (±0.15 cm) */
  double ir_jy[5];     /* 各路左右错位 (±0.10 cm) */
  double line_half_w;  /* 有效黑线半宽 (1.02 ~ 1.28 cm) */
  double init_lat;     /* 发车初始横向偏移 */
  double init_yaw_rad; /* 发车初始航向角误差 */
} CarParams_t;

static CarParams_t nominal_params(void)
{
  CarParams_t p;
  memset(&p, 0, sizeof(p));
  p.batt_scale   = 1.00;
  p.motor_asym   = 0.00;
  p.deadzone     = 180.0;
  p.kv           = 0.142;
  p.eff_track    = 35.5;
  p.tau_ms       = 35.0;
  p.ir_arm       = 11.2;
  p.ir_pitch     = 1.55;
  p.ir_y_off     = 0.0;
  p.ir_skew_rad  = 0.0;
  p.line_half_w  = 1.15;
  p.init_lat     = 0.0;
  p.init_yaw_rad = 0.0;
  return p;
}

static CarParams_t random_params(void)
{
  CarParams_t p;
  p.batt_scale   = rng_range(0.74, 1.12);
  p.motor_asym   = rng_range(-0.08, 0.08);
  p.deadzone     = rng_range(160.0, 205.0);
  p.kv           = rng_range(0.135, 0.150);
  p.eff_track    = rng_range(33.0, 38.5);
  p.tau_ms       = rng_range(24.0, 46.0);
  p.ir_arm       = rng_range(10.2, 12.6);
  p.ir_pitch     = rng_range(1.45, 1.68);
  p.ir_y_off     = rng_range(-0.42, 0.42);
  p.ir_skew_rad  = rng_range(-2.5, 2.5) * M_PI / 180.0;
  for (int i = 0; i < 5; ++i)
  {
    p.ir_jx[i] = rng_range(-0.15, 0.15);
    p.ir_jy[i] = rng_range(-0.10, 0.10);
  }
  p.line_half_w  = rng_range(1.02, 1.28);
  p.init_lat     = rng_range(-0.55, 0.55);
  p.init_yaw_rad = rng_range(-4.5, 4.5) * M_PI / 180.0;
  return p;
}

static double wheel_vel_target(int16_t pwm, double gain, const CarParams_t *p)
{
  double u = (double)pwm * p->batt_scale * gain;
  double au = fabs(u);
  if (au <= p->deadzone) return 0.0;
  double lin = (au - p->deadzone) * p->kv;
  /* 高占空比轻度饱和，对齐 400->30cm/s, 700->58cm/s, -750->-60cm/s */
  double sat = lin / (1.0 + 0.0045 * lin);
  return (u > 0.0) ? sat : -sat;
}

static uint8_t sample_sensors(const TrackMap_t *m, const CarParams_t *p,
                              double x, double y, double theta)
{
  /* 车体坐标系：前向 = (cos th, sin th), 左向 = (-sin th, cos th) */
  const double ct = cos(theta);
  const double st = sin(theta);
  const double lx = -st;
  const double ly =  ct;
  const double cs = cos(p->ir_skew_rad);
  const double ss = sin(p->ir_skew_rad);
  uint8_t bits = 0u;

  /* i=0..4 对应 L1(+2), L2(+1), M(0), R2(-1), R1(-2) */
  for (int i = 0; i < 5; ++i)
  {
    double lateral = (double)(2 - i) * p->ir_pitch + p->ir_y_off;
    double bx = p->ir_arm - lateral * ss + p->ir_jx[i];
    double by = lateral * cs + p->ir_jy[i];
    double wx = x + bx * ct + by * lx;
    double wy = y + bx * st + by * ly;
    if (point_on_black(m, wx, wy, p->line_half_w))
    {
      bits |= (uint8_t)(IR_BIT_L1 >> i);
    }
  }
  return bits;
}

/* ------------------------ 5. 单局闭环运行与评估 ------------------------ */
typedef struct
{
  int      passed;
  int      cp_reached;
  int      dash_half_turn;
  uint32_t end_ms;
  char     reason[64];
} TrialResult_t;

static TrialResult_t run_trial(const TrackMap_t *m, const CarParams_t *p,
                               int verbose, uint32_t v_from, uint32_t v_to)
{
  TrialResult_t res;
  memset(&res, 0, sizeof(res));

  /* 初始车体位姿（沿发车航向垂直施加横向偏差） */
  double theta = wrap_pi(m->start_theta + p->init_yaw_rad);
  double nx = -sin(m->start_theta);
  double ny =  cos(m->start_theta);
  double x  = m->start_x + p->init_lat * nx;
  double y  = m->start_y + p->init_lat * ny;
  double vl = 0.0, vr = 0.0;
  int    next_cp = 0;
  double dash_yaw = 0.0, yaw_min = 0.0, yaw_max = 0.0;

  TrackCtrl_Init(0u);
  s_sim_left  = 0;
  s_sim_right = 0;

  for (uint32_t ms = 10u; ms <= 90000u; ms += 10u)
  {
    s_sim_ir = sample_sensors(m, p, x, y, theta);
    TrackCtrl_Step(ms);
    const TrackContext_t *ctx = TrackCtrl_GetContext();

    if (verbose && ms >= v_from && ms <= v_to &&
        (v_to < 90000u || ms % 100u == 0u || ctx->turn.lock_dir != 0u || ctx->is_stopped))
    {
      printf("t=%5lu ir=%02X us=%02X err=%4d L=%4d R=%4d lk=%u cr=%u ls=%u st=%u | x=%6.1f y=%6.1f th=%6.1f cp=%d\n",
             (unsigned long)ms, (unsigned)ctx->raw_ir, (unsigned)ctx->used_ir,
             (int)ctx->error, (int)ctx->left_pwm, (int)ctx->right_pwm,
             (unsigned)ctx->turn.lock_dir, (unsigned)ctx->is_cross,
             (unsigned)ctx->is_lost, (unsigned)ctx->is_stopped,
             x, y, theta * 180.0 / M_PI, next_cp);
    }

    /* 1ms 子步长积分刚体运动 */
    /* tl、tr 是当前指令对应的稳态目标。vl、vr 每毫秒只走完剩余差值的一部分，
     * 所以换向命令生效后，模拟车轮仍可能短暂沿原方向运动。
     * 两轮同速时角速度为零，反向等速时平均速度为零。角速度以弧度/秒计，
     * 乘 0.001 才是这个 1 ms 子步转过的角度。十次子步后控制器才重新采样。 */
    double tl = wheel_vel_target(s_sim_left,  1.0 - p->motor_asym, p);
    double tr = wheel_vel_target(s_sim_right, 1.0 + p->motor_asym, p);
    double alpha = 1.0 / (p->tau_ms + 1.0);
    for (int sub = 0; sub < 10; ++sub)
    {
      vl += alpha * (tl - vl);
      vr += alpha * (tr - vr);

      /* 对转急弯时四驱横向摩擦略降线速度，单轮停止(700/0)保留惯性前行 */
      double v = 0.5 * (vl + vr);
      if (vl * vr < -25.0)
      {
        v *= 0.80;
      }
      double omega = (vr - vl) / p->eff_track;
      x += v * cos(theta) * 0.001;
      y += v * sin(theta) * 0.001;
      theta = wrap_pi(theta + omega * 0.001);
      /* 积分连续航向，避免跨 ±180° 时误报。统计不参与控制或完赛判定。 */
      if (next_cp >= m->dash_begin && next_cp < m->dash_end)
      {
        dash_yaw += omega * 0.001;
        if (dash_yaw < yaw_min) yaw_min = dash_yaw;
        if (dash_yaw > yaw_max) yaw_max = dash_yaw;
        if (yaw_max - yaw_min >= M_PI) res.dash_half_turn = 1;
      }
    }

    /* 检查是否冲出赛道边界 */
    if (x < m->min_x - 10.0 || x > m->max_x + 10.0 ||
        y < m->min_y - 10.0 || y > m->max_y + 10.0)
    {
      res.passed     = 0;
      res.cp_reached = next_cp;
      res.end_ms     = ms;
      snprintf(res.reason, sizeof(res.reason), "OFF_MAP@%s",
               (next_cp < m->n_cps) ? m->cps[next_cp].name : "END");
      return res;
    }

    /* 按序推进路径检查点（须同时满足位置与航向大致一致，防逆行误判） */
    if (next_cp < m->n_cps)
    {
      const Checkpoint_t *cp = &m->cps[next_cp];
      double dx = x - cp->x;
      double dy = y - cp->y;
      if (dx * dx + dy * dy <= cp->r * cp->r)
      {
        int heading_ok = 1;
        if (cp->heading_deg < 900.0)
        {
          double diff = fabs(wrap_pi(theta - cp->heading_deg * M_PI / 180.0));
          heading_ok = (diff <= 65.0 * M_PI / 180.0);
        }
        if (heading_ok)
        {
          ++next_cp;
          if (!m->is_map_b && next_cp == m->n_cps)
          {
            res.passed     = 1;
            res.cp_reached = next_cp;
            res.end_ms     = ms;
            snprintf(res.reason, sizeof(res.reason), "LAP_OK");
            return res;
          }
        }
      }
    }

    /* 停机判定 */
    if (ctx->is_stopped)
    {
      if (m->is_map_b && next_cp == m->n_cps)
      {
        /* 图 B 须过完末端短尾并基本朝出口方向安全停在空白区（不能掉头朝向虚线！） */
        double want = m->cps[m->n_cps - 1].heading_deg * M_PI / 180.0;
        double diff = fabs(wrap_pi(theta - want));
        if (diff <= 55.0 * M_PI / 180.0)
        {
          res.passed     = 1;
          res.cp_reached = next_cp;
          res.end_ms     = ms;
          snprintf(res.reason, sizeof(res.reason), "END_STOP_OK");
          return res;
        }
        else
        {
          res.passed     = 0;
          res.cp_reached = next_cp;
          res.end_ms     = ms;
          snprintf(res.reason, sizeof(res.reason), "BAD_END_HEADING(%.0fdeg)",
                   diff * 180.0 / M_PI);
          return res;
        }
      }
      res.passed     = 0;
      res.cp_reached = next_cp;
      res.end_ms     = ms;
      snprintf(res.reason, sizeof(res.reason), "STOP@%s",
               (next_cp < m->n_cps) ? m->cps[next_cp].name : "END");
      return res;
    }
  }

  res.passed     = 0;
  res.cp_reached = next_cp;
  res.end_ms     = 90000u;
  snprintf(res.reason, sizeof(res.reason), "TIMEOUT@%s",
           (next_cp < m->n_cps) ? m->cps[next_cp].name : "END");
  return res;
}

typedef struct
{
  char reason[64];
  int  count;
  int  sample_seed;
} FailBucket_t;

static void eval_map(const TrackMap_t *m, int trials, uint32_t base_seed, int *total_pass, int *total_runs)
{
  FailBucket_t buckets[32];
  int n_buckets = 0;
  int pass = 0;
  int half_turns = 0;
  double sum_sec = 0.0;

  /* 第 0 局为理想标称车，1..trials-1 为蒙特卡洛随机扰动车 */
  for (int t = 0; t < trials; ++t)
  {
    CarParams_t p;
    if (t == 0)
    {
      p = nominal_params();
    }
    else
    {
      s_rng = base_seed + (uint32_t)t * 2654435761u;
      p = random_params();
    }
    TrialResult_t r = run_trial(m, &p, 0, 0u, 90000u);
    half_turns += r.dash_half_turn;
    if (r.passed)
    {
      ++pass;
      sum_sec += (double)r.end_ms * 0.001;
    }
    else
    {
      int found = 0;
      for (int b = 0; b < n_buckets; ++b)
      {
        if (strcmp(buckets[b].reason, r.reason) == 0)
        {
          ++buckets[b].count;
          found = 1;
          break;
        }
      }
      if (!found && n_buckets < 32)
      {
        strcpy(buckets[n_buckets].reason, r.reason);
        buckets[n_buckets].count = 1;
        buckets[n_buckets].sample_seed = t;
        ++n_buckets;
      }
    }
  }

  printf("%-10s: %3d/%3d (%5.1f%%)", m->name, pass, trials, 100.0 * (double)pass / (double)trials);
  if (pass > 0)
  {
    printf(" | avg_time=%.1fs", sum_sec / (double)pass);
  }
  if (m->dash_end > m->dash_begin) printf(" | dash_yaw>=180deg: %d", half_turns);
  printf("\n");
  for (int b = 0; b < n_buckets; ++b)
  {
    printf("   FAIL x%-3d: %-28s (sample trial=%d)\n",
           buckets[b].count, buckets[b].reason, buckets[b].sample_seed);
  }

  *total_pass += pass;
  *total_runs += trials;
}

int main(int argc, char **argv)
{
  TrackMap_t mapA, mapB, mapAM, mapBM;
  int trials = 100;
  int total_pass = 0, total_runs = 0;

  build_map_a(&mapA);
  build_map_b(&mapB);
  mirror_map(&mapA, &mapAM, "MapA_Mir");
  mirror_map(&mapB, &mapBM, "MapB_Mir");

  /* 支持诊断单局详细轨迹：sim_2d trace <A|B|AM|BM|BS|BMS> <trial_idx> */
  if (argc >= 4 && strcmp(argv[1], "trace") == 0)
  {
    TrackMap_t mapBS_t, mapBMS_t;
    const TrackMap_t *m = &mapA;
    uint32_t seed = 1001u;
    int is_stress = 0;
    if (strcmp(argv[2], "B") == 0)       { m = &mapB;  seed = 2001u; }
    else if (strcmp(argv[2], "AM") == 0) { m = &mapAM; seed = 3001u; }
    else if (strcmp(argv[2], "BM") == 0) { m = &mapBM; seed = 4001u; }
    else if (strcmp(argv[2], "BS") == 0 || strcmp(argv[2], "BMS") == 0)
    {
      build_map_b(&mapBS_t);
      mapBS_t.name = "MapB_Stress";
      mapBS_t.n_prims -= 6;
      map_add_seg(&mapBS_t, 215.0, 102.0, 215.0, 93.0);
      map_add_seg(&mapBS_t, 215.0,  85.5, 215.0, 79.5);
      map_add_seg(&mapBS_t, 215.0,  71.5, 215.0, 65.5);
      map_add_seg(&mapBS_t, 215.0,  57.0, 215.0, 51.0);
      map_add_seg(&mapBS_t, 215.0,  42.0, 215.0, 22.0);
      map_add_seg(&mapBS_t, 215.0,  22.0, 205.5, 22.0);
      mirror_map(&mapBS_t, &mapBMS_t, "MapBM_Str");
      is_stress = 1;
      if (strcmp(argv[2], "BS") == 0) { m = &mapBS_t;  seed = 7001u; }
      else                            { m = &mapBMS_t; seed = 8001u; }
    }
    int t = atoi(argv[3]);
    CarParams_t p;
    if (t == 0 && !is_stress) p = nominal_params();
    else
    {
      s_rng = seed + (uint32_t)t * 2654435761u;
      p = random_params();
      if (is_stress)
      {
        p.batt_scale = rng_range(0.68, 0.90);
        p.motor_asym = rng_range(-0.11, 0.11);
        p.ir_y_off   = rng_range(-0.55, 0.55);
      }
    }
    uint32_t v_from = (argc >= 5) ? (uint32_t)atoi(argv[4]) : 0u;
    uint32_t v_to   = (argc >= 6) ? (uint32_t)atoi(argv[5]) : 90000u;
    printf("Params: batt=%.2f asym=%.3f dead=%.0f track=%.1f arm=%.2f pitch=%.2f yoff=%.2f hw=%.2f\n",
           p.batt_scale, p.motor_asym, p.deadzone, p.eff_track,
           p.ir_arm, p.ir_pitch, p.ir_y_off, p.line_half_w);
    TrialResult_t r = run_trial(m, &p, 1, v_from, v_to);
    printf("RESULT: passed=%d cp=%d/%d end=%lums reason=%s\n",
           r.passed, r.cp_reached, m->n_cps, (unsigned long)r.end_ms, r.reason);
    return r.passed ? 0 : 1;
  }

  /* 额外严苛测试：低电(0.68~0.90x) + 大偏置(±0.55cm) + 宽虚线隙(7.5~9.0cm) 专项拷打图B与镜像B */
  if (argc >= 2 && strcmp(argv[1], "stress") == 0)
  {
    TrackMap_t mapBS, mapBMS;
    int s_trials = (argc >= 3) ? atoi(argv[2]) : 200;
    int spass = 0, sruns = 0;

    build_map_b(&mapBS);
    mapBS.name = "MapB_Stress";
    /* 替换为更严苛的宽隙短段虚线（模拟真实场地反光/低电/偏入虚线） */
    mapBS.n_prims -= 6;
    map_add_seg(&mapBS, 215.0, 102.0, 215.0, 93.0);  /* 9.0cm 角后短桩 */
    map_add_seg(&mapBS, 215.0,  85.5, 215.0, 79.5);  /* 隙1=7.5cm, 段2=6.0cm */
    map_add_seg(&mapBS, 215.0,  71.5, 215.0, 65.5);  /* 隙2=8.0cm, 段3=6.0cm */
    map_add_seg(&mapBS, 215.0,  57.0, 215.0, 51.0);  /* 隙3=8.5cm, 段4=6.0cm */
    map_add_seg(&mapBS, 215.0,  42.0, 215.0, 22.0);  /* 隙4=9.0cm, 末端竖段=20cm */
    map_add_seg(&mapBS, 215.0,  22.0, 205.5, 22.0);  /* 9.5cm 短尾 */
    mirror_map(&mapBS, &mapBMS, "MapBM_Str");

    printf("=== Harsh Low-Battery / Wide-Dash Stress Test (%d trials/map) ===\n", s_trials);
    for (int side = 0; side < 2; ++side)
    {
      const TrackMap_t *sm = side ? &mapBMS : &mapBS;
      uint32_t bseed = side ? 8001u : 7001u;
      FailBucket_t buckets[32];
      int nb = 0, pass = 0, half_turns = 0;
      for (int t = 0; t < s_trials; ++t)
      {
        s_rng = bseed + (uint32_t)t * 2654435761u;
        CarParams_t p = random_params();
        p.batt_scale = rng_range(0.68, 0.90);
        p.motor_asym = rng_range(-0.11, 0.11);
        p.ir_y_off   = rng_range(-0.55, 0.55);
        TrialResult_t r = run_trial(sm, &p, 0, 0u, 90000u);
        half_turns += r.dash_half_turn;
        if (r.passed) { ++pass; }
        else
        {
          int f = 0;
          for (int b = 0; b < nb; ++b)
          {
            if (strcmp(buckets[b].reason, r.reason) == 0) { ++buckets[b].count; f = 1; break; }
          }
          if (!f && nb < 32)
          {
            strcpy(buckets[nb].reason, r.reason);
            buckets[nb].count = 1;
            buckets[nb].sample_seed = t;
            ++nb;
          }
        }
      }
      printf("%-12s: %3d/%3d (%5.1f%%) | dash_yaw>=180deg: %d\n",
             sm->name, pass, s_trials, 100.0 * (double)pass / (double)s_trials, half_turns);
      for (int b = 0; b < nb; ++b)
      {
        printf("   FAIL x%-3d: %-28s (sample=%d)\n", buckets[b].count, buckets[b].reason, buckets[b].sample_seed);
      }
      spass += pass; sruns += s_trials;
    }
    printf("STRESS ALL  : %3d/%3d (%5.1f%%)\n", spass, sruns, 100.0 * (double)spass / (double)sruns);
    return 0;
  }

  if (argc >= 2)
  {
    int n = atoi(argv[1]);
    if (n > 0 && n <= 2000) trials = n;
  }

  printf("=== 2D Closed-Loop Monte Carlo Simulation (%d trials/map) ===\n", trials);
  eval_map(&mapA,  trials, 1001u, &total_pass, &total_runs);
  eval_map(&mapB,  trials, 2001u, &total_pass, &total_runs);
  eval_map(&mapAM, trials, 3001u, &total_pass, &total_runs);
  eval_map(&mapBM, trials, 4001u, &total_pass, &total_runs);
  printf("OVERALL   : %3d/%3d (%5.1f%%)\n",
         total_pass, total_runs, 100.0 * (double)total_pass / (double)total_runs);
  return 0;
}
