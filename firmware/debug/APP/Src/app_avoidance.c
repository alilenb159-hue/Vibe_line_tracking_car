#include "app_avoidance.h"
#include "app_config.h"
#include "app_tracking.h"
#include "bsp_ir.h"

/*
 * 自主避障状态机（P5.11.50）：
 *   1) 循迹直行/缓弯期间由调用方周期性触发非阻塞超声测距，连续 AVOID_CONFIRM_HITS 次
 *      命中 [AVOID_MIN_CM, AVOID_TRIG_CM] 后启动避障（0 超时或单帧毛刺自动清零）；
 *   2) AUTO 模式下停车并依次扫测左(120°)与右(60°)，选更空旷一侧绕行并回中(90°)；
 *      LEFT/RIGHT 模式跳过扫测，直接沿指定侧绕行；
 *   3) 对称梯形绕行：转出 → 斜向外驶出 → 回正平行 → 沿侧面驶过 → 向内转回 →
 *      直行寻黑线（超时保护停车）→ 见黑线后向绕行侧回正对准中路，交还循迹控制。
 */

enum
{
  AVOID_IDLE = 0u,
  AVOID_SCAN_L,
  AVOID_SCAN_R,
  AVOID_STOP,
  AVOID_TURN_OUT,
  AVOID_FWD_OUT,
  AVOID_TURN_PAR,
  AVOID_FWD_PASS,
  AVOID_TURN_IN,
  AVOID_SEEK_LINE,
  AVOID_ALIGN
};

static uint8_t  s_mode = AVOID_MODE_OFF;
static uint8_t  s_phase = AVOID_IDLE;
static uint8_t  s_side = TRACK_DIR_NONE;
static uint8_t  s_hits = 0u;
static uint8_t  s_scan_trig = 0u;
static uint8_t  s_seek_dirty = 0u;
static uint8_t  s_seek_white = 0u;
static uint8_t  s_has_done = 0u;
static uint16_t s_dist_l = 0u;
static uint16_t s_dist_r = 0u;
static uint32_t s_phase_ms = 0u;
static uint32_t s_done_ms = 0u;

static uint8_t is_narrow_line(uint8_t ir)
{
  uint8_t low, cnt = 0u, m;

  ir &= IR_MASK;
  if (ir == 0u)
  {
    return 0u;
  }
  low = (uint8_t)(ir & (uint8_t)(0u - ir));
  if (((uint8_t)(ir + low) & ir) != 0u)
  {
    return 0u; /* 过滤 0D/1D/1B 等非连续灰砖杂波 */
  }
  for (m = ir; m != 0u; m >>= 1)
  {
    cnt += (uint8_t)(m & 1u);
  }
  return (cnt <= 3u) ? 1u : 0u; /* 仅接受 1~3 路连续窄黑线，过滤 0F/1E/1F 宽块/灰砖 */
}

static uint8_t opp_dir(uint8_t dir)
{
  return (dir == TRACK_DIR_LEFT) ? TRACK_DIR_RIGHT : TRACK_DIR_LEFT;
}

static void set_turn(uint8_t dir, int16_t outer, int16_t inner,
                     int16_t *l, int16_t *r)
{
  if (dir == TRACK_DIR_LEFT)
  {
    *l = inner;
    *r = outer;
  }
  else
  {
    *l = outer;
    *r = inner;
  }
}

void Avoid_SetMode(uint8_t mode)
{
  if (mode <= AVOID_MODE_RIGHT)
  {
    s_mode = mode;
  }
}

uint8_t Avoid_GetMode(void)
{
  return s_mode;
}

const char *Avoid_ModeName(uint8_t mode)
{
  switch (mode)
  {
    case AVOID_MODE_AUTO:  return "auto";
    case AVOID_MODE_LEFT:  return "left";
    case AVOID_MODE_RIGHT: return "right";
    default:               return "off";
  }
}

void Avoid_Reset(uint32_t now_ms)
{
  s_phase = AVOID_IDLE;
  s_side = TRACK_DIR_NONE;
  s_hits = 0u;
  s_scan_trig = 0u;
  s_seek_dirty = 0u;
  s_seek_white = 0u;
  s_has_done = 0u;
  s_dist_l = s_dist_r = 0u;
  s_phase_ms = now_ms;
  s_done_ms = now_ms;
}

uint8_t Avoid_IsEnabled(void)
{
  return s_mode != AVOID_MODE_OFF;
}

uint8_t Avoid_IsActive(void)
{
  return s_phase != AVOID_IDLE;
}

AvoidOut Avoid_CheckTrigger(uint32_t now_ms, uint8_t cm_ready, uint16_t cm,
                            uint8_t allow_trigger)
{
  AvoidOut out = {0};

  if (s_mode == AVOID_MODE_OFF || s_phase != AVOID_IDLE)
  {
    return out;
  }
  if (!allow_trigger ||
      (s_has_done && (uint32_t)(now_ms - s_done_ms) < AVOID_COOLDOWN_MS))
  {
    s_hits = 0u;
    return out;
  }
  if (!cm_ready)
  {
    return out;
  }

  if (cm >= AVOID_MIN_CM && cm <= AVOID_TRIG_CM)
  {
    ++s_hits;
    if (s_hits >= AVOID_CONFIRM_HITS)
    {
      s_hits = 0u;
      s_phase_ms = now_ms;
      s_scan_trig = 0u;
      s_seek_dirty = 0u;
      s_seek_white = 0u;
      s_dist_l = s_dist_r = 0u;
      out.active = 1u;
      out.evt = TRACK_EVT_OBS_START;
      out.evt_val = cm;

      if (s_mode == AVOID_MODE_LEFT)
      {
        s_side = TRACK_DIR_LEFT;
        s_phase = AVOID_STOP;
      }
      else if (s_mode == AVOID_MODE_RIGHT)
      {
        s_side = TRACK_DIR_RIGHT;
        s_phase = AVOID_STOP;
      }
      else
      {
        s_side = TRACK_DIR_NONE;
        s_phase = AVOID_SCAN_L;
        out.servo_set = 1u;
        out.servo_angle = AVOID_SERVO_LEFT;
      }
      out.side = s_side;
    }
  }
  else
  {
    s_hits = 0u;
  }
  return out;
}

AvoidOut Avoid_Step(uint32_t now_ms, uint8_t ir, uint8_t cm_ready, uint16_t cm)
{
  AvoidOut out = {0};
  uint32_t elapsed = (uint32_t)(now_ms - s_phase_ms);
  uint8_t opp;
  uint8_t near_inner;

  if (s_phase == AVOID_IDLE)
  {
    return out;
  }

  out.active = 1u;
  out.side = s_side;

  /* 绕行途中若压到灰砖/大面积杂波(0D/1D/1E/0F/1F)，标记为脏，回线前须先回白底(00 满 3 帧)再认窄黑线 */
  if (s_phase >= AVOID_FWD_OUT && s_phase <= AVOID_SEEK_LINE)
  {
    if (ir == 0u)
    {
      if (s_seek_white < 3u)
      {
        ++s_seek_white;
      }
      if (s_seek_white >= 3u)
      {
        s_seek_dirty = 0u;
      }
    }
    else if (!is_narrow_line(ir))
    {
      s_seek_dirty = 1u;
      s_seek_white = 0u;
    }
  }

  switch (s_phase)
  {
    case AVOID_SCAN_L:
      if (elapsed >= AVOID_SCAN_WAIT_MS)
      {
        if (!s_scan_trig)
        {
          s_scan_trig = 1u;
          out.trigger_ultra = 1u;
        }
        else if (cm_ready || elapsed >= AVOID_SCAN_WAIT_MS + AVOID_SCAN_EXTRA_MS)
        {
          s_dist_l = (cm_ready && cm != 0u) ? cm : AVOID_OPEN_CM;
          s_phase = AVOID_SCAN_R;
          s_phase_ms = now_ms;
          s_scan_trig = 0u;
          out.servo_set = 1u;
          out.servo_angle = AVOID_SERVO_RIGHT;
        }
      }
      break;

    case AVOID_SCAN_R:
      if (elapsed >= AVOID_SCAN_WAIT_MS)
      {
        if (!s_scan_trig)
        {
          s_scan_trig = 1u;
          out.trigger_ultra = 1u;
        }
        else if (cm_ready || elapsed >= AVOID_SCAN_WAIT_MS + AVOID_SCAN_EXTRA_MS)
        {
          s_dist_r = (cm_ready && cm != 0u) ? cm : AVOID_OPEN_CM;
          s_side = (s_dist_r > s_dist_l) ? TRACK_DIR_RIGHT : TRACK_DIR_LEFT;
          out.side = s_side;
          out.servo_set = 1u;
          out.servo_angle = AVOID_SERVO_CENTER;
          s_phase = AVOID_TURN_OUT;
          s_phase_ms = now_ms;
          set_turn(s_side, AVOID_TURN_OUTER, AVOID_TURN_INNER, &out.left, &out.right);
        }
      }
      break;

    case AVOID_STOP:
      if (elapsed >= AVOID_STOP_MS)
      {
        s_phase = AVOID_TURN_OUT;
        s_phase_ms = now_ms;
        set_turn(s_side, AVOID_TURN_OUTER, AVOID_TURN_INNER, &out.left, &out.right);
      }
      break;

    case AVOID_TURN_OUT:
      if (elapsed >= AVOID_TURN_OUT_MS)
      {
        s_phase = AVOID_FWD_OUT;
        s_phase_ms = now_ms;
        out.left = out.right = AVOID_FWD_SPEED;
      }
      else
      {
        set_turn(s_side, AVOID_TURN_OUTER, AVOID_TURN_INNER, &out.left, &out.right);
      }
      break;

    case AVOID_FWD_OUT:
      if (elapsed >= AVOID_FWD_OUT_MS)
      {
        opp = opp_dir(s_side);
        s_phase = AVOID_TURN_PAR;
        s_phase_ms = now_ms;
        set_turn(opp, AVOID_TURN_OUTER, AVOID_TURN_INNER, &out.left, &out.right);
      }
      else
      {
        out.left = out.right = AVOID_FWD_SPEED;
      }
      break;

    case AVOID_TURN_PAR:
      opp = opp_dir(s_side);
      if (elapsed >= AVOID_TURN_PAR_MS)
      {
        s_phase = AVOID_FWD_PASS;
        s_phase_ms = now_ms;
        out.left = out.right = AVOID_FWD_SPEED;
      }
      else
      {
        set_turn(opp, AVOID_TURN_OUTER, AVOID_TURN_INNER, &out.left, &out.right);
      }
      break;

    case AVOID_FWD_PASS:
      if (elapsed >= AVOID_FWD_PASS_MS)
      {
        opp = opp_dir(s_side);
        s_phase = AVOID_TURN_IN;
        s_phase_ms = now_ms;
        set_turn(opp, AVOID_TURN_OUTER, AVOID_TURN_INNER, &out.left, &out.right);
      }
      else
      {
        out.left = out.right = AVOID_FWD_SPEED;
      }
      break;

    case AVOID_TURN_IN:
      opp = opp_dir(s_side);
      if (elapsed >= AVOID_TURN_IN_MS)
      {
        s_phase = AVOID_SEEK_LINE;
        s_phase_ms = now_ms;
        out.left = out.right = AVOID_FWD_SPEED;
      }
      else
      {
        set_turn(opp, AVOID_TURN_OUTER, AVOID_TURN_INNER, &out.left, &out.right);
      }
      break;

    case AVOID_SEEK_LINE:
      if (!s_seek_dirty && is_narrow_line(ir))
      {
        s_phase = AVOID_ALIGN;
        s_phase_ms = now_ms;
        set_turn(s_side, AVOID_ALIGN_OUTER, AVOID_ALIGN_INNER, &out.left, &out.right);
      }
      else if (elapsed >= AVOID_SEEK_MAX_MS)
      {
        s_phase = AVOID_IDLE;
        out.active = 0u;
        out.stopped = 1u;
        out.evt = TRACK_EVT_OBS_STOP;
        out.evt_val = (uint16_t)elapsed;
      }
      else
      {
        out.left = out.right = AVOID_FWD_SPEED;
      }
      break;

    case AVOID_ALIGN:
      near_inner = (s_side == TRACK_DIR_LEFT) ? IR_BIT_L2 : IR_BIT_R2;
      if ((elapsed >= AVOID_ALIGN_MIN_MS && is_narrow_line(ir) &&
           (ir & (IR_BIT_M | near_inner)) != 0u) ||
          (elapsed >= AVOID_ALIGN_MAX_MS && is_narrow_line(ir)))
      {
        s_phase = AVOID_IDLE;
        s_done_ms = now_ms;
        s_has_done = 1u;
        out.active = 0u;
        out.done = 1u;
        out.evt = TRACK_EVT_OBS_DONE;
        out.evt_val = (uint16_t)elapsed;
      }
      else if (elapsed >= AVOID_ALIGN_MAX_MS)
      {
        s_phase = AVOID_IDLE;
        out.active = 0u;
        out.stopped = 1u;
        out.evt = TRACK_EVT_OBS_STOP;
        out.evt_val = (uint16_t)elapsed;
      }
      else
      {
        set_turn(s_side, AVOID_ALIGN_OUTER, AVOID_ALIGN_INNER, &out.left, &out.right);
      }
      break;

    default:
      s_phase = AVOID_IDLE;
      out.active = 0u;
      break;
  }

  return out;
}
