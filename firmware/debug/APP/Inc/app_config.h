#ifndef __APP_CONFIG_H
#define __APP_CONFIG_H

/* 读宏的方法（P5.9）
 * #define 给常量起名字，编译前替换。文件开头的 #ifndef / #define 和末尾的
 * #endif 防止同一头文件被重复展开。4u 表示无符号整数 4，u 不是时间单位。
 * TRACK 表示循迹，MS 是毫秒，FRAMES 是控制采样次数，ERR 是位置偏差。
 * 一帧指 Tracking_Step 执行一次。目标周期 10 ms，串口打印等会影响实际间隔。
 * 上电默认参数见 app_tracking.c 的 TRACK_DEFAULTS。串口修改的是内存里的
 * s_params，show 可查看，reset 恢复默认。改这里的宏要重新编译和烧写。
 *  
 * 速度值是给电机的 PWM 指令，正负号决定方向。400 对应 40% 占空比，
 * 没有编码器时无法由此读出实际转速。BASE 是直行时两边共用的起始值。 */
#define TRACK_SPEED_BASE   400   /* 串口 base400 */

/* 基础速度下限。普通弯道内轮可低于该值，最低为零。 */
#define TRACK_SPEED_MIN    300   /* 基础指令下限 */

/* 单轮最高速度（先保守，防冲出赛道） */
#define TRACK_SPEED_MAX    750

/* 沿用 kp 命令名。轻偏档两轮各加减 kp 的一半，kp150 对应 475/325。 */
#define TRACK_KP           150

/* 循迹控制周期（ms） */
#define TRACK_LOOP_MS      10
/* EDGE 指最外侧 L1 或 R1。单外路前几帧先限制偏差，达到确认帧数才用满偏差。 */
#define TRACK_EDGE_CONFIRM_FRAMES 4u  /* 第 4 帧起允许 ±200，仍不反转 */
#define TRACK_CURVE_LIMIT          175 /* 确认前的偏差上限，不是 PWM */
#define TRACK_FORWARD_HOLD_FRAMES 3u  /* 锁向回线时 M 仍黑，短暂保持前进差速 */
#define TRACK_PARTIAL_CROSS_FRAMES 2u /* 未锁向时，不完整横穿需连续确认两帧 */

/* SHARP 指急转。OUTER 是转弯外侧轮，INNER 是内侧轮，左右随转向改变。
 * 例如右转找线时，左轮用 outer，右轮用 inner。普通弧线走 steer_curve，
 * 不使用这一对反转参数。LOCK 表示记住转向，LOST 表示五路全白。 */
#define TRACK_SHARP_ERR      190    /* 满偏候选及急转输出阈值 */
#define TRACK_SHARP_OUTER    700    /* 串口 outer700 */
#define TRACK_LOCK_LOST_DELAY_MS 80u  /* 已锁向且连续全白，短暂断线保持原输出 */
/* P5.4 仅长时间锁向且同侧外探头仍压线时提高外轮，超时保护不变。 */
#define TRACK_EDGE_BOOST_MS     1000u
#define TRACK_EDGE_OUTER        560
#define TRACK_LOCK_LOST_INNER (-650) /* 串口 search-650，锁向全白快转且减半前冲(防低电漂出短尾) */
#define TRACK_SHARP_INNER   (-100)  /* 串口 inner-100，负号表示反向 */
#define TRACK_SHARP_LOST_MS  1500   /* 串口 lost1500，普通偏侧丢线找线时限 */

/* 锁向至少维持 80 ms，连续确认居中才释放。 */
#define TRACK_TURN_LOCK_MIN_MS  80     /* 锁向后至少保持这么久才允许解锁 */
#define TRACK_CENTER_FRAMES     3u     /* 18:00 起 3u：连续 3 帧（30ms）居中才解锁（扫过 M 不算） */
#ifndef TRACK_UNLOCK_MEMORY_MS
#define TRACK_UNLOCK_MEMORY_MS  60u    /* P5.6 居中解锁后首次全白沿原方向找线，0 恢复 P5.5 */
#endif
#define TRACK_TURN_MAX_MS       2500   /* 锁向超时事件 9，s 模式持续偏外沿事件 12 */
#define TRACK_CURVE_EDGE_MAX_MS 4500u  /* p 模式持续偏外沿超时事件 12（完整覆盖 270° 圆环与 700/-350 稳转） */

/* CAND = candidate，候选方向。偏差很大时记下，居中会清除。丢线时若上次偏差不足以选方向，可在此时间内参考候选。 */
#define TRACK_SHARP_CAND_MS     300

/* 偏侧丢线且未锁向时，交替执行 PIVOT（转向）和 PROBE（斜前探），先转后探。 */
#define TRACK_LOST_PROBE_MS     60

/* 每次转向阶段的时长，整次找线的上限另由 lost_ms 控制。 */
#define TRACK_LOST_PIVOT_MS     80     /* 18:35 由 100 缩到 80：找线转一小步就前探，别在原地甩头 */

/* 连续急转超时（2026-12-15 15:10 加）：连续处于急弯输出（如线一直在探头下原地打转/
 * 卡住）超过此时长 → 强制停车，避免电机一直原地磨；中途只要有一帧不处于急弯重新计时。 */
#define TRACK_SHARP_MAX_MS      3000
/* p 模式事件 17 专用。acute0 沿用 lost，非零时单独控制首次全白。
 * 给回线留出至少 200 ms。boost 是外轮 PWM 增量，见线后立即撤销。 */
#define TRACK_ACUTE_DEFAULT_MS   2200
#define TRACK_ACUTE_DEFAULT_BOOST  75
#define TRACK_ACUTE_MAX_MS       2200
#define TRACK_ACUTE_RECOVERY_MS   200u
#define TRACK_ACUTE_BOOST_MS    1000u
#define TRACK_ACUTE_BOOST_MAX    100

/* 路口出口屏蔽窗（2026-12-15 15:20 加；17:10 由 200 提到 450ms）：看到完整横穿后，接下来这段时间内出现的
 * 多路偏一侧黑（横条残余，如 L2+M+R2+R1）或单侧大偏差不判急弯、不上锁，按普通
 * 差速输出且偏差限幅 ±100，避免过完路口被误锁成拐弯。 */
#define TRACK_AFTER_CROSS_MS    450
/* 仅 p 分档模式。横线消失后，连续同侧外沿可提前恢复弯道差速。
 * 同侧三黑票数达标才记方向。回中只保留短暂记忆，不延长直行丢线时限。 */
#define TRACK_EXIT_EDGE_FRAMES   3u
#define TRACK_BIAS_EDGE_MISS_MAX 8u  /* 弯道入横线前允许短暂内路过渡帧数，与 8 帧短窗一致 */
#define TRACK_OBLIQUE_CURVE_FRAMES 10u /* 确认单侧弯道所需的最少纯单侧外路帧数（防阶梯短修正误判） */
#define TRACK_OBLIQUE_CROSS_MS   40u  /* 单侧弯道经 M 连续过渡到对侧外路的最长斜横穿窗（覆盖实测 20~30ms） */
#define TRACK_BAND_VOTES         6u  /* 最近八次至少六票，左右对称 */
#define TRACK_BEND_MEMORY_MS   220u  /* 从最后一次确认算，不因居中续期 */
#define TRACK_ACUTE_APEX_MS    400u  /* 分离锐角汇入四黑顶点后，穿越尖端的最大保护时长 */
#define TRACK_STRAIGHT_CONFIRM_FRAMES 20u /* p 模式连续居中 200 ms 后进入直道加速档 */
#define TRACK_STRAIGHT_SPEED         400  /* 直道稳速档（400/400 全圈约 55s<<90s，避免入锐角/直角前提速漏票冲出） */
#define TRACK_DEADEND_CROSS_MS       600u /* 直道十字后在此时间窗内断线视为尽头十字候选 */
#define TRACK_DEADEND_WHITE_MS       250u /* 尽头全白确认时长（大于虚线间隙、小于 400ms 停机） */
#define TRACK_DEADEND_REV_MS         280u /* 倒回十字中心时长 */
#define TRACK_DEADEND_REV_SPEED     (-450) /* 倒回十字中心占空比 */
#define TRACK_DEADEND_SKIP1_MS       300u /* 第一侧扫线前跳过直行断头的屏蔽时长 */
#define TRACK_DEADEND_SWEEP1_MS      950u /* 第一侧扫线最长时间（未见窄线则翻向另一侧） */
#define TRACK_DEADEND_SKIP2_MS       950u /* 翻向另一侧时跨过直行断头的屏蔽时长 */
#define TRACK_DEADEND_SWEEP2_MS     2000u /* 第二侧扫线最长时间，超时保护停车 */

/* ===== 路口与虚线段（P5，2026-12-15 加入；13:45 按直角弯实测收紧） ===== */

/* CROSS 表示横穿。confirm_cross 检查左右最外侧和 M 是否同时黑，
 * 全黑、部分横穿、锁向中横穿的确认次数不同。确认后默认同速 420，稳定偏侧入弯时沿用轻偏档。
 * MIN_ON 是 line_error 处理多路压黑的路数阈值，单独改它不会改变路口所需位。 */
#define TRACK_CROSS_MIN_ON   3u
#define TRACK_CROSS_SPEED    420
#define TRACK_CROSS_MAX_MS   300u  /* 连续确认横线异常，停车 */

/* P5.5 未锁向时，一条斜线也能覆盖相邻的三、四路探头。
 * 00111/11100、01111/11110 按加权偏差差速，设 0 时按较大偏差处理。 */
#ifndef TRACK_SIDE_BAND_DIFF
#define TRACK_SIDE_BAND_DIFF 1u
#endif

/* 锁定期确认路口：急弯锁向期间，完整横穿（L1/M/R1 同黑）需连续这么多帧
 * 才清锁改为直行（10ms/帧 → 4 帧约 40ms）；弯角顶点叠层黑块只闪 1~2 帧，
 * 不会打断急弯转向。 */
#define TRACK_CROSS_CONFIRM_FRAMES  4u   /* 17:10 由 3u 提到 4u：刚出弯遇横条残余时别过早清锁直行 */

/* DASH 指虚线。五路全白时，先检查单外路后丢线及已有锁向。
 * 未锁向时依次参考上次明显偏差、有效候选、解锁后的短时记忆。
 * 都没有方向证据时沿上次小偏差通过短缺口，最多等 DASH_LOST_MS。 */
#define TRACK_DASH_ERR_MAX   50
#define TRACK_DASH_LOST_MS   400
#define TRACK_BLANK_LOST_MS   500u /* p 模式居中全白保护时长（覆盖 ~250ms 虚线白隙，脱轨或驶出末端短尾后 0.5s 及时停机保日志） */

/* ===== 自主避障（P5.11.50：HC-SR04 非阻塞测距 + 舵机扫测 + 左右对称绕行） ===== */
#define AVOID_PING_MS        60u   /* 非阻塞超声触发间隔（>30ms 避免串回波） */
#define AVOID_MIN_CM         4u    /* 有效近距下限（过滤 0/极近噪声） */
#define AVOID_TRIG_CM        28u   /* 触发避障距离阈值（cm，实测留足 205mm 障碍转向余量） */
#define AVOID_CONFIRM_HITS   3u    /* 连续近距确认次数（3*60ms=180ms 消抖） */
#define AVOID_OPEN_CM        400u  /* 扫测无回波按最空旷距离处理 */
#define AVOID_SERVO_CENTER   90u   /* 舵机正前角度 */
#define AVOID_SERVO_LEFT     120u  /* 舵机左侧扫测角度 */
#define AVOID_SERVO_RIGHT    60u   /* 舵机右侧扫测角度 */
#define AVOID_SCAN_WAIT_MS   350u  /* 舵机到位等待时长 */
#define AVOID_SCAN_EXTRA_MS  60u   /* 扫测回波额外保护时长 */
#define AVOID_STOP_MS        120u  /* 强制侧绕行先刹停消惯性 */
#define AVOID_TURN_OUT_MS    420u  /* 向绕行侧转出 ~70°（实测 300ms 仅 ~45° 易擦箱角） */
#define AVOID_FWD_OUT_MS     850u  /* 斜向外驶出 ~25cm（覆盖 205mm 宽障碍） */
#define AVOID_TURN_PAR_MS    420u  /* 转回至平行赛道 */
#define AVOID_FWD_PASS_MS    900u  /* 沿障碍侧面驶过 ~29cm */
#define AVOID_TURN_IN_MS     350u  /* 向赛道内侧转回 ~60° */
#define AVOID_SEEK_MAX_MS    2200u /* 回线直行超时保护 */
#define AVOID_ALIGN_MIN_MS   140u  /* 见黑线后最少回正时长 */
#define AVOID_ALIGN_MAX_MS   900u  /* 回正最长时长 */
#define AVOID_COOLDOWN_MS    1500u /* 绕行完成后防二次误触发冷却时长 */
#define AVOID_FWD_SPEED      400   /* 避障直行占空比 */
#define AVOID_TURN_OUTER     700   /* 避障原地转外轮占空比 */
#define AVOID_TURN_INNER    (-600) /* 避障原地转内轮占空比 */
#define AVOID_ALIGN_OUTER    650   /* 回线对正外轮占空比（防地垫静摩擦堵转） */
#define AVOID_ALIGN_INNER   (-550) /* 回线对正内轮占空比 */

#endif /* __APP_CONFIG_H */
