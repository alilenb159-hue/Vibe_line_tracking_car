#ifndef __TRACK_CONFIG_H
#define __TRACK_CONFIG_H

/*
 * =============================================================================
 * 循迹小车核心参数配置表（所有控制常量集中管理，便于阅读和统一微调）
 * =============================================================================
 * 单位约定：
 *   - *_MS     : 毫秒（ms）
 *   - *_FRAMES : 控制帧数（1 帧 = TRACK_LOOP_MS = 10 ms）
 *   - *_PWM    : 电机 PWM 占空比指令，范围 -999 ~ +999（正=前进，负=反转）
 */

/*
 * 参数阅读示例
 *   3 帧确认在第 3 次采样时成立。采样时刻若为 0、10、20 ms，首末相隔 20 ms。
 *   30 ms 超时则从起始时间戳计时，最早在第 30 ms 的检查中成立。
 *   TRACK_PWM_MIN/MAX 只约束经过 clamp_pwm 的计算结果。固定档位可以给出
 *   275、50、0 和负值，最后 BSP 再按 MOTOR_PWM_MAX 限制指令绝对值。
 *   带 MS 的参数以时间近似运动过程，电量和负载变化会改变同一时长走过的距离。
 */
/* -------------------- 1. 控制周期与整车脱机启动 -------------------- */
#define TRACK_LOOP_MS               10u   /* 主控制周期：每 10 ms 采样决策一次 */
#define CAR_STANDBY_ALIGN_MS      2000u   /* 待机态仅 M(0x04) 对准黑线连续保持 2 秒自动发车 */
#define CAR_STANDBY_LEAVE_MS       200u   /* 停车回待机后须先离开纯 0x04 满 0.2 秒防原地误重启 */

/* -------------------- 2. 电机 PWM 固定档位 -------------------- */
#define TRACK_PWM_BASE             400    /* 直行基础速度（40% 占空比） */
#define TRACK_PWM_MIN              300    /* 普通限幅下限（高于四驱起步死区） */
#define TRACK_PWM_MAX              750    /* 单轮安全上限（防高速冲出赛道） */
#define TRACK_PWM_LAUNCH           600    /* 发车首段纯中线起步加速档 */
#define TRACK_LAUNCH_MS            300u   /* 起步加速最长持续时间 */

#define TRACK_PWM_GENTLE_STEP       75    /* 轻偏/前探/过路口差速半宽（400±75 = 475/325） */
#define TRACK_PWM_SLIGHT_FAST      525    /* 轻微偏线(06/0C, err=±50) 外轮档 */
#define TRACK_PWM_SLIGHT_SLOW      275    /* 轻微偏线(06/0C, err=±50) 内轮档 */
#define TRACK_PWM_INNER_FAST       700    /* 内路偏线(02/08, err=±100) 外轮档 */
#define TRACK_PWM_INNER_SLOW       250    /* 内路偏线(02/08, err=±100) 内轮档 */
#define TRACK_PWM_OUTER_FAST       700    /* 外双黑/初见外沿(err=±150/175) 外轮档 */
#define TRACK_PWM_OUTER_SLOW         0    /* 外双黑/初见外沿 内轮停止，靠单侧差速收弯 */

#define TRACK_PWM_CROSS            420    /* 垂直十字路口直行档 */
#define TRACK_PWM_EDGE_OUTER       700    /* 连续单外路(01/10 满 4 帧) 外轮档 */
#define TRACK_PWM_EDGE_INNER      (-350)  /* 连续单外路 内轮反转档（跨过四驱静摩擦死区） */
#define TRACK_PWM_EDGE_BOOST_ADD    50    /* 长时间压外沿(如 270° 大圆环) 外轮加力增量 */

#define TRACK_PWM_PROBE_OUTER      700    /* 虚线白隙温和弧探 外轮档 */
#define TRACK_PWM_PROBE_INNER       50    /* 虚线白隙温和弧探 内轮正转低速，防原地甩头 */

#define TRACK_PWM_LOCK_OUTER       700    /* 急弯/直角锁向全白快转 外轮档 */
#define TRACK_PWM_LOCK_INNER      (-650)  /* 急弯/直角锁向全白快转 内轮反转档（小前冲、抗压降） */
#define TRACK_PWM_LOCK_SOFT_INNER (-100)  /* 解锁后短时回锁前 30 ms 温和缓冲内轮档 */
#define TRACK_PWM_LOCK_ALIGN_OUTER 600    /* 锁向见线回正阶段 外轮档 */
#define TRACK_PWM_LOCK_ALIGN_INNER (-650) /* 锁向见线回正阶段 内轮微后撤反转档（防滑出短尾） */

#define TRACK_PWM_ACUTE_OUTER      500    /* 锐角首次全白原地略后撤快转 外轮档 */
#define TRACK_PWM_ACUTE_INNER     (-750)  /* 锐角首次全白原地略后撤快转 内轮满反转档 */
#define TRACK_PWM_ACUTE_BOOST       75    /* 锐角首次全白超过 1 秒后的外轮加力增量 */

/* -------------------- 3. 传感器偏差、确认帧与锁向门限 -------------------- */
#define TRACK_IR_COUNT               5u   /* 五路红外探头数量 */
#define TRACK_ERR_SHARP            190    /* 触发急转/记录候选方向的满偏阈值 */
#define TRACK_ERR_EDGE_LIMIT       175    /* 单外路未满确认帧时的偏差限幅 */
#define TRACK_ERR_DASH_MAX          50    /* 丢线前视为居中虚线的最大偏差绝对值 */

#define TRACK_EDGE_CONFIRM_FRAMES    4u   /* 单外路(L1/R1) 连续确认帧数（40 ms） */
#define TRACK_CENTER_FRAMES          3u   /* 急弯锁向后连续居中解锁帧数（30 ms） */
#define TRACK_FORWARD_HOLD_FRAMES    3u   /* 锁向回线刚见 M 时的前进差速保持帧数 */
#define TRACK_PARTIAL_CROSS_FRAMES   2u   /* 未锁向时不完整横穿（L1+M+R1）确认帧数 */
#define TRACK_LOCK_CROSS_FRAMES      4u   /* 锁向期间五路全黑清锁确认帧数（40 ms） */

#define TRACK_LOCK_MIN_MS           80u   /* 急弯锁向后允许居中/过冲解锁的最短保持时间 */
#define TRACK_UNLOCK_MEMORY_MS      60u   /* 居中解锁后保留原弯向的短时记忆窗 */
#define TRACK_UNLOCK_CLEAR_M_MS     20u   /* 距解锁满 20 ms 且当前为纯中线时清除回锁记忆 */
#define TRACK_UNLOCK_REENTRY_MS     30u   /* 解锁回锁全白前 30 ms 温和缓冲时长 */
#define TRACK_LAST_TURN_MS         380u   /* 出直角后记忆原弯向以接回首段虚线的时长（兼容低电短桩） */
#define TRACK_LAST_TURN_EDGE_MS    300u   /* 出直角后 300ms 内抑制 1~2 帧单外路毛刺误锁 */
#define TRACK_SHARP_CAND_MS        300u   /* 急弯候选方向有效期 */
#define TRACK_OUTER_PAIR_FRAMES      6u   /* 连续外双黑(18/03) 判定直角尾沿的最少帧数 */
#define TRACK_BAND_CONFIRM_FRAMES    3u   /* 侧三黑/侧四黑(1C/1E/07/0F) 连续确认帧数 */
#define TRACK_BAND_MILD_CLEAR        4u   /* 连续 4 帧同侧轻偏(06/0C) 清除直道末端侧带/非顶点弯向 */
#define TRACK_OUTER_TAIL_MS         80u   /* 外双黑/侧带经短尾沿入全白的有效衔接窗 */
#define TRACK_DELAYED_LOCK_MS      420u   /* 经内路/短中线入全白先跨过虚线隙，满 420 ms 再升锁 */
#define TRACK_DASH_LOCK_MS         650u   /* 虚线巡航态下跨白隙的延时升锁门限（覆盖低电宽隙） */
#define TRACK_DASH_GAP_MIN_MS       40u   /* 判定刚跨过虚线白隙的最短全白时长 */
#define TRACK_DASH_GAP_MAX_MS      780u   /* 普通跨隙确认上限，出弯主动找线另见 FollowLine 的 exit_probe */
#define TRACK_DASH_MODE_MS         850u   /* 虚线态保持窗（覆盖低电单段虚线；遇 90° 侧带/路口立即退出） */

/* -------------------- 4. 路口屏蔽、斜横穿、锐角投票与尽头十字 -------------------- */
#define TRACK_AFTER_CROSS_MS       450u   /* 过路口后的出口屏蔽窗（防横条残余误锁弯） */
#define TRACK_EXIT_EDGE_FRAMES       3u   /* 屏蔽窗内连续同侧外沿提前恢复弯道差速的帧数 */
#define TRACK_BIAS_EDGE_MISS_MAX     8u   /* 入弯偏侧跟踪允许短暂漏见最外探头的帧数 */
#define TRACK_OBLIQUE_CURVE_FRAMES  10u   /* 判定斜横穿前所需的纯单侧弯道最少帧数 */
#define TRACK_OBLIQUE_CROSS_MS      40u   /* 单侧弯道经 M 斜穿到对侧外路的最长衔接窗 */

#define TRACK_ACUTE_VOTES            6u   /* 8 帧滑窗内确认锐角方向的最少有效票数 */
#define TRACK_SPLIT_V_FRAMES         4u   /* 分离双线锐角汇合前最少连续帧数 */
#define TRACK_SPLIT_V_GAP_MS        40u   /* 分离双线衔接顶点(1B/1F/1E/0F) 的最大时间间隔 */
#define TRACK_BEND_MEMORY_MS       220u   /* 锐角投票方向记忆时长 */
#define TRACK_ACUTE_APEX_MS        450u   /* 锐角汇合顶点穿越保护时长 */
#define TRACK_APEX_FULL_CAP         12u   /* 顶点保护下 1F/1B 最大续期帧数（保留灰砖 300ms 停机） */
#define TRACK_RECENT_SIDE_MS        40u   /* 刚偏一侧后短暂忽略对侧孤立单黑的窗口 */

#define TRACK_DEADEND_CROSS_MS     850u   /* 直道十字后短距断线视为尽头十字的时间窗（兼容低电） */
#define TRACK_DEADEND_WHITE_MS     250u   /* 尽头全白确认时长（长于常规虚线间隙） */
#define TRACK_DEADEND_REV_MS       310u   /* 尽头十字倒回中心时长 */
#define TRACK_DEADEND_REV_PWM     (-450)  /* 尽头十字倒回占空比 */
#define TRACK_DEADEND_SKIP1_MS     250u   /* 第一侧扫线跳过直行断头的屏蔽时长 */
#define TRACK_DEADEND_SWEEP1_MS    760u   /* 第一侧白区扫线超时（高电不扫到 180° 来路，见线可延 220ms 对正） */
#define TRACK_DEADEND_SWEEP1_EXT   220u   /* 第一侧已压到分支黑线时的额外对正宽限（低电兼容） */
#define TRACK_DEADEND_SKIP2_MS    1040u   /* 翻向另一侧跨回并越过直行断头的屏蔽时长（SWEEP1+280ms） */
#define TRACK_DEADEND_SWEEP2_MS   2100u   /* 第二侧扫线超时保护 */

/* -------------------- 5. 失线相位与安全超时保护 -------------------- */
#define TRACK_LOST_PIVOT_MS         80u   /* 偏侧丢线找线：单轮转向相位时长 */
#define TRACK_LOST_PROBE_MS         60u   /* 偏侧丢线找线：斜前探相位时长 */
#define TRACK_DASH_GLIDE_MIN_MS    220u   /* 长虚线白隙平滑滑行起始时刻（避开第 3 轮猛拐） */
#define TRACK_DASH_GLIDE_MAX_MS    420u   /* 长虚线白隙平滑滑行结束时刻 */

#define TRACK_BLANK_LOST_MS        500u   /* 居中进入长空白区（如赛道末端）的停机保护时长 */
#define TRACK_DASH_BLANK_MS        780u   /* 虚线巡航态下居中跨宽白隙的停机保护时长（兼容低电） */
#define TRACK_SHARP_LOST_MS       1500u   /* 普通偏侧/直角锁向丢线找线超时 */
#define TRACK_ACUTE_LOST_MS       2200u   /* 锐角首次全白找线专属超时 */
#define TRACK_ACUTE_RECOVERY_MS    200u   /* 锐角首次找线后预留的最小回中时间 */
#define TRACK_ACUTE_BOOST_MS      1000u   /* 锐角首次全白超 1 秒启用外轮加力 */

#define TRACK_CROSS_MAX_MS         300u   /* 连续处于已确认横穿状态的限时，从首个 is_cross 帧开始 */
#define TRACK_LOCK_MAX_MS         2500u   /* 单次急弯锁向超时停机（防原地死转） */
#define TRACK_SHARP_MAX_MS        3000u   /* 连续急转输出超时停机 */
#define TRACK_EDGE_BOOST_MS        500u   /* 持续压外沿满 0.5 秒启用收弯加力 */
#define TRACK_CURVE_EDGE_MAX_MS   4500u   /* 连续压同侧外沿超时停机（完整覆盖 270° 大圆环） */

#endif /* __TRACK_CONFIG_H */
