# 脱机主固件说明（`firmware/release` · V3.3）

本目录为五路红外四驱循迹小车的**脱机主版本**（无串口依赖，仅中间探头 `M` 对准黑线连续保持 2 秒自动发车，失线/全黑超时自动保护停机并回到待机态）。沿用纯五路红外、10 ms 控制周期与固定 PWM 差速档位，左右逻辑严格镜像对称。

Keil 工程入口：[MDK-ARM/line_tracking_car.uvprojx](MDK-ARM/line_tracking_car.uvprojx)（ARM Compiler 6 / Keil V6 零错误零警告）。

## 阅读与学习路线

第一次阅读建议先跟完**一帧普通循迹**，再追踪连续几帧如何触发急弯锁向与虚线跨隙。每次只关注下表中的关键变量：

| 想弄清的问题 | 代码入口 | 观察点 |
| :--- | :--- | :--- |
| 为什么对准黑线 2 秒才自动发车 | [`Car_Step`](APP/Src/app_car.c) | `mode`、`need_leave`、`held_ms` |
| 为什么 `PB5` 与 `PB9` 为高得到 `0x06` | [`IR_ReadBitmap`](BSP/Src/bsp_ir.c) | `pins`、镜像前后的 `raw` |
| 哪些黑点真正参与了偏差计算 | [`TrackCtrl_Step`](APP/Src/track_controller.c) | `raw_ir`、`ir`、`prev_used_ir` |
| 怎样从 5 位红外位图算出偏差 | [`TrackSensor_CalcError`](APP/Src/track_sensor.c) | `sum`、`cnt`、`err` |
| 为什么右偏时左轮更快 | [`TrackMotor_SteerCurve`](APP/Src/track_motor.c) → [`Motor_SetSpeed`](BSP/Src/bsp_motor.c) | `fast_pwm`、`slow_pwm`、`ccr` |
| 出直角后第一段白隙为何容易打转 | [`TrackState_FindLine`](APP/Src/track_state.c) → [`car_release_test.c`](TEST/Host/car_release_test.c) | 搜索 `3.3`，比较 250 ms 与 260 ms 两次调用的 `last_turn_dir`、`lock_dir` 和内轮指令 |

**手算练习**：假设已过起步阶段且未处于锁向或路口屏蔽窗内。按车头视角从左到右读五位，`0x06 = 00110` 表示 `M` 与 `R2` 压黑，偏差 `(0 + 1) × 100 ÷ 2 = +50`，左右 PWM 档位分别为 `525`、`275`。把输入镜像为 `0x0C` 手算后再到 `TEST/Host/car_release_test.c` 的 `test_symmetric_tracking_scenarios` 核对镜像关系。

阅读计时器与门限时，可对照 [参数配置表](APP/Inc/track_config.h) 与 [运行时状态结构](APP/Inc/track_types.h)。

## V3.3 核心改进：出弯首段白隙保持

- 以**首次全白时刻**判断是否处于出弯记忆窗内：窗内开始的第一个白隙在单外路短暂擦边后，不会因旧偏差在紧接的全白帧里突然重锁 `700/-650` 打转，而是继续沿用温和前探档（外轮 `700`、内轮 `50`），直到重新见线、触发有效锁向或超时保护停机。
- 持续外双黑仍保留延时锁向，保证连续直角正常通过；出弯首隙在主动找线期间重新见线，满足最短白隙且在路口屏蔽窗外时即可切入虚线巡航态。
- 参考思路：[Pololu 3pi Line Maze Solver 讨论](https://forum.pololu.com/t/3pi-line-maze-solver/825) 与 [Pololu 3pi User's Guide](https://www.pololu.com/docs/0j21/all)。

## 本地主机单测与 2D 闭环物理仿真

在 Windows 下安装 Visual Studio C++ 生成工具后，运行：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File TEST/Host/run_tests.ps1 -SimTrials 200
```

脚本会自动使用 MSVC `/W4 /WX /DHOST_TEST` 编译并运行：
1. `car_release_test.exe`：脱机待机/发车流 + 全量左右镜像对称单元测试；
2. `sim_2d.exe`：标准四图（Track A / Track B / A 镜像 / B 镜像）2D 刚体闭环蒙特卡洛仿真 + 低电宽隙压测（`stress`）；
3. `golden_replay.exe`：串口日志逐帧离线回放工具。

> 如需单局轨迹追踪，可在脚本输出的临时目录中运行：`.\sim_2d.exe trace B 61 50750 51500`。仿真结果仅用于状态机回归对照，不能替代实车场地验证。
