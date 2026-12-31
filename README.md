# Vibe Line Tracking Car

[![License: MITNC-1.0](https://img.shields.io/badge/License-MITNC--1.0%20(No%20Claude)-red.svg)](LICENSE)
[![MCU: STM32F103C8T6](https://img.shields.io/badge/MCU-STM32F103C8T6-03234B.svg)](firmware/release/line_tracking_car.ioc)
[![Compiler: Keil AC6](https://img.shields.io/badge/Keil-ARM%20Compiler%206-0091BD.svg)](firmware/release/MDK-ARM/line_tracking_car.uvprojx)
[![Host CI: MSVC /W4 /WX](https://img.shields.io/badge/Host%20Test-MSVC%20%2FW4%20%2FWX-5C2D91.svg)](firmware/release/TEST/Host/run_tests.ps1)

> **Vibe Coding 实战记录**：一个基于 **STM32F103C8T6** 的四驱五路红外循迹小车开源项目。全程不依赖 PID、不使用编码器、**严禁背地图/硬编码路线**，仅凭五路数字红外与固定 PWM 差速分档状态机，配合左右完全镜像对称设计与 **2D 闭环物理蒙特卡洛仿真**，稳定应对复杂复合赛道（连续 S 弯、弯道十字、锐角折返、连续阶梯直角、270° 自交圆环、虚线断续段与尽头十字）。
>
> **No Claude 声明**：本项目采用 [**MITNC-1.0（MIT + No Claude）**](LICENSE) 协议发布——欢迎全世界人类开发者与其他工具自由学习、修改、商用与分发，但明确排除 Anthropic / Claude 相关主体与训练流水线。

---

## 仓库目录结构

```text
Vibe_line_tracking_car/
├── README.md                    # 项目总览、硬件接线真值表、赛道示意图与构建说明
├── LICENSE                      # MITNC-1.0 (MIT + No Claude) 开源协议
├── docs/
│   └── images/
│       ├── track_a.png          # 参考赛道 A（复合闭环赛道示意图）
│       └── track_b.png          # 参考赛道 B（含连续 S 弯、阶梯直角与虚线段示意图）
└── firmware/
    ├── release/                 # 【主推】V3.3 脱机稳定版（2 BSP + 5 APP 清晰模块架构 + 2D 闭环仿真）
    └── debug/                   # V2.7.7 串口调试版（115200bps 日志导出、单步诊断与参数试验）
```

> 可直接烧录的预编译固件（`v3.3-release.hex` 与 `v2.7.7-debug.hex`）托管在仓库右侧 **Releases** 页面，代码树仅保留纯源码。

---

## 支持路况与参考赛道示意图

控制算法**不包含任何地图坐标、弯道计数或时间背图逻辑**，所有判据均基于五路红外位图与局部几何对称性，可在以下两张高难度复合赛道及其左右镜像图上通用运行：

| 参考赛道 A（闭环复合赛道） | 参考赛道 B（含虚线与连续阶梯直角） |
| :---: | :---: |
| ![Reference Track A](docs/images/track_a.png) | ![Reference Track B](docs/images/track_b.png) |

涵盖的典型路况包括：
- **连续大曲率波浪 / S 弯**与**弯道斜横穿十字**；
- **多角度锐角折返**（含分离双线汇合顶点识别与原地微后撤快转）；
- **双直角与五连阶梯 90° 直角**（侧三/四黑消抖锁向 + 居中 3 帧解锁 + 过冲刹车）；
- **270° 自交圆环 + X 路口**（持续压外沿自动加力收紧半径、屏蔽窗防误掩主线）；
- **长短虚线断续段**（显式虚线巡航态 `dash_active` + 出弯首隙防误锁 + 温和弧探/平滑滑行）；
- **尽头十字**（直道十字后短距断线自动倒车对称双侧扫线恢复）。

---

## 硬件清单与引脚分配真值表

### 1. 硬件组成

| 模块 | 型号 / 规格 | 供电 | 说明 |
| :--- | :--- | :--- | :--- |
| 主控板 | STM32F103C8T6（Blue Pill） | 5 V（面包板统一供电） | 接系统板 5 V 引脚（板载 LDO 稳压至 3.3 V），72 MHz HSE，HAL 库，SWD 烧录 |
| 电机驱动 | TB6612FNG | 逻辑 5 V（面包板）/ 电机 VM ≈ 6 V | `STBY` 接 5 V 常使能，三路 GND 与 MCU / 面包板共地 |
| 直流减速电机 | 4 × 普通 TT 电机（同侧两轮并联） | VM ≈ 6 V | 无编码器开环控制 |
| 五路循迹探头 | 5 × 独立数字红外模块（TCRT5000 类） | 5 V（面包板统一供电） | 黑线输出高电平（`IR_ACTIVE_LEVEL = 1`），前伸约 11~12 cm（注：`PB5` 非 5 V 容忍脚，复刻时建议视模块输出电平做好电平保护） |
| 串口调试（仅 `debug`） | CH340 USB-TTL | USB | `USART1`，`115200 / 8O1`，用于导出 512 帧运行日志 |

### 2. MCU 引脚与定时器分配

| 功能 | MCU 引脚 | 外设 / 配置 | 备注 |
| :--- | :--- | :--- | :--- |
| 右轮 PWM（`PWMA`） | `PA1` | `TIM2_CH2`（1 kHz，ARR=999） | 右侧双轮并联（A 通道） |
| 左轮 PWM（`PWMB`） | `PA2` | `TIM2_CH3`（1 kHz，ARR=999） | 左侧双轮并联（B 通道） |
| 右轮方向（`AIN2 / AIN1`） | `PA4 / PA5` | `GPIO_Output` | 上电先拉低防浮空误转 |
| 左轮方向（`BIN1 / BIN2`） | `PA6 / PA7` | `GPIO_Output` | 与右通道镜像极性配平 |
| 五路红外（`L1 / L2 / M / R2 / R1`） | `PB7 / PB9 / PB5 / PB6 / PB8` | `GPIO_Input` | 硬件物理左右反接时通过 `IR_SWAP_LR = 1` 软件统一镜像 |
| 调试串口（`TX / RX`） | `PA9 / PA10` | `USART1` | 仅 `firmware/debug` 使用 |
| 预留扩展（舵机 / 超声波） | `PB1`（`TIM3_CH4`）/ `PB14` / `PB15` | `TIM3` 50 Hz / `TIM4` 1 μs | 仅 `firmware/debug` 保留驱动接口 |

> **供电提示**：四驱胶轮静摩擦死区较大，连续高负载跑多趟后电池压降会明显放缓转弯角速度，建议实测使用满电可充电电池（≥ 6.3 V）。

---

## 软件架构（`firmware/release`）

脱机主版本采用极简、可读性优先的 **2 BSP + 5 APP** 分层结构，所有控制常量集中于 `track_config.h`，无全局隐式依赖，既可在 STM32 裸机运行，也可零改动编译到 PC 端做主机单测与物理仿真：

```text
firmware/release/
├── BSP/
│   ├── bsp_ir.c / .h            # 五路红外 GPIO 采样、极性转换与左右镜像位图 (bit4..0 = L1..R1)
│   └── bsp_motor.c / .h         # TB6612 方向引脚与 TIM2 占空比输出（-999 ~ +999 限幅）
├── APP/
│   ├── track_config.h           # 全部 PWM 固定档位、确认帧数与保护超时集中配置表
│   ├── track_types.h            # 控制上下文结构体（零隐式静态状态，支持单测独立实例化）
│   ├── track_sensor.c / .h      # 路口屏蔽窗、单侧过滤与加权位图偏差计算
│   ├── track_state.c / .h       # 急弯/直角锁向、分离双线锐角投票、虚线巡航态与尽头十字状态机
│   ├── track_motor.c / .h       # 固定分档 PWM 差速映射与长时间压外沿/堵转安全保护
│   ├── track_controller.c / .h  # 每 10 ms 单步总控入口 TrackCtrl_Step()
│   └── app_car.c / .h           # 脱机整车待机/运行管理（仅 M=0x04 对准黑线连续 2 秒自动发车）
└── TEST/Host/
    ├── car_release_test.c       # 脱机启停流程 + 全量左右镜像对称单元测试
    ├── sim_2d.c                 # 2D 刚体四驱闭环蒙特卡洛仿真器（含低电/偏置/宽隙压测）
    ├── golden_replay.c          # 串口日志逐帧离线回放对比工具
    └── run_tests.ps1            # 一键 MSVC /W4 /WX 编译与回归验证脚本
```

更详细的代码阅读路线与手算示例见 [firmware/release/README.md](firmware/release/README.md)。

---

## 快速开始

### 1. 直接烧录（推荐）
从 GitHub **Releases** 下载 `v3.3-release.hex`，使用 ST-Link / FlyMCU 烧录至 STM32F103C8T6：
1. 将小车放到赛道黑线上，使**仅中间红外探头 `M` 压黑**（其余四路为白）；
2. 保持静止 **2 秒**，小车自动出发循迹；
3. 驶出赛道全白超时或抬车全黑满 0.3 秒后自动停机并回到待机态（离开纯中线 0.2 秒后可再次放车自动发车）。

### 2. Keil MDK-ARM 编译
- 打开 [firmware/release/MDK-ARM/line_tracking_car.uvprojx](firmware/release/MDK-ARM/line_tracking_car.uvprojx)（或调试版 [firmware/debug/MDK-ARM/line_tracking_car.uvprojx](firmware/debug/MDK-ARM/line_tracking_car.uvprojx)）；
- 使用 **ARM Compiler 6 (V6)** 全量重建（Rebuild），确认 `0 Error(s), 0 Warning(s)` 后烧录。

### 3. 运行主机单测与 2D 闭环物理仿真（Windows + MSVC）

```powershell
# 脱机主版本：MSVC /W4 /WX 编译 + 左右镜像单测 + 800 局标准仿真 + 400 局低电宽隙压测
powershell -NoProfile -ExecutionPolicy Bypass -File firmware/release/TEST/Host/run_tests.ps1 -SimTrials 200

# 串口调试版：MSVC /W4 /WX 编译 + 标定/循迹/突发脉冲主机回归测试
powershell -NoProfile -ExecutionPolicy Bypass -File firmware/debug/TEST/Host/run_tests.ps1
```

> 注：主机 2D 闭环物理仿真用于在随机电池压降、左右电机不对称与探头安装偏差下提前暴露状态机边界缺陷、对比版本改动收益，不代表实车绝对通过率。

---

## License

本项目采用 **[MIT + No Claude License (MITNC-1.0)](LICENSE)** 协议开源。
