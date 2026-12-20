# R6 Drone — Dual-MCU Wireless FPV & Closed-Loop Differential Drive Recon Vehicle

<p align="center">
  <b><a href="#english">English</a></b> &nbsp;|&nbsp; <b><a href="#中文说明">中文说明</a></b>
</p>

---

<a id="english"></a>

## English

> **Course**: EIE331 Embedded Systems Design — Macau University of Science and Technology (MUST)  
> **Authors**: Haoyu Du (`1230005544`), Jiayi Yu (`1230016142`)  
> **Form Factor**: 250 mm × Ø90 mm 3D-printed PETG cylindrical chassis, 0.7 kg, Ø100 mm off-road tires, rear anti-torque tail rod

### 1. Overview

**R6 Drone** is a physical embedded-systems replica of the reconnaissance drone from *Rainbow Six Siege*. To solve the tension between high-bandwidth wireless video streaming and deterministic high-frequency motor control on a compact, low-cost chassis, the system adopts a **dual-MCU heterogeneous architecture**:

- **ESP32-CAM (OV3660, FreeRTOS dual-core, 4 MB PSRAM)** creates a local Wi-Fi SoftAP (`R6CAM`), serves a zero-install mobile browser FPV + RC interface (`http://192.168.4.1`), isolates HTTP control (`:80`), MJPEG streaming (`:81`, measured **24 fps** @ 640×480), and snapshot (`:82`) onto separate ports/tasks, and bridges commands to the motion controller over UART1 at **20 Hz** with **CRC16-CCITT** framing.
- **TI TM4C123GH6PM (ARM Cortex-M4F @ 80 MHz, bare-metal)** runs a deterministic **1 ms SysTick cooperative scheduler** with a **100 Hz (`dt = 10 ms`)** dual-wheel independent PI closed-loop speed controller, dual hardware quadrature encoder interfaces (`QEI0`/`QEI1` with 212.5 ns hardware digital glitch filtering), a non-blocking DRV8874 driver state machine, and single-point safety arbitration (500 ms link-timeout disarm, active braking, E-STOP latch, `nFAULT`, stall, and reverse-runaway protection).

### 2. Hardware Architecture

| Subsystem | Key Components & Specifications |
| :--- | :--- |
| **Motion MCU** | TI EK-TM4C123GXL LaunchPad (`TM4C123GH6PM`, 80 MHz, Flash 43.7 KB / 17.1%, SRAM 5.9 KB / 18.6%) |
| **Vision & Wi-Fi Bridge** | ESP32-CAM + OV3660 camera (4 MB PSRAM), UART1 (`PB0`/`PB1`, 115200 8N1, 3.3 V logic) |
| **Motor Drivers** | 2 × TI DRV8874 single-channel H-bridge modules (20 kHz PWM, `PH`, `nSLEEP`, `nFAULT`, active brake & Hi-Z) |
| **Drive Motors & Encoders** | 2 × GA25-370 6 V 1:103 gear motors (58 RPM no-load) with Hall quadrature encoders (`QEI0`: `PD6`/`PD7`, `QEI1`: `PC5`/`PC6`) |
| **Power & Protection** | 3S LiPo (11.1 V, 3500 mAh, 45C) → KCD3 30 A switch + 10 A blade fuse → F450 PDB → parallel **6 V** motor rail & **5 V** logic/camera rail |
| **Mechanical** | 3D-printed PETG cylindrical shell, Ø100 mm rubber off-road wheels + 4 mm brass couplers, rear anti-torque tail rod |

### 3. Repository Structure

```text
R6-Drone/
├── TM4C闭环控制代码/        # Final TI CCS 12.8.1 TM4C123 closed-loop firmware (v1.3.3, 500 ms timeout)
├── ESP32摄像头代码/         # Final Arduino-ESP32 camera & Phone RC v3 closed-loop firmware
├── 运动测试台/              # Phase 3 Windows PowerShell WinForms closed-loop RPM / PI test bench
├── 电机转动测试台/          # Phase 2 encoder CPR calibration bench (v1.1.1) + mock-serial verifier
└── 视频图片/                # Hardware test & full assembled demonstration videos (V1–V6)
```

### 4. Verified Test Highlights

- **Phase 2 Encoder Calibration** (3 × 10-revolution trials per wheel):
  - Left wheel median: **4342.3 counts/rev** (spread **0.28%**, pass ≤ 5%)
  - Right wheel median: **4350.1 counts/rev** (spread **1.00%**, pass ≤ 5%)
- **Phase 3 Hardware Bench Closed-Loop Tracking** (114.9 s, 1052 samples, `dt = 10 ms` constant, `Fault = 0`):
  - Dual-wheel `+45/+45 RPM` steady state: **+42.53 / +42.61 RPM** (left-right difference **0.08 RPM**)
  - Active braking from ±45 RPM (3 trials): instantaneous zero in **106.7 ms** avg; filtered zero in **≤ 329 ms** (pass ≤ 500 ms)
- **Automated Regression & Safety Verification**:
  - **10/10 PASS** in Unicorn ARM ELF fault-injection regression (`nFAULT`, stall, reverse-runaway, E-STOP, timing jitter, timeout)
  - **28/28 PASS** (normal mode) + **33/33 PASS** (read-only mode) in `电机转动测试台/tools/verify_bench.ps1`
- **Assembled Floor Driving & FPV (`视频图片/V6_assembled_floor_drive_and_fpv.mp4`)**:
  - Smooth forward/reverse driving, braking, continuous 360° in-place differential spinning, and live **24 fps** VGA FPV on mobile browser.

### 5. Quick Reproduction Guide

1. **Flash TM4C123**: Import `TM4C闭环控制代码` into **TI Code Composer Studio 12.8.1** (TI ARM Compiler v20.2.7.LTS + TivaWare), Clean & Build, and flash via on-board ICDI USB.
2. **Flash ESP32-CAM**: Open `ESP32摄像头代码/cam_rc_v3_fixed_500ms_closed_loop.ino` in **Arduino IDE** (`AI Thinker ESP32-CAM`, PSRAM enabled) and upload. *Both MCUs must run matching closed-loop firmware (enforced via `0x20`/`0x40` handshake flags).*
3. **Run & Drive**: Power on via the main switch, connect a phone to Wi-Fi SoftAP `R6CAM`, open `http://192.168.4.1`, verify link status, and tap **ARM** to drive.
4. **Optional Host Test Benches (Windows PowerShell 5.1)**:
   - Phase 2 encoder calibration: `电机转动测试台/电机测试台.cmd`
   - Phase 3 closed-loop RPM / PI bench: `运动测试台/Start_Bench.cmd`

---

<a id="中文说明"></a>

## 中文说明

> **课程**：澳门科技大学（MUST）EIE331 嵌入式系统设计（Embedded Systems Design）  
> **成员**：杜浩宇（`1230005544`）、余佳益（`1230016142`）  
> **整机形态**：250 mm × Ø90 mm 3D 打印 PETG 圆筒底盘，整重 0.7 kg，Ø100 mm 越野胎，尾部防自转支撑尾杆

### 1. 项目简介

**R6 Drone** 是对《彩虹六号：围攻》（*Rainbow Six Siege*）战术侦察小车的实体嵌入式复刻。针对紧凑低成本圆筒底盘上“实时无线图传与高频电机闭环控制难以兼顾”以及“无线链路抖动易引发失控”两大工程痛点，系统采用 **TM4C123GH6PM + ESP32-CAM 双控异构架构**：

- **ESP32-CAM（OV3660，FreeRTOS 双核，4 MB PSRAM）**：开启本地 Wi-Fi 热点（`R6CAM`），提供免安装手机浏览器第一人称图传与遥控页面（`http://192.168.4.1`）；将 HTTP 控制（`:80`）、MJPEG 视频流（`:81`，VGA 640×480 实测 **24 fps**）与单帧抓拍（`:82`）隔离在三个独立端口/任务中，并以 **20 Hz** 频率通过带 **CRC16-CCITT** 校验的 UART1 串口协议与主控双向握手。
- **TI TM4C123GH6PM（ARM Cortex-M4F @ 80 MHz，裸机）**：运行确定性 **1 ms SysTick 协作式调度器** 与 **100 Hz（`dt = 10 ms`）** 双轮独立 PI 闭环调速，结合双路硬件正交编码器（`QEI0`/`QEI1`，开启 212.5 ns 硬件数字毛刺滤波）、非阻塞 DRV8874 驱动状态机以及单点安全裁决机制（500 ms 断联自动撤防、主动刹车、急停锁存、`nFAULT`、堵转与闭环方向防飞车保护）。

### 2. 硬件架构

| 子系统 | 核心器件与关键规格 |
| :--- | :--- |
| **实时运动主控** | TI EK-TM4C123GXL LaunchPad（`TM4C123GH6PM`，80 MHz；编译占用 Flash 43.7 KB / 17.1%、SRAM 5.9 KB / 18.6%） |
| **图传与无线网桥** | ESP32-CAM + OV3660 摄像头（4 MB PSRAM），UART1（`PB0`/`PB1`，115200 8N1，3.3 V 电平） |
| **电机驱动模块** | 2 × TI DRV8874 单路 H 桥驱动板（20 kHz PWM、`PH`、`nSLEEP`、`nFAULT`，支持主动刹车与 Hi-Z 关断） |
| **驱动电机与编码器** | 2 × GA25-370 6 V 1:103 减速电机（空载 58 RPM），带霍尔正交编码器（`QEI0`：`PD6`/`PD7`，`QEI1`：`PC5`/`PC6`） |
| **供电与硬件保护** | 3S LiPo（11.1 V，3500 mAh，45C）→ KCD3 30 A 总开关 + 10 A 插片保险丝 → F450 分电板 → 并联 **6 V** 动力轨与 **5 V** 逻辑/图传轨 |
| **机械结构** | 3D 打印 PETG 圆筒外壳、Ø100 mm 红圈橡胶越野胎 + 4 mm 铜制联轴器、背部防自转支撑尾杆 |

### 3. 仓库目录结构

```text
R6-Drone/
├── TM4C闭环控制代码/        # TM4C123 闭环控制最终版 CCS 12.8.1 工程（v1.3.3，500 ms 超时）
├── ESP32摄像头代码/         # ESP32-CAM 摄像头与 Phone RC v3 闭环最终版源码
├── 运动测试台/              # Phase 3 上位机双轮 RPM / PI 闭环测试台（PowerShell WinForms）
├── 电机转动测试台/          # Phase 2 电机圈数与编码器 CPR 标定台（v1.1.1）及离线验证脚本
└── 视频图片/                # 完整台架联调与封壳地面实跑测试视频（V1–V6）
```

### 4. 核心实测结果

- **Phase 2 编码器实机标定**（每轮 3 次 × 手转 10 圈）：
  - 左轮中位数：**4342.3 counts/rev**（极差离散度 **0.28%**，验收 ≤ 5%）
  - 右轮中位数：**4350.1 counts/rev**（极差离散度 **1.00%**，验收 ≤ 5%）
- **Phase 3 实机台架闭环跟踪**（114.9 s，1052 采样点，`dt = 10 ms` 恒定，全程 `Fault = 0`）：
  - 双轮 `+45/+45 RPM` 同步稳态：**+42.53 / +42.61 RPM**（左右均值差仅 **0.08 RPM**）
  - ±45 RPM 主动刹车计时（3 次实测）：瞬时转速平均 **106.7 ms** 归零，滤波转速 **≤ 329 ms** 完全归零（验收 ≤ 500 ms）
- **自动化回归与安全验证**：
  - Unicorn ARM ELF 异常注入回归 **10/10 组 PASS**（覆盖 `nFAULT`、堵转、防飞车、急停、时序超限、通信超时）
  - 上位机标定台 `verify_bench.ps1` 离线模拟串口回归 **普通模式 28/28 PASS + 只读模式 33/33 PASS**
- **封壳整机着地实跑与图传（`视频图片/V6_assembled_floor_drive_and_fpv.mp4`）**：
  - 地面直行进退、主动刹停、连续 360° 原地差速转向顺畅，手机端实时显示 **24 fps** 第一人称 VGA 画面。

### 5. 快速复现步骤

1. **烧录 TM4C123**：在 **TI Code Composer Studio 12.8.1**（TI ARM Compiler v20.2.7.LTS + TivaWare）导入 `TM4C闭环控制代码`，Clean & Build 后通过板载 ICDI USB 烧录。
2. **烧录 ESP32-CAM**：在 **Arduino IDE** 中选择 `AI Thinker ESP32-CAM`（启用 PSRAM），打开 `ESP32摄像头代码/cam_rc_v3_fixed_500ms_closed_loop.ino` 编译烧录。*注意：两端须配套刷写闭环版本（网页端严格校验 `0x20`/`0x40` 闭环握手标志）。*
3. **上电操控**：闭合总开关，手机连入 Wi-Fi 热点 `R6CAM`，浏览器打开 `http://192.168.4.1`，确认在线与闭环就绪后点击 **使能 ARM** 即可遥控。
4. **上位机测试台（可选，Windows PowerShell 5.1）**：
   - Phase 2 编码器圈数标定：`电机转动测试台/电机测试台.cmd`
   - Phase 3 闭环 RPM / PI 测试：`运动测试台/Start_Bench.cmd`
