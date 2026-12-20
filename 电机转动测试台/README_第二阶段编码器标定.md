# R6 Encoder Calibration Bench v1.1.1 — Phase 2

**基准程序：** 用户确认可用的 `R6_OpenLoop_Motor_Bench_v1.0.1`  
**目标固件：** `R6_TM4C_Controller_CCS v1.2.1`  
**目标 MCU：** TM4C123GH6PM  
**QEI：** QEI0 / PD6-PD7（左 M0）；QEI1 / PC5-PC6（右 M1）  
**串口：** UART0 / ICDI Virtual COM，115200 baud，8N1  
**运行环境：** Windows 10/11、Windows PowerShell 5.1、.NET WinForms

## 1. 本版新增内容

本版在 v1.0.1 已验证可用的开环调速台上增加第二阶段：左右霍尔编码器独立 CPR 标定向导。

标定值定义为：

**QEI quadrature counts per gearbox output-shaft revolution（每个减速箱输出轴/车轮完整转动一圈产生的 QEI 计数数目）。**

这不是霍尔传感器的基础 PPR，也不是电机裸轴每圈计数。QEI 使用 A/B 正交解码，固件的 QEI 位置计数与电机厂家标注的 PPR 不是同一个量。

## 2. 标定原理

v1.2.1 的 `S` 详细状态会输出：

```text
encoder cpr : 0 (UNCALIBRATED)
...
  encoder 0 : pos 99814 delta 0 counts/s 0
...
  encoder 1 : pos 235630 delta 0 counts/s 0
```

向导在“读取起点”和“读取终点”时各发送一次只读 `S`，并等待一份新鲜状态响应中的 `uptime`、`encoder 0`、`encoder 1` 三部分。随后计算：

```text
delta_counts = wrap_safe(end_pos - start_pos)
counts_per_output_rev = abs(delta_counts) / manually_counted_revolutions
```

位置差使用 32-bit signed wrap-safe subtraction，避免 QEI 自由运行计数器经过 int32 显示边界时产生巨大假值。

每台电机独立标定。建议每次转动 10 个完整输出轴/车轮圈数，每侧至少重复 3 次。结果以中位数作为 CPR，并计算均值、标准差、最大最小离散度和方向符号一致性。

稳定标准：
- 每侧至少 3 次有效测量；
- 所有试次沿“车辆前进滚动方向”手动转动时，QEI 符号一致；
- `(max - min) / median <= 5%`。

不符合时向导仍保留测量记录，但不会允许保存为“稳定标定档案”。

## 3. 重要硬件安全步骤

**标定期间不要让驱动器能够给电机上电。软件停车不是物理隔离。**

1. 关闭 6V 电机 VM 电源。
2. 将左右电机的两根动力线从 DRV8874 的 OUT1/OUT2 端物理隔离。
3. 保留霍尔编码器的 VCC、GND、A、B 供电和信号连接；TM4C 继续通过 USB 供电，编码器供电按电机模块原有额定方式保持。
4. 保持编码器与 TM4C 共地。
5. 将车轮架空，给车轮/减速箱输出轴做明显标记。
6. 在向导中勾选硬件隔离确认。
7. 选择左轮或右轮，输入完整圈数（默认 10），点击“读取起点 SR”。
8. 沿车辆前进时该车轮的滚动方向，手动旋转准确的圈数。
9. 停稳后点击“读取终点 SR”。
10. 每侧至少做 3 次。再切换另一侧重复。

如果无法安全隔离两根电机动力线，先不要开始手动旋转；应先确认可用的硬件断电/输出隔离方式。不要仅靠 `B` 主动刹车状态手动回驱电机。

## 4. 向导操作

主窗口连接 COM 后：
- 确认板载固件为 v1.2.1；
- 确认 `rc: off`；
- 确认 `rc: off`；
- `motion ok` / nFAULT 状态会显示供参考，但由于本向导只读取 QEI、且要求电机动力线物理隔离，不把它们作为捕获条件；不要为了标定而盲目清除故障。
- 点击右下角“阶段 2：编码器标定”。

向导只允许通过 UART0 发送 `S` 查询。它不会发送 `D`、`B`、`X`、`F`、`Y`、`K`、`E`、`T` 或 `M`。打开标定窗口不会启动电机，也不会修改 TM4C 固件状态。

每次测量：
- 读取起点；
- 手动转动已选择车轮的指定完整圈数；
- 读取终点；
- 向导自动计算 delta 和 counts/output-rev 并加入记录；
- 对同一侧重复至少 3 次；
- 对另一侧独立重复。

若 delta=0，本次测量不加入记录。请检查霍尔编码器供电、共地、A/B 线路以及手动旋转是否确实带动减速箱输出轴。

## 5. 方向符号 / invert

向导要求沿“车辆前进时该轮的滚动方向”手动旋转。若 raw QEI delta 为负，档案会记录：

```text
invertForLogicalForward = 1
```

否则记录 0。

这对应后续固件的 `I <motor> <v>` 编码器符号反转配置建议。当前阶段不会自动发送 `I` 命令，也不会改变任何固件方向映射。

## 6. CPR 档案与 v1.2.1 限制

稳定结果保存到：

```text
%LOCALAPPDATA%\R6MotorBench\encoder_calibration.json
```

档案分别保存左轮 M0、右轮 M1 的 CPR 中位数、均值、标准差、离散度、方向符号和每次原始试验数据。

**本工具不会发送 `K` 命令。** 已检查 v1.2.1 源码：
- `encoder_set_cpr(uint32_t)` 使用单一全局 `g_ui32Cpr`；
- `K <cpr>` 会把同一个 CPR 同时应用到两个编码器；
- 该命令只修改运行时 RAM，不写入非易失存储器。

因此第二阶段必须保留左右独立测量值。第三阶段如需支持两侧 CPR 不同，必须先修改 TM4C 固件，使 `encoder_set_cpr()` 改为每个通道独立 CPR，再启用各自的 RPM 计算与 PI。不能在本阶段把两个值平均后自动写入 `K`。

## 7. 预期值仅供交叉检查

当前固件 `board_config.h` 备注的厂家参数为 11 PPR、103:1 减速箱、AB 四倍频，理论预期：

```text
11 × 4 × 103 = 4532 QEI counts / output revolution
```

**4532 不是默认值，也不会被程序写入。** 实测数据与 4532 有偏差时应先复测和检查圈数、接线、QEI 信号，不应为了贴近预期而手动改数。

## 8. 阶段范围

- 阶段 1：开环 PWM 调速——继承 v1.0.1，保留左右独立控制和安全联锁。
- 阶段 2：左右编码器 CPR 实测——本版新增。
- 阶段 3：独立 CPR 固件支持、RPM 验证、PI 闭环恒速——尚未启用。

CPR 标定完成并保存后，主窗口仍显示 RPM N/A，直到后续固件明确加载每侧 CPR。不会因为存在 JSON 档案就假装 MCU 已完成标定。


## v1.1.1 修复说明

本修订修复 Windows PowerShell 5.1 对中文弯引号的解析冲突，并修正详细状态 `uptime` 行的正则表达式。请使用本压缩包内的完整程序，不要只替换旧目录中的单个脚本。
