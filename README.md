# 自平衡车 + 二维云台视觉瞄准系统

基于 **STM32F407ZGT6** 的两轮自平衡小车，车身上装一台由步进电机驱动的二维云台，云台上带摄像头（K230）和激光笔。摄像头识别画面中的字母 A~F，视觉结果通过串口回传给 STM32，云台闭环把目标拉到画面中心，激光随之指向该字母。

思路参考 2025 年电赛 E 题「简易自行瞄准装置」，但需求是自己定的：不识别靶心，改为识别字母并支持**跟随 / 遍寻**两种视觉模式。

## 硬件组成

| 部件 | 型号 | 说明 |
|---|---|---|
| 主控 | STM32F407ZGT6 | 168MHz，1MB Flash |
| 姿态传感器 | MPU6050 | I2C1，陀螺 ±500dps / 加速度 ±2g |
| 电机驱动 | TB6612FNG ×1 | 双路，TIM1 输出 20kHz PWM |
| 电机 | 带 30:1 减速箱的直流编码电机 | 13 线霍尔编码器，轮径 65mm |
| 编码器接口 | TIM2 / TIM5 | 编码器模式 ×4 倍频，总 1560 计数/圈 |
| 灰度传感器 | TCRT5000 ×8 | ADC1 + DMA 循环采样，用于循迹 |
| 步进驱动 | DRV8825 ×2 | 12V 供电，1/16 细分，Vref 按 `I = Vref/0.5` 设定 |
| 步进电机 | 42 步进（1.8°/步） | 云台 pan / tilt 两轴，开环无编码器 |
| 显示 | SSD1306 OLED 128×64 | I2C2，400kHz |
| 视觉模块 | K230（CanMV） | 自带 YOLO11 推理，UART1 → STM32 USART3 |
| 蓝牙 | HC-05/06 | USART2，手机 APP 发送 `[key,...]` 指令 |
| 电源 | 12V 锂电池 | 电机/步进走 12V，逻辑 3.3V |

## 引脚分配

| 功能 | 引脚 | 外设 |
|---|---|---|
| 左轮 PWM | PE9 | TIM1_CH1 |
| 右轮 PWM | PE11 | TIM1_CH2 |
| 左轮方向 | PD12 / PD13 | GPIO（AIN1/AIN2） |
| 右轮方向 | PD14 / PD15 | GPIO（BIN1/BIN2） |
| 左轮编码器 | PA0 / PA1 | TIM5 Encoder |
| 右轮编码器 | PA15 / PB3 | TIM2 Encoder |
| MPU6050 | PB6 / PB7 | I2C1（地址 0xD0） |
| OLED | PF0 / PF1 | I2C2 |
| 8 路灰度 | PA2~PA7、PB0 / PB1 | ADC1 IN2~IN9，DMA |
| 蓝牙 | PD5 / PD6 | USART2，115200 |
| K230 视觉 | PB10 / PB11 | USART3，115200 |
| 调试串口 | PA9 / PA10 | USART1，115200 |
| 云台 pan | PE2 / PE3 | STEP / DIR |
| 云台 tilt | PE4 / PE5 | STEP / DIR |
| 激光 | PD0 | GPIO 输出 |
| 循迹模式键 | PG6 | 上拉输入，低有效 |
| 手动模式键 | PG7 | 上拉输入，低有效 |
| 视觉模式键 | PG8 | 上拉输入，FOLLOW ⇄ SCAN |
| 目标字母键 | PG9 | 上拉输入，A~F 循环 |
| 心跳灯 | PG13 | 500ms 翻转 |
| 瞄准指示灯 | PG14 | GPIO 输出 |

## 软件架构

FreeRTOS（CMSIS-RTOS v2），堆 32KB，tick 1ms。

| 任务 | 优先级 | 栈 | 周期 | 职责 |
|---|---|---|---|---|
| `imuTask` | AboveNormal | 1.5KB | 5ms | I2C 读 MPU6050，更新全局姿态缓存 |
| `commTask` | AboveNormal | 2KB | 1ms | 蓝牙 `[...]` 帧解析，写控制目标 |
| `aimTask` | Normal | 1.5KB | 20ms | 视觉伺服状态机 + 云台两轴推进 |
| `uiTask` | Normal | 1.5KB | 20ms 扫描 / 100ms 刷屏 | 按键消抖 + OLED 显示 |
| `debugTask` | BelowNormal | 3KB | 100ms | USART1 上报速度与 PWM |
| `defaultTask` | Normal | 0.5KB | 500ms | 心跳灯 |

**平衡环不在任务里**，跑在 TIM3 的 1kHz 中断中（`Balance_Control_1kHz`）。理由：中断时序严格，任务受调度器影响。TIM3 优先级 5，USART2/3 为 6，SysTick 15 —— 数值越小优先级越高，且 ≥5 才允许调用 FreeRTOS 的 `FromISR` API（`configMAX_SYSCALL_INTERRUPT_PRIORITY = 5`）。

### 控制链路

```
编码器 → AveSpeed(r/s) ─┐
                         ├→ 速度环 PID → 目标倾角(±10°) ─┐
目标速度(摇杆/循迹) ────┘                                │
                                                          ├→ 角度环 PID → 平均控制量(±85)
MPU6050 → Angle(°) ─────────────────────────────────────┘
                                                          ↓
编码器 → DifSpeed(r/s) → 转向环 PID → 差分控制量(±30) → 混控 → ±100 → ×84 → CCR
```

- 串级结构：速度环的输出是角度环的**目标倾角**，倾身才产生加速度。
- 差速解耦：`PWM_L = AvePWM + DifPWM/2`、`PWM_R = AvePWM - DifPWM/2`，平均量不变，平衡环感知不到转向。
- 量纲统一：三个环的输出都是 **-100~100**，`Motor_Set()` 内部 ×84 映射到 TIM1 的 CCR（0~8400）。这样教程级的 PID 参数可以原样使用，不必因为 ARR 从 99 变成 8399 而重调整套增益。
- 角度环限幅给 ±85 而非 100，是为了留 15 的余量给差速，否则平均量打满后转向被切顶。

### 姿态解算

互补滤波：

```c
AngleGyro = Angle + (float)imu_gy / 65.5f * 0.001f;   // ±500dps → 65.5 LSB/(°/s)
Angle     = Alpha * AngleGyro + (1 - Alpha) * AngleAcc;   // Alpha = 0.98
AngleAcc  = atan2f(imu_ax, imu_az) * RAD_TO_DEG;
```

`AngleGyro` 的系数必须是 65.5，与 `MPU6050.c` 里写入 `GYRO_CONFIG = 1<<3`（FS_SEL=1，±500dps）对应。早期代码按 ±2000dps 换算，陀螺通道被放大 4 倍，表现为角度虚高、车持续抖动后冲。

## 视觉协议

K230 与 STM32 之间走 USART3，115200，全双工。

**上行（K230 → STM32）7 字节：**

```
AA 55 | letter | dxH dxL | dyH dyL
        0 = 未识别到目标，1..6 = A..F
        dx/dy = 目标中心相对画面中心的像素偏差，右/下为正（int16 大端）
```

**下行（STM32 → K230）2 字节：**

```
5A | letter     0 = 不限（画面里谁清楚就报谁），1..6 = 只报这个字母
```

下行只在「目标字母发生变化」时发送一次，不周期性广播。加这条链路是为了避免「STM32 在等 A、画面中央却是 B、K230 一直报 B」的僵局。

接收端是一个逐字节状态机（`Vision_RxByte`），自动重新对齐帧头，丢字节后下一帧仍能同步。

### 云台伺服

云台是**开环步进**，没有位置反馈，所以用**增量式**而非位置式：

```
Δstep = Kp × 像素偏差      →  gimbal_pan_target = pan_now + Δstep（带限幅）
```

三条约束缺一不可：

- **每帧只积分一次**（`vision_tick != aim_frame` 判断）。图像 30fps、任务 50Hz，若每 20ms 都按同一 `dx` 累加，等于重复纠偏四五次，会直接冲过头。
- **死区 ±4px**：激光光斑有直径，无死区会在中心来回抖。
- **超前量 ±40 步**：大偏差时目标不能一次跑到 80 步外，否则云台落后必然过冲。

`Axis_Move()` 每 20ms 最多走 8 步、每步 400µs，物理上限约 **400 step/s ≈ 45°/s**。所有扫描参数都按这个上限设计。

### 两种视觉模式

| 阶段 | 跟随 FOLLOW | 遍寻 SCAN |
|---|---|---|
| 有目标 | 闭环微调 dx→0 | 完全相同 |
| 丢失后 | 在最后位置 ±20° 小幅摆动找回 | 横扫下一个字母 |
| 结束 | 永不结束 | 扫完一轮回第一个，循环 |

锁定内核只有一份，差别只在「丢失之后干什么」。

## 构建

用 **Keil MDK 5** 打开：

```
MDK-ARM/che.uvprojx
```

编译配置：`Cortex-M4 FPU`，`USE_HAL_DRIVER`，`STM32F407xx`。源文件分四组：`Core`、`Drivers`、`Middlewares`（FreeRTOS）、`Hardware`（MPU6050、Motor、Encoder、PID、OLED）。

`keilkill.bat` 可清理编译中间文件。

## 操作说明

**上电**：`RunFlag = 1`，调度器启动后自动进入闭环，扶着直立、松手即自平衡。倾角超过 30° 时该拍不输出，角度回到范围内自动恢复，不需要按键。

**按键：**

| 键 | 功能 |
|---|---|
| PG6 | 切循迹模式（底盘固定巡航 1.0 r/s，按灰度偏差转向） |
| PG7 | 切手动模式（蓝牙摇杆控制） |
| PG8 | 视觉模式 FOLLOW ⇄ SCAN |
| PG9 | 目标字母：`-` → A → B → C → D → E → F → `-` |

**蓝牙指令（USART2，`[key,name,action]` 格式）：**

```
[key,vmode,F]      切换到跟随模式
[key,vmode,S]      切换到遍寻模式
[key,letter,A]     只认 A（B~F 同理，0 表示不限）
[slider,Trim,x]    角度零点微调，补偿 MPU6050 安装倾斜
[slider,AngleKp,x] 在线调角度环 Kp（SpeedKp 同理）
[joystick,LH,LV,RH,RV]   手动模式摇杆，LV/25 → ±4 r/s
```

**OLED 显示：**

| 行 | 内容 |
|---|---|
| 1 | `TRACK/MANUAL` + `R`(平衡环开关) + `L`(激光状态) |
| 2 | `PN`/`TL` 云台两轴累计步数 |
| 3 | `DX`/`DY` 视觉像素偏差 |
| 4 | `FOLLOW/SCAN` + `L:x`(实际识别到的字母) + `T:x`(目标字母) + 帧时延(ms) |

## 工程结构

```
che/
├── Core/
│   ├── Inc/          main.h, FreeRTOSConfig.h
│   └── Src/          main.c（任务与平衡环）, stm32f4xx_it.c, stm32f4xx_hal_msp.c
├── Hardware/
│   ├── MPU6050.c/.h      I2C 读写与初始化
│   ├── Motor.c/.h        PWM + 方向，内部 ×84 映射
│   ├── Encoder.c/.h      读增量并清零
│   ├── PID.c/.h          PID_t 结构体与 PID_Update
│   ├── OLED.c/.h         SSD1306，影子显存只回写变化页
│   └── OLED_Font.h       8×16 ASCII 字库
├── Drivers/          STM32F4xx HAL + CMSIS
├── Middlewares/      FreeRTOS
├── MDK-ARM/          Keil 工程
└── che.ioc           CubeMX 配置
```

## 当前状态与已知限制

**已实现并验证：**

- 平衡环（1kHz 中断，串级 PID + 差速解耦），实车能站
- 编码器测速，量纲统一为 r/s（`13×4` 线、30 减速比、1ms 窗口）
- 灰度循迹模式、蓝牙手动模式、两种模式平滑切换
- OLED 状态显示、四个物理按键、蓝牙调参
- 视觉串口协议两端已实现（7 字节上行 + 2 字节下行）

**已实现但尚未联调验证：**

- K230 端字母识别与上报（`k230/demo-camera-uart.py`，YOLO11 模型已训练）
- 云台增量式伺服闭环、跟随/遍寻状态机

**已知限制：**

1. **云台 Kp 未整定**。理论值 `Kp = (视场角/像素宽) × (步数/度) ≈ 0.67`，需实车确认方向后再调，代码默认 0.6。
2. **遍寻只扫 pan，不扫 tilt**。字母若分布在不同高度会漏，需要扩展成「行扫描」两层状态机。
3. **扫描速度受机构限制**。`Axis_Move` 每拍 8 步、每步 400µs，一轮 A→F 约 22 秒。想快只能减小 400µs 或提高每拍步数，受驱动器最高频率约束。
4. **1ms 测速窗口分辨率 0.64 r/s**，低速时有量化抖动，速度环 Kp 会把它放大成原地抽动。要治需把速度环降到 100Hz、窗口放 10ms。
5. **TCRT5000 黑白阈值未标定**（代码初值 `vmin=500 / vmax=2500`，极性可能与实际相反）；ADC 采样时间仍为 3 周期，对高输出阻抗的 TCRT5000 偏短，建议改 84 周期。
6. **`Axis_Move` 用 GPIO 翻转 + 空循环发脉冲**，会占满 20ms 周期，量大时顶不住，最终应换成定时器 PWM。
7. **未实现 `HAL_UART_ErrorCallback`**。串口发生 ORE/帧错误后接收会静默停住，需要重清标志并重新 `HAL_UART_Receive_IT`。

## 致谢 / 参考

- 平衡车控制结构参考常见教程的串级 PID + 差速解耦方案
- 步进驱动参数、细分设置参考 DRV8825 数据手册
- K230 端使用 01Studio CanMV 的 `PipeLine` + `YOLO` 库与在线训练模型
