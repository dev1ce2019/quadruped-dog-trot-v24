# CoursePS2_TrotV24 四足机器狗 · V28 双步态 + 6 轴 IMU 真闭环与调试上位机

本仓库包含亚博 24 路舵机控制板（**STM32F103RC**，至少 256 KB Flash）驱动的 **12 自由度四足机器狗**（`CoursePS2_TrotV24`）工程最终 **V28** 版本：**4 组 × 3 路并行 TIM1 PWM（上限 24000 μs）**、**双步态引擎（经典查表步态 1 + 低冲击提前着地 3D-IK 步态 2）**、**亚博 6 轴 IMU 全轴 PD+I 姿态稳控 + 航向锁死**、**CAD 模型地面自动粗调平**，以及配套**单文件离线网页上位机**与**教学视频剧本**（[`视频生成.md`](视频生成.md)）。

> [!IMPORTANT]
> 当前最终烧录固件为 `CoursePS2_TrotV24/DogPS2/CoursePS2_TrotV24_Telemetry.hex`（**V28**，Keil5 `0 Error(s), 0 Warning(s)`，Flash 范围 `0x08000000..0x08036F97`，距 `0x08037000` 剩 `104 B`，SHA256 `BB0D924E510D956294E2E6F6A9EF37867E3174B03369CCDD08CF78658A96E487`）。原版 V24 基准镜像 `CoursePS2_TrotV24.hex` 保持未改（SHA256 `21AE54C6702C1CD48F20ED6509D2674953A0727ABC1720DFFA2B0BBFEABF1ECA`）。如需恢复原版行为，将 `USER/telemetry_cfg.h` 中 `ENABLE_WEB_TELEMETRY` 改回 `0` 即可。

## V28 最新核心亮点

- **V27.2 4 组并行 TIM1 PWM**：打破旧版串联 `19500 μs` 限制，12 路独立支持 `1000..2000 μs`（总上限 `24000 μs`），Flash 安全静默窗扩大 16 倍至 **`8 ms`**。
- **V28 步态 2 低冲击运动学重构**（`USER/gait2.h`）：默认 `1.2 Hz / 56 mm / 抬腿 28 mm / 占空 62% / slew 58 / icr_x -20 / x_bias -12 / pitch 0`；20 帧软启动、提前着地 `ul=min(1, u/0.90)` + 5 次多项式主动回拉、后弯膝 `swx=0.45h`、支撑柔顺预压 `-1.5 mm`、相位-限幅同步保护。
- **V28 6 轴 IMU 全轴 PD+I + 航向锁死**（`USER/imu.h`）：完整解析亚博 `0x7E 0x23 @ 115200`（Euler `roll/pitch/yaw` + `gx/gy/gz`）与维特 `0x55`；俯仰 PD+漏积分 I、横滚 PD、直行 Yaw 航向角锁死 + `Gz` 阻尼；支撑加权融合（摆动顶点 `0.20` / 支撑 `1.00`）+ `12°` 倾倒缩步保护。
- **上位机一键工具**（`V24_步态调试上位机.html`）：Tab 3 新增 **「🧭 一键自动辨识 IMU 极性 (防正反馈)」** 与 **「⚡ 一键启用步态2推荐 IMU 闭环」**；Tab 4 提供 **3 步软件调零 + CAD 双极探针/LM 地面自动粗调平**；`@DOG` 实时遥测扩展 `imu_droll_x10` / `imu_dyaw_x10` / `imu_yaw_x10`。
- **教学视频剧本与 RL 展望**：[`视频生成.md`](视频生成.md) 含完整分幕教学剧本、AI 视频 Prompt 与后期 **RSL-RL PPO 强化学习**升级路线。

---

## 1. 目录结构

```text
.
├── README.md                              # 本说明文档（V28 最终版）
├── 视频生成.md                             # 教学视频创作剧本（含 RSL-RL PPO 强化学习展望）
├── V24_步态调试上位机.html                 # 核心单文件离线网页上位机（监控/3D姿态/双步态/IMU极性辨识/软件调零）
├── 启动步态调试上位机.bat                  # Windows 一键启动器（自动开启 localhost 解锁 Web Serial）
├── tools/
│   ├── studio_server.py                   # 零依赖 Python 本地服务桥接（静态托管 + /api/keil-log）
│   └── studio_server.mjs                  # 零依赖 Node.js 本地服务桥接（与 Python 版接口完全一致）
└── CoursePS2_TrotV24/
    └── DogPS2/
        ├── 先看这里.txt                    # 原版 V24 首次试机与手柄标定手册
        ├── CoursePS2_TrotV24.hex          # 原版 V24 烧录镜像（保留未改）
        ├── V24_标定助手.html               # 原版 V24 离线标定计算页（保留未改）
        ├── 验证/                           # Keil 编译日志、轨迹验证、Hex 对比日志
        └── CoursePS2/
            ├── generate.py                # 步态与轨迹生成器（输出 stance.h / limits_pwm.h / path.h）
            ├── calgen.py                  # 四脚独立 XYZ 标定查找表生成器（输出 cal_xyz.h）
            ├── test_hex.py / test_cal.py  # 基于 Unicorn 的 ARM HEX 软件仿真测试
            ├── verify_trajectory.py       # 轨迹与偏航几何校验脚本
            ├── compare_hex.py             # 与 V23 HEX 字节级对照脚本
            ├── BSP/
            │   ├── bsp_timer.c            # TIM1 50Hz 串联 PWM 状态机与安全保护
            │   ├── limits_pwm.h           # 12 路舵机安全脉宽上下限窗口
            │   ├── bsp_servo.h / .c       # 24 路舵机 GPIO 映射
            │   ├── bsp_ps2.h / .c         # PS2 手柄 SPI 模拟驱动
            │   └── bsp_usart.h / .c       # 串口驱动（含 USART1_IRQHandler 回显）
            └── USER/
                ├── main.c                 # 主循环（已加 #if ENABLE_WEB_TELEMETRY 可选钩子）
                ├── motion.h               # 动作状态机（已加 #if ENABLE_WEB_TELEMETRY 镜像变量）
                ├── cal_store.h            # Flash 32KB 追加式标定存储（0x08038000..0x0803FFFF）
                ├── cal_ui.h               # 手柄标定模式 UI
                ├── stance.h / path.h      # 中位姿与 10 组步态 + 33 组偏航轨迹表
                ├── keil_debug_monitor.ini # [新增] Keil uVision4 / 5 实时状态监控脚本
                ├── telemetry_cfg.h        # [新增] USB 串口遥测总开关（当前默认 1 开启）
                ├── telemetry.h            # [新增] USART1 DMA 零中断冲突遥测与在线调参模块（V26 @PONG,V24_TELEM4）
                ├── gait2.h                # [新增] V26.2 步态 2 高速 3D-IK + 摆线 + SE(2) ICR 实时引擎（含俯仰调平）
                ├── imu.h                  # [新增] V27 亚博 6 轴 IMU 驱动（USART3 PC10/PC11 + DMA1_Ch3，纯定点防震荡闭环）
                ├── cfg_store.h            # [新增] 独立配置区 Flash 追加存储（0x08037000，TAG=0x26C2 步态 / 0x26C3 新零点+IMU）
                └── CoursePS2.uvprojx      # Keil 5 工程文件（ARM Compiler 5，IROM1=0x37000）
```

---

## 2. 硬件架构与核心原理

### 2.1 “实时舵机状态”的物理边界
本板使用 **3 线开环 PWM 舵机**（无电位器电压引出、无总线角度/电流回传）。因此，无论通过 Keil Debug 还是串口上位机读取到的“实时舵机状态”，指的是：
- MCU **实时输出给 12 个舵机引脚的目标脉宽 `next_us[12]`（μs）** 与 TIM1 中断锁存脉宽 `us[12]`
- 当前生效的四脚 **XYZ 标定偏移 `xyz_mm[12]`**、Flash 已存值 `saved_mm[12]` 与解算后的 **关节零偏 `joint_trim[12]`（μs）**
- 状态机 `phase`、当前步态 `dir` / 帧索引 `pos`、偏航偏移 `yaw_delta`、右后脚临时微调 `fine_step`、使能掩码 `mask`、故障保护 `fault`、总脉宽预算 `ΣPWM`
- 上位机网页根据上述脉宽，按 `generate.py` 完全一致的正向运动学（FK）实时解算并渲染 **3D 姿态、四脚足端 (X, Y, Z) 坐标、支撑多边形与示波器波形**

> 若机械实际位置与上位机理论姿态不一致（例如舵盘错齿、连杆间隙、负载下垂），请使用 **Tab 3 四脚 XYZ 标定助手** 实测毫米值后修正。

### 2.2 12 舵机通道映射表

| 通道 | 腿 | 关节 | 丝印端口 | STM32 引脚 | 极性 `SIGNS` | V24 中位 `midpose` | 安全窗 `[low, high]` (μs) |
|---|---|---|---|---|---:|---:|---|
| M01 | FL 左前 | Roll 侧摆 | J1  | PA0  | +1 | 1500 | `[1271, 1643]` |
| M02 | FL 左前 | Hip 大腿  | J5  | PB4  | -1 | 1399 | `[1294, 1618]` |
| M03 | FL 左前 | Knee 小腿 | J9  | PA15 | +1 | 1557 | `[1411, 1826]` |
| M04 | FR 右前 | Roll 侧摆 | J6  | PB5  | +1 | 1444 | `[1301, 1673]` |
| M05 | FR 右前 | Hip 大腿  | J10 | PB3  | +1 | 1712 | `[1493, 1817]` |
| M06 | FR 右前 | Knee 小腿 | J2  | PA1  | -1 | 1475 | `[1205, 1621]` |
| M07 | HL 左后 | Roll 侧摆 | J13 | PB6  | -1 | 1611 | `[1414, 1774]` |
| M08 | HL 左后 | Hip 大腿  | J17 | PC6  | -1 | 1501 | `[1395, 1696]` |
| M09 | HL 左后 | Knee 小腿 | J21 | PA8  | +1 | 1473 | `[1267, 1689]` |
| M10 | HR 右后 | Roll 侧摆 | J18 | PC7  | -1 | 1611 | `[1461, 1796]` |
| M11 | HR 右后 | Hip 大腿 (S22) | J22 | PB14 | +1 | 1580 | `[1379, 1698]` |
| M12 | HR 右后 | Knee 小腿 | J14 | PB7  | -1 | 1533 | `[1284, 1765]` |

- **TIM1 串联 PWM 机制**：50 Hz 周期 = 20000 μs。TIM1 中断依次拉高并拉低 M01..M12，剩余时间为空闲间隔（兼做 Flash 写入安全窗口）。因此硬约束为：
  - `Σnext_us[0..11] <= 19500 μs`（超过立刻置 `fault = 1` 切断输出）
  - V24 基线轨迹最大总脉宽 `19186 μs`，预留了 `300 μs`（`CAL_BUDGET`）给四脚 XYZ 标定
  - M11 (S22) 绝对下限 `1337 μs`，Walk 摆动软下限 `1343 μs`（历史已包含一齿机械校正）
- **Flash 标定区**：`0x08038000 ~ 0x0803FFFF`（32 KiB，1024 条只追加记录，CRC16 + 提交标记 `0x5AA5`，遇旧数据不自动擦除）。
- **默认步态特性**：L1+↑ 前进 Trot 默认带 `+9.0°`（`YAW_DEFAULT = 18`）名义左补，周期 75 帧（1.5 s）。

### 2.3 PS2 手柄按键速查（原版 V24）

| 模式 | 组合键 | 功能 |
|---|---|---|
| 普通模式 | `START` | 回站中位（短响进入 READY） |
| 普通模式 | `L1 + ↑` / `L1 + ↓` | 前进 / 后退 Trot（1.5 s 周期） |
| 普通模式 | `R1 + ↑` | 慢速对照 Trot |
| 普通模式 | `L1 + ←` / `L1 + →` | Trot 原地左转 / 右转 |
| 普通模式 | `↑` / `↓` / `←` / `→` | Walk 四向静态步态 |
| 普通模式 | `R2 + □` / `R2 + ○` | 增 / 减左补偏航（每档 0.5°，RAM 临时生效） |
| 普通模式 | `R2 + △` / `R2 + ×` | 恢复默认 9° / 关闭偏航纠偏 |
| 普通模式 (V26 双引擎单向版) | `SELECT + R1` | 切换 **步态 1（经典查表）** / **步态 2（高速 3D-IK + 摆线 + ICR）** |
| 普通模式 (V26 步态 1) | `SELECT + L1` | 仅切换 **行走 (WALK)** / **奔跑 (RUN)** 档位（1短响=行走，长响=奔跑；独立维护各自的 `yaw` 与 `fine`） |
| 普通模式 (V26 步态 2) | `△ / × / □ / ○` 或 `↑ / ↓ / ← / →` | 高速前进 / 后退 / 左转 / 右转（支持斜向组合；按住 `R1` 触发 Turbo 提频 +15%，上限 3.3 Hz） |
| 普通模式 (遥测单向版) | 其他所有调参/标定/保存组合键 | **已禁用**（调参、高度、关节与 Flash 保存全部仅由网页端单向下发控制） |
| 普通模式 | `SELECT + △` / `×` / `○` | 右后脚临时下移 / 上移 / 归零（不写 Flash） |
| 普通模式 | `L2 + R2` (长按 0.5s) | 架空自检 |
| 标定模式 | `SELECT + START` (1.5s) | 进入 / 退出标定模式（指示灯持续闪烁） |
| 标定模式 | `△` / `○` / `□` / `×` | 选腿：左前(1声) / 右前(2声) / 左后(3声) / 右后(4声) |
| 标定模式 | `↑/↓` `←/→` `L1/R1` | 当前腿前后 / 左右 / 上下 ±1 mm（范围 ±10 mm） |
| 标定模式 | `L2`(1s) / `L2+R2`(1.5s) | 当前腿归零 / 四腿全部归零 |
| 标定模式 | `SELECT + L2`(1s) | 恢复上次已保存值 |
| 标定模式 | `R2`(1s) | 保存四腿 XYZ 到 Flash（等 3 声完成） |

---

## 3. 方案一：通过 Keil4 / Keil5 Debug 实时读取舵机状态（免改代码）

> [!CAUTION]
> **硬件调试安全警告**：
> 1. 固件 `main.c` 调用了 `GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE)` 释放 PA15/PB3/PB4 给舵机使用，因此 **必须使用 SWD 接口（PA13 SWDIO / PA14 SWCLK / GND）**，不能使用 JTAG。
> 2. **严禁在舵机动力电源开启时打断点或点击 Stop 暂停 CPU**！`TIM1_UP_IRQHandler` 中若 `frame - last > 3` 会立刻触发 `fault = 1` 切断输出，且停机瞬间某路 PWM 可能卡在高电平导致舵机撞限位发热。请全程使用 **不停机全速运行 + Periodic Window Update**，或先断开舵机动力仅给 MCU 逻辑供电调试。

### 3.1 Keil4 与 Keil5 工程说明
- 当前工程文件为 `CoursePS2/USER/CoursePS2.uvprojx`（Keil uVision 5 格式，ARM Compiler 5）。
- 若必须使用 **Keil4**：在 Keil4 中新建 `STM32F103RC` 工程，导入 `USER/`、`CMSIS/`、`FWLib/src/`、`BSP/`、`APP/` 源文件与头文件路径，**IROM1 设为 `0x08000000` 大小 `0x38000`**（为标定区保留 `0x08038000..0x0803FFFF`），勾选 `Use MicroLIB` 与 `C99 Mode`，宏定义填 `STM32F10X_HD,USE_STDPERIPH_DRIVER`。
- 也可直接用 Keil5（或 Keil4 兼容的调试器如 ST-Link V2 / J-Link）挂载已烧录的原版 HEX，加载下方 `.ini` 脚本读取固定 RAM 地址。

### 3.2 Watch 窗口不停机实时查看（Live Watch）
1. 在 Debug Settings → Trace / Debug 中确认选择 **SWD**。
2. 进入 Debug 后全速运行（`F5`），在菜单勾选 **View → Periodic Window Update**。
3. 在 Watch 1 窗口添加变量（或在 Command 窗口输入地址表达式）：

| 变量名 | V24 原版固定地址 | 类型 | 说明 |
|---|---|---|---|
| `heartbeat` | `0x20000000` | `u32` | 主循环心跳帧号 |
| `nv_state` / `nv_index` | `0x2000000C` / `0x0D` | `u8` | Flash 写入状态与索引 |
| `nv_next` | `0x2000000E` | `u16` | 下一可用标定槽位 (0..1024) |
| `phase` | `0x20000010` | `u8` | 状态机 (0IDLE,1CTR,2RDY,3RUN,4RET,5ADJ,6CAL) |
| `fine_step` | `0x20000014` | `s32` | 右后脚临时高度微调 (-4..+4) |
| `yaw_delta` | `0x20000018` | `s32` | 偏航偏移 (相对 `YAW_DEFAULT=18`) |
| `cal_leg` | `0x2000001D` | `u8` | 标定选中腿 (0..3, 4=未选) |
| `dir` / `pos` | `0x2000002A` / `0x2E` | `u8` / `u16` | 当前步态编号与帧索引 |
| `mask` / `frame` / `fault` | `0x20000048` / `0x4C` / `0x50` | `u16`/`u32`/`u8` | 掩码、50Hz 帧号、故障标志 |
| `total` | `0x20000054` | `u16` | TIM1 统计总脉宽 (μs) |
| `xyz_mm[12]` | `0x2000008C` | `s8[12]` | 当前 4 腿 XYZ 标定 (mm) |
| `saved_mm[12]` | `0x20000098` | `s8[12]` | Flash 已存 XYZ 标定 (mm) |
| `joint_trim[12]` | `0x200000A4` | `s8[12]` | 当前生效的 12 路关节零偏 (μs) |
| `next_us[12]` | `0x200000D0` | `u16[12]` | 主循环输出 12 路脉宽 (μs) |
| `us[12]` | `0x200000E8` | `u16[12]` | TIM1 当前锁存脉宽 (μs) |
| `Data[9]` | `0x20000160` | `u8[9]` | PS2 手柄原始 SPI 报文 |

### 3.3 使用 `keil_debug_monitor.ini` 联动网页上位机
已提供脚本 `CoursePS2_TrotV24/DogPS2/CoursePS2/USER/keil_debug_monitor.ini`，兼容 Keil uVision 4 / 5：
1. 在 Keil Debug 的 **Command 窗口**输入：
   ```text
   INCLUDE ..\USER\keil_debug_monitor.ini
   ```
   （也可在 `Options for Target → Debug → Initialization File` 中填入该文件路径，每次进 Debug 自动加载。）
2. 加载后 Toolbox 会新增 5 个一键按钮：
   - **Dog Pretty**：在 Command 窗口打印表格化的 12 路舵机脉宽、偏置、XYZ 标定与 `19500 μs` 余量。
   - **Dog Dump**：输出单行 `@DOG,...` 标准遥测帧。
   - **Hex Dump**：执行 `d 0x20000000, 0x2000016F` 导出原始 RAM 内存块。
   - **Log Start / Log Stop**：开启 / 关闭 `LOG > dog_debug.log`。
3. **联动网页上位机实时可视化（两种方式）**：
   - **实时推流（软件仿真）**：在 Command 窗口先后执行 `LOG > dog_debug.log` 和 `dog_sim_stream()`，然后运行 `启动步态调试上位机.bat` 打开网页，点击右上角 **“追踪 Keil 日志”**，网页会每 200 ms 自动增量读取并在 3D 骨架和示波器中实时刷新。
   - **快照解析（硬件 SWD 或离线）**：复制 Command 窗口的 `dog_dump()` 或 `dog_hex_dump()` 输出，粘贴到网页 **Tab 4「Keil4/5 Debug & 内存解析」** 中点击 **“解析并导入监控”**，或直接打开 `dog_debug.log` 文件。

---

## 4. 方案二：通过网页上位机（Web Serial）实时读取与在线调参

### 4.1 启动网页上位机
双击根目录的 **`启动步态调试上位机.bat`**。
- 脚本会自动检测 `D:\anaconda\python.exe`、系统 `python` 或 `node`，启动本地服务并打开浏览器访问 `http://127.0.0.1:8765/`。
- **为什么需要本地启动器？** Chrome / Edge 出于安全策略，在直接双击 `file://` 打开 HTML 时会禁用 `navigator.serial`（Web Serial API）及轮询本地日志接口；通过 `http://127.0.0.1` 打开即可完整解锁。
- 若仅使用**离线仿真、步态参数设计、XYZ 尺测计算和粘贴解析 Keil 日志**，直接双击 `V24_步态调试上位机.html` 即可离线运行。

### 4.2 USB 串口（CH340 / USART1）遥测固件使用步骤
新增模块 `telemetry.h` 采用 **DMA1_Channel4 (USART1_TX) + DMA1_Channel5 (USART1_RX 环形缓冲)** 的零中断轮询设计，**不会**与 `BSP/bsp_usart.c` 中既有的 `USART1_IRQHandler` 冲突，也**不会**干扰 `TIM1_UP_IRQHandler` 脉宽精度，且在 Flash 写入间隙自动暂停发送。

当前 `CoursePS2_TrotV24/DogPS2/CoursePS2/USER/telemetry_cfg.h` **已默认设为**：
```c
#define ENABLE_WEB_TELEMETRY 1
```
直接按以下 4 步即可使用 USB 串口连接：
1. 在 Keil5 中打开 `CoursePS2/USER/CoursePS2.uvprojx`，点击 **Rebuild** 生成新的 `OBJ/CoursePS2.hex`（如需恢复原版 V24，将开关改回 `0`）。
2. 使用板载 USB 线（板载 CH340 转 `USART1: PA9 TX / PA10 RX`）通过 **FlyMcu** 烧录新 HEX（**切勿勾选整片擦除**，以保留 `0x08038000` 处的标定记录）。
3. **关闭 FlyMcu 释放串口**，双击根目录 **`启动步态调试上位机.bat`** 打开浏览器（`http://127.0.0.1:8765/`）。
4. 在网页右上角确认波特率 **`115200 bps`**，点击 **“连接串口”** 并选择对应的 USB 串口（COM 口）。
   - 网页连接后会自动释放 **DTR / RTS** 信号，防止板载 CH340 一键下载电路误复位 MCU 或进入 BootLoader；
   - 首次连接会自动同步板卡当前 Flash 加载的 `xyz_mm`、`yaw_delta` 与 `fine_step`，顶部 `RX: xx.x Hz` 显示实时接收频率（默认约 10 Hz）；
   - 无物理 PS2 手柄时，Tab 3 虚拟按键会自动前置 2 帧中性有效包触发 `released=1`，松手或断联 300 ms 后自动回站；
   - 点击红色 **急停 ESTOP** 会立即切断 12 路 PWM 并轮询刷出 `@OK,ESTOP` 确认回执。

> 开启 `ENABLE_WEB_TELEMETRY=1` 后，固件 ROM 仅增加约 1.5~2 KB（当前约 205 KB / 224 KB 限额内）；但 RAM 布局会偏移，若同时使用 Keil Debug 脚本，请按新生成的 `CoursePS2.map` 更新地址。

### 4.3 串口通信协议速查（115200 8N1）

- **上行遥测帧**（默认 10 Hz，由 `TELEM_DIV=5` 控制）：
  ```text
  @DOG,<frame>,<fault>,<mask>,<phase>,<dir>,<pos>,<yaw_delta>,<fine_step>,<cal_leg>,<nv_next>,<total>,<u0>..<u11>,<x0>..<x11>,<s0>..<s11>,<t0>..<t11>,<key_hex>,<spd>,<amp>,<mode>,<body_h_mm>,<cfg_nv_next>,<gait_engine>\r\n
  ```
- **独立配置区 Flash（严格单向：网页调参 → MCU RAM / Flash → PS2 遥控器仅执行运动）**：`0x08037000 ~ 0x08037FFF`（4 KiB，64 条追加式记录，CRC16 + `0x5AA5` 提交标记）。步态配置 `TAG = 0x26C2`（兼容读取 `0x26C1`/`0x25C1`），**新零点 + IMU 配置 `TAG = 0x26C3`**（与步态配置共存，不碰原 XYZ 标定区 `0x08038000`）。当前 `HEX` 结束于 `0x08036DD3`，距 `0x08037000` 余量 **`556 B`**。
- **V27 软件调零（`zero_us[12]` + 动态安全窗）**：
  - 在网页 **Tab 4** 按 **① 全部归 1500 μs → ② 12 路独立微调（`1000..2000 μs`，`Σ ≤ 18900 μs`）→ ③ `$ZSAVE` 写入 Flash `0x26C3`**；保存后 `START` 回站、步态 1/2 及动态安全窗 `dyn_low/dyn_high` 自动跟随新零点平移（步态 2 自动取消旧右后脚 `11 mm` 硬编码偏置）。
- **V27 亚博 6 轴 IMU 接入（`USART3` + `DMA1_Channel3` 零抖动）**：
  - 接线：`IMU TX → PC11 (RX3)`、`IMU RX → PC10 (TX3)`、`GND → GND`、`3.3V/5V → VCC`；解析 `0x55` 11 字节协议（`0x52` 角速度 + `0x53` 姿态角），支持 **`9600 / 115200 bps` 开机自动探测**，网页支持旋转 `0°/90°/180°/270°` 与三轴反向，提供 **站立调平 / 步态 2 动态俯仰 / 横滚 / 陀螺仪走直** 四项独立开关（断线 >300 ms 自动平滑衰减至 0）。
  - **步态 1（经典查表）**：行走（WALK）与奔跑（RUN）各自独立保存四向 `spd`/`amp` 及独立的 **`yaw` 偏航与 `fine` 右后脚微调**；从步态 2 或其他状态切回步态 1 会自动停动、清零 `dir`/`pos`、退出姿态锁与 1500 μs 模式并回到 START 初始站姿。
  - **步态 2（高速 3D-IK + 摆线 + SE(2) ICR）**：独立 `gait2.h` 实时解算引擎，采用自包含单精度多项式三角/反三角/开方函数（零 `libm` / 双精度膨胀）；修复原恒定前伸导致的落地前倒缩（改为自适应过顶前伸 `swx = 0.35 * h`，触地/离地均为 0），新增 **`g2_pitch_mm`（前后俯仰调平 `-20..+20 mm`，默认 `+6 mm` 压前抬后消除前高后低）**。V26.2 默认「实机高效」参数：`freq=1.6 Hz (1.0..3.3)`、`stride=56 mm`、`lift=30 mm`、`duty=56%`（保留 12% 四足双支撑过渡）、`turn=20°`、`icr_x=-15 mm`、`x_bias=-10 mm`、`slew=62 μs/帧`、`dh=0`、`pitch=+6 mm`，斜向 `0.72×stride / 0.50×turn`，`R1` Turbo 可再提频 +15%。
  - **第 1 步（下发时实时保存）**：网页每次修改或下发都会自动保存完整参数包（含步态 1 / 步态 2 / 高度关节）到浏览器 `localStorage`，重开页面自动恢复。
  - **第 2 步（单向下发 + 回读校验）**：网页顺序下发 `$WALKALL → $RUNALL → $HEIGHT → $JOINTS → $G2ALL → $GMODE → $MODE`，完成后自动发送 `$CFG_GET#` 执行 **MCU RAM 回读校验**。MCU 返回的 `@CFG` 绝不反向覆盖网页参数。
  - **第 3 步（独立存入 MCU Flash + 硬件回读校验）**：点击 **“独立存入 MCU Flash (断电重启保持)”** 会先下发核验无 `@ERR`，再写入 `0x08037000` 并经 `cfg_nv_valid()` CRC 回读校验后才短响与上报 `@OK,CFG_SAVE`。
  - **手柄端零调参/零保存**：遥测版固件已取消 PS2 手柄端所有步速/步幅/偏航/微调/高度/标定/保存按键，手柄仅负责 `START`、方向运动、`SELECT + L1`（步态 1 档位切换）、`SELECT + R1`（步态 1/2 引擎切换）及步态 2 的 `R1` Turbo（`ENABLE_WEB_TELEMETRY=0` 仍保留原版 V24 全部行为）。
- **下行安全控制指令**（以 `$` 开头、`#` 结尾）：

| 指令 | 说明 | 安全校验 |
|---|---|---|
| `$PING#` | 心跳探测，回复 `@PONG,V24_TELEM5`（V27 双引擎 + 软件调零 + IMU） | 随时可用 |
| `$ZGET#` | 读取当前生效的 12 路新零点与 IMU 配置（回复 `@ZERO,...`） | 随时可用 |
| `$ZCAL,<0\|1\|2>#` | 退出 / 从 `1500 μs` / 从当前零点进入软件调零模式（临时放宽 `[1000,2000] μs`） | 仅标定/写 Flash 中拒绝 |
| `$ZSET,<ch>,<us>#` / `$ZALL,<12整数>#` | 在调零模式下微调单路或全部 12 路绝对脉宽 | `[1000,2000] μs`，`Σ ≤ 18900 μs` |
| `$ZSAVE#` | 提交新零点与 IMU 配置并异步写入 Flash（`TAG=0x26C3`） | CRC16 回读校验 |
| `$ZRST#` | 恢复原版 V24 出厂 `midpose` 零点与原始限位窗 | 静止时生效 |
| `$IMU,<en>,<mount>,<kpP>,<kpR>,<kpY>[,<baud>]#` | 设置 IMU 闭环开关、安装旋转/反向、增益与波特率策略 | 全参数边界校验 |
| `$IMU_ZERO#` | 以当前水平姿态标定 IMU `Roll/Pitch` 零点偏移 | 随时可用 |
| `$GMODE,<0\|1>[,<wake>]#` | 切换步态引擎（0=步态1经典查表, 1=步态2高速3D-IK）；清零动作并平滑回站，`wake=1` 时 `IDLE` 下自动起身 | 仅标定/写 Flash 中拒绝 |
| `$ZERO1500,<0\|1>#` | 进入 / 退出 12 路纯 `1500 μs` 装舵盘调零模式（进入自动锁站防误触行走） | 全通道限位窗内，总和 `18000 μs` |
| `$WYAW,<delta>#` / `$RYAW,<delta>#` | 独立设置步态 1 行走 / 奔跑的偏航偏移 | 限 `YAW_MIN..YAW_MAX` |
| `$WFINE,<step>#` / `$RFINE,<step>#` | 独立设置步态 1 行走 / 奔跑的右后脚微调 | 限 `[-4, +4]` |
| `$G2ALL,<12整数>#` | 原子设置步态 2 全部 12 项参数（第 12 项为 `g2_pitch_mm` 前后俯仰调平 `-20..+20 mm`） | 全量边界钳位 |
| `$G2RST#` | 一键恢复步态 2 默认极速巡航参数 | 恢复 `gait2.h` 默认值 |
| `$STAT#` | 立即请求上报一帧 `@DOG,...` | 随时可用 |
| `$RATE,<0..50>#` | 设置主动上报分频（0暂停, 1=50Hz, 5=10Hz） | 限 `[0, 50]` |
| `$XYZ,<leg>,<dx>,<dy>,<dz>#` | 在线修改单腿标定偏移（mm） | 经 `make_trim()` 校验 `±10mm` 与 `≤300μs` |
| `$XYZALL,<12个整数>#` | 原子设置四腿全部 12 轴标定 | 经 `make_trim()` 校验 |
| `$YAW,<delta>#` | 调整 L1 偏航偏移（相对 `YAW_DEFAULT=18`） | 限 `YAW_MIN..YAW_MAX` |
| `$SPEED,<50..130>#` | 在线调整行走步速百分比（100=原版） | 限 `[50, 130]` |
| `$AMP,<50..115>#` | 在线调整步幅百分比（Walk 自动 ≤100%） | 限 `[50, 115]` |
| `$GAIT,<spd>,<amp>,<yaw_d>,<fine>#` | 原子下发步速/步幅/偏航/右后微调 | 全量边界 + 繁忙校验 |
| `$GAITRST#` | 一键恢复当前模式默认值 | 支持 `IDLE/READY/ADJUSTING` |
| `$MODE,<0\|1\|2>#` | 切换模式（0=行走, 1=奔跑, 2=高度/关节独立调节） | 静止时生效 |
| `$WALK,<0..3>,<spd>,<amp>#` / `$WALKALL,<8或10整数>#` | 单独或批量设置行走模式四向参数（可选附带 `yaw,fine`） | 速度 50..130%，步幅 50..100% |
| `$RUN,<0..3>,<spd>,<amp>#` / `$RUNALL,<9或10整数>#` | 单独或批量设置奔跑模式四向参数与 `yaw`（可选附带 `fine`） | 速度 50..160%，步幅 50..115% |
| `$HEIGHT,<-30..+20>#` | 独立调节机身高度（mm） | 非线性 IK + 总脉宽预算校验 |
| `$JOINT,<0..11>,<-120..+120>#` / `$JOINTS,<12整数>#` | 独立调节单个或全部 12 路关节偏移（μs） | 安全窗 + 总脉宽 ≤19450μs |
| `$POSERST#` | 高度与 12 路关节偏移一键归零 | 静止时生效 |
| `$CFG_GET#` / `$CFG_SAVE#` / `$CFG_RST#` | 读取 / 保存到 MCU Flash(`0x08037000`) / 恢复出厂配置 | 掉电保存，CRC16 校验 |
| `$FINE,<step>#` | 调整右后脚临时高度（-4..+4） | 限 `[-4, +4]` |
| `$REVERT#` / `$ZERO#` | 恢复已保存标定 / 四腿标定归零 | 经 `make_trim()` 校验 |
| `$SAVE#` | 触发 TIM1 空隙安全写入 Flash | 仅 `READY/CALIBRATING` 且 `mask=4095` |
| `$KEY,<hex16>#` | 虚拟手柄按键注入（如 `$KEY,0410#`） | 300ms 看门狗超时自动松键，物理手柄优先 |
| `$STOP#` | 清除虚拟按键，平滑回站 | 随时可用 |
| `$ESTOP#` | **急停**：置 `fault=1, mask=0` 切断所有舵机输出 | 最高优先级，随时生效 |

---

## 5. 步态辅助设计与闭环调参工作流

建议按如下闭环步骤科学调参：

1. **架空采样与基线核对**
   - 保持机器狗架平、四脚悬空，用 Keil Debug 或 Web Serial 连接上位机 **Tab 1**。
   - 观察 **3D 姿态视图** 与 **12 路舵机卡片**：确认 `MASK = 0xFFF`、`FAULT = 0`，检查是否有通道在站立或摆动峰值时靠近红框（限位饱和或 `M11/S22 < 1343 μs`）。
2. **先调静态标定（Tab 3）**
   - 按 `先看这里.txt` 用刻度尺量取四脚 **Z 高度 → X 前后 → Y 宽度**，填入 Tab 3 计算器或用在线微调按钮（单轮 1~2 mm）。
   - 观察 `预算: xx / 300 μs` 徽章，确保留有足够余量且四脚回站一致后再保存到 Flash。
3. **再调动态步态（Tab 2）**
   - 根据实测现象在 Tab 2 调节参数：
     - **右后脚/后脚拖地**：适度提高 `HIGH_REAR_MM`（或通过 `RH_DROP_MM` / Tab 3 微调 Z 轴）。
     - **起步冲量过大/打滑**：减小 `LONG_SCALE` 或 `S_BASE`，或适当拉长 `PERIOD`（如 75 → 85 帧降低步频）。
     - **走直线偏航（左/右偏）**：先在 Tab 3 / 普通模式用 `R2+□/○` 测出走直的 `yaw_step` 档位，再填回 Tab 2 的 `YAW_STEP`。
     - **舵机发抖/过快**：打开 Tab 1 示波器切换到 **`帧间跳变 Δμs`**，确认峰值是否贴近 30~54 μs/帧；可增大 `SWING_FWD` 或减小 `HIGH_FRONT_MM`/`LONG_REACH`。
   - **实时查看 6 项自动安全体检**：全部为绿色/可接受状态后再导出。
4. **回填工程、重新生成与仿真验证**
   - 点击 Tab 2 的 **“生成并下载 generate.py”**（需通过本地启动器打开才能自动融合原文件；离线 `file://` 下导出的是参数补丁）。
   - 备份原 `CoursePS2_TrotV24/DogPS2/CoursePS2/generate.py` 后替换为新文件。
   - 在 `CoursePS2_TrotV24/DogPS2/CoursePS2/` 目录下执行：
     ```powershell
     python -B generate.py
     python -B calgen.py
     ```
     （若本机 Python 路径为 Anaconda，请用 `D:\anaconda\python.exe -B ...`。）
   - 用 Keil5 **Rebuild** `USER/CoursePS2.uvprojx`，再运行软件仿真校验：
     ```powershell
     python -B test_hex.py
     python -B test_cal.py
     ```
5. **架空复核 → 落地短试**
   - 烧录新 HEX（不要整片擦除），先架空试跑前进、后退、转向和松手回站，确认无异响卡滞后再落地短距离实测。

---

## 6. 常见问题排查

| 现象 | 可能原因 | 处理方式 |
|---|---|---|
| 蜂鸣器连续间隔短响 (`fault=1`) | TIM1 检测到总脉宽 `>19500 μs`、单路越窗或主循环阻塞 `frame-last>3`（常见于硬件 Debug 打断点） | 断开动力检查是否打过断点；在上位机或 Keil 看 `total` 和 `next_us[0..11]` 确认越限通道后重新上电 |
| 网页“连接串口”提示不支持 Web Serial | 直接双击 `file://` 打开了 HTML，或未使用 Chrome / Edge | 双击 **`启动步态调试上位机.bat`**，使用 Chrome/Edge 访问 `http://127.0.0.1:8765/` |
| 开启遥测后串口收不到数据 | `telemetry_cfg.h` 仍为 `0`、波特率未选 `115200`、TX/RX 未交叉连接或未共地 | 核对 `ENABLE_WEB_TELEMETRY=1` 并 Rebuild；USB-TTL TX 接板 PA10，RX 接板 PA9，GND 共地 |
| Keil `d` 命令解析出来数值全错 | 烧录的是修改重编译后的固件（RAM 地址已变） | 打开新的 `USER/Listings/CoursePS2.map` 核对 `next_us` / `xyz_mm` / `phase` 等地址并同步更新 `keil_debug_monitor.ini` |
| 保存到 Flash 长响失败 | 芯片容量非 256/384/512 KB、预留区有非本版数据、1024 槽已写满或供电不足 | 保留测量记录，核对芯片型号、`nv_next` 值、写保护与电源电压；切勿在未备份时整片擦除 |
| 步态设计导出提示 IK 无解 | 步长、前伸或抬腿高度超出大腿(110mm)+小腿(131.8mm)工作空间 | 回调减小 `S_BASE`、`LONG_SCALE`、`LONG_REACH` 或 `HIGH_FRONT_MM` |

---

## 7. 安全声明
本套件的所有轨迹计算、仿真回放与上位机监测均为**实验台辅助工具**。首次上电及每次修改步态参数后，**务必使用限流稳压电源并准备物理急停断电开关，先架空确认方向与机械间隙，手远离连杆关节**，确认稳定后再落地测试。
