# rookie_foc_framework

面向初学者的模块化、渐进式 PMSM 磁场定向控制（FOC）嵌入式 C 框架，基于 **STM32G431RBTx**（Cortex-M4, 170 MHz）开发并完成全套台架实测验证。

项目采用**“薄核心 + 可裁剪插件”**设计：新手可以先从最纯粹的经典三环 PI 读起，再按需逐级开启电流环解耦、两段折线死区补偿、一阶 LADRC 速度环、离线参数自动辨识与真无感闭环。

---

## 核心特性

- **三级一键学习档位（`FOC_PROFILE`）**：
  - `1 (BEGINNER)`：纯经典三环 PI + 编码器，关闭全部进阶插件，代码主线最薄，适合第一周入门。
  - `2 (SENSORED)`：完整有感高性能版，开启交叉耦合解耦、反电势前馈、两段折线死区补偿与一阶 LADRC 速度环。
  - `3 (FULL)`：完整发布版（默认），在 2 档基础上开启真无感闭环控制。
- **清晰的双节拍控制主线**：
  - **20 kHz 快环（TIM1 中心对齐 + ADC2 注入中断）**：双低边相电流采样 → 快速过流保护 → Clarke / Park → 电流环 PI → 反 Park → 死区补偿 → 七段式 SVPWM。
  - **1 kHz 慢环（TIM2 中断）**：差分测速 → 母线过欠压与编码器失联保护 → 位置环 / 速度环（PI 或 LADRC）。
- **已验收的真无感闭环（`cmd_mode = 4`）**：
  - 统一观测调度层（`obs_sensorless`）与纯数学观测算法（`obs_flux` / `obs_smo`）解耦。
  - 默认搭载 Ortega 有效磁链观测器 + 50 Hz 临界阻尼叉积 PLL + 在线直流电压偏置抑制。
  - 四段式启动状态机（90° 预牵引 → 0° 对齐 → I/F 主动阻尼强拖 → 电流矢量投影无扰切闭环）。
- **离线参数自动校准与辨识插件（默认关闭，按需开启）**：
  - 一键电零位与编码器方向校准（`calib_zero`）、静态 `Rs / Ld / Lq` 辨识（`identify_rl`）、双速差分永磁磁链辨识（`identify_flux`），支持单步或一键全流程串行执行。
- **开箱即用的波形与安全机制**：
  - USART3 DMA 500 Hz 非阻塞输出 8 通道 **VOFA+ JustFloat** 波形（常规 / 影子观测对比 / 无感调试三套视图）。
  - 物理级硬件过流（20 kHz 立即关管）、母线过欠压（3 ms 去抖）、编码器失联与无感失步锁存保护。

---

## 工程目录结构

新手学习建议先只看标有 **【必读】** 的目录，其余硬件驱动与进阶插件可先当黑盒折叠：

```text
rookie_foc_framework/
├── App/
│   ├── motor_config.h         # 【新手唯一必改】档位切换、硬件/电机参数、基础三环 PI 与保护阈值
│   └── motor_config_adv.h     # 专家微调参数（LADRC / 死区折线 / 无感 / 辨识时序）
├── FOC_Core/                  # 【核心必读】纯经典 FOC 算法（仅 4 对文件）
│   ├── motor.h / .c           # 20 kHz 快环与 1 kHz 慢环主线、状态机管理
│   ├── foc_math.h / .c        # 角度规约、快速 SinCos、Clarke/Park/反Park、七段式 SVPWM
│   ├── pid.h / .c             # 带条件积分抗饱和的通用 PI 控制器
│   └── protect.h / .c         # 过流、过欠压、编码器失联保护
├── BSP/                       # 【硬件黑盒】换板或移植芯片时才需要关注
│   ├── foc_port.h             # 临界区与内存屏障移植原语
│   ├── bsp_pwm.h / .c         # TIM1 中心对齐 PWM 与门极使能分离驱动
│   ├── bsp_adc.h / .c         # ADC2 注入组相电流（2048 点零偏校准）+ 常规组 DMA
│   └── bsp_encoder.h / .c     # SPI1 16-bit 非阻塞寄存器直驱磁编码器
├── Addons/                    # 【进阶插件箱】所有模块均支持宏开关零开销裁剪
│   ├── Debug/                 # VOFA+ JustFloat 波形发送 (debug_vofa)
│   ├── Comp/                  # 一阶 LADRC、解耦前馈、两段折线死区、谐波/齿槽补偿槽位
│   ├── Calib/                 # 校准调度器、零位校准、RL 辨识、磁链辨识
│   └── Sensorless/            # 观测器调度层、磁链观测器、滑模观测器、无感启动与控制
├── Core/                      # STM32CubeMX 生成的 HAL 初始化与中断入口
├── docs/images/               # 机制对照实测图表
├── CMakeLists.txt             # ARM GCC + CMake 构建脚本
└── rookie_foc_framework.ioc   # STM32CubeMX 工程配置文件
```

---

## 硬件平台与外设分配

| 模块 | 外设 / 引脚 | 配置说明 |
| :--- | :--- | :--- |
| MCU | STM32G431RBT6 | 170 MHz（16 MHz HSE + PLL），开启硬件 FPU |
| 三相 PWM | TIM1 CH1/CH2/CH3 (`PC0 / PC1 / PC2`) | 中心对齐 20 kHz（ARR = 4250），CH4 内部触发 ADC2 |
| 门极使能 | `PB0` (A)、`PA1` (B)、`PA2` (C)、`PA0` (D 预留常关) | 驱动使能与 PWM 波形分离，停机/故障立即拉低 |
| 相电流采样 | ADC2 注入组 `PA6` (IA, IN3)、`PA4` (IC, IN17) | 5 mΩ 采样电阻 × 10 倍运放，20 kHz 同步采样，上电 2048 点零偏校准 |
| 母线电压等 | ADC2 常规组 6 通道 DMA（TIM2 1 kHz 触发） | `PC5` (IN11) 母线分压 100 kΩ / 4.7 kΩ，附温度与预留通道 |
| 磁编码器 | SPI1 (`PB3/PB4/PB5`) + 软件片选 `PB9` | 16-bit Mode 3，5.3125 MHz，非阻塞中断读取 |
| 波形串口 | USART3 (`PB10/PB11`) + DMA | `1,500,000 baud` 8N1，VOFA+ `JustFloat` 协议（500 Hz） |
| 状态指示灯 | `PC14` (绿)、`PC13` (蓝)、`PC15` (红) | 低电平点亮：绿=空闲，蓝=运行，绿+蓝=校准，红=故障 |

> 注：板载 `USART1`、`KEY1/KEY2`、`DRV_D_EN` 仅作硬件预留，当前固件未使用。

---

## 快速上手

### 1. 环境准备与编译

需要工具链：`arm-none-eabi-gcc`、`CMake >= 3.22`、`Ninja`（或 Make）以及烧录器（J-Link / ST-Link）。

```bash
# Release 全量构建（默认 FOC_PROFILE=3 完整发布版）
cmake -B build-release -DCMAKE_BUILD_TYPE=Release
cmake --build build-release

# 切换 1 档新手入门版（可直接改 App/motor_config.h，或通过编译参数覆盖）
cmake -B build-beginner -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_FLAGS="-DFOC_PROFILE=1"
cmake --build build-beginner
```

编译产物位于构建目录下的 `rookie_foc_framework.elf / .hex / .bin`。

### 2. 适配你的电机

只需打开 `App/motor_config.h`，修改第 1、2 节中的硬件与电机参数：
- **板级采样**：`SHUNT_RESISTANCE_OHM`、`CURRENT_AMP_GAIN`、`VBUS_R_HIGH_OHM / LOW_OHM` 及电流极性 `ADC_IA_SIGN / ADC_IC_SIGN`。
- **电机本体**：`MOTOR_POLE_PAIRS`、`MOTOR_ENCODER_SIGN`、`MOTOR_ELEC_ZERO_RAD`、`MOTOR_RS_OHM`、`MOTOR_LD_H`、`MOTOR_LQ_H`、`MOTOR_FLUX_WB`。
- 若未知电机参数，可在 `App/motor_config_adv.h` 中临时开启 `ENABLE_CALIB_ZERO` / `ENABLE_IDENTIFY_RL` / `ENABLE_IDENTIFY_FLUX`，自动辨识后回填。

### 3. Live Watch 调试与控制命令

烧录上电后等待绿灯常亮（代表 2048 点 ADC 零偏校准通过），在调试器 Live Watch 中修改以下全局变量即可控制：

| 变量名 | 取值 | 含义 |
| :--- | :--- | :--- |
| `cmd_mode` | `0` / `1` / `2` / `3` / `4` | `0` 开环电压、`1` 力矩闭环、`2` 速度闭环、`3` 位置闭环、`4` 真无感速度闭环 |
| `cmd_enable` | `APP_CMD_STOP (0)` | 正常停机并复位控制器 |
| `cmd_enable` | `APP_CMD_START (1)` | 按 `cmd_mode` 启动运行 |
| `cmd_enable` | `APP_CMD_CLEAR_FAULT (2)` | 清除故障锁存（需母线电压恢复正常） |
| `cmd_enable` | `3` / `4` / `5` / `6` | 启动校准任务：`3` 零位、`4` RL 辨识、`5` 磁链辨识、`6` 一键全套 |
| `motor.target_vel` | 浮点 (rpm) | 速度模式与无感模式目标转速（支持正反转，默认 `60.0f`） |
| `motor.target_iq` | 浮点 (A) | 力矩模式 q 轴目标电流（默认 `0.0f`） |
| `motor.target_pos` | 浮点 (rad) | 位置模式目标角度 |

### 4. VOFA+ 波形观测

串口连接 `USART3`（`1,500,000 baud`，`8N1`，协议选择 `JustFloat`），可通过 `App/motor_config.h` 中的 `VOFA_OBS_SHADOW_CH` 切换 3 套 8 通道布局：

- **`0`（默认 · 常规 FOC）**：`vel_ref, speed_rpm, target_iq, iq, id, target_pos, total_pos, vbus`
- **`1`（影子观测器对比）**：`true_elec, active_theta, active_err_deg, active_rpm, shadow_theta, shadow_err_deg, shadow_rpm, enc_rpm`
- **`2`（无感起动与调速诊断）**：`vel_ref, obs_rpm, enc_rpm, obs_err_deg, target_iq, iq, id, sl_state`

---

## 台架实测与机制 A/B 对照

测试平台：STM32G431RB + 24 V 母线 + 7 极对数 PMSM（`Rs ≈ 0.181 Ω`, `Ld ≈ 48.5 µH`, `Lq ≈ 73.3 µH`, `ψf ≈ 2.565 mWb`）。  
Release 构建全矩阵（`FOC_PROFILE = 1/2/3`、`ENABLE_SENSORLESS = 0`、通道 1 抽检）均 **0 error、0 warning**。

### 1. 发布版通道 0 终验摘要

| 测试工况（默认 `FOC_PROFILE_FULL` · 通道 0） | 实测结果 | 故障状态 |
| :--- | :--- | :--- |
| `+100 rpm` 真无感起动 | `0.614 s` 切入，后 150 ms 实轴转速 `85.39–134.28 rpm` | 零故障 |
| `-100 rpm` 真无感起动 | `0.584 s` 切入，后 150 ms 实轴同向转速 `85.33–132.56 rpm` | 零故障 |
| `±300 rpm` 真无感高速稳态 | 稳态 `|iq|` 峰值 `0.231 A`（正向）/ `0.217 A`（反向） | 零故障 |
| 有感速度闭环（`60 rpm` 给定） | 检查点实测 `59.66 rpm` | 零故障 |
| 有感位置闭环（`+0.35 rad` 步进） | 实测 `+0.3491 rad`（静差 `0.0009 rad`） | 零故障 |

### 2. 核心机制 A/B 对照实测（T01–T15）

| 机制模块 | 对照工况 | 关闭（基线） | 开启（定版） | 实测结论与适用边界 |
| :--- | :--- | :--- | :--- | :--- |
| 两段折线死区补偿 | 开环 `+20 rpm` / 无感 `±300 rpm` | 开环 THD `24.45%`；无感 SD `4.34 / 4.57 rpm` | 开环 THD **`3.12%`**；无感 SD **`2.77 / 3.02 rpm`** | 开环 5/7 次谐波降 76%–81%，过零平顶从 `13.87%` 降至 `0.67%` |
| 解耦 + 反电势前馈 | `240–250 rpm` 5 ms 力矩脉冲 / `±300 rpm` | `|Id|` 尖峰 `0.136 A`；`iq` 积分 `±0.608 V` | `|Id|` 尖峰 **`0.045 A`**；`iq` 积分 **`±0.048 V`** | 交叉耦合降 67%，稳态电流环积分负担降 92% |
| 测速 36 阶修正 | 有感 PI `+60 rpm` | `Iq` 36X `0.0856 A` | `Iq` 36X **`0.0137 A`** | `15→35 rpm` 淡入，`60 rpm` 下 36X 电流抖动降 84%（仅 PI 分支生效） |
| 齿槽转矩 LUT 前馈 | 有感 PI `±5 rpm` / `±1 rpm` | `±5 rpm` SD `6.70 / 7.24 rpm`；`±1 rpm` 爬行 | `±5 rpm` SD **`1.53 / 1.30 rpm`**；`±1 rpm` 匀速 | `14/24/48/84X` 速度阶次衰减 `92.7%–99.7%` |
| 经典 PI vs 一阶 LADRC | `±5 rpm` / `±200 rpm` / `+0.35 rad` | `±5 rpm` SD `7.58/8.09`；位置静差 `0.020 rad` | `±5 rpm` SD **`3.43/3.32`**；位置静差 **`0.000 rad`** | 低速抗扰与定位显著优于 PI；高速 `200 rpm` 高频 `Iq` 噪声略高于 PI |
| 在线直流偏置抑制 | 无感 `+200 / ±300 rpm`（注入 `−0.5 LSB`） | `1fe` `8.37 / 13.1 / 16.0 rpm` | `1fe` **`0.23 / 1.15 / 1.64 rpm`** | `±300 rpm` 估速 SD 从 `9.6/11.5` 压至 `2.8/3.2 rpm`，`u_dc` 收敛在 `±13 mV` |
| I/F 主动阻尼切入 | 无感 `±100 rpm` 各 5 次起动 | 150 ms `70–150 rpm` 通过率 `4/10` | 通过率 **`10/10`**（`0.584–0.614 s`） | 切入功角由 `15.9°–45.8°` 收敛至 `−6.8°~+13.4°`，全段零故障 |
| 无感低速 `Id` 偏置 | 无感 `+60 / ±100 / ±300 rpm` | `+60 rpm` 估速 SD `71.9 rpm`，`|Iq|` 峰 `2.22 A` | `+60 rpm` SD **`26.2 rpm`**，`|Iq|` 峰 **`0.27 A`** | `220→280 rpm` 淡出至 `0 A`；`±60 rpm` 为低速边界，建议 `≥ 80 rpm` 连续运行 |
| 离线自动参数辨识 | 零位（6 位）/ RL（5 位）/ 磁链（5 次） | — | RL CV `< 1.4%`；磁链 `2.573–2.578 mWb` | 零位 6/6 成功；未开编码器线性化时单电周期零位跨位极差约 `0.24 rad` |

### 3. 核心机制对照图表

> 将看板导出的 6 张 PNG 放入 `docs/images/` 目录后，下方图片会自动渲染：

| 两段折线死区补偿（T02） | 电流环解耦与反电势前馈（T03） |
| :---: | :---: |
| ![T02 死区补偿](docs/images/t02_deadtime_comp.png) | ![T03 解耦与反电势前馈](docs/images/t03_decouple_bemf.png) |

| 齿槽转矩 LUT 前馈（T06） | 经典 PI vs 一阶 LADRC（T07） |
| :---: | :---: |
| ![T06 齿槽 LUT](docs/images/t06_cogging_lut.png) | ![T07 PI vs LADRC](docs/images/t07_pi_vs_ladrc.png) |

| 在线直流偏置抑制（T10） | 无感 I/F 主动阻尼起动（T11） |
| :---: | :---: |
| ![T10 直流偏置抑制](docs/images/t10_dc_bias_suppression.png) | ![T11 I/F 主动阻尼](docs/images/t11_if_active_damping.png) |

---

## 新手阅读顺序建议

1. 将 `App/motor_config.h` 里的 `FOC_PROFILE` 改为 `1`，通读 `Core/Src/main.c` 了解 20 kHz / 1 kHz / 主循环三层节拍。
2. 精读 `FOC_Core/foc_math.c`、`FOC_Core/pid.c` 与 `FOC_Core/motor.c`，亲手在开环（`cmd_mode=0`）→ 力矩（`1`）→ 速度（`2`）→ 位置（`3`）依次点亮电机。
3. 切到 `FOC_PROFILE = 2`，阅读 `Addons/Comp/` 中的前馈解耦、死区补偿与一阶 LADRC，对比 VOFA+ 波形变化。
4. 切回 `FOC_PROFILE = 3`，阅读 `Addons/Sensorless/obs_flux.c` 与 `sensorless_ctrl.c`，体验真无感双向启动与调速。

---

## 安全提示

首次适配陌生电机或电源前，请务必使用带限流功能的直流稳压电源（建议先限流 2–3 A），确保电机空载固定牢靠，并先在 `cmd_mode = 0`（开环低压）验证三相线序与编码器读数正常后再切入闭环。