# rookie_foc_framework_v1

面向学习者的 STM32G474 单电机经典三环 FOC 框架（20 kHz 电流环 + 1 kHz 速度/位置环），兼顾教材级代码可读性与实板高性能补偿。

硬件平台：JF-探索者 V1.1 驱动板（STM32G474RBT6）+ VCE2755Q 磁编码器 + TYI-4008 云台电机。

---

## 一、新手第一遍只读这 6 个文件

1. `README.md` —— 模式规则、变量含义与上手步骤（本文档）
2. `APP/motor_config.h` —— 电机参数、控制增益、保护阈值与教学模式开关
3. `APP/app.c` —— 默认目标、启停命令分发、状态灯与 VOFA+ 波形上报
4. `FOC_Core/motor.c` —— FOC 20 kHz 快环与 1 kHz 慢环主流程
5. `FOC_Core/foc_math.c` —— Clarke、Park、反 Park 与 SVPWM 数学实现
6. `FOC_Core/pid.c` —— 带条件积分抗饱和的 PI 控制器

> 硬件采样时序（`BSP/`、`Core/`）、参数辨识（`Addons/Calib/`）与进阶补偿（`Addons/Comp/`）在理解主线后再按需深入。

---

## 二、补偿与辨识配置

在 `APP/motor_config.h` 中，`FOC_ENABLE_COMP` 和 `FOC_ENABLE_CALIB` 默认为 0。设置 `FOC_ENABLE_COMP=1` 可启用进阶补偿，包括可单独配置的六次电谐波 SOGI PIR。参数位于 `Addons/Comp/comp_config.h`。电流 PI 根据 Rs 与 Ld/Lq 分别计算离散 Z 域增益。

设置 `FOC_ENABLE_CALIB=1` 启用静态辨识。**必须先确认并设置 `MOTOR_POLE_PAIRS`，极对数未知时禁止运行辨识。**

---

## 三、控制模式、命令与观测速查表

上电初始化完成后系统默认处于 **待命态（绿灯，`motor.state == 0`）**，功率级关断。
通过调试器 Live Watch 修改 `cmd_mode`、`cmd_enable` 与对应目标变量即可驱动电机：

| 控制模式 (`cmd_mode`) | 有效用户输入 | 算法自动生成的参考 | 建议观察变量 | 注意事项 |
|---|---|---|---|---|
| `0`: 开环电压 (`OPENLOOP`) | `motor.openloop_rpm`、`motor.openloop_uq` | 积分生成 `elec_angle` | `elec_angle`, `uq`, `speed_rpm` | 不依赖编码器；修改 `target_speed` 无效 |
| `1`: 力矩/电流 (`TORQUE`) | `motor.target_iq` (进阶 `target_id`) | `iq_ref = clamp(target_iq)` | `iq_ref`, `iq`, `id` | 使能瞬间会先清零，运行后再给定电流 |
| `2`: 速度 (`SPEED`) | `motor.target_speed` (rpm) | 慢环生成 `speed_ref` → `iq_ref` | `speed_ref`, `speed_rpm`, `iq_ref`, `iq` | 修改 `target_iq` 不生效；启用 `FOC_ENABLE_COMP` 后自动叠加齿槽/摩擦前馈 |
| `3`: 位置 (`POSITION`) | `motor.target_pos` (rad) | 位置 P 生成 `speed_ref` → `iq_ref` | `target_pos`, `total_pos`, `speed_ref` | 使能瞬间自动锁定当前位置，防上电突跳 |

### 启停命令 (`cmd_enable`) 与状态灯

- `cmd_enable`: `0 = 停机`、`1 = 按 cmd_mode 启动`、`2 = 清除故障`、`3 = 静态参数辨识`
- **运行中修改 `cmd_mode` 不会热切换**，需先停机再切换模式重新启动；若输入非法模式值，系统会拒绝启动。
- **RGB 状态灯**：绿 = 待命 (`IDLE`)，蓝 = 运行 (`RUN`)，黄 = 参数辨识 (`CALIB`)，红 = 故障锁存 (`FAULT`)。
- **VOFA+ JustFloat 8 通道（USART1 2 Mbps）**：`[0] speed_ref`, `[1] speed_rpm`, `[2] iq_ref`, `[3] iq`, `[4] id`, `[5] elec_angle`, `[6] vbus`, `[7] temp_c`。

---

## 四、推荐渐进学习路线

1. **电压开环**：设为 `FOC_ENABLE_COMP = 0`，运行模式 `0`，核对 `elec_angle`、`mech_angle` 与极对数方向。
2. **坐标变换与调制**：对照教材框图精读 `FOC_Core/foc_math.c` 与 `Motor_FastLoop_20kHz()`。
3. **电流闭环**：运行模式 `1`，给小电流（如 `target_iq = 0.3f`）观察 `iq_ref` 与 `iq` 跟踪。
4. **速度与位置闭环**：运行模式 `2` / `3`，观察 `speed_ref` 斜坡与三环串级关系。
5. **静态参数辨识**：确认极对数且启用辨识后，在待命态下置 `cmd_enable = 3`，阅读 `Addons/Calib/` 理解电零位、Rs、Ld、Lq 辨识流程。
6. **切回满血模式做 A/B 对比**：将 `FOC_ENABLE_COMP` 设为 `1`，逐项对比死区、角度超前、解耦前馈与齿槽补偿带来的波形变化。

---

## 五、构建提示

- 本工程使用 **CMake + `arm-none-eabi-gcc`**（CLion 或命令行）管理全部自研源码目录（`APP/`、`BSP/`、`FOC_Core/`、`Addons/`、`Modules/`），新增源文件自动纳入编译。
- `.cproject`（STM32CubeIDE）默认只包含 `Core/` 与 `Drivers/`；如需在 CubeIDE 中编译，请在工程属性中将上述自研目录加入 Source Location 与 Include Paths。

## 六、模块与按键

- `Modules/Key` 处理按键，`Modules/Vofa` 上传遥测，USART1 DMA 仅用于 VOFA+ 发送。完整 CANopen、CAN、RS485、RingBuffer、SeqLock 和 UART 层保存在 `feat/v2-comm-base` 分支。v1 保留 CubeMX 外设配置。

| 按键 | 短按 | 长按 |
|---|---|---|
| KEY1 | 启停或清故障 | 空闲时申请静态辨识，需启用辨识 |
| KEY2 | 空闲时切换模式 | 请求停止 |

## 七、运行保护

- `FAULT_OVERSPEED`：机械转速绝对值超过 900 rpm，连续 15 ms 后锁存。
- `FAULT_STALL`：闭环中 dq 电流矢量幅值至少为电流上限的 85%，同时转速绝对值低于 15 rpm，连续 3000 ms 后锁存。
- NTC 原始码值过温判定独立于主循环温度缓存。未启用独立看门狗。
