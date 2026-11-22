# 开源机械臂/舵机驱动安全机制调研（2026-11-23）

> 目的：给 armd 的「堵转 + 硬件保护」需求做外部对照，避免漏掉会造成硬件损坏的保护项。
> 方法：两个独立 research agent 检索 GitHub / ROBOTIS e-Manual / ROS 文档（2026-11-22/23），
> 本文汇总其结论并与 armd v0.2.0（事故后首版）及 v0.3.0（本版）逐项对照。
> 相关：[`docs/INCIDENT-2026-11-22.md`](INCIDENT-2026-11-22.md)、[`docs/SAFETY-DESIGN.md`](SAFETY-DESIGN.md)。

## 1. 对照对象

| 项目 | 类型 | 与本案相关性 |
|---|---|---|
| [huggingface/lerobot](https://github.com/huggingface/lerobot)（v0.7.0 起 `SerialMotorsBus`，rustypot 后端） | 主从遥操作/数据集框架，Koch/SO-ARM100 事实标准 | 同款 XL330/XL430 + Koch v1.1，遥操作安全策略最直接参照 |
| [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100)、[jess-moss/koch-v1-1](https://github.com/jess-moss/koch-v1-1) | 硬件仓库 | 无驱动代码，硬件层面参照 |
| [ROBOTIS-GIT/dynamixel-sdk](https://github.com/ROBOTIS-GIT/dynamixel-sdk)、[dynamixel-workbench](https://github.com/ROBOTIS-GIT/dynamixel-workbench)、[open_manipulator](https://github.com/ROBOTIS-GIT/open_manipulator) | 官方 SDK/工具/ROS 机械臂 | 寄存器语义与控制表唯一权威来源 |
| [pollen-robotics/microduck robotd](https://github.com/pollen-robotics/microduck)、[rustypot](https://github.com/pollen-robotics/rustypot) | Rust 机器人守护进程/舵机库 | 守护进程安全分层（safety 独占 IO、deadman、启动审计）最接近 armd |
| ROS2 `ros2_control` / MoveIt | 通用机器人控制 | `joint_limits`（soft limits + k_velocity）、速度缩放、命令限幅 |

## 2. 能力对照矩阵

| 保护能力 | lerobot | ROBOTIS SDK/workbench | open_manipulator | microduck robotd | armd v0.2.0 | armd v0.3.0 |
|---|---|---|---|---|---|---|
| 堵转/限位保护 | 🟡 PR #4447 可选（电流+位置，整臂停，默认关） | ❌ | ❌ | 🟡 deadman 500ms 只清速度 | ✅ 逐电机 400ms 默认开 | ✅ +负载/电流维度 |
| 单电机故障隔离 | ❌ 一个 error 可能整次 read raise | ❌ 调用方处理 | ❌ | ❌ 全有或全无 sync read | ✅ `motor_errors` 逐电机 | ✅ |
| 硬件告警自动 torque off | ❌ 文档明确 "an alarm … does not raise" | ❌ | ❌ | ❌ | ❌（v0.2 只标记） | ✅（`torque_off_on_hardware_error`） |
| 串口 fd 生命周期 | ❌ PR #4695 仍存在 disable 失败跳过问题 | — | — | ✅ 单一 IO owner | ✅ close-before-open | ✅ |
| Reboot / clear_error RPC | ❌ | ✅ SDK 有 reboot/factory reset | ❌ | ✅ reboot 清 latch | ✅ v0.2 | ✅ + restore_safety |
| Bus Watchdog（98） | ❌ | ❌ | ❌ | ❌ | ❌ | ✅ 默认部署 2000ms |
| Shutdown(63) 审计/恢复 | 写死 52（见下） | ❌ | ❌ | ✅ 启动断言 shutdown=52 | ❌ | ✅ 审计 + `arm.restore_safety` |
| 温度保护 | ❌ 只读 telemetry | ❌ | ❌ | ❌ | ❌ | ✅ 55℃ 预警 / 65℃ torque off |
| 欠压保护 | ❌ | ❌ | ❌ | ❌ | ❌ | ✅ 按电机阈值 + 1s 持续 |
| 输出力矩/冲击上限 | 🟡 夹爪写 Max_Torque/Protection_Current（PR #1809） | ✅ PWM Limit / Goal PWM / Goal Current 寄存器 | ❌ | ✅ current_limit=1000 + Goal Current | ❌ | ✅ Goal PWM(100) 上限（RAM，自动重下发） |
| 单次目标增量限制 | 🟡 `max_relative_target`（teleop 层，默认 None） | ❌ | ❌ | ❌ | ❌ | ✅ `goal_max_delta`（部署 1600） |
| Profile 速度/加速度上限 | ❌（默认 0=无限） | ✅ 寄存器（默认 0=无限） | ❌ | ✅ profile 限制 | ❌ | ✅ `profile_velocity_limit` / `profile_acceleration_limit` |
| 软限位 | 标定 range 静默 clamp | — | MoveIt joint limits | — | ✅ Operating_Mode 感知 clamp+告警 | ✅ |
| E-stop | ❌ | ❌ | ❌ | ✅ deadman（仅停速度） | ❌ | ✅ `arm.estop`（torque off + 清目标） |
| 启动/退出 torque 策略 | ✅ 退出默认 disable torque（`disable_torque_on_disconnect=True`） | 析构写 torque=0 | — | ✅ 启动审计 | 🟡 重启不自动清 → v0.3 用 Bus Watchdog 覆盖崩溃场景 | ✅（Bus Watchdog + 文档化"退出不断扭"） |
| 首帧防突变 | ❌（#5324 首帧全速突跳） | ❌ | trajectory 规划 | — | 🟡 依赖客户端 | ✅ goal_max_delta + profile 上限 |
| 参考实现质量 | 生态默认并不安全，事故 PR 多 | 寄存器权威 | 只做位置控制 | 安全分层设计最好 | 已是稀缺能力 | 见 §3 |

图例：✅ 有且默认生效 / 🟡 有但有条件或可选 / ❌ 无。

## 3. 关键发现（直接改变设计的结论）

### 3.1 lerobot 生态的默认值并不安全

- `motors_bus.py` 明确：状态包里的 alarm（如 overload）**不会 raise**，只有 `definition.refuses(status)` 才报错 → 默认忽略硬件告警。
- `disable_torque_on_disconnect` 默认 True，但 `sync_write` 无回执，"lost packet goes unnoticed"；PR #4695 一台电机 disable 失败会跳过后续电机。
- teleop 的 `ensure_safe_goal_position`（等价于我们的 `goal_max_delta`）**默认 `max_relative_target=None` 不生效**；旧版 aloha 配置与 Trossen 文档强烈建议开 5°，说明"首帧/标定偏移导致全速猛冲"是真实事故模式（[lerobot#5324](https://github.com/huggingface/lerobot/issues/5324)）。
- 夹爪烧毁事故后（PR #1809），SO follower 每次连接硬写 `Max_Torque_Limit=50%`、`Protection_Current=250`、`Overload_Torque=25` → 说明**夹爪/末端执行器是烧毁高发点**，必须有扭矩/电流上限。
- 正在讨论的 stall 保护（PR #4447）用的是**电流 + 位置误差 + 持续时间**，触发后整臂停、默认关闭；我们的逐电机版本更细，但缺电流维度 → 本版补 `stall_current_ma`/`stall_load_pct`。

### 3.2 ROBOTIS 官方寄存器层面的硬件保护（v0.3.0 已用）

| 寄存器 | 地址/单位 | 默认 | 保护作用 |
|---|---|---|---|
| Shutdown(63) | EEPROM 1B | XL430=52(0x34: overload+electrical+overheat)，XL330=53(0x35: +input voltage) | 命中即清 Torque_Enable、输出 0，**只有 REBOOT 能恢复** |
| Bus Watchdog(98) | RAM 1B, 20ms 单位 1..127 | 0=关 | **仅在 Torque ON 时监控**；超时舵机停止、Goal 变只读、读回 0xFF；写 0 清错；v38+ |
| Hardware Error Status(70) | RAM 1B | 0 | 真正硬件错误位（0x01 电压/0x04 过温/0x08 编码器/0x10 电击/0x20 过载/0x80 alert） |
| Temperature Limit(31) | EEPROM ℃ | XL430=72 / XL330=70 | 到阈值触发 overheat（默认在 Shutdown 掩码内） |
| PWM Limit(36) / Goal PWM(100) | EEPROM/RAM | 885 / 不限 | **位置模式下唯一的硬件力矩/冲击上限**（XL430 无电流控制） |
| Profile Accel/Vel(108/112) | RAM | 0 = 无限 | 位置阶跃没有软启停（很多客户端不写 → 猛冲） |
| Current Limit(38)/Goal Current(102) | EEPROM/RAM | XL330 1750mA / ±limit | 仅模式 0/5 生效；XL430 不支持 |
| Reboot(0x08) | 指令 | — | 清 latched 硬件错误；RAM 复位（Torque=0、Goal 未定、98/108/112 复位），EEPROM 保留 |

**协议纠错（v0.2.0 的一个真 bug）**：状态包 ERROR 字段 bit7=Alert，低 7 位是**指令错误码**
（0x01 Result Fail / 0x02 Instruction / 0x03 CRC / 0x04 Data Range / 0x05 Data Length /
0x06 Data Limit / 0x07 Access），**不是**硬件错误位。v0.2.0 把低 4 位当硬件位解码，会把
"Data Limit Error 0x06"误判成"过热+编码器错误"并执行 gravity-drop 式 torque off。v0.3.0 修复：
bit7 才触发硬件保护并去读 70 拿真实原因；纯指令错误只记录日志/返回错误，不 torque off、不 latch。

### 3.3 守护进程安全分层

- microduck `robotd`：safety 独占唯一 IO 写句柄（borrow checker 强制）、deadman 500ms（只清速度，
  "stop is not limp"）、启动审计（return_delay/baud/pwm_slope/shutdown=52/current_limit=1000）、
  reboot 后等 500ms、EEPROM 写后 20ms。→ armd 借鉴：启动审计 + reboot 后重新下发输出/protocol 限制。
- `rustypot`：完整寄存器映射与错误枚举，无安全策略 → 我们保留自实现、补策略层。
- ROS2/MoveIt：`joint_limits`/`k_velocity` 按距离降速、`default_velocity_scaling_factor`、
  `enforce_command_limits` → armd 的软限位目前是"位置 clamp"，后续可做"接近限位降速"（未实现，P2）。

## 4. v0.3.0 据此补上的保护（本版已实现）

1. **状态错误分类修复** + 每次 alert 读 Hardware_Error_Status(70) 拿真实原因（避免误 torque off / 误导排障）。
2. **硬件错误自动 torque OFF**（可配 `torque_off_on_hardware_error`，默认开），并回退目标。
3. **Bus Watchdog 硬件失效保护**：连接/reboot/重新使能时武装，20ms 单位（部署 2000ms），
   慢轮询/长操作时 keepalive，检测 0xFF 后先 torque off、清错、回退目标、重新武装；`arm.reboot` 后重武装。
4. **Shutdown(63) 审计 + `arm.restore_safety`**：发现掩码缺 overload/electrical/overheat 位会告警；
   RPC 按型号恢复 XL430=52 / XL330=53，并把被调高的 Temperature Limit / Velocity Limit 恢复到官方默认。
5. **过温保护**：55℃ 预警事件、65℃ torque off（低于舵机自身 70/72℃ 阈值，提前动作）。
6. **欠压保护**：按电机配置阈值（XL430 12V→10.5V，XL330 5V→4.5V），持续 1s 触发 torque off。
7. **负载/电流维度堵转**：XL430 用 Present Load(%)、XL330 用 Present Current(mA)，
   与 `|goal-present|>tolerance` 联合判定，持续 `stall_timeout_ms` → torque off（补 lerobot PR#4447 的维度）。
8. **输出力矩/冲击上限**：`goal_pwm` → Goal PWM(100)（RAM，位置模式最终输出限制），
   连接/reboot/切模式/重新使能后自动重下发；`profile_velocity_limit`/`profile_acceleration_limit`
   防止客户端不设 profile（默认 0=无限速度）导致猛冲，并对客户端写入做上限夹紧。
9. **目标增量限制**：`goal_max_delta`（部署 1600 counts）防止标定/首帧类巨大跳变；客户端写 profile/goal-pwm 也受限。
10. **`arm.estop`**：一键全臂 torque off + 清目标（等价于 e-stop），并广播 `estop` 事件。

## 5. 尚未实现 / 有意不做的（P2，需真机/上层配合）

| 项 | 原因 / 建议 |
|---|---|
| 客户端陈旧心跳 → goal TTL | 位置保持是正常行为；teleop 自己已有 stale 帧保护。若未来有不可信客户端，可加 `goal_ttl_ms` 策略。 |
| 电流环 / Goal Current | XL430 不支持；XL330 仅在模式 0/5 生效，位置模式用 Goal PWM 更通用。 |
| Current Limit(38) EEPROM 写入 | 改 EEPROM 会改变最大保持力矩（肘部本就偏弱），先用 Goal PWM（RAM）+ 过载保护。 |
| 扩展模式(mode 4)位置限位 | 主臂多圈自由手，EEPROM 限位不适用；由上层标定范围约束。 |
| 软限位接近时降速（k_velocity） | 需要轨迹层支持，armd 只做 clamp；可后续按距离线性限制 goal 增量。 |
| 退出/断开时是否 torque off | 两种都有风险：断扭→自由落体；保持→远端着火风险。v0.3.0 保持"显式 RPC 才断扭"，Bus Watchdog 负责 daemon 崩溃场景。 |
| Factory Reset | 危险（ID→1、baud→57600、限位/模式/Shutdown 全复位），不暴露 RPC。 |
| Bus Watchdog 真实触发语义台架验证 | e-Manual 说明"停止 + Goal 只读 + 0 清错"，但"停止后 Torque 是否仍 1"未在真机验证；当前实现先 torque off 再处理，保守安全。 |
| 首帧从 present 起步 | 由 `goal_max_delta` + profile 上限覆盖；进一步可在 torque-on 时把 goal 初始化为 present（P2）。 |
| Fast Sync Read(0x8A) | fw 满足（XL430 v45+/XL330 v46+ 但本机 XL430 fw50、XL330 fw52/53），可提吞吐；非安全项。 |

## 6. 主要引用

- lerobot: [motors_bus.py](https://github.com/huggingface/lerobot/blob/main/src/lerobot/motors/motors_bus.py) ·
  [robots/utils.py `ensure_safe_goal_position`](https://github.com/huggingface/lerobot/blob/main/src/lerobot/robots/utils.py) ·
  [koch_follower](https://github.com/huggingface/lerobot/blob/main/src/lerobot/robots/koch_follower/koch_follower.py) ·
  [PR#1809 夹爪烧毁后保护](https://github.com/huggingface/lerobot/pull/1809) ·
  [PR#4447 stall 保护讨论](https://github.com/huggingface/lerobot/pull/4447) ·
  [issue#5324 首帧突跳](https://github.com/huggingface/lerobot/issues/5324)
- ROBOTIS: [XL430 控制表](https://emanual.robotis.com/docs/en/dxl/x/xl430-w250/) ·
  [XL330 控制表](https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/) ·
  [Bus Watchdog](https://emanual.robotis.com/docs/en/dxl/x/xl430-w250/#bus-watchdog98) ·
  [Shutdown](https://emanual.robotis.com/docs/en/dxl/x/xl430-w250/#shutdown63) ·
  [Protocol 2.0 状态包](https://emanual.robotis.com/docs/en/dxl/protocol2/) ·
  [dynamixel-sdk](https://github.com/ROBOTIS-GIT/dynamixel-sdk) ·
  [dynamixel-workbench](https://github.com/ROBOTIS-GIT/dynamixel-workbench)
- 守护进程: [microduck robotd](https://github.com/pollen-robotics/microduck) ·
  [rustypot](https://github.com/pollen-robotics/rustypot)
- ROS: [ros2_control joint_limiting](https://github.com/ros-controls/ros2_control/blob/master/hardware_interface/doc/joint_limiting.rst)
