# armd API 参考（v0.4.1，更新 2026-11-24）

Dynamixel 机械臂串口守护进程：独占串口总线，对上层提供 NDJSON RPC 与发布订阅；持有标定档案（profile）；内置安全层（堵转/软限位/单电机隔离，v0.3.0 增加硬件保护：Bus Watchdog、Shutdown 审计、过温/欠压/过载、输出限幅、E-stop）。v0.4.0 增加内置 Web 控制台/HTTP API：浏览器一键快速释放每条臂的 torque（fail-safe）；v0.4.1 起 token 完全可选（默认无鉴权、适合家庭/可信局域网，需要收紧时配置 web.token）。

> 完整 HTML 文档（含架构/安装/排障/示例）：`viking://resources/armd/armd.html`；
> 本机文档站 http://127.0.0.1:8790/ ｜局域网 http://air.my:8790/ ｜机器可读规范 `viking://resources/armd/api.json`

## 传输

- Unix socket：/tmp/armd.sock（macOS/Linux 本机；权限 0600）
- TCP：tcp://host:8771（下位机/网络场景，配置 listen 里开启）
- 帧格式：NDJSON：一行一个 JSON。请求/响应用 id 配对；推送帧带 event 字段、无 id。
- 鉴权：配置 token 后，客户端必须先发 hello 带 token，否则所有方法返回 unauthorized。
- JSON-RPC：兼容 JSON-RPC 2.0：请求带 "jsonrpc":"2.0" 时响应也带。

## 请求 / 响应示例

```json
{"id": 7, "method": "arm.state", "params": {"arm": "koch_v1_1:follower"}}
```

```json
{"id": 7, "result": {"seq": 123, "connected": true, "joints": {"1": 1511}, "deg": {"shoulder_pan": 43.24}, "torque": {"1": true}, "goals": {"1": 1511}, "stalls": {}, "motor_errors": {}, "safety": {"stall_protection": true, "stall_timeout_ms": 400, "stall_tolerance": 60, "auto_torque_off": true, "soft_limits": true, "stall_exclude_motors": [6], "torque_off_on_hardware_error": true, "max_temperature_c": 65.0, "temperature_warn_c": 55.0, "bus_watchdog_ms": 2000, "goal_max_delta": 1600, "goal_pwm": 800, "profile_velocity_limit": 300, "profile_acceleration_limit": 100, "stall_load_pct": 60.0, "stall_current_ma": 1400, "voltage_protection": true}, "health": {"1": {"voltage": 12.1, "temp": 31, "load_pct": 12.5}, "3": {"voltage": 5.1, "temp": 29, "current_ma": 180}}, "protections": {}, "shutdown": {"1": 52, "3": 53}, "bus_watchdog": {"1": 100, "3": 100}}}
```

错误响应：

```json
{"id": 7, "error": {"code": "no_such_arm", "message": "unknown arm 'x'"}}
```

## 方法总览

| 方法 | 说明 |
|---|---|
| `ping` | 健康检查。 |
| `hello` | 鉴权握手（配置了 token 时必需）。 |
| `info` | 守护进程信息。 |
| `arm.list` | 所有机械臂摘要：id/label/port/sim/motors/connected/hz/seq/error/profile_saved_at/motor_errors/stalls/protections/stats。 |
| `arm.state` | 读状态缓存，不占总线。deg 只在有 profile 时出现。v0.2.0 新增 velocity/goals/torque/limits/motor_errors/stalls/safety；v0.3.0 新增 health 电流/负载、protections/shutdown/bus_watchdog 与扩展 safety 摘要。 |
| `arm.read` | 立刻 sync_read 一次（占用总线），用于即时取值/标定采点。v0.2.0 起按电机返回硬件 error（errors），单电机故障不再整次失败。 |
| `arm.read_register` | 读任意控制表寄存器（小端有符号解析）。 |
| `arm.write_register` | 写任意寄存器（等舵机状态包确认）。Goal_Position(116) 依次过 Operating_Mode 软限位 → goal_max_delta 夹紧（clamped/warnings）；profile/goal_pwm 客户端写入受配置上限夹紧；latched 硬件错误下 Torque ON 被拒绝（需 arm.reboot）。 |
| `arm.sync_write` | 同步写多个舵机（广播式，不等回包）。Goal_Position(116) 同样过软限位 + goal_max_delta（clamped 为按电机对象，reject 模式整体拒绝并返回 soft_limit）；Torque ON 遇到 latched 硬件错误的电机会被跳过并在 warnings 中说明。 |
| `arm.torque` | 扭矩开关（写 Torque_Enable=64）。enable=true 时清除该电机 stall 标记与 protections，并重新武装 Bus Watchdog、重下发 Goal PWM/Profile 上限；latched 硬件错误下拒绝使能（warnings 提示 reboot）。 |
| `arm.torque_off` | 按电机 torque OFF 的便捷方法（等价 arm.torque enable=false，默认全部电机）。应急卸力矩用；E-stop 请用 arm.estop（额外清目标）。 |
| `arm.estop` | E-stop：对全部/指定电机立即 torque OFF + 清目标 + 清堵转标记，并发 event:"estop"。需上层显式重新使能（写目标 + arm.torque enable=true）。 |
| `arm.restore_safety` | 把 Shutdown(63) 恢复为官方默认保护掩码（XL430=0x34/52，XL330=0x35/53，要求 torque OFF，先自动 torque off）；若 Temperature Limit 被调高于官方默认（XL430 72/XL330 70）或 Velocity Limit 高于默认（265/1620/445）则一并恢复。EEPROM 写入，RPC 等待上限 3000ms。 |
| `arm.reboot` | 发 Dynamixel Reboot(0x08) 清除 latched 硬件错误（如 0x80 alert）；默认全部 motors。等待期间每 200ms 发 keepalive（防其它 torque ON 电机被 Bus Watchdog 误停）；重启后 RAM 复位：torque=false、goal 清空、重新读安全寄存器、重下发 Goal PWM/Profile 上限、重新武装 Bus Watchdog。等待最长 5s。 |
| `arm.clear_error` | 只清 armd 侧 motor_errors/stalls/protections 标记 + 读 Hardware_Error_Status(70)。若硬件仍报错（latched），warnings 会提示用 arm.reboot；不替代 reboot。 |
| `arm.sim.inject` | 仅仿真臂的故障注入：stall（顶住该电机）/ hardware_error（回 alert + HW overload 位，直到 reboot）/ no_response（完全不应答）/ transport_error（整条总线传输错误，模拟 USB 掉线，验证 fd 释放）/ overheat（温度 80℃）/ overload（负载 80%）/ undervoltage（电压 4.0V）/ bus_watchdog（98 回读 0xFF）/ servo_shutdown（舵机自己清 torque + 硬件错误）/ clear（清除全部注入）。真机臂返回 not_sim。 |
| `arm.ping` | 单舵机 ping，返回 model number。硬件 error 位会转 serial_error 并在 motor_errors 里标记该电机。 |
| `arm.set_rate` | 改轮询频率。 |
| `arm.reconnect` | 强制关串口再重开（排查用）。v0.2.0 保证先 close 旧 fd 再 open，不再出现 Device or resource busy。 |
| `arm.stats` | 计数器。v0.2.0 新增 stalls/torque_offs/opens/closes；v0.3.0 新增 protections。fd 不变量：connected 期间恰好 1 个 live 串口句柄，即 opens - closes == 1；worker 关闭/断线释放 fd 后二者相等。 |
| `arm.profile.get` | 读取标定档案。 |
| `arm.profile.set` | 校验并持久化档案（覆盖前自动留历史快照）。 |
| `arm.profile.history` | 历史快照列表（保留最近 20 份）。 |
| `arm.profile.restore` | 从历史快照恢复。 |
| `arm.profile.delete` | 删除档案。 |
| `arm.calibration.snapshot` | 标定采点用：当前 raw（按关节名）+角度+健康，不占总线。 |
| `sub.subscribe` | 订阅状态流。rate>=54 时直通每个轮询帧；更低频率按时间抽帧。 |
| `sub.unsubscribe` | 退订。 |
| `sub.rate` | 改订阅频率。 |

## 方法详情

### `ping`

健康检查。

返回：

```json
{
  "pong": "bool",
  "version": "str",
  "uptime_sec": "int"
}
```

### `hello`

鉴权握手（配置了 token 时必需）。

| 参数 | 类型 |
|---|---|
| `token` | str（可选） |

返回：

```json
{
  "ok": "bool",
  "auth_required": "bool",
  "version": "str"
}
```

### `info`

守护进程信息。

返回：

```json
{
  "version": "str",
  "uptime_sec": "int",
  "socket": "str",
  "arms": "[str]"
}
```

### `arm.list`

所有机械臂摘要：id/label/port/sim/motors/connected/hz/seq/error/profile_saved_at/motor_errors/stalls/protections/stats。

返回：

```json
{
  "[arm]": "见 arm.state",
  "additional": "每项含 motor_errors/stalls/protections 安全摘要"
}
```

### `arm.state`

读状态缓存，不占总线。deg 只在有 profile 时出现。v0.2.0 新增 velocity/goals/torque/limits/motor_errors/stalls/safety；v0.3.0 新增 health 电流/负载、protections/shutdown/bus_watchdog 与扩展 safety 摘要。

| 参数 | 类型 |
|---|---|
| `arm` | str |

返回：

```json
{
  "seq": "int",
  "ts": "int ms",
  "connected": "bool（单电机错误不影响，保持 true）",
  "joints": "{motor_id: raw}（多圈关节/主臂 mode 4 可超出 0..4095，如 6133 / -2889）",
  "velocity": "{motor_id: raw}（轮询窗口不含 velocity 时为空；多圈关节同样可超出 0..4095）",
  "deg": "{joint: deg}",
  "joint_names": "{motor_id: joint}",
  "health": "{motor_id: {voltage, temp, current_ma?（XL330，mA）, load_pct?（XL430，0.1%）}}",
  "hz": "float",
  "read_us": "int",
  "error": "str|null（仅整臂/传输层错误）",
  "motor_errors": "{motor_id: {code:int|null（状态包 ERROR 字节，0x80=alert）, hardware_bits:int|null（HW Error Status(70) 位）, names:[str]（硬件原因如 overload；无响应用 no_response）, message:str, ts:int, since_ms:int}}",
  "stalls": "{motor_id: {motor, reason, position, goal, stall_ms, ts, torque_off, action, reverted_goal}}",
  "protections": "{motor_id: {motor, reason, action:'torque_off'|'warn', torque_off:bool, value:object|null, ts:int}}（每电机保留最近一次硬件保护事件）",
  "shutdown": "{motor_id: int}（Shutdown(63) 掩码，读到时才出现；XL430=52/0x34，XL330=53/0x35）",
  "bus_watchdog": "{motor_id: int}（Bus Watchdog(98) 回读：0=关，1..127=启用，255=看门狗错误）",
  "torque": "{motor_id: bool}（已知才出现）",
  "limits": "{motor_id: {min, max}}（EEPROM；Max=48 4B、Min=52 4B，读到才出现）",
  "goals": "{motor_id: raw}（armd 最后接受的目标，软限位/goal_max_delta 后）",
  "safety": "{stall_protection, stall_timeout_ms, stall_tolerance, auto_torque_off, soft_limits, stall_exclude_motors, torque_off_on_hardware_error, max_temperature_c, temperature_warn_c, bus_watchdog_ms, goal_max_delta, voltage_protection, shutdown_audit, goal_pwm, profile_velocity_limit, profile_acceleration_limit, stall_load_pct, stall_current_ma}",
  "profile_saved_at": "int|null",
  "arm": "str",
  "port": "str",
  "sim": "bool",
  "poll_addr": "int",
  "motors": "[u8]"
}
```

### `arm.read`

立刻 sync_read 一次（占用总线），用于即时取值/标定采点。v0.2.0 起按电机返回硬件 error（errors），单电机故障不再整次失败。

| 参数 | 类型 |
|---|---|
| `arm` | str |
| `motors` | [u8]（可选） |
| `timeout_ms` | int（可选），默认 50 |

返回：

```json
{
  "positions": "{motor_id: raw}",
  "errors": "{motor_id: error_byte}"
}
```

### `arm.read_register`

读任意控制表寄存器（小端有符号解析）。

| 参数 | 类型 |
|---|---|
| `arm` | str |
| `motor` | u8 |
| `address` | u16 |
| `length` | u16 |

返回：

```json
{
  "data": "[u8]",
  "value": "int",
  "model": "int|null（预留）"
}
```

### `arm.write_register`

写任意寄存器（等舵机状态包确认）。Goal_Position(116) 依次过 Operating_Mode 软限位 → goal_max_delta 夹紧（clamped/warnings）；profile/goal_pwm 客户端写入受配置上限夹紧；latched 硬件错误下 Torque ON 被拒绝（需 arm.reboot）。

| 参数 | 类型 |
|---|---|
| `arm` | str |
| `motor` | u8 |
| `address` | u16 |
| `length` | u16 |
| `value` | int |

返回：

```json
{
  "ok": "bool",
  "applied": "int|null（Goal 写入时经软限位后的实际下发值）",
  "clamped": "{requested, applied, min, max}|null",
  "warnings": "[str]"
}
```

### `arm.sync_write`

同步写多个舵机（广播式，不等回包）。Goal_Position(116) 同样过软限位 + goal_max_delta（clamped 为按电机对象，reject 模式整体拒绝并返回 soft_limit）；Torque ON 遇到 latched 硬件错误的电机会被跳过并在 warnings 中说明。

| 参数 | 类型 |
|---|---|
| `arm` | str |
| `address` | u16 |
| `length` | u16 |
| `values` | {motor_id: value} |

返回：

```json
{
  "ok": "bool",
  "clamped": "{motor_id: {requested, applied, min, max}}",
  "warnings": "[str]",
  "torque": "{motor_id: bool}（写 Torque_Enable 时）"
}
```

### `arm.torque`

扭矩开关（写 Torque_Enable=64）。enable=true 时清除该电机 stall 标记与 protections，并重新武装 Bus Watchdog、重下发 Goal PWM/Profile 上限；latched 硬件错误下拒绝使能（warnings 提示 reboot）。

| 参数 | 类型 |
|---|---|
| `arm` | str |
| `enable` | bool |
| `motors` | [u8]（可选） |

返回：

```json
{
  "ok": "bool",
  "torque": "{motor_id: bool}"
}
```

### `arm.torque_off`

按电机 torque OFF 的便捷方法（等价 arm.torque enable=false，默认全部电机）。应急卸力矩用；E-stop 请用 arm.estop（额外清目标）。

| 参数 | 类型 |
|---|---|
| `arm` | str |
| `motors` | [u8]（可选） |

返回：

```json
{
  "ok": "bool",
  "torque": "{motor_id: bool}"
}
```

### `arm.estop`

E-stop：对全部/指定电机立即 torque OFF + 清目标 + 清堵转标记，并发 event:"estop"。需上层显式重新使能（写目标 + arm.torque enable=true）。

| 参数 | 类型 |
|---|---|
| `arm` | str |
| `motors` | [u8]（可选） |

返回：

```json
{
  "ok": "bool",
  "motors": "[u8]",
  "torque": "{motor_id: bool}"
}
```

### `arm.restore_safety`

把 Shutdown(63) 恢复为官方默认保护掩码（XL430=0x34/52，XL330=0x35/53，要求 torque OFF，先自动 torque off）；若 Temperature Limit 被调高于官方默认（XL430 72/XL330 70）或 Velocity Limit 高于默认（265/1620/445）则一并恢复。EEPROM 写入，RPC 等待上限 3000ms。

| 参数 | 类型 |
|---|---|
| `arm` | str |
| `motors` | [u8]（可选） |

返回：

```json
{
  "ok": "bool",
  "motors": "{motor_id: {model:int, model_name:str, shutdown:{old:int|null, new:int, ok:bool, error?:str}, temperature_limit?:{old:int, new:int, ok:bool}, velocity_limit?:{old:int, new:int, ok:bool}, ok:bool}}",
  "warnings": "[str]"
}
```

### `arm.reboot`

发 Dynamixel Reboot(0x08) 清除 latched 硬件错误（如 0x80 alert）；默认全部 motors。等待期间每 200ms 发 keepalive（防其它 torque ON 电机被 Bus Watchdog 误停）；重启后 RAM 复位：torque=false、goal 清空、重新读安全寄存器、重下发 Goal PWM/Profile 上限、重新武装 Bus Watchdog。等待最长 5s。

| 参数 | 类型 |
|---|---|
| `arm` | str |
| `motors` | [u8]（可选） |

返回：

```json
{
  "ok": "bool",
  "rebooted": "[u8]",
  "failed": "[u8]",
  "errors": "{motor_id: str}（Reboot 指令本身失败的电机）",
  "failures": "{motor_id: str}（重启后 ping 仍失败的原因）",
  "torque": "{motor_id: bool}",
  "limits": "{motor_id: {min, max}}",
  "warnings": "[str]"
}
```

### `arm.clear_error`

只清 armd 侧 motor_errors/stalls/protections 标记 + 读 Hardware_Error_Status(70)。若硬件仍报错（latched），warnings 会提示用 arm.reboot；不替代 reboot。

| 参数 | 类型 |
|---|---|
| `arm` | str |
| `motors` | [u8]（可选） |

返回：

```json
{
  "ok": "bool",
  "cleared": "[u8]",
  "hardware_error_status": "{motor_id: u8}",
  "warnings": "[str]"
}
```

### `arm.sim.inject`

仅仿真臂的故障注入：stall（顶住该电机）/ hardware_error（回 alert + HW overload 位，直到 reboot）/ no_response（完全不应答）/ transport_error（整条总线传输错误，模拟 USB 掉线，验证 fd 释放）/ overheat（温度 80℃）/ overload（负载 80%）/ undervoltage（电压 4.0V）/ bus_watchdog（98 回读 0xFF）/ servo_shutdown（舵机自己清 torque + 硬件错误）/ clear（清除全部注入）。真机臂返回 not_sim。

| 参数 | 类型 |
|---|---|
| `arm` | str |
| `kind` | str（stall|hardware_error|no_response|transport_error|overheat|overload|undervoltage|bus_watchdog|servo_shutdown|clear） |
| `motors` | [u8]（可选） |
| `enable` | bool（可选），默认 True |

返回：

```json
{
  "ok": "bool",
  "kind": "str",
  "motors": "[u8]",
  "enable": "bool",
  "sim": true
}
```

### `arm.ping`

单舵机 ping，返回 model number。硬件 error 位会转 serial_error 并在 motor_errors 里标记该电机。

| 参数 | 类型 |
|---|---|
| `arm` | str |
| `motor` | u8 |

返回：

```json
{
  "model": "int"
}
```

### `arm.set_rate`

改轮询频率。

| 参数 | 类型 |
|---|---|
| `arm` | str |
| `hz` | float (0.5~500) |

返回：

```json
{
  "ok": "bool",
  "hz": "float"
}
```

### `arm.reconnect`

强制关串口再重开（排查用）。v0.2.0 保证先 close 旧 fd 再 open，不再出现 Device or resource busy。

| 参数 | 类型 |
|---|---|
| `arm` | str |

返回：

```json
{
  "ok": "bool"
}
```

### `arm.stats`

计数器。v0.2.0 新增 stalls/torque_offs/opens/closes；v0.3.0 新增 protections。fd 不变量：connected 期间恰好 1 个 live 串口句柄，即 opens - closes == 1；worker 关闭/断线释放 fd 后二者相等。

| 参数 | 类型 |
|---|---|
| `arm` | str |

返回：

```json
{
  "polls": "int",
  "read_errors": "int",
  "writes": "int",
  "frames_published": "int",
  "frames_dropped": "int",
  "reconnects": "int",
  "urgent_queued": "int",
  "normal_queued": "int",
  "stalls": "int（堵转触发次数）",
  "torque_offs": "int（安全层自动/手动 torque off 次数）",
  "opens": "int（串口 open 次数）",
  "closes": "int（串口 close 次数）",
  "protections": "int（硬件保护事件次数，v0.3.0）"
}
```

### `arm.profile.get`

读取标定档案。

| 参数 | 类型 |
|---|---|
| `arm` | str |

返回：

```json
{
  "profile": "profile|null",
  "path": "str",
  "has_profile": "bool"
}
```

### `arm.profile.set`

校验并持久化档案（覆盖前自动留历史快照）。

| 参数 | 类型 |
|---|---|
| `arm` | str |
| `profile` | profile |

返回：

```json
{
  "profile": "profile",
  "path": "str"
}
```

### `arm.profile.history`

历史快照列表（保留最近 20 份）。

| 参数 | 类型 |
|---|---|
| `arm` | str |

返回：

```json
{
  "history": "[{name, savedAt}]",
  "dir": "str"
}
```

### `arm.profile.restore`

从历史快照恢复。

| 参数 | 类型 |
|---|---|
| `arm` | str |
| `name` | str |

返回：

```json
{
  "restored": "str",
  "profile": "profile"
}
```

### `arm.profile.delete`

删除档案。

| 参数 | 类型 |
|---|---|
| `arm` | str |

返回：

```json
{
  "deleted": "bool"
}
```

### `arm.calibration.snapshot`

标定采点用：当前 raw（按关节名）+角度+健康，不占总线。

| 参数 | 类型 |
|---|---|
| `arm` | str |

返回：

```json
{
  "raw": "{joint: raw}",
  "deg": "{joint: deg}",
  "seq": "int",
  "ts": "int",
  "connected": "bool",
  "health": "{motor_id: {voltage, temp}}"
}
```

### `sub.subscribe`

订阅状态流。rate>=54 时直通每个轮询帧；更低频率按时间抽帧。

| 参数 | 类型 |
|---|---|
| `arms` | [str]（可选） |
| `rate_hz` | float（可选），默认 60 |

返回：

```json
{
  "sub_id": "int",
  "rate_hz": "float",
  "arms": "[str]"
}
```

### `sub.unsubscribe`

退订。

| 参数 | 类型 |
|---|---|
| `sub_id` | int |

返回：

```json
{
  "ok": "bool"
}
```

### `sub.rate`

改订阅频率。

| 参数 | 类型 |
|---|---|
| `sub_id` | int |
| `rate_hz` | float |

返回：

```json
{
  "ok": "bool"
}
```

## 发布订阅事件

### `state`

周期状态帧。v0.2.0 增加 velocity/motor_errors/stalls/torque/limits/goals/safety；v0.3.0 增加 health.current_ma/load_pct、motor_errors.hardware_bits、protections/shutdown/bus_watchdog 与扩展 safety。

```json
{
  "event": "\"state\"",
  "sub": "int",
  "arm": "str",
  "seq": "int",
  "ts": "int ms",
  "connected": "bool",
  "hz": "float",
  "joints": "{motor_id: raw}",
  "velocity": "{motor_id: raw}",
  "deg": "{joint: deg}",
  "health": "{motor_id: {voltage, temp, current_ma?（XL330）, load_pct?（XL430）}}",
  "torque": "{motor_id: bool}",
  "limits": "{motor_id: {min, max}}",
  "goals": "{motor_id: raw}",
  "motor_errors": "{motor_id: {code, hardware_bits, names, message, ts, since_ms}}",
  "stalls": "{motor_id: {motor, reason, position, goal, stall_ms, ts, torque_off, action, reverted_goal}}",
  "safety": "{stall_protection, stall_timeout_ms, stall_tolerance, auto_torque_off, soft_limits, stall_exclude_motors, torque_off_on_hardware_error, max_temperature_c, temperature_warn_c, bus_watchdog_ms, goal_max_delta, voltage_protection, shutdown_audit, goal_pwm, profile_velocity_limit, profile_acceleration_limit, stall_load_pct, stall_current_ma}",
  "protections": "{motor_id: {motor, reason, action, torque_off, value, ts}}",
  "shutdown": "{motor_id: int（Shutdown(63) 掩码）}",
  "bus_watchdog": "{motor_id: int（0=关 / 1..127=启用 / 255=watchdog error）}"
}
```

### `arm`

连接状态变化事件（掉线/恢复）。单电机 error 不触发此事件。

```json
{
  "event": "\"arm\"",
  "sub": "int",
  "arm": "str",
  "connected": "bool",
  "error": "str|null",
  "ts": "int ms"
}
```

### `stall`

堵转/过载保护触发（每电机只发一次，重新使能/新目标/clear_error 后清除）。v0.3.0 的负载/电流维度过载以 protection(reason=overload) 事件上报。

```json
{
  "event": "\"stall\"",
  "sub": "int",
  "arm": "str",
  "motor": "u8",
  "reason": "\"stall\"",
  "position": "int raw（触发时位置）",
  "goal": "int raw（触发时的目标）",
  "stall_ms": "int",
  "torque_off": "bool",
  "action": "\"torque_off+goal_revert\" | \"goal_revert\"",
  "reverted_goal": "int（回退后的目标）",
  "ts": "int ms"
}
```

### `motor_error`

单电机硬件 error（状态包 alert）或连续无响应首次出现；不影响整臂 connected。v0.3.0 起 hardware_bits 给出硬件原因，names 不再笼统写 hardware_alert。

```json
{
  "event": "\"motor_error\"",
  "sub": "int",
  "arm": "str",
  "motor": "u8",
  "code": "u8|null（状态包 ERROR 字节；bit7=0x80 alert，低 7 位是指令错误码；null=连续无响应）",
  "names": "[str]（真实硬件原因如 overload/overheating/input_voltage；无响应用 no_response）",
  "message": "str",
  "ts": "int ms",
  "hardware_bits": "u8|null（Hardware_Error_Status(70) 硬件错误位，alert 时读取）"
}
```

### `motor_recovered`

该电机故障清除（重新读到数据 / reboot / clear_error 后）。

```json
{
  "event": "\"motor_recovered\"",
  "sub": "int",
  "arm": "str",
  "motor": "u8",
  "ts": "int ms"
}
```

### `protection`

v0.3.0 硬件保护事件（每电机同 reason 去重；temperature_warn 仅告警 torque_off=false）。

```json
{
  "event": "\"protection\"",
  "sub": "int",
  "arm": "str",
  "motor": "u8",
  "reason": "\"hardware_error\"|\"overheat\"|\"undervoltage\"|\"overload\"|\"bus_watchdog\"|\"servo_shutdown\"|\"temperature_warn\"（goal_delta 预留）",
  "action": "\"torque_off\"|\"warn\"",
  "torque_off": "bool",
  "value": "object|null（触发时观测值：temp/voltage/load_pct/current_ma/code 等）",
  "ts": "int ms"
}
```

### `estop`

E-stop（arm.estop）：全臂/指定电机 torque OFF + 清目标。

```json
{
  "event": "\"estop\"",
  "sub": "int",
  "arm": "str",
  "motors": "[u8]",
  "ts": "int ms"
}
```

## 安全层（堵转 / 软限位 / 故障隔离 / 硬件保护）

2026-11-22 事故：从臂肘部（motor 3）顶住机械限位持续输出力矩 → 舵机 latch hardware error 0x80 → v0.1.0 读失败/重连循环且串口 fd 未释放，Device or resource busy 永久无法恢复。v0.2.0 建立三道防线（堵转/软限位/单电机隔离+fd 生命周期）；v0.3.0 对照开源实现（详见 docs/SAFETY-RESEARCH.md）补齐硬件/固件层保护：Shutdown(63) 审计与恢复、Bus Watchdog(98)、过温/欠压/负载-电流过载、输出力矩/冲击上限、E-stop，并纠正状态包 ERROR 语义。目标：即使上层写错、daemon 卡住或进程崩溃，也不把舵机顶坏/烧坏。冻结规范见 docs/SAFETY-DESIGN.md。

### 四道防线（v0.3.0）

#### ① 堵转保护（v0.2.0，v0.3.0 增加负载/电流维度）

- 触发：每电机 StallTracker：|goal - present| > stall_tolerance(60) 且 |velocity| <= stall_velocity_epsilon(2) 且 torque_on，持续 stall_timeout_ms(400)；v0.3.0 另加负载/电流维度：XL430 Present Load(%) ≥ stall_load_pct（建议 60）或 XL330 Present Current(mA) ≥ stall_current_ma（建议 1400），且 |goal-present| > stall_tolerance，同样持续 stall_timeout_ms；stall_exclude_motors 里的电机跳过
- 动作：只对该电机：torque OFF（auto_torque_off=true 时，默认开）→ goal 回退到限位内侧 → state.stalls + stats.stalls + event:"stall"；同臂其他电机完全不受影响
- 观察/验收：arm.state.stalls / event:"stall"；arm.read_register(motor, 64, 1) 应读到 0；不会产生 hardware error；负载维度触发在 state.protections 里同样有记录
- 默认值：`stall_protection=true, stall_timeout_ms=400, stall_tolerance=60, stall_velocity_epsilon=2, auto_torque_off=true, stall_recover_margin=20, stall_exclude_motors=[]（shipped configs [6]）, stall_load_pct=0（部署 60）, stall_current_ma=0（部署 1400）`

#### ② 软限位（Operating_Mode 感知）

- 触发：写 Goal_Position(116) 且 soft_limits=true；生效范围由该电机 Operating_Mode(11) 决定
- 动作：位置模式(mode 3)/未知：夹到 0..4095，再按 EEPROM Min/Max Position Limit（Max=48 4B、Min=52 4B）夹到 [min+soft_limit_margin, max-soft_limit_margin]；扩展位置模式(mode 4，主臂)：只夹到 ±1,048,575，不套 EEPROM 限位。clamp 模式下发夹紧值 + clamped/warnings；reject 模式返回 soft_limit 不下发
- 观察/验收：mode 3 下写 5000 → applied=4095-margin 或 soft_limit；mode 4 允许负值/>4095 多圈目标；写成功后更新 goals 并清除该电机 stall 标记
- 默认值：`soft_limits=true, soft_limit_mode="clamp", soft_limit_margin=10`

#### ③ 单电机故障隔离 + 串口 fd 生命周期

- 触发：某舵机状态包 error 位非 0（v0.3.0 起只有 bit7=Alert 才算硬件错误）或连续 ≥10 次轮询无响应
- 动作：sync_read 按电机返回 {data, errors}；alert 电机读 Hardware_Error_Status(70) 得 hardware_bits，只写 motor_errors[id]；connected 保持 true、其他电机正常；恢复自动清除并 motor_recovered；Link 保证 open 前先 close、读失败 3 次先释放 fd 再重连，打开失败时 io=None
- 观察/验收：arm.list[].motor_errors / arm.state.motor_errors；fd 不变量：connected 期间 opens - closes == 1，断线释放后相等；sim.inject transport_error 验证释放路径
- 默认值：`无需配置；connected 语义见 arm.state.connected`

#### ④ 硬件/固件层保护（v0.3.0）

- 触发：状态包 alert(bit7=1) 且 Hardware_Error_Status(70) 非 0；温度/电压/负载越限；Bus Watchdog(98) 回读 0xFF；Shutdown(63) 掩码缺保护位；客户端写 Goal 突变或未设 profile/PWM 上限
- 动作：按项处理（见下方「保护原因」表）：该电机 torque OFF + goal 回退 + state.protections[id] + event:"protection"（temperature_warn 仅告警不 torque off）；Torque ON 遇 latched 硬件错误直接拒绝直到 reboot；Bus Watchdog 由 armd 每次轮询/keepalive 喂包，daemon 卡死时舵机自动停止；Shutdown 掩码启动审计 + arm.restore_safety 恢复；goal_pwm/profile 上限在连接/reboot/切模式/重新使能后自动重下发；arm.estop 全臂卸力矩
- 观察/验收：arm.state.protections / shutdown / bus_watchdog / health（current_ma 或 load_pct）与扩展 safety 摘要；event:"protection" / event:"estop"；arm.stats.protections
- 默认值：`torque_off_on_hardware_error=true, max_temperature_c=65, temperature_warn_c=55, min_voltage_v={}（部署见默认值表）, voltage_timeout_ms=1000, bus_watchdog_ms=0（部署 2000）, goal_max_delta=0（部署 1600）, shutdown_audit=true, goal_pwm=0（部署 follower 800 / leader 0）, profile_velocity_limit=0（部署 300）, profile_acceleration_limit=0（部署 100）`

### 保护原因（state.protections / event:"protection"）

| reason | 触发条件 | 动作 | value 示例 |
|---|---|---|---|
| `hardware_error` | 状态包 ERROR bit7=Alert（0x80）且 Hardware_Error_Status(70) 非 0；true 时 torque_off_on_hardware_error 生效 | torque_off + goal 回退；motor_errors[id].code=0x80、hardware_bits=70 的位、names 为真实硬件原因；屏蔽该电机 Torque ON 直到 arm.reboot | `{code:128}` |
| `overload` | XL430 load_pct ≥ stall_load_pct 或 XL330 current_ma ≥ stall_current_ma，且 |goal-present| > stall_tolerance，持续 stall_timeout_ms | torque_off + goal 回退（负载/电流维度的堵转保护） | `{load_pct, current_ma}` |
| `overheat` | temp ≥ max_temperature_c（默认 65℃，低于舵机自身 70/72℃ 阈值） | torque_off + goal 回退；温度回落到阈值-5℃ 后解除标记 | `{temp, limit_c}` |
| `temperature_warn` | temp ≥ temperature_warn_c（默认 55℃）且仍低于 max_temperature_c | 仅告警（torque_off=false），不改变扭矩 | `{temp, warn_c}` |
| `undervoltage` | voltage < min_voltage_v[id] 持续 voltage_timeout_ms（默认 1000ms） | torque_off + goal 回退 | `{voltage, min_voltage}` |
| `bus_watchdog` | Bus Watchdog(98) 回读 0xFF（daemon 卡死/总线中断后舵机已停止） | 先 torque_off、写 98=0 清错、goal 回退、重新武装配置值 | `{watchdog:"error"}` |
| `servo_shutdown` | 已标记硬件错误的电机，其 Torque_Enable 由 1 变为 0（舵机自身 Shutdown 掩码命中） | 记录保护事件（torque_off=false，舵机已自行卸力）；需查 70 + reboot/restore_safety | `{torque:0}` |
| `goal_delta（预留）` | 单次 Goal 相对 Present 变化超过 goal_max_delta | 当前实现通过 RPC warnings 夹紧并告警，不产生 protection 事件；reason 预留给客户端/后续版本 | `—` |
| `estop` | 调用 arm.estop | 专门发 event:"estop"（不写 protections）；全臂/指定电机 torque OFF + 清目标 + 清堵转标记 | `—` |

### 关键控制表寄存器（X 系列）

| 寄存器 | 地址/大小 | 默认 | 作用 |
|---|---|---|---|
| `Shutdown(63)` | EEPROM 1B | XL430=0x34(52)；XL330=0x35(53) | 命中硬件错误即清 Torque_Enable、输出 0，只有 REBOOT 能恢复；armd 启动审计 + arm.restore_safety 恢复 |
| `Bus Watchdog(98)` | RAM 1B，20ms 单位 | 0=关；1..127=启用；0xFF=看门狗错误 | 仅 TorqueEnable=1 时监控；armd 每次轮询/keepalive 喂指令，daemon 崩溃/卡死时舵机自动停止；写 0 清错；部署 2000ms（→100） |
| `Hardware Error Status(70)` | RAM 1B | 0 | 真正的硬件错误位：0x01 电压 / 0x04 过温 / 0x08 编码器(仅 XL430) / 0x10 电击 / 0x20 过载 / 0x80 alert |
| `Temperature Limit(31)` | EEPROM 1B（℃） | XL430 72；XL330 70 | 到阈值触发 overheat（默认在 Shutdown 掩码内）；arm.restore_safety 不允许把它调高 |
| `Max/Min Position Limit(48/52)` | EEPROM 各 4B | 单圈 0..4095 | v0.2.0 文档写成 48/4 窗口（48+50）是 bug；X 系列 Min 在地址 52，两者各 4B；软限位 mode 3 使用 |
| `PWM Limit(36) / Goal PWM(100)` | EEPROM 2B / RAM 2B | 885 / 不限 | 位置模式下唯一的硬件力矩/冲击上限（XL430 无电流控制）；armd 用 goal_pwm 夹紧客户端写入并在连接/reboot/切模式/重新使能后重下发 |
| `Profile Acceleration(108) / Velocity(112)` | RAM 4B | 0 = 无限 | 位置阶跃没有软启停；armd 用 profile_*_limit 防止客户端不设 profile 时全速猛冲，并夹紧客户端写入 |
| `Current Limit(38) / Goal Current(102)` | EEPROM/RAM 2B | XL330 1750mA / ±limit | 仅 XL330 且模式 0/5 生效；XL430 不支持；位置模式用 Goal PWM 更通用 |
| `Present Load(126) XL430 / Present Current(126) XL330` | RAM 2B | 0.1% / mA | 负载/电流维度保护 + state.health.load_pct/current_ma |
| `Operating_Mode(11)` | RAM 1B | 位置 3 / 扩展位置 4 | 软限位范围选择（mode 3: 0..4095+EEPROM；mode 4: ±1,048,575） |
| `Reboot(0x08)` | 指令 | — | 清 latched 硬件错误；RAM 复位（Torque=0、Goal 未定、98/108/112 复位），EEPROM 保留 |

### 恢复流程

#### latched 硬件错误（状态包 0x80 alert）恢复

1. arm.list / arm.state 确认 motor_errors[id].code=128(0x80)、hardware_bits 给出真实原因（如 32=overload）、names 如 ["overload"]；connected 仍应为 true
2. 若 torque_off_on_hardware_error=true（默认）该电机已 torque OFF + goal 回退，Torque ON 会被拒绝
3. 排查机械卡死/限位/负载/供电/温度等外部原因（health 有电压/温度/电流或负载）
4. arm.reboot(motors=[该电机]) 清除 latched 错误（最长 5s；成功后 torque=false、自动重新读安全寄存器/重下发输出限制/重新武装 Bus Watchdog）
5. 若 Shutdown(63) 掩码被改坏（启动日志会告警），用 arm.restore_safety 恢复官方默认（XL430 52 / XL330 53）
6. 确认 motor_errors 已空后，给安全新目标并 arm.torque(enable=true)，或 arm.estop 之后重新使能

#### 过温 / 欠压恢复

1. arm.state.protections[id].reason=overheat/undervoltage，value 里有 temp/limit_c 或 voltage/min_voltage；health 有实时值
2. 过温：停止动作、检查散热/负载，等温度回落到 max_temperature_c-5℃ 以下（55~65℃ 之间只会发 temperature_warn，不 torque off）
3. 欠压：检查电源/线缆/电池；电压恢复并稳定后重新使能
4. 排查后 arm.torque(enable=true) 重新使能（protections 标记在重新使能时清除），再给目标

#### Bus Watchdog 触发 / daemon 卡死恢复

1. arm.state.bus_watchdog[id]==255(0xFF) 或 event:"protection" reason=bus_watchdog；舵机已停止输出
2. armd 会自动：该电机 torque OFF → 写 98=0 清错 → goal 回退 → 重新武装配置值
3. 确认 armd 进程健康（若 daemon 卡死/崩溃，重启后自动重连并重新武装；崩溃期间舵机由看门狗兜底停止）
4. 检查 bus_watchdog_ms 与轮询/长操作（如 reboot 期间每 200ms keepalive），避免配置过小误触发（建议 1000~2000）
5. 重新 arm.torque(enable=true) 恢复；Bus Watchdog 在 TorqueEnable=1 时生效

#### servo_shutdown（舵机自己 torque 1→0）

1. arm.state.protections[id].reason=servo_shutdown 且 motor_errors 有该电机；说明 Shutdown(63) 掩码内某个硬件错误命中，舵机已自行卸力
2. 按 latched 硬件错误流程处理：读 motor_errors.hardware_bits 定位原因 → 排除外部故障
3. arm.reboot 或断电清除后，若怀疑掩码被改坏用 arm.restore_safety 恢复默认保护
4. 确认后重新使能

#### E-stop（arm.estop）恢复

1. arm.estop 后该臂/指定电机 torque=false、goals 清空、stall 标记清除，并收到 event:"estop"
2. 排查触发原因；E-stop 是显式动作，不会自动恢复（这是安全语义）
3. 按需给安全目标（会先过软限位 + goal_max_delta）后 arm.torque(enable=true)；重新使能时自动重武装 Bus Watchdog 并重下发输出限制

#### 状态包指令错误（Data Range/Length/Limit 等）不要当硬件故障

1. 状态包 ERROR 低 7 位是指令错误码（如 0x04 data_range_error / 0x06 data_limit_error），RPC 返回 serial_error，但不会 torque off、不会标记 hardware_bits
2. 检查写入的地址/长度/值范围（如 EEPROM 写入需要 Torque OFF、Goal 目标超过软限位在 reject 模式返回 soft_limit）
3. 不要因为指令错误去 arm.reboot（无意义）；只有状态包 bit7=Alert 或 Hardware_Error_Status(70) 非 0 才是硬件错误

#### 串口 Device or resource busy / fd 泄漏（v0.1.0 事故根因）

1. v0.1.0 中读失败后旧 fd 不释放、再次 open 永远 EBUSY。升级 v0.2.0+ 后已修：Link 保证 open 前先 close，读失败 3 次先释放 fd 再重连
2. 现场处置：升级 armd → arm.reconnect（先 close 再 open）→ 仍 busy 用 lsof /dev/cu.usbmodem* 确认没有其它进程占用（zeropose 直连等）
3. 设备节点消失/仅剩旧 fd：unplug 后重新插上，armd 会自动重连；fd 不变量：connected 期间 opens - closes == 1，断线释放后相等
4. 与硬件错误区分：busy 是主机侧 fd/独占问题；状态包 0x80/HW Status 非 0 才是舵机硬件 latch

### 状态包 ERROR 与 Hardware_Error_Status(70) 位

| 位 | 名称 | 含义 |
|---|---|---|
| `状态包 ERROR bit7=0x80` | `hardware_alert（alert）` | 有 latched 硬件错误；触发硬件保护前先读 Hardware_Error_Status(70) 拿真实原因 |
| `状态包 ERROR 低 7 位` | `指令错误码（不是硬件位！）` | 0x01 result_fail / 0x02 instruction_error / 0x03 crc_error / 0x04 data_range_error / 0x05 data_length_error / 0x06 data_limit_error / 0x07 access_error；只返回错误/记日志，不标记硬件错误、不 torque off（v0.2.0 误当硬件位的 bug 已修） |
| `HW Status 0x80` | `hardware_alert` | 硬件告警汇总位 |
| `HW Status 0x20` | `overload` | 过载（堵转/顶住限位典型原因；事故中的 latched 0x80 实际原因） |
| `HW Status 0x10` | `electrical_shock` | 电气冲击 |
| `HW Status 0x08` | `motor_encoder` | 电机/编码器异常（仅 XL430） |
| `HW Status 0x04` | `overheating` | 过温 |
| `HW Status 0x01` | `input_voltage` | 输入电压异常 |

### 安全配置默认值

| 配置项 | 默认 | 含义 |
|---|---|---|
| `stall_protection` | `true` | 堵转保护总开关 |
| `stall_timeout_ms` | `400` | 堵转/过载条件持续多久触发（建议 300–500） |
| `stall_tolerance` | `60` | |Goal-Present| 偏差阈值（counts） |
| `stall_velocity_epsilon` | `2` | 视为静止的 |Present_Velocity| 阈值 |
| `auto_torque_off` | `true` | 堵转触发时自动 torque OFF 该电机 |
| `stall_recover_margin` | `20` | 堵转回退目标离 EEPROM 限位内侧的余量（counts） |
| `stall_exclude_motors` | `[]（shipped configs: [6]）` | 不参与堵转自动保护的电机（夹爪夹住物体时 Goal-Present 长期有偏差属正常） |
| `stall_load_pct` | `0（部署 60）` | XL430 Present Load(%) 过载阈值；0=关 |
| `stall_current_ma` | `0（部署 1400）` | XL330 Present Current(mA) 过载阈值；0=关 |
| `temperature_warn_c` | `55.0` | 温度预警阈值（℃），只发 protection 警告不 torque off；0=关 |
| `max_temperature_c` | `65.0` | 主动过温保护：≥ 该值 torque OFF（低于舵机自身 70/72℃）；0=关 |
| `min_voltage_v` | `{}（部署：leader 全 4.5；follower 1/2=10.5，3–6=4.5）` | 按电机欠压阈值(V)；空=关 |
| `voltage_timeout_ms` | `1000` | 电压低于阈值持续多久触发欠压保护（ms） |
| `bus_watchdog_ms` | `0（部署 2000）` | Bus Watchdog(98) 超时（20ms 取整 1..127，2000ms→100）；daemon 卡死/崩溃时舵机自动停止；建议 1000~2000 |
| `goal_max_delta` | `0（部署 1600）` | 单次 Goal 相对 Present 最大变化（counts），超限夹紧+告警，防标定/首帧猛冲；0=关 |
| `goal_pwm` | `0（部署：follower 800 / leader 0）` | Goal PWM(100) 上限（0..885），位置模式最终输出力矩/冲击上限；RAM，连接/reboot/切模式/重新使能后自动重下发；0=关 |
| `profile_velocity_limit` | `0（部署 300）` | Profile Velocity(112) 上限（0.229 rev/min）；客户端写 0/超限时夹紧；0=关 |
| `profile_acceleration_limit` | `0（部署 100）` | Profile Acceleration(108) 上限（214.577 rev/min²）；同上；0=关 |
| `torque_off_on_hardware_error` | `true` | 任一电机出现 latched 硬件错误（alert）→ 该电机 torque OFF + goal 回退，屏蔽 Torque ON 直到 reboot |
| `shutdown_audit` | `true` | 连接时审计 Shutdown(63)，缺 overload/electrical shock/overheat 位则告警；修复用 arm.restore_safety |
| `soft_limits` | `true` | 写 Goal_Position 时做软限位（按 Operating_Mode 生效） |
| `soft_limit_mode` | `"clamp"` | clamp=夹紧+警告；reject=返回 soft_limit 错误 |
| `soft_limit_margin` | `10` | 软限位内侧余量（counts） |

### 注意事项

- 状态包 ERROR 语义（v0.3.0 纠错）：bit7=Alert 才是硬件错误；低 7 位是指令错误码（0x01..0x07，如 data_range_error/data_limit_error），只记日志/返回 serial_error，绝不 torque off、不标记硬件错误。真实硬件原因读 Hardware_Error_Status(70)，写入 motor_errors[id].hardware_bits，names 反映原因（如 overload），code 仍是状态包 ERROR 字节（0x80）。
- 软限位按 Operating_Mode(11) 生效：位置模式(3) 用 EEPROM Min/Max 且绝对 0..4095；扩展位置模式(4) 只做 ±1,048,575 绝对范围，不套 EEPROM 限位（主臂真实电机是 mode 4）。worker 连接时读 Operating_Mode，每秒刷新并跟踪对 addr 11 的写入（遥操作启动时会把从臂切到 3）。
- EEPROM 位置限位地址纠错：X 系列 Max Position Limit 是地址 48（4B），Min Position Limit 是地址 52（4B）——v0.2.0 文档写成 48/4 窗口（48+50）是 bug，v0.3.0 已修正（读取 48/4 与 52/4 两次）。
- 多圈关节（主臂 mode 4）的 state.joints / state.velocity / goals 可以超出 0..4095（实测 pan 6133、roll -2889），这是正常的多圈位置，不是坏值。
- Bus Watchdog(98) 仅在 TorqueEnable=1 时监控：armd 每次轮询/keepalive 喂指令（慢轮询时也发）；arm.reboot 等待期间每 200ms keepalive，防止其它 torque ON 电机被误停；daemon 崩溃/卡死时舵机自动停止（这是进程级兜底，不依赖 armd 存活）。
- 健康轮询（1s）：144 读电压/温度 + 126 按型号读电流(XL330, mA)或负载(XL430, 0.1%)；即使 monitor=false，只要配置了 max_temperature_c>0 或 min_voltage_v 非空也会启用（保护需要）。
- Goal 写入保护顺序：Operating_Mode 软限位 → goal_max_delta 夹紧 → 下发；profile/goal_pwm 客户端写入也受上限夹紧（warnings 说明）。Goal PWM/Profile 是 RAM 寄存器，reboot/切模式后丢失，armd 在连接/reboot/切模式/重新使能后自动重下发。
- latched 硬件错误（典型状态包 0x80）不会因重连或 clear_error 自动清除，必须 arm.reboot 或物理断电；arm.clear_error 只清 armd 侧标记并读 70 验证，仍有错误时 warnings 提示 reboot。
- Shipped configs（configs/koch*.json）已显式写部署推荐值：bus_watchdog_ms=2000、max_temperature_c=65、temperature_warn_c=55、goal_max_delta=1600、torque_off_on_hardware_error=true、shutdown_audit=true、stall_load_pct=60、stall_current_ma=1400、profile_velocity_limit=300、profile_acceleration_limit=100、goal_pwm=800(follower)/0(leader)、min_voltage_v 按 12V/5V 电机分档。代码默认值更保守（均为 0/关），部署配置是推荐值。
- fd 不变量：connected 期间恰好有 1 个 live 串口句柄，即 stats.opens - stats.closes == 1；worker 关闭/断线释放 fd 后两者相等。


## Web 控制台（快速释放 torque）

v0.4.0 起 armd 进程内直接提供极简 HTTP 服务 + 单页控制台，核心目标是安全地「一键快速释放每条机械臂的 torque」（fail-safe 动作），并提供 E-stop。v0.4.1 起 token 完全可选：未配置 web.token 时 /api/* 无需鉴权（页面不会弹 token 框），适合家庭/可信局域网；需要收紧时配置 web.token。页面与接口全部编进二进制：不引入 HTTP 框架、无外部资源/CDN，离线局域网可用；动作经进程内 dispatch（Daemon::web_call）复用 Unix socket RPC 的 arm.torque / arm.estop 语义与安全层，不存在第二套控制逻辑。默认只监听 127.0.0.1:8791 且只允许释放（allow_enable=false）；非 loopback 监听且未配置 token 时仍会启动，仅打印安全 WARNING。完整使用说明见 docs/WEB-CONTROL.md。

### 快速开始

#### 1. 配置（~/.config/armd/config.json 顶层）

```
{
  "socket": "/tmp/armd.sock",
  "web": {
    "listen": "127.0.0.1:8791",
    "token": null,
    "allow_enable": false
  },
  "arms": [ ... ]
}
```

#### 2. 重启 armd，确认 Web 已启动

```
launchctl kickstart -k gui/$(id -u)/com.armd   # air.my
tail -5 /tmp/armd.log
# [armd] Web 控制台: http://127.0.0.1:8791/ · 无 token 鉴权（LAN 可直接访问） · allow_enable=false
curl -s http://127.0.0.1:8791/api/health
# {"ok":true,"service":"armd","version":"0.4.1","ts":...}
```

#### 3. 浏览器打开控制台

```
# 本机：http://127.0.0.1:8791/ （/index.html、/armd-web 等价）
# LAN/手机（air.my）：listen 改成 0.0.0.0:8791 即可，token 可选 → http://air.my:8791/
# 默认无 token：打开即用、页面不会弹 token 框；需要收紧时再配置 web.token
# 页面每 1~2s 轮询 /api/status，主按钮=释放 torque
```

### 配置（config 顶层 web 块）

| 配置项 | 默认值 | 说明 |
|---|---|---|
| `web.listen` | `"127.0.0.1:8791"` | HTTP 监听地址（host:port，IPv6 用 [::1]:8791）。web 字段缺省 = 不启动 Web（daemon 其余功能不受影响）。 |
| `web.token` | `null` | API 访问令牌，**完全可选**（默认 null = 不鉴权；未配置时同 LAN 任何设备都能打开页面并释放 torque，适合家庭/可信局域网，页面不会弹 token 框）。设置后所有 /api/* 需鉴权（Authorization: Bearer / X-Armd-Token / ?token=）。生成：openssl rand -hex 24。 |
| `web.allow_enable` | `false` | 是否允许 HTTP API 重新使能 torque（/api/.../torque/on）。默认关闭：Web 只能做释放/急停这类 fail-safe 动作，重新上力矩必须走 Unix socket/CLI。 |

### HTTP API

请求/响应均为 JSON；成功统一带 `"ok":true`，错误统一 `{"ok":false,"error":{"code","message"}}`。不支持 `sub.*` 订阅；HTTP 与 Unix socket RPC 可同时使用；arm id 含 `:` 时客户端必须 URL-encode（`%3A`）。

| 方法 | 路径 | 鉴权 | 请求体 | 成功响应 | 说明 |
|---|---|---|---|---|---|
| `GET` | `/、/index.html、/armd-web` | 不需要 | `—` | `单页 HTML（text/html; charset=utf-8）` | 内置控制台页面（含内联 CSS/JS，无外部资源）。 |
| `GET` | `/api/health` | 可选* | `—` | `{"ok":true,"service":"armd","version":"0.4.1","ts":<ms>}` | 健康检查。 |
| `GET` | `/api/status` | 可选* | `—` | `{"ok":true,"service":"armd","ts":<ms>,"version":"0.4.1","uptime_sec":<int>,"token_required":<bool>,"allow_enable":<bool>,"listen":"<addr>","arms":[…]（与 arm.list/arm.state 同源）}` | 所有臂状态快照（id/connected/hz/torque/motor_errors/stalls/protections/safety/stats 等）。 v0.4.1 新增响应字段 token_required（服务端是否配置 web.token；页面据此隐藏 token 输入 UI）。 |
| `POST` | `/api/arms/{arm}/torque/off` | 可选* | `可选 {"motors":[1,2]}（缺省=全部电机）` | `{"ok":true,"arm":"<id>","enable":false,"motors":[<实际释放的 motors>],"result":<arm.torque RPC 结果>,"elapsed_ms":<int>}` | 释放 torque（fail-safe，立即经该臂 urgent 队列执行，无需二次确认）。arm id 含 : 时客户端必须 URL-encode（%3A）。 |
| `POST` | `/api/arms/{arm}/torque/on` | 可选* | `可选 {"motors":[…]}` | `同 off（enable:true）；allow_enable=false 时 HTTP 403 forbidden，不执行任何动作` | 重新使能 torque（受 allow_enable 限制；会清 stall/protections、重武装 Bus Watchdog、重下发输出限制）。 |
| `POST` | `/api/torque/off` | 可选* | `{"arm":"<id>","motors":[…]?}` | `同 /api/arms/{arm}/torque/off` | curl/脚本便利别名。 |
| `POST` | `/api/torque/on` | 可选* | `{"arm":"<id>","motors":[…]?}` | `同 on（受 allow_enable 限制）` | curl/脚本便利别名；默认 403。 |
| `POST` | `/api/estop` | 可选* | `可选 {"arms":["<id>",…]}（缺省=全部臂）` | `{"ok":true,"results":{"<arm>":{"ok":true,"result":<arm.estop RPC 结果>} 或 {"ok":false,"error":{…}}},"elapsed_ms":<int>}` | E-stop：torque OFF + 清目标 + 清堵转标记，发 estop 事件；不会自动恢复。 |
| `OPTIONS` | `任意路径` | 不需要 | `—` | `204 No Content（CORS 预检）` | 预检请求。 |

\* 默认无 token、无需鉴权（页面不会弹 token 框）；配置非空 `web.token` 后所有 `/api/*` 需要鉴权，页面 `GET /` 仍不需要 token。

### 鉴权 / CORS / 限额

默认无 token，所有 /api/* 无需鉴权（页面不会弹 token 框；页面用 GET /api/status 的 token_required 字段判断是否显示 token 输入 UI）。设置非空 web.token 后，所有 /api/* 需要鉴权；页面 GET / 始终不需要 token。

- `Authorization: Bearer <token>`
- `X-Armd-Token: <token>`
- `?token=<token>（会进 shell history/访问日志，仅临时调试用）`

失败 → HTTP 401 {"ok":false,"error":{"code":"unauthorized","message":"..."}}；token 比较为常量时间比较。

> token 可选（v0.4.1）：非 loopback 监听（如 0.0.0.0:8791）且未配置 token 时 armd 仍会启动 Web，只在启动日志打印安全 WARNING——同一局域网内任何设备都可访问页面并释放 torque（仅 fail-safe 方向，allow_enable=false 不能上力矩）。适合家庭/可信网络；需要收紧时配置非空 token（openssl rand -hex 24）。

生成 token：

```bash
openssl rand -hex 24
```

CORS：允许任意 Origin（Access-Control-Allow-Origin: *）；允许方法 GET, POST, OPTIONS；允许头 Content-Type, Authorization, X-Armd-Token；OPTIONS 预检返回 204。

| 项目 | 限制 |
|---|---|
| `请求体` | JSON（可空），≤ 64 KiB |
| `请求头` | ≤ 16 KiB |
| `socket 读写超时` | 5 s |
| `连接` | 每连接一个线程，Connection: close（HTTP/1.1 短连接） |
| `缓存` | Cache-Control: no-store（动作/状态响应不缓存） |
| `订阅` | HTTP 不支持 sub.* 订阅（流式推送走 Unix socket）；HTTP 与 Unix RPC 可同时使用 |

| HTTP | code | 含义 |
|---|---|---|
| `400` | `bad_request` | JSON 非法、motors 不是 0~253 整数数组、缺少 arm 等 |
| `401` | `unauthorized` | token 缺失/错误 |
| `403` | `forbidden` | allow_enable=false 时调用 torque/on（不执行动作） |
| `404` | `not_found` | 路径不存在 / 未知动作 / arm 不存在（RPC no_such_arm 映射为 404） |
| `405` | `method_not_allowed` | 动作接口只支持 POST |
| `500` | `internal` | RPC 内部错误（serial_error/timeout 等非 4xx 错误映射） |

### curl 示例

#### 健康检查 / 状态（配置 token 后加 -H；无 token 时去掉）

```bash
export ARMD_WEB_TOKEN=$(openssl rand -hex 24)   # 仅示意；实际用配置里的 token
ARMD=http://127.0.0.1:8791
curl -s "$ARMD/api/health"
curl -s -H "Authorization: Bearer $ARMD_WEB_TOKEN" "$ARMD/api/status" | python3 -m json.tool
```

#### 一键释放某条臂的 torque（fail-safe；页面主按钮等价操作）

```bash
curl -s -X POST "$ARMD/api/arms/koch_v1_1%3Afollower/torque/off" \
  -H "Authorization: Bearer $ARMD_WEB_TOKEN" -H 'Content-Type: application/json' -d '{}'
```

#### 只释放指定电机（便利别名 /api/torque/off）

```bash
curl -s -X POST "$ARMD/api/torque/off" \
  -H "X-Armd-Token: $ARMD_WEB_TOKEN" -H 'Content-Type: application/json' \
  -d '{"arm":"koch_v1_1:follower","motors":[3]}'
```

#### E-stop 全部臂（也可 {"arms":["koch_v1_1:follower"]} 指定）

```bash
curl -s -X POST "$ARMD/api/estop" \
  -H "Authorization: Bearer $ARMD_WEB_TOKEN" -H 'Content-Type: application/json' -d '{}'
```

#### 重新使能：默认配置下被拒（403，不执行任何动作）

```bash
curl -s -o /dev/null -w '%{http_code}\n' -X POST "$ARMD/api/torque/on" \
  -H "Authorization: Bearer $ARMD_WEB_TOKEN" -H 'Content-Type: application/json' \
  -d '{"arm":"koch_v1_1:follower"}'
# → 403 {"ok":false,"error":{"code":"forbidden",...}}
```

### 安全注意事项

- 默认 release-only：allow_enable=false 时 HTTP 只能释放/急停，不能重新上力矩；最坏情况（误点/同 LAN 设备访问）也只是“松臂”，不会突然驱动机器人。
- 释放 = 失去保持力：torque OFF 后机械臂靠重力会掉/自由活动，点按钮前先托住/固定；E-stop 还会清目标，需显式重新给目标 + 使能才能恢复。
- token 完全可选（v0.4.1）：默认无鉴权，同 LAN 任何设备打开 http://<host>:8791/ 即可释放 torque（仅 fail-safe 方向）；适合家庭/可信网络。需要收紧时配置 web.token（三种传法见鉴权），用 openssl rand -hex 24 生成，不入 git/不截图。
- 即使只做 fail-safe，也不建议把 8791 直接暴露公网：需要远程时用 SSH 端口转发 / Tailscale / WireGuard 等隧道；Web 是明文 HTTP（配了 token 时 token 也明文过网）。
- 无 token 时，本机/同 LAN 浏览器里的任意网页都可能向该地址发 POST（CORS 只挡读响应，不挡请求）；介意误操作/跨站风险就配置 web.token 收紧。
- Web 不是独立看门狗：armd 进程崩溃时 Web 一起失效；进程崩溃兜底是舵机 Bus Watchdog。Web 不能替代物理急停/断电。
- 权限与 Unix socket RPC 等价（动作经 Daemon::web_call 复用 dispatch）；动作可在 arm.state/torque、event:"estop"、stats.torque_offs 与日志中审计。
- 上 LAN/手机访问（air.my）：web.listen 改为 0.0.0.0:8791 即可（token 可选，家庭可信网络可不配），URL http://air.my:8791/；macOS 防火墙需允许 armd 接收传入连接；改完重启 armd。

## 错误码

| 错误码 | 含义 |
|---|---|
| `bad_request` | 参数缺失/类型错误/校验失败 |
| `no_such_arm` | arm id 不存在（可用 arm.list 查询） |
| `no_such_sub` | 订阅 id 不存在 |
| `unknown_method` | 未知方法 |
| `queue_full` | urgent/normal 队列满，客户端应退避重试 |
| `timeout` | worker 未在期限内回复（总线可能卡住；arm.reboot 最长等 5s，arm.restore_safety 最长 3s） |
| `serial_error` | 串口/舵机错误。v0.2.0 起单电机硬件 error 不再导致整次读失败（只记 state.motor_errors）；v0.3.0 起状态包指令错误（code 低 7 位，如 data_range_error）也映射为 serial_error，但不会触发硬件保护；这里只剩传输层/整臂错误 + 指令错误 |
| `soft_limit` | soft_limit_mode="reject" 时写入的 Goal_Position 超出软限位，整次写入被拒绝 |
| `not_sim` | arm.sim.inject 用在了非仿真臂（sim=false）上 |
| `io_error` | 本地文件读写失败（如 profile 写入） |
| `unauthorized` | 已配置 token，但连接未先 hello |
| `closed` | 客户端已关闭（客户端侧错误） |

## 标定档案 profile

标定档案：raw→URDF 关节角的换算参数。存在 ~/.config/armd/profiles/<arm-id>.json。

| 字段 | 含义 |
|---|---|
| `zero` | {joint: raw} |
| `sign` | {joint: 1|-1} |
| `grip` | open: int；closed: int；angle: float (5~140.5, 可选) |
| `spin` | wrist_roll: float (-180~180, 可选) |
| `savedAt` | int (unix 秒) |

换算公式：

```
非夹爪关节：deg = wrap(raw - zero) % 4096（折到 ±2048）× 360/4096 × sign；夹爪：deg = clamp((raw - closed)/(open - closed), 0, 1) × (angle 或 137.5)
```

## 配置项

| 配置项 | 默认值 | 说明 |
|---|---|---|
| `web.listen` | "127.0.0.1:8791" | HTTP 监听地址（host:port，IPv6 用 [::1]:8791）。web 字段缺省 = 不启动 Web（daemon 其余功能不受影响）。 |
| `web.token` | null | API 访问令牌，**完全可选**（默认 null = 不鉴权；未配置时同 LAN 任何设备都能打开页面并释放 torque，适合家庭/可信局域网，页面不会弹 token 框）。设置后所有 /api/* 需鉴权（Authorization: Bearer / X-Armd-Token / ?token=）。生成：openssl rand -hex 24。 |
| `web.allow_enable` | false | 是否允许 HTTP API 重新使能 torque（/api/.../torque/on）。默认关闭：Web 只能做释放/急停这类 fail-safe 动作，重新上力矩必须走 Unix socket/CLI。 |
| `socket` | /tmp/armd.sock | 兼容字段：未配 listen 时等价 listen=[unix:<socket>] |
| `listen` | [] | 监听地址数组：unix:<path> / tcp://host:port |
| `token` | null | 可选访问令牌 |
| `identity` | /tmp/armd-identity.json 或 /run/armd/identity.json | 身份文件路径 |
| `arms[].id` | — | 对外 arm id，建议 <robot>:<role> |
| `arms[].port` | — | 串口设备路径（sim=true 可空） |
| `arms[].baud` | 1000000 | 波特率 |
| `arms[].poll_hz` | 60 | 轮询频率 |
| `arms[].motors` | [1,2,3,4,5,6] | 轮询的舵机 id |
| `arms[].poll_addr` | 132（未显式配置且 stall_protection=true 时自动用 128） | 轮询寄存器地址。显式配置后维持旧语义（把读到的值当 Present_Position），velocity 未知 → 堵转检测自动跳过 |
| `arms[].poll_len` | 4（未显式配置且 stall_protection=true 时自动用 8） | 轮询寄存器长度。默认安全配置下单次 sync_read 读 addr=128/len=8（Present_Velocity + Present_Position），只多 4 字节/电机 |
| `arms[].monitor` | False | 每秒读电压/温度（寄存器 144/146） |
| `arms[].joint_names` | {} | 舵机 id→关节名，标定档案与角度换算必需 |
| `arms[].profile` | ~/.config/armd/profiles/<arm-id>.json | 标定档案路径 |
| `arms[].sim` | False | 仿真臂（arm.sim.inject 仅对 sim 臂可用） |
| `arms[].reconnect_sec` | 2.0 | 断线重连间隔 |
| `arms[].read_timeout_ms` | 30 | 单次 sync_read 超时 |
| `arms[].stall_protection` | True | 堵转/限位保护总开关（最后一道防线，建议保持开启） |
| `arms[].stall_timeout_ms` | 400 | Goal-Present 偏差 + 静止条件持续多久触发堵转保护（建议 300–500） |
| `arms[].stall_tolerance` | 60 | 判定堵转的 |Goal-Present| 阈值（counts） |
| `arms[].stall_velocity_epsilon` | 2 | 视为静止的 |Present_Velocity| 阈值（X 系列单位 0.229rpm） |
| `arms[].auto_torque_off` | True | 堵转触发时自动对故障电机 torque OFF |
| `arms[].stall_recover_margin` | 20 | 堵转回退目标离 EEPROM 限位内侧的余量（counts） |
| `arms[].stall_exclude_motors` | [] | 不参与堵转自动保护的电机（shipped configs 用 [6] 排除夹爪：夹住物体时 Goal-Present 长期有偏差属正常） |
| `arms[].torque_off_on_hardware_error` | True | 检测到 latched 硬件错误（状态包 alert）时对该电机 torque OFF + goal 回退，并屏蔽 Torque ON 直到 reboot |
| `arms[].max_temperature_c` | 65.0 | 主动过温保护：Present Temperature ≥ 该值（℃）对该电机 torque OFF（低于舵机自身 70/72℃ 阈值）；0=关 |
| `arms[].temperature_warn_c` | 55.0 | 温度预警阈值（℃）：≥ 该值发 protection 警告事件（torque_off=false），不改变扭矩；0=关 |
| `arms[].min_voltage_v` | {} | 按电机的欠压保护阈值（V），如 {"1":10.5,"3":4.5}；持续 voltage_timeout_ms 后 torque OFF；空=关（部署见 configs） |
| `arms[].voltage_timeout_ms` | 1000 | 电压低于阈值持续多久触发欠压保护（ms） |
| `arms[].stall_load_pct` | 0.0 | XL430 Present Load(%) 过载阈值（与目标偏差联合判定，持续 stall_timeout_ms → torque OFF）；0=关，建议 60 |
| `arms[].stall_current_ma` | 0 | XL330 Present Current(mA) 过载阈值（同上）；0=关，建议 1400 |
| `arms[].bus_watchdog_ms` | 0 | Dynamixel Bus Watchdog(98) 超时（20ms 取整到 1..127；2000ms→100）。armd 每次轮询/keepalive 喂包，daemon 卡死/崩溃时舵机自动停止；0=关，建议 1000~2000，部署 2000 |
| `arms[].goal_max_delta` | 0 | 单次 Goal_Position 相对 Present 的最大变化（counts），超限夹紧并 warnings；防止标定错误/首帧导致猛冲；0=关，部署 1600 |
| `arms[].goal_pwm` | 0 | Goal PWM(100) 上限（0..885）：位置模式下最终输出 PWM/力矩上限（RAM，连接/reboot/切模式/重新使能后自动重下发）；0=关，部署 follower 800 / leader 0 |
| `arms[].profile_velocity_limit` | 0 | Profile Velocity(112) 上限（0.229 rev/min）：当前值 0（无限）或超限时写入，并夹紧客户端写入；0=关，部署 300 |
| `arms[].profile_acceleration_limit` | 0 | Profile Acceleration(108) 上限（214.577 rev/min²）；同上；0=关，部署 100 |
| `arms[].shutdown_audit` | True | 连接时读取 Shutdown(63)，缺 overload/electrical shock/overheat 保护位则告警；用 arm.restore_safety 恢复官方默认 |
| `arms[].soft_limits` | True | 写 Goal_Position(116) 时做软限位；按 Operating_Mode：mode 3/未知用 0..4095 + EEPROM Min/Max（Max 地址 48/4B、Min 地址 52/4B），mode 4 只用 ±1,048,575 绝对范围（主臂为 mode 4） |
| `arms[].soft_limit_mode` | "clamp" | "clamp"（夹紧+返回警告，默认）或 "reject"（返回 soft_limit 错误） |
| `arms[].soft_limit_margin` | 10 | 软限位内侧余量（counts） |

仓库：Gogs adam/armd, GitHub ColdZoo/armd, 本地 /raid/Projects/armd；客户端：clients/python/armd_client.py（纯标准库；ArmdClient 支持 auto_reconnect 自动重连+重订阅）
CLI：`python3 clients/python/armd_client.py --socket /tmp/armd.sock <info|arms|state|read|stats|watch|torque|write|profile|snapshot|reboot|clear-error|torque-off|safety|sim-inject>`

## 版本

### v0.4.1（2026-11-24）

- Web 控制台 token 改为**完全可选**（用户决定「页面上 token 验证不是必要的」）：未配置 web.token 时 /api/* 无需鉴权，打开页面直接可用，页面不会弹 token 输入框
- 非 loopback 监听（如 0.0.0.0:8791）且 token 为空时不再拒绝启动 Web，改为启动日志打印安全 WARNING（同一 LAN 内任何设备可访问并释放 torque；仅 fail-safe 方向，allow_enable 默认 false）
- token 能力保留：配置 web.token 后仍支持 Authorization: Bearer / X-Armd-Token / ?token= 三种传法，页面在 401 时提示输入；适合需要收紧的部署
- 适用场景：家庭/可信局域网直接使用；公网暴露需 SSH 隧道/VPN（Web 为明文 HTTP，不提供 TLS）
- GET /api/status 响应新增 token_required（bool，服务端是否配置 web.token）：无 token 时为 false，页面据此隐藏 token 输入 UI；新增字段不破坏旧客户端

### v0.4.0（2026-11-24）

- 新增内置 Web 控制台 + HTTP API：armd 进程内极简 HTTP 服务（std::net::TcpListener，无新依赖），单页控制台一键快速释放每条臂 torque / E-stop；默认只监听 127.0.0.1:8791
- 新增配置 web.listen / web.token / web.allow_enable：非 loopback 监听必须设置非空 token，否则拒绝启动 Web 服务（日志报错、daemon 其余功能照常）——v0.4.1 起改为 token 可选、仅打印安全 WARNING，不再拒绝启动；web 字段缺省 = 不启动
- HTTP API（复用进程内 RPC dispatch，语义与 Unix socket 一致）：GET /api/health、GET /api/status；POST /api/arms/{arm}/torque/off|on、/api/torque/off|on、/api/estop；token 支持 Authorization: Bearer / X-Armd-Token / ?token=；CORS 任意 Origin；请求体上限 64 KiB，每连接一线程
- 安全默认 release-only：allow_enable=false 时重新使能 torque 一律 HTTP 403 且不执行动作；Web 只能做 fail-safe 释放/急停，重新上力矩走 Unix socket/CLI
- 页面 web/armd-control.html 由 include_str! 编入二进制，无外部资源/CDN，离线 LAN 可用；arm id 路径支持 percent-decode（如 %3A）；响应带 Cache-Control: no-store / Connection: close

### v0.3.0（2026-11-23）

- 硬件保护层：状态包 ERROR 语义纠错（bit7=Alert 才是硬件错误，低 7 位是指令错误码）；读 Hardware_Error_Status(70) 得 hardware_bits；latched 硬件错误自动 torque OFF（torque_off_on_hardware_error）
- 新增 Bus Watchdog(98) 支持（20ms 单位，daemon 崩溃兜底，部署 2000ms）；Shutdown(63) 审计 + arm.restore_safety；被动 servo_shutdown 检测
- 新增过温（55℃ 预警/65℃ torque off）、欠压（按电机阈值+1s）、负载/电流维度过载保护；health 增加 current_ma(XL330)/load_pct(XL430)
- 输出限制：goal_pwm(Goal PWM 100)、profile_velocity/acceleration_limit（RAM，连接/reboot/切模式/重新使能后重下发，客户端写入夹紧）；goal_max_delta 防目标突变
- 新增 RPC：arm.estop、arm.restore_safety；arm.sim.inject 新增 overheat/overload/undervoltage/bus_watchdog/servo_shutdown；state 新增 protections/shutdown/bus_watchdog；新事件 protection/estop；stats 新增 protections
- EEPROM 位置限位地址纠错：X 系列 Max=48(4B)、Min=52(4B)（v0.2.0 的 48/4 窗口/50 是 bug）

### v0.2.0（2026-11-22）

- 安全层：堵转保护（400ms 默认，torque OFF + goal 回退 + 事件）、Operating_Mode 感知软限位（mode 3 用 0..4095+EEPROM 限位，mode 4 用 ±1,048,575 绝对范围；clamp/reject）、单电机故障隔离（per-motor errors，connected 保持 true）
- 新增 RPC：arm.reboot / arm.clear_error / arm.torque_off / arm.sim.inject；arm.read 带 errors；write/sync_write 带 clamped/warnings
- 新增事件：stall / motor_error / motor_recovered；state 帧新增 velocity/goals/torque/limits/motor_errors/stalls/safety；stats 新增 stalls/torque_offs/opens/closes
- 串口 fd 生命周期修复：open 前先 close，连续读失败先释放 fd 再重连，断线不再 100% CPU 自旋（事故根因）
- 新增配置：stall_* / soft_limit_* / stall_exclude_motors（默认即安全，旧配置兼容）

### v0.1.0（2026-11）

- JSON-RPC 2.0 兼容、token 鉴权、Unix+TCP 双传输
- 标定档案 profile + 历史快照/恢复
- 电压/温度监控、ARM 交叉编译产物
- 订阅限流、单实例锁 + identity 文件
