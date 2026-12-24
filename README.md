# armd — 机械臂串口守护进程（Rust）

**一条串口总线只允许一个程序碰**。armd 独占主臂/从臂的串口，对上层应用提供
Unix socket 上的 **RPC + 发布订阅**；zeropose 等程序不再直接读串口。

```
┌──────────────┐   ┌──────────────┐   ┌──────────────┐
│  zeropose    │   │  遥操作/取证  │   │  你自己的脚本 │      ← 任意语言，仅 RPC
└──────┬───────┘   └──────┬───────┘   └──────┬───────┘
       └────────── Unix socket (/tmp/armd.sock, 0600) ──────────┘
                              │  NDJSON：RPC + 订阅流
                    ┌─────────┴──────────┐
                    │       armd         │  Rust，单进程
                    │  worker(主臂) ×1   │  每臂一线程、独占一条总线
                    │  worker(从臂) ×1   │  各自命令/响应/发布队列
                    └───┬────────────┬───┘
                /dev/cu.usbmodem5AB01834471   主臂（Dynamixel XL330 ×6）
                /dev/cu.usbmodem5A7C1190831   从臂（XL430 ×2 + XL330 ×4）
```

## 为什么拆

- 串口半双工、独占：两个程序同时开同一条总线会互相打断帧，轻则超时、重则乱序。
- 之前每个客户端各自轮询：60Hz×N 个进程 = 总线负载翻倍，定时抖动也各自承担。
- armd 里**一次轮询 → 分发给所有订阅者**，总线只被一个线程按固定节拍访问。

## Web 控制台 · 快速释放 torque（v0.4.1）

![armd Web 控制台](docs/screenshots/web-console-desktop.png)

**出事时最短的一条松臂路径**：armd 进程内自带极简 HTTP 服务 + 单页控制台，
浏览器/手机打开就能**一键快速释放每条机械臂的 torque**（fail-safe 动作）或触发 E-stop。
页面与 API 全部编进二进制，无外部框架/静态文件/CDN，离线局域网可用；动作复用
`arm.torque`/`arm.estop` 的 RPC 语义与安全层，默认**只能释放、不能重新上力矩**。
**v0.4.1 起 token 完全可选**：默认无鉴权，页面打开即用、不会弹 token 框；需要收紧时再配置。

```json
"web": {
  "listen": "127.0.0.1:8791",
  "token": null,
  "allow_enable": false
}
```

（`web` 位于 `~/.config/armd/config.json` 顶层，缺省 = 不启动 Web，本仓库 `configs/*.json`
已带此块。`listen` 默认 loopback，改 `0.0.0.0:8791` 即可 LAN/手机访问；`token` **可选**
（v0.4.1：默认 `null` = 无鉴权、页面不弹 token 框；需要收紧时填 `openssl rand -hex 24` 的输出，
设置后所有 `/api/*` 需鉴权）；`allow_enable` 默认 `false`：HTTP 只能释放/急停。）

```bash
launchctl kickstart -k gui/$(id -u)/com.armd    # 重启（日志 /tmp/armd.log）
open http://127.0.0.1:8791/                     # 控制台（/armd-web 等价）
curl -s http://127.0.0.1:8791/api/health        # 健康检查
curl -s -X POST http://127.0.0.1:8791/api/arms/koch_v1_1%3Afollower/torque/off \
  -H 'Content-Type: application/json' -d '{}'   # 一键释放（arm id 里的 : 用 %3A）
curl -s -X POST http://127.0.0.1:8791/api/estop \
  -H 'Content-Type: application/json' -d '{}'   # E-stop 全部臂
curl -s -X POST http://127.0.0.1:8791/api/torque/on \
  -H 'Content-Type: application/json' -d '{"arm":"koch_v1_1:follower"}'
# → 403 forbidden（allow_enable=false，不执行任何动作）；重新使能请用 Unix socket/CLI
```

- **LAN/手机（air.my）**：`~/.config/armd/config.json` 里把 `listen` 改成 `"0.0.0.0:8791"` 即可
  （token 可选：家庭/可信网络不配也能手机直接打开），重启 armd 后访问 **<http://air.my:8791/>**，
  页面打开即用、不会弹 token 框。macOS 防火墙需允许 armd 接收传入连接。同 LAN 内任何设备都能
  释放 torque（只有 fail-safe 方向）；需要收紧时再配 `web.token`。
- **安全默认**：`allow_enable=false` 时 Web 只做 fail-safe 动作；
  **释放后失去保持力，点按钮前先托住机械臂**；token 可选（默认无鉴权，适合家庭可信网络；
  不可信网络/公网务必配 token 或不要暴露 8791，远程用 SSH 隧道/VPN）。
- 端口约定：**8791 = Web 控制台**（armd 内置），8790 = 文档站（`armd --docs`）。
- 完整说明（API 全表、鉴权/CORS/限额、LAN/手机、排障、安全 checklist）：
  [`docs/WEB-CONTROL.md`](docs/WEB-CONTROL.md)。

## 安全层（v0.3.0：堵转 + 硬件保护）

2026-11-22 事故：从臂肘部（motor 3）顶住机械限位持续输出力矩 → 舵机 latch `hardware error 0x80`
→ 旧版 worker 读失败/重连循环且串口 fd 未释放 → `Device or resource busy` 永久无法恢复。
v0.2.0 建立三道防线；v0.3.0 对照开源实现（[`docs/SAFETY-RESEARCH.md`](docs/SAFETY-RESEARCH.md)）
补齐**硬件/固件层保护**，目标：上层写错、daemon 卡住或进程崩溃也不把舵机顶坏/烧坏。
冻结规范：[`docs/SAFETY-DESIGN.md`](docs/SAFETY-DESIGN.md)；事故记录：
[`docs/INCIDENT-2026-11-22.md`](docs/INCIDENT-2026-11-22.md)。

| 防线 | 做什么 | 默认 |
|---|---|---|
| ① 堵转保护 | 每电机 `StallTracker`：`\|goal-present\|>60 && \|velocity\|<=2 && torque_on` 持续 400ms → **只对故障电机** torque OFF + goal 回退到限位内侧（`auto_torque_off`），发 `event:"stall"`，同臂其他电机不受影响 | `stall_protection=true` |
| ② 软限位 | 写 `Goal_Position(116)` 前按 `Operating_Mode` 拦截：位置模式(3) 用 `0..4095` + EEPROM Min/Max；扩展位置模式(4，主臂) 只用 `±1,048,575` 绝对范围，不套 EEPROM 限位 | `soft_limits=true`, `soft_limit_mode="clamp"` |
| ③ 单电机故障隔离 + fd 生命周期 | 单电机 hardware error/连续无响应只记 `motor_errors`，`connected` 保持 true；`Link` open 前先 close、读失败 3 次先释放 fd 再重连 | 无需配置 |
| ④ 硬件/固件层保护（v0.3.0） | 状态包 bit7=Alert 时读 Hardware_Error_Status(70) 得真实原因并 torque OFF；Bus Watchdog(98) daemon 崩溃兜底；Shutdown(63) 审计 + `arm.restore_safety`；过温(55℃ 预警/65℃ off)、欠压(按电机阈值)、负载/电流过载；`goal_pwm`/`profile_*` 输出限幅、`goal_max_delta` 防目标突变；`arm.estop` 一键卸力 | `torque_off_on_hardware_error=true`、`max_temperature_c=65`、`bus_watchdog_ms=0`（部署 2000）、`shutdown_audit=true` |
| ⑤ Web 控制台（v0.4.0 引入，v0.4.1 token 可选） | 内置 HTTP 服务 + 单页控制台：浏览器/手机**一键快速释放每条臂 torque**（fail-safe）、E-stop；动作复用 `arm.torque`/`arm.estop` 与安全层，默认 release-only（不能远程上力矩）；token **可选**（默认无鉴权，适合家庭/可信 LAN；需要收紧再配 token） | `web.listen="127.0.0.1:8791"`、`web.token=null`、`web.allow_enable=false` |

- 夹爪夹住物体时 Goal-Present 长期有偏差属正常，shipped configs 用 `stall_exclude_motors: [6]`
  把夹爪排除出堵转自动保护（事故中的 motor 3 不排除）。
- 软限位按 `Operating_Mode` 生效：位置模式(3) 用 EEPROM Min/Max 且绝对 `0..4095`；扩展位置模式(4)
  只做 `±1,048,575` 绝对范围，**不套 EEPROM 限位**（主臂为 mode 4）。多圈关节的
  `state.joints/velocity` 可超出 `0..4095`（实测 pan 6133、roll -2889），不是坏值。
- latched `0x80` 不会被重连清除，必须 `arm.reboot` 或物理断电；`arm.clear_error` 只清 armd 侧标记。
- **状态包 ERROR 语义纠错**：bit7=Alert 才是硬件错误；低 7 位是指令错误码（Data Range/Length/Limit 等），
  只返回 `serial_error`，**不** torque off、不标记硬件错误。真实原因看 `motor_errors[].hardware_bits`
  （读寄存器 70），`names` 如 `overload`。v0.2.0 把低 4 位当硬件位的 bug 已修。
- **硬件保护事件**：`event:"protection"`（reason=hardware_error/overheat/undervoltage/overload/
  bus_watchdog/servo_shutdown/temperature_warn；temperature_warn 只告警）+ `event:"estop"`；
  状态里对应 `protections` / `shutdown` / `bus_watchdog` 字段。
- **Bus Watchdog(98)**：仅在 TorqueEnable=1 时监控，armd 每次轮询/keepalive 喂包；daemon 卡死/崩溃时
  舵机自动停止。部署 2000ms（20ms 单位→100）。触发后自动 torque off + 清错 + goal 回退 + 重新武装。
- **Shutdown(63) 审计**：官方默认 XL430=0x34(52)/XL330=0x35(53)；被改坏会告警，用 `arm.restore_safety`
  恢复（同时把被调高的 Temperature Limit 72/70 与 Velocity Limit 265/1620/445 恢复默认）。
- **EEPROM 位置限位地址**：X 系列 Max Position Limit=地址 48（4B）、Min=地址 52（4B）——
  v0.2.0 文档的「48/4 窗口」是 bug，已修正。

## 快速开始

```bash
cargo build --release            # 产物在 /tmp/armd-target/release/armd（.cargo/config.toml 指定）
cp target/release/armd ~/.local/bin/   # 或 cargo install --path .

# 1) 无硬件自测（带一个 sim 臂，正弦轨迹）
armd --sim --socket /tmp/armd-sim.sock
python3 clients/python/armd_client.py --socket /tmp/armd-sim.sock watch sim

# 2) 真机（配置见 configs/koch.json，默认读 ~/.config/armd/config.json）
cp configs/koch.json ~/.config/armd/config.json
armd --config ~/.config/armd/config.json
armd_client() { python3 clients/python/armd_client.py --socket /tmp/armd.sock "$@"; }
armd_client arms
armd_client state koch_v1_1:follower
armd_client safety koch_v1_1:follower        # 安全层状态（stalls/motor_errors/torque/limits）
armd_client reboot koch_v1_1:follower --motors 3   # 清 latched 0x80（Dynamixel Reboot 0x08）
armd_client torque-off koch_v1_1:follower    # 应急卸力矩
# 无硬件验证安全逻辑：sim 臂注入堵转/硬件错误/传输错误
armd_client --socket /tmp/armd-sim.sock sim-inject sim stall --motors 3
```

air.my 上已装 LaunchAgent `com.armd`（登录自启 + 崩溃重启，日志 `/tmp/armd.log`；
plist 里设了 `SoftResourceLimits.NumberOfFiles=4096`，改 plist 后需 `bootout` + `bootstrap` 才生效）：

```bash
launchctl kickstart -k gui/$(id -u)/com.armd    # 重启
launchctl bootout gui/$(id -u)/com.armd         # 停止
```

## 配置（JSON）

```json
{
  "socket": "/tmp/armd.sock",
  "web": {
    "listen": "127.0.0.1:8791",
    "token": null,
    "allow_enable": false
  },
  "arms": [
    {
      "id": "koch_v1_1:follower",
      "label": "Koch v1.1 从臂",
      "port": "/dev/cu.usbmodem5A7C1190831",
      "baud": 1000000,
      "poll_hz": 60,
      "read_timeout_ms": 30,
      "reconnect_sec": 2.0,
      "motors": [1, 2, 3, 4, 5, 6],
      "stall_protection": true,
      "stall_timeout_ms": 400,
      "stall_tolerance": 60,
      "stall_velocity_epsilon": 2,
      "auto_torque_off": true,
      "stall_recover_margin": 20,
      "stall_exclude_motors": [6],
      "stall_load_pct": 60,
      "stall_current_ma": 1400,
      "soft_limits": true,
      "soft_limit_mode": "clamp",
      "soft_limit_margin": 10,
      "torque_off_on_hardware_error": true,
      "max_temperature_c": 65,
      "temperature_warn_c": 55,
      "min_voltage_v": {"1": 10.5, "2": 10.5, "3": 4.5, "4": 4.5, "5": 4.5, "6": 4.5},
      "voltage_timeout_ms": 1000,
      "bus_watchdog_ms": 2000,
      "goal_max_delta": 1600,
      "goal_pwm": 800,
      "profile_velocity_limit": 300,
      "profile_acceleration_limit": 100,
      "shutdown_audit": true
    }
  ]
}
```

> 安全相关字段全部可省略（默认即安全，v0.1.0 旧配置无需改动）。完整字段见
> [`docs/api.json`](docs/api.json) 的 `config_fields` 与 [`docs/SAFETY-DESIGN.md`](docs/SAFETY-DESIGN.md)。

| 字段 | 默认 | 说明 |
|---|---|---|
| `web.listen` | `"127.0.0.1:8791"` | Web 控制台/HTTP API 监听地址（v0.4.0 引入，**顶层** `web` 块）。`web` 字段缺省 = 不启动 Web；改 `0.0.0.0:8791` 即可 LAN 访问（token 可选，非 loopback 无 token 会打印安全 WARNING，不阻止启动） |
| `web.token` | `null` | Web API 令牌，**完全可选**（v0.4.1：默认 `null` = 不鉴权、页面不弹 token 框；局域网可信网络可不用）。设置后所有 `/api/*` 需要 `Authorization: Bearer <token>` / `X-Armd-Token` / `?token=`；生成：`openssl rand -hex 24` |
| `web.allow_enable` | `false` | 是否允许 HTTP API 重新使能 torque。默认 false：Web 只能释放/急停，不能上力矩 |
| `id` | — | 对外 arm id；zeropose 用 `<robot>:<role>` |
| `port` | — | 串口设备路径（`sim: true` 时可空） |
| `baud` | 1000000 | 总线波特率 |
| `poll_hz` | 60 | 轮询频率（一次 sync_read 全部电机） |
| `read_timeout_ms` | 30 | 单次 sync_read 超时 |
| `reconnect_sec` | 2.0 | 断线重连间隔 |
| `motors` | 1..6 | 轮询的舵机 id |
| `poll_addr` / `poll_len` | 未配置且 `stall_protection=true` 时自动 128 / 8 | 轮询寄存器。默认安全配置下同时读 Present_Velocity+Present_Position（只多 4 字节/电机）；显式配置则维持旧语义（velocity 未知 → 堵转检测跳过） |
| `sim` | false | 仿真臂（`arm.sim.inject` 仅对 sim 臂可用） |
| `stall_protection` | true | 堵转/限位保护总开关（最后一道防线） |
| `stall_timeout_ms` | 400 | Goal-Present 偏差 + 静止条件持续多久触发（建议 300–500） |
| `stall_tolerance` | 60 | 判定堵转的 \|Goal-Present\| 阈值（counts） |
| `stall_velocity_epsilon` | 2 | 视为静止的 \|Present_Velocity\| 阈值（0.229rpm/单位） |
| `auto_torque_off` | true | 触发时自动对故障电机 torque OFF |
| `stall_recover_margin` | 20 | 回退目标离 EEPROM 限位内侧的余量（counts） |
| `stall_exclude_motors` | `[]`（本仓库 configs 用 `[6]`） | 不参与堵转自动保护的电机；夹爪夹住物体时 Goal-Present 长期有偏差属正常，排除避免误触发 |
| `soft_limits` | true | 写 Goal_Position(116) 时做软限位（按 Operating_Mode 生效） |
| `soft_limit_mode` | "clamp" | `clamp`（夹紧+警告）/ `reject`（返回 `soft_limit` 错误） |
| `soft_limit_margin` | 10 | 软限位内侧余量（counts） |
| `torque_off_on_hardware_error` | true | latched 硬件错误（状态包 alert）时自动 torque OFF + goal 回退，屏蔽 Torque ON 直到 reboot |
| `max_temperature_c` | 65 | 主动过温保护：≥ 该值（℃）torque OFF；0=关 |
| `temperature_warn_c` | 55 | 温度预警：≥ 该值只发 `protection` 告警，不 torque off；0=关 |
| `min_voltage_v` | `{}` | 按电机欠压阈值（V）。本仓库部署：leader 全 4.5；follower 1/2=10.5、3–6=4.5 |
| `voltage_timeout_ms` | 1000 | 欠压持续多久触发 torque OFF |
| `stall_load_pct` | 0（部署 60） | XL430 Present Load(%) 过载阈值（与目标偏差联合判定） |
| `stall_current_ma` | 0（部署 1400） | XL330 Present Current(mA) 过载阈值 |
| `bus_watchdog_ms` | 0（部署 2000） | Bus Watchdog(98) 超时（20ms 取整 1..127；2000→100）；daemon 崩溃时舵机自动停止 |
| `goal_max_delta` | 0（部署 1600） | 单次 Goal 相对 Present 最大变化（counts），超限夹紧+告警，防首帧/标定猛冲 |
| `goal_pwm` | 0（部署 follower 800 / leader 0） | Goal PWM(100) 上限（0..885），位置模式输出力矩/冲击上限；RAM，连接/reboot/切模式/重新使能后重下发 |
| `profile_velocity_limit` | 0（部署 300） | Profile Velocity(112) 上限（0.229 rev/min），客户端写 0/超限时夹紧 |
| `profile_acceleration_limit` | 0（部署 100） | Profile Acceleration(108) 上限（214.577 rev/min²），同上 |
| `shutdown_audit` | true | 连接时审计 Shutdown(63) 掩码，缺保护位告警；`arm.restore_safety` 修复 |

## RPC 速查（v0.3.0）

NDJSON over Unix socket / TCP，完整参数/返回见 [`docs/api.json`](docs/api.json) 与 [`docs/armd.html`](docs/armd.html)。

| 方法 | 说明 |
|---|---|
| `ping` / `info` / `hello` | 健康检查、守护进程信息、token 握手 |
| `arm.list` | 所有臂摘要（含 `motor_errors`/`stalls` 安全层摘要） |
| `arm.state` | 状态缓存：joints/velocity/deg/health（含 current_ma/load_pct）+ goals/torque/limits/motor_errors（hardware_bits）/stalls/protections/shutdown/bus_watchdog/safety |
| `arm.read` | 立刻 sync_read，返回 `positions` + 按电机 `errors` |
| `arm.read_register` / `arm.write_register` / `arm.sync_write` | 任意寄存器读写；写 Goal(116) 先过软限位（`clamped`/`warnings`，reject 模式 `soft_limit`） |
| `arm.torque` / `arm.torque_off` | 扭矩开关 / 按电机 torque OFF（应急卸力矩） |
| `arm.estop` | E-stop：全臂/指定电机 torque OFF + 清目标，发 `estop` 事件；需显式重新使能 |
| `arm.reboot` | Dynamixel Reboot(0x08)，清 latched 硬件错误（如 0x80），最长 5s；期间 keepalive 防 Bus Watchdog 误停 |
| `arm.restore_safety` | 恢复 Shutdown(63) 官方默认掩码（XL430=52/XL330=53）+ 被调高的温度/速度上限 |
| `arm.clear_error` | 清 armd 侧 `motor_errors`/`stalls`/`protections` 标记 + 读 Hardware_Error_Status(70) |
| `arm.sim.inject` | 仅 sim 臂故障注入：`stall`/`hardware_error`/`no_response`/`transport_error`/`overheat`/`overload`/`undervoltage`/`bus_watchdog`/`servo_shutdown`/`clear` |
| `arm.ping` / `arm.set_rate` / `arm.reconnect` / `arm.stats` | 单电机 ping、改轮询频率、强制重连（先关后开）、计数器（含 stalls/torque_offs/opens/closes/protections） |
| `arm.profile.*` / `arm.calibration.snapshot` | 标定档案读取/写入/历史/恢复/删除、采点 |
| `sub.subscribe` / `sub.unsubscribe` / `sub.rate` | 状态流订阅/退订/改频率；事件 `state`/`arm`/`stall`/`motor_error`/`motor_recovered` |

错误码新增 `soft_limit`（软限位 reject）与 `not_sim`（sim.inject 用在真机臂）。

另有 **内置 HTTP API（v0.4.1，Web 控制台；token 可选）**，与 Unix socket RPC 并存，动作语义一致：
`GET /api/health`、`GET /api/status`（响应含 `token_required` 表示是否配置了 token）、
`POST /api/arms/{arm}/torque/off|on`、`POST /api/torque/off|on`、`POST /api/estop`；默认只绑
`127.0.0.1:8791`，无 token 时 `/api/*` 无需鉴权，且 `torque/on` 返回 403（`allow_enable=false`）。
完整表与 curl 示例见 [`docs/WEB-CONTROL.md`](docs/WEB-CONTROL.md)。

## 标定档案（profile）

标定数据（零位 / 方向 / 夹爪行程）由 armd 持有，**所有应用通过 RPC 读写**，不再各存一份：

```bash
python3 clients/python/armd_client.py --socket /tmp/armd.sock profile koch_v1_1:follower   # 读取
python3 clients/python/armd_client.py --socket /tmp/armd.sock snapshot koch_v1_1:follower  # 采点：raw(按关节名)+角度+电压温度
python3 clients/python/armd_client.py --socket /tmp/armd.sock profile koch_v1_1:follower --set profile.json
```

- 文件：`~/.config/armd/profiles/<arm-id>.json`（可在配置里用 `profile` 覆盖路径）
- 配置里 `joint_names` 声明「舵机 id → 关节名」，armd 才能校验 profile 并换算角度
- `arm.state` 会带 `deg`（标定后的关节角）和 `health`（电压/温度），其他应用直接可用
- 插上臂第一次启动时，若 armd 没有 profile，zeropose 会自动把本地旧标定迁移进来

## 开发文档（给其他 agent/应用）

- **HTML 文档（自包含，可直接浏览器打开）**：[`docs/armd.html`](docs/armd.html) —— 架构、配置、协议、全部 RPC 方法、事件、安全层、profile、示例、排障 FAQ
- **机器可读规范**：[`docs/api.json`](docs/api.json)（HTML 由它生成：`python3 scripts/gen-armd-doc.py`）
- **安全层冻结规范**：[`docs/SAFETY-DESIGN.md`](docs/SAFETY-DESIGN.md)（接口/行为语义的唯一事实源；v0.3.0 见 §9）
- **Web 控制台/HTTP API（v0.4.0 引入，v0.4.1 token 可选）**：[`docs/WEB-CONTROL.md`](docs/WEB-CONTROL.md) —— 快速释放 torque、API 全表、鉴权/安全模型、LAN/手机访问、排障
- **事故记录**：[`docs/INCIDENT-2026-11-22.md`](docs/INCIDENT-2026-11-22.md)（fd 泄漏 / 0x80 根因与时间线）
- **安全机制调研**：[`docs/SAFETY-RESEARCH.md`](docs/SAFETY-RESEARCH.md)（lerobot/ROBOTIS/microduck 对照，v0.3.0 设计依据）
- **本地文档站**：`armd --docs`（默认 http://127.0.0.1:8790/ ，`/api.json` 给程序读）；
  air.my 上已装 LaunchAgent `com.armd.docs`，常驻 http://127.0.0.1:8790/ ，局域网可看 `http://air.my:8790/`
- 文档里 `…`、字段含义、错误码齐全，其他 agent 基于 `docs/api.json` + `docs/armd.html` 开发即可

## 客户端

- Python（零依赖，标准库）：[`clients/python/armd_client.py`](clients/python/armd_client.py)
  —— `ArmdClient` 同步 RPC + `StateStream` 订阅最新状态；支持 `auto_reconnect=True` 断线自动重连 + 自动重订阅；
  CLI 支持 `info/arms/state/read/stats/watch/torque/write/profile/snapshot` 以及 v0.2.0 安全层
  `reboot/clear-error/torque-off/safety/sim-inject`。
- 其他语言：协议是 **NDJSON over Unix socket**，照 [`docs/DESIGN.md`](docs/DESIGN.md) 实现即可（十几行）。

## 性能（真机，air.my）

- 总线轮询 60Hz 稳定（两个臂同时在线，各 60Hz，`read_errors=0`）
- 订阅 60Hz 直通（订阅频率 ≥54Hz 时不按时间抽帧），帧间隔均值 16.7ms
- 本机 RPC 往返 <1ms；发送写命令到总线的延迟 ≤2ms（worker 每 2ms 检查一次队列）
- 对比：之前 Python 直连时 macOS 定时器合并会把 60Hz 拖到 20Hz，只能靠自旋补偿

## 排障（含 2026-11-22 事故）

### `Device or resource busy` / 串口 fd 泄漏

事故根因（v0.1.0）：读失败后旧 fd 未释放，TIOCEXCL 使再次 open 永远 EBUSY；断线后 worker 还
100% CPU 自旋。**v0.2.0 已修**：`Link` 保证 open 前先 close、读失败 3 次先释放 fd 再重连、断线不死循环。
现场处置顺序：

```bash
lsof /dev/cu.usbmodem*        # 确认没有其它进程（zeropose 直连 / 旧 armd）占用
python3 clients/python/armd_client.py --socket /tmp/armd.sock reconnect koch_v1_1:follower
# 仍 busy：插拔 USB；最后才重启 armd（不要删锁文件）
launchctl kickstart -k gui/$(id -u)/com.armd
```

fd 不变量：connected 期间 `stats.opens - stats.closes == 1`（恰好一个 live 句柄），断线释放后相等；
差值 >1 才是泄漏。可用 `arm.sim.inject kind="transport_error"` 在 sim 臂上验证释放路径。

### 进程还在但 Web/RPC 无响应（连接 fd 耗尽，2026-12-24 事故）

症状：`armd` 进程和端口都在，`/api/health` 却 `Connection reset by peer`；日志反复刷
`accept error (unix): Too many open files`。现场证据：armd 251 个 fd（约 120 条客户端连接，每连接
占 2 个 fd）、`zeropose` 147 个 fd + 4000+ 线程。根因是 zeropose 在 armd 掉线重试时 `open()` 失败
却没有关闭已建立的 client/订阅（已修复，见 zeropose 侧 `ArmdBackend.open()` 的 finally 清理），
把 armd 默认 256 的 fd 上限耗尽；随后 armd 连串口重连的 `open()` 都拿不到 fd，于是永久卡死。
**LaunchAgent 的 KeepAlive 只在进程退出时生效，对“活着但不可用”无效**，所以它不会自动恢复。

排障与处置：

```bash
lsof -p $(pgrep -x armd) | wc -l        # ~256 即 fd 耗尽
lsof -p $(pgrep -x armd) | awk '{print $5}' | sort | uniq -c  # 看 unix/TCP/串口 fd 数量
ps -M <zeropose-pid> | wc -l            # 客户端线程数异常（本事故 4000+）
lsof +L1                                 # 已删除但仍被占用的大文件（本事故 /tmp/armd.log 17GB）
launchctl kickstart -k gui/$(id -u)/com.armd     # 重启释放全部 fd
launchctl kickstart -k gui/$(id -u)/com.zeropose.web  # 同时清掉泄漏的客户端
```

防御：armd accept 出错会退避 500ms（不再空转刷日志）；air.my 的 com.armd LaunchAgent 已设
`SoftResourceLimits.NumberOfFiles=4096`。不要只看 launchd 状态，服务“活着”不等于“可用”。

### 舵机 latched `hardware error 0x80`（hardware_alert）

顶住限位/堵转后舵机 latch 的错误，普通重连不清除：

```bash
python3 clients/python/armd_client.py --socket /tmp/armd.sock safety koch_v1_1:follower
# motor_errors["3"].code == 128
python3 clients/python/armd_client.py --socket /tmp/armd.sock reboot koch_v1_1:follower --motors 3
# 或 arm.clear_error 只清 armd 标记；hardware_error_status 仍非 0 时必须 reboot/断电
```

### 收到 `event:"stall"` / `state.stalls`

堵转保护触发了：该电机已 torque OFF + goal 回退。先排除机械卡死/限位/负载，再给安全新目标
（写入即清除该电机 stall 标记）并 `arm.torque(enable=true)`。夹爪夹住物体时 Goal-Present 长期
有偏差属正常——shipped configs 已用 `stall_exclude_motors: [6]` 排除，不要靠关 `stall_protection` 解决。

### 单个舵机不动，其它正常

v0.2.0 起单电机故障被隔离（`connected` 仍 true）：看 `arm.list[].motor_errors` /
`arm.state.motor_errors`。`code=128` 且 `hardware_bits` 非 0 是硬件错误（看原因，如 `overload`），
用 `arm.reboot`；`names=["no_response"]` 检查供电/线缆/ID。

### 状态包 Data Range / Data Limit 等错误（低 7 位）

状态包 ERROR 的 **bit7 才是硬件 Alert**；低 7 位是**指令错误码**（如 0x04 data_range_error、
0x06 data_limit_error），RPC 返回 `serial_error` 但**不会** torque off 或标记硬件错误。
检查地址/长度/取值范围（写 EEPROM 需先 torque OFF；reject 模式越软限位返回 `soft_limit`），
不要为指令错误 reboot。真实硬件原因看 `motor_errors[].hardware_bits`（读寄存器 70）。

### Bus Watchdog 触发（state.bus_watchdog[id]=255）

daemon 卡死/总线中断后舵机由 Bus Watchdog 自动停止。armd 恢复后自动 torque off → 写 98=0 清错 →
goal 回退 → 重新武装（`event:"protection"` reason=`bus_watchdog`）。排查进程/总线健康，确认
`bus_watchdog_ms` 不过小（建议 1000~2000，部署 2000）；重新使能后看门狗自动生效。

### 过温 / 欠压 / 过载保护

看 `event:"protection"` 与 `arm.state.protections[id]`（reason=overheat/undervoltage/overload，
value 有实测 temp/voltage/load_pct/current_ma）。55~65℃ 只发 `temperature_warn`（不 torque off）；
≥65℃、欠压持续 1s 或负载/电流超阈值才 torque off。排查散热/电源/负载后重新使能。

### Shutdown(63) 掩码审计告警 / 恢复安全配置

启动日志提示 Shutdown 掩码缺 overload/electrical shock/overheat 位（被改坏会失去舵机自身硬件保护）。
用 `arm.restore_safety`（要求 torque OFF，自动先卸力）恢复：XL430=0x34(52)/XL330=0x35(53)，
并把被调高的 Temperature Limit(72/70) 与 Velocity Limit(265/1620/445) 恢复官方默认。

### 舵机自己 torque 1→0（servo_shutdown）

`state.protections[id].reason=servo_shutdown`：Shutdown 掩码内的硬件错误命中，舵机自行卸力。
按 latched 硬件错误处理（查 `motor_errors.hardware_bits` → 排除外部故障 → `arm.reboot`），
必要时 `arm.restore_safety`，再重新使能。

### E-stop 之后如何恢复

`arm.estop` 后 torque=false、目标清空；E-stop 不会自动恢复（安全语义）。排除原因后给安全目标
（会先过软限位 + `goal_max_delta`）再 `arm.torque(enable=true)`；重新使能时自动重武装 Bus Watchdog
并重下发 Goal PWM/Profile 上限。
完整根因、时间线与证据：[`docs/INCIDENT-2026-11-22.md`](docs/INCIDENT-2026-11-22.md)；
接口语义：[`docs/SAFETY-DESIGN.md`](docs/SAFETY-DESIGN.md)。

## 部署到 ARM 开发板（下位机）

目标拓扑：**机械臂的串口插在 ARM 板上，板上跑 armd；air.my / 手机 / 其他设备通过网络连它。**

```
   air.my（zeropose / 遥操作 / 脚本）        手机 / 平板
        │  tcp://arm-board.my:8771              │ tcp://arm-board.my:8771
        └───────────────┬───────────────────────┘
                        ▼
              ┌────────────────────┐
              │  ARM 开发板（Linux） │  armd（systemd 服务）
              │  /dev/ttyACM0/1     │  ← 独占两条 Dynamixel 总线
              └─────────┬──────────┘
                  主臂 / 从臂
```

步骤：

```bash
# 1) 编译：本机交叉编译已验证（aarch64 / armv7 都产出 ELF）：
./scripts/build-arm.sh          # → dist/armd-aarch64、dist/armd-armv7
#    或者直接在板上 cargo build --release
#    CI：.github/workflows/arm.yml 打 tag 时自动产出两个架构的 artifact
# 2) 拷到板上安装（systemd 单元 + 配置模板）
scp target/release/armd arm-board:/tmp/
scp configs/koch-arm-board.json arm-board:/tmp/config.json
ssh arm-board 'cd /tmp && git clone … 或 scp deploy/ -r /tmp/'
ssh arm-board 'sudo ./deploy/install-arm.sh /tmp/armd /tmp/config.json'
# 3) 串口权限 + 屏蔽串口控制台（Armbian 常见坑）
ssh arm-board 'sudo usermod -aG dialout armd; sudo systemctl mask serial-getty@ttyS2'
# 4) 检查
ssh arm-board 'systemctl status armd; cat /run/armd/identity.json; journalctl -u armd -n 20'
```

客户端侧（网络）：

```bash
# 配置里 listen 加了 tcp://0.0.0.0:8771 之后：
python3 clients/python/armd_client.py --socket tcp://arm-board.my:8771 --token $ARMD_TOKEN arms
# zeropose 直接走网络后端（ARMD_TOKEN 用环境变量传）：
ARMD_TOKEN=$ARMD_TOKEN python -m zeropose --armd tcp://arm-board.my:8771
```

注意事项：

- **只有板上的 armd 能碰串口**：air.my 上不要再起 armd（或把它的 `arms` 清空），否则两边会抢总线
  （两个 armd 各自有单实例锁，但锁是"同一台机器同一路径"，跨机器靠人工约束）。
- **网络一定要开 token**（`config.token`），否则局域网内任何设备都能写舵机寄存器。
- 下位机没有桌面，`on_disconnect` 行为要提前想好：网络断了，舵机是保持最后姿态还是松力矩 ——
  目前 armd 默认维持 `Torque_Enable` 不变（不主动上电/断电），上电保持姿态属于应用层策略。
- 网络传输（NDJSON，60Hz×6 电机 ≈ 1–2 KB/s）带宽压力很小；但延迟从本机 <1ms 变成 Wi-Fi/LAN 的 2–20ms，
  遥操作类应用建议在客户端做插值/前瞻。
- **Web 控制台（v0.4.0 引入，v0.4.1 token 可选）**：板上配置默认 `web.listen="127.0.0.1:8791"`
  （只有板上本机能访问）；要让 air.my/手机通过 LAN 打开，把 `web.listen` 改成 `0.0.0.0:8791`
  即可（token 可选：家庭可信网络可不配；不可信网络请配 `web.token`），重启 armd 后访问
  `http://arm-board.my:8791/`。未配 token 时 armd 仍会启动，只在日志打印安全 WARNING。

## 结构

```
src/dxl.rs        Dynamixel Protocol 2.0（CRC/帧构造/解析，真机字节流验证）
src/port.rs       串口传输层（真实串口 + sim 实现，同一 trait）
src/arm.rs        每臂 worker：队列/轮询/状态缓存/发布/重连
src/server.rs     Unix socket / TCP RPC + 发布订阅（NDJSON），单实例锁、identity 文件
src/config.rs     配置（含 v0.2.0 安全层字段）
src/safety.rs     安全层纯逻辑（stall 计时/错误位命名/软限位，可单测）
src/web.rs        内置 Web 控制台 + HTTP API（v0.4.0 引入、v0.4.1 token 可选；std 实现、无新依赖、复用 RPC dispatch）
web/armd-control.html  单页控制台（include_str! 编进二进制，无外部资源）
clients/python/   Python 客户端
docs/DESIGN.md    架构、RPC 协议全文、队列与背压、安全层/fd 生命周期/软限位
docs/WEB-CONTROL.md  Web 控制台/HTTP API 使用文档（v0.4.0 引入，v0.4.1 token 可选）
docs/SAFETY-DESIGN.md  安全层冻结规范（接口/行为语义；v0.3.0 §9）
docs/SAFETY-RESEARCH.md  开源实现安全机制调研（v0.3.0 设计依据）
docs/INCIDENT-2026-11-22.md  2026-11-22 fd 泄漏/0x80 事故记录
```
