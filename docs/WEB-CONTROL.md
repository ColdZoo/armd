# armd Web 控制台 · 快速释放 torque（v0.4.1）

![armd Web 控制台 · 桌面](screenshots/web-console-desktop.png)

<p align="center"><img src="screenshots/web-console-mobile.png" alt="armd Web 控制台 · 手机" width="360"></p>

> **v0.4.1 变更**：token **完全可选**（用户决定「页面上 token 验证不是必要的」）。
> 不配 `web.token` 时 `/api/*` 无需鉴权、页面打开即用、不会弹 token 框，LAN 直接可访问；
> 需要收紧时再配置 token（行为保留）。默认仍然是 **release-only**（只能释放/急停，不能上力矩）。


> **一句话**：armd 进程内自带一个极简 HTTP 服务 + 单页控制台，浏览器/手机打开就能
> **一键快速释放每条机械臂的 torque**（fail-safe 动作）或触发 E-stop。
> 页面与 API 全部编进二进制，不依赖外部框架/静态文件/CDN，离线局域网可用。
>
> 目标不是替代物理急停，而是给「软件层紧急松臂」一条最短路径：出事时不用找终端、
> 不用连 Unix socket，点一下就把力矩放掉。

配套冻结契约：`/tmp/armd-web-contract.md`；机器可读规范：[`api.json`](api.json)
（`web` 段）；生成文档：[`armd.html`](armd.html)；实现：`src/web.rs` + `web/armd-control.html`。

---

## 1. 为什么需要它（安全动机）

2026-11-22 事故（[`INCIDENT-2026-11-22.md`](INCIDENT-2026-11-22.md)）中，从臂肘部顶住机械限位
持续输出力矩，最终舵机 latch `hardware error 0x80`、串口 fd 泄漏、只能断电恢复。
v0.2.0/v0.3.0 把保护做进了 daemon（堵转/软限位/Bus Watchdog/E-stop 等），但**触发释放的操作路径**
仍然要求你会用 RPC/CLI。v0.4.0 补上最后一段：一个**任何设备浏览器都能打开、只做安全动作**的
控制台——出事时先松力矩，再排查。

设计取舍（为什么它“敢”默认打开且默认只能释放）：

- **默认只监听 `127.0.0.1`**：默认只给本机用；要上 LAN 需显式改 `0.0.0.0:8791`
  （token 可选：v0.4.1 起不再强制，适合家庭/可信网络；需要收紧时再配 token）。
- **默认 release-only（`allow_enable=false`）**：HTTP 只能释放/急停，**不能重新上力矩**。
  最坏情况（误点、同 LAN 设备访问、恶意网页）也只是“松臂”，不会把机械臂突然驱动起来。
- **复用 RPC dispatch**：动作走与 Unix socket 完全相同的 `arm.torque` / `arm.estop` 语义，
  安全层（软限位、硬件保护、事件、审计）全部照旧，不存在第二套控制逻辑。
- **无新依赖**：`std::net::TcpListener` + 每连接一线程，页面 `include_str!` 编入二进制，
  离线 LAN / 下位机都可用。

---

## 2. 快速开始（本机，零配置）

### 2.1 配置 `web` 块

`~/.config/armd/config.json` 的**顶层**（与 `socket`、`arms` 同级）加：

```json
{
  "socket": "/tmp/armd.sock",
  "web": {
    "listen": "127.0.0.1:8791",
    "token": null,
    "allow_enable": false
  },
  "arms": [ "…原有 arms 配置不变…" ]
}
```

| 字段 | 默认 | 说明 |
|---|---|---|
| `web.listen` | `"127.0.0.1:8791"` | HTTP 监听地址（`host:port`，IPv6 用 `[::1]:8791`）。**`web` 字段缺省 = 不启动 Web**（daemon 其余功能完全不受影响）。 |
| `web.token` | `null` | API 访问令牌，**完全可选**（v0.4.1）。默认 `null` = 不鉴权：`/api/*` 无需 token、页面不会弹 token 框，适合家庭/可信网络（此时同 LAN 任何设备都能打开页面并释放 torque）。设置后所有 `/api/*` 需鉴权（`Authorization: Bearer <token>` / `X-Armd-Token` / `?token=`）；用 `openssl rand -hex 24` 生成。配置后页面在收到 401 时会提示输入 token。 |
| `web.allow_enable` | `false` | 是否允许 HTTP API 重新使能 torque（`/api/.../torque/on`）。默认关闭：Web 只能做释放/急停这类 fail-safe 动作，重新上力矩必须走 Unix socket/CLI。 |

> 端口约定：**8791 = Web 控制台**（armd 内置）；8790 = 文档站（`armd --docs`），两者互不冲突。
> 本仓库 `configs/koch.json`、`configs/koch-arm-board.json` 已带 `web` 块（loopback 默认值），
> 拷到 `~/.config/armd/config.json` 后重启即可生效。

### 2.2 重启 armd 并确认 Web 已启动

```bash
# air.my（LaunchAgent 常驻）
launchctl kickstart -k gui/$(id -u)/com.armd
tail -5 /tmp/armd.log
# 期望日志：
# [armd] Web 控制台: http://127.0.0.1:8791/ · 无 token 鉴权（LAN 可直接访问） · allow_enable=false · 动作 API: POST /api/arms/<arm>/torque/off

# 或前台调试
~/.local/bin/armd --config ~/.config/armd/config.json
```

自查：

```bash
curl -s http://127.0.0.1:8791/api/health
# {"ok":true,"service":"armd","version":"0.4.1","ts":1795...}
lsof -nP -iTCP:8791 -sTCP:LISTEN     # 确认进程在监听
```

### 2.3 打开页面

浏览器访问 **<http://127.0.0.1:8791/>**（`/index.html`、`/armd-web` 等价）。

- 页面中文文案，每臂一张卡片：连接状态、力矩、温度/电压、保护/堵转摘要，
  **「释放 torque」** 按钮（主操作）与 **E-stop** 按钮。
- **token 完全可选（v0.4.1）**：默认不配 token，页面打开即可用、**不会弹 token 框**。
  若配置了 `web.token`，页面首次 `/api/*` 请求会收到 401 → 提示输入 token，之后随每个请求带上
  （token 不要存到公开位置；浏览器隐私模式/公共电脑用完关闭）。
- 页面每 1~2 秒轮询 `/api/status`；**页面数据是快照，不是订阅流**，需要 60Hz 实时流请用 Unix socket 订阅。

---

## 3. HTTP API（完整表）

- 帧：HTTP/1.1，`Content-Type: application/json; charset=utf-8`，`Cache-Control: no-store`，
  `Connection: close`。
- 成功响应统一带 `"ok": true`；错误统一 `{"ok":false,"error":{"code":"…","message":"…"}}`。
- 请求体 JSON 可空；`motors` 缺省 = 该臂配置的全部电机；非法值 → 400。
- 路径里的 arm id 可能含 `:`，**客户端必须 URL-encode**（`koch_v1_1:follower` →
  `koch_v1_1%3Afollower`）；服务端 percent-decode（含 `%20` 等）。
- 不支持 `sub.*` 订阅（HTTP 不做流式推送）；HTTP 与 Unix socket RPC 可同时使用。

| 方法 | 路径 | 鉴权 | 请求体 | 成功响应 |
|---|---|---|---|---|
| GET | `/`、`/index.html`、`/armd-web` | 不需要 | — | 单页 HTML（`text/html; charset=utf-8`） |
| GET | `/api/health` | 可选* | — | `{"ok":true,"service":"armd","version":"0.4.1","ts":<ms>}` |
| GET | `/api/status` | 可选* | — | `{"ok":true,"service":"armd","ts":<ms>,"version":"0.4.1","uptime_sec":<int>,"token_required":<bool>,"allow_enable":<bool>,"listen":"<addr>","arms":[…]}`；`arms[]` 与 `arm.list`/`arm.state` 同源，至少含 `id,label,connected,error,hz,sim,port,joints,torque,motor_errors,stalls,protections,safety,stats` |
| POST | `/api/arms/{arm}/torque/off` | 可选* | 可选 `{"motors":[1,2]}` | `{"ok":true,"arm":"<id>","enable":false,"motors":[<实际释放的 motors>],"result":<arm.torque RPC 结果>,"elapsed_ms":<int>}` |
| POST | `/api/arms/{arm}/torque/on` | 可选* | 可选 `{"motors":[…]}` | 同 off（`enable:true`）；**`allow_enable=false` 时 HTTP 403 `forbidden`，不执行任何动作** |
| POST | `/api/torque/off` | 可选* | `{"arm":"<id>","motors":[…]?}` | 同 `/api/arms/{arm}/torque/off`（curl/脚本便利别名） |
| POST | `/api/torque/on` | 可选* | 同上 | 同 on（受 `allow_enable` 限制） |
| POST | `/api/estop` | 可选* | 可选 `{"arms":["<id>",…]}`（缺省 = 全部臂） | `{"ok":true,"results":{"<arm>":{"ok":true,"result":<arm.estop RPC 结果>} 或 {"ok":false,"error":{…}}},"elapsed_ms":<int>}` |
| OPTIONS | 任意路径 | 不需要 | — | 204（CORS 预检） |

\* 默认无 token、无需鉴权（页面不会弹 token 框）；配置了非空 `web.token` 后所有 `/api/*` 需要鉴权，页面 `GET /` 仍不需要 token。

**`token_required`（v0.4.1 新增字段）**：`GET /api/status` 响应里的 `token_required` 表示服务端是否配置了
`web.token`（默认 `false`）。页面据此**隐藏/显示 token 输入 UI**——无 token 时页面不会弹 token 框；
这是新增字段，不影响旧客户端（可忽略）。

### 3.1 动作结果的语义（与 RPC 一致）

- `/torque/off` = `arm.torque {enable:false, motors?}`：立即经该臂 worker 的 **urgent 队列**执行，
  写 `Torque_Enable=0`；**fail-safe，不需要二次确认**。`motors` 缺省为全部电机。
- `/torque/on` = `arm.torque {enable:true, motors?}`：重新使能（会清 stall/protections、
  重武装 Bus Watchdog、重下发 Goal PWM/Profile 上限）。**默认被禁（403）**；页面上的重新使能
  也必须显式确认（且要求 `allow_enable=true`）。
- `/api/estop` = `arm.estop`：torque OFF + 清目标 + 清堵转标记，并发 `estop` 事件；
  **不会自动恢复**（安全语义），需要上层显式给目标 + 重新使能。
- 未显式指定 `motors` 时，响应里的 `motors` 回填该臂配置的全部电机（便于页面展示）。
- 排查细节看 `result`（与 RPC 返回同构，如 `{ok, torque:{id:bool}, warnings?}`）。

### 3.2 响应示例

```json
// GET /api/status（截断）
{
  "ok": true,
  "service": "armd",
  "version": "0.4.1",
  "ts": 1795321234567,
  "uptime_sec": 3621,
  "token_required": false,
  "allow_enable": false,
  "listen": "127.0.0.1:8791",
  "arms": [
    {
      "id": "koch_v1_1:follower",
      "label": "Koch v1.1 从臂 FOLLOWER",
      "connected": true,
      "hz": 60.1,
      "torque": {"1": true, "2": true, "3": true, "4": true, "5": true, "6": true},
      "protections": {},
      "stalls": {},
      "safety": {"stall_protection": true, "soft_limits": true, "bus_watchdog_ms": 2000}
    }
  ]
}
```

```json
// POST /api/torque/off  {"arm":"koch_v1_1:follower","motors":[3]}
{
  "ok": true,
  "arm": "koch_v1_1:follower",
  "enable": false,
  "motors": [3],
  "result": {"ok": true, "torque": {"3": false}},
  "elapsed_ms": 2
}
```

```json
// POST /api/torque/on（默认配置下的拒绝：HTTP 403）
{
  "ok": false,
  "error": {
    "code": "forbidden",
    "message": "Web API 未允许重新使能 torque（配置 web.allow_enable=false）；请用 arm.torque（Unix socket/CLI）显式操作"
  }
}
```

```json
// 鉴权失败（HTTP 401）
{
  "ok": false,
  "error": {
    "code": "unauthorized",
    "message": "缺少或错误的访问 token（Authorization: Bearer <token> / X-Armd-Token / ?token=）"
  }
}
```

### 3.3 curl 示例（默认无 token；配置了 `web.token` 时才需要 `$ARMD_WEB_TOKEN`）

```bash
# 0) 可选：配置了 web.token 时才需要准备 token（生成本身见 §4）
export ARMD_WEB_TOKEN=$(openssl rand -hex 24)
ARMD=http://127.0.0.1:8791
# 下面命令里的 -H "Authorization: ..." 仅配置了 web.token 时需要；默认无 token 直接删掉即可

# 1) 健康检查 / 看状态（默认无 token 直接调；配了 token 时加 -H）
curl -s "$ARMD/api/health"
curl -s -H "Authorization: Bearer $ARMD_WEB_TOKEN" "$ARMD/api/status" | python3 -m json.tool

# 2) 一键释放某条臂的 torque（页面主按钮的等价操作；fail-safe）
curl -s -X POST "$ARMD/api/arms/koch_v1_1%3Afollower/torque/off" \
  -H "Authorization: Bearer $ARMD_WEB_TOKEN" -H 'Content-Type: application/json' -d '{}'

# 3) 只释放指定电机（便利别名 /api/torque/off）
curl -s -X POST "$ARMD/api/torque/off" \
  -H "X-Armd-Token: $ARMD_WEB_TOKEN" -H 'Content-Type: application/json' \
  -d '{"arm":"koch_v1_1:follower","motors":[3]}'

# 4) E-stop 全部臂（也可 {"arms":["koch_v1_1:follower"]} 指定）
curl -s -X POST "$ARMD/api/estop" \
  -H "Authorization: Bearer $ARMD_WEB_TOKEN" -H 'Content-Type: application/json' -d '{}'

# 5) 重新使能：默认配置下被拒（403，不执行任何动作）
curl -s -o /dev/null -w '%{http_code}\n' -X POST "$ARMD/api/torque/on" \
  -H "Authorization: Bearer $ARMD_WEB_TOKEN" -H 'Content-Type: application/json' \
  -d '{"arm":"koch_v1_1:follower"}'
# → 403
```

---

## 4. 鉴权 / CORS / 限制

### 4.1 鉴权（token **完全可选**，默认不鉴权）

**默认（未配置 `web.token`）**：所有 `/api/*` 无需鉴权，页面打开即用、不会弹 token 框；
同一网络内任何设备都能访问页面并释放 torque——这是 v0.4.1 的明确取舍，适合家庭/可信局域网。

**配置了非空 `web.token` 后**（需要收紧时），以下任一方式均可：

1. `Authorization: Bearer <token>`
2. `X-Armd-Token: <token>`
3. `?token=<token>`（注意：token 会进 shell history / 代理和访问日志，**仅临时调试用**）

页面通过 `GET /api/status` 的 `token_required` 字段判断是否显示 token 输入 UI：
无 token（`false`）时页面不会弹 token 框；配置 token 后页面在收到 401 时提示输入。

失败 → HTTP 401 `{"ok":false,"error":{"code":"unauthorized","message":"…"}}`（仅配置 token 后会出现）。
token 比较为常量时间比较。

**生成 token（可选）**：

```bash
openssl rand -hex 24    # 48 个十六进制字符，例如 7f3c…（不要用短/可猜 token）
```

**v0.4.1 规则**：`web.listen` 不是 loopback（`127.0.0.1`/`localhost`/`::1`）且未配置 token 时，
armd **仍会启动 Web**，只在启动日志打印安全 WARNING
（`web.listen=… 不是 loopback 且未设置 web.token：同局域网内任何设备都可访问控制台并释放 torque…`）。
适合家庭可信网络；不可信网络/需要收紧时配置非空 token，或不要 `0.0.0.0` 监听。

### 4.2 CORS

允许任意 Origin（`Access-Control-Allow-Origin: *`）；允许方法 `GET, POST, OPTIONS`；
允许头 `Content-Type, Authorization, X-Armd-Token`；`OPTIONS` 预检返回 204。
这是为了支持手机浏览器/其他设备上的页面直接调用（页面与 API 同源时其实用不到）。

### 4.3 限额

| 项目 | 限制 |
|---|---|
| 请求体 | JSON（可空），≤ 64 KiB |
| 请求头 | ≤ 16 KiB |
| socket 读写超时 | 5 s |
| 连接 | 每连接一个线程，响应后 `Connection: close`（HTTP/1.1 短连接） |
| 缓存 | `Cache-Control: no-store`（状态/动作响应不缓存，避免页面显示旧数据） |

### 4.4 HTTP 错误码

| HTTP | code | 含义 |
|---|---|---|
| 400 | `bad_request` | JSON 非法、`motors` 不是 0~253 整数数组、缺少 `arm` 等 |
| 401 | `unauthorized` | token 缺失/错误（仅配置了 `web.token` 时会出现） |
| 403 | `forbidden` | `allow_enable=false` 时调用 torque/on（不执行动作） |
| 404 | `not_found` | 路径不存在 / 未知动作 / arm 不存在（RPC `no_such_arm` 映射为 HTTP 404） |
| 405 | `method_not_allowed` | 动作接口只支持 POST |
| 500 | `internal` | RPC 内部错误（`serial_error`/`timeout` 等非 4xx 错误映射） |

---

## 5. 安全模型（务必读完再上 LAN）

1. **Web 默认只能释放，不能上力矩。** `allow_enable=false` 时 `torque/on` 一律 403 且不执行；
   重新上力矩必须走本机 Unix socket/CLI（`arm.torque enable=true`）并现场确认。
2. **释放 = 失去保持力，不是“停一下”。** torque OFF 后机械臂靠重力/外力会掉或自由活动；
   **点按钮前先托住/固定机械臂**，E-stop 还会清目标，需要重新给目标 + 使能才能恢复。
3. **token 完全可选（v0.4.1）**：默认无鉴权，**同一局域网内任何设备**打开页面就能释放 torque
   （只有 fail-safe 方向，不能上力矩）。适合家庭/可信网络；不可信网络请配置 `web.token`
   （用 `openssl rand -hex 24` 生成，不要用 `armd`、`123456`、机器人名等可猜值；token 不要提交进
   git、不要发群里/截图）。
4. **不要把 8791 直接暴露到公网。** 即使只做 fail-safe 也不建议端口映射；如需远程，用 SSH 端口转发、
   Tailscale/WireGuard 等 VPN/隧道。Web 是明文 HTTP，不提供 TLS——配了 token 时 token 也会明文过网。
5. **无 token 的暴露面**：不仅局域网设备，本机/同 LAN 浏览器里的任意网页也可能向该地址发 POST
   （浏览器不阻止跨站请求，CORS 只是不让它读响应）。介意误操作/跨站风险就配置 token 收紧。
6. **权限边界**：Web 动作与 Unix socket RPC 同权限（本机 socket 是 `0600`，Web 默认无鉴权/可配 token）；
   Web 不是独立看门狗——armd 进程崩溃时 Web 一起失效；进程崩溃兜底是舵机的 Bus Watchdog。
7. **审计**：动作会体现在 `arm.state`（`torque`/`goals`/`protections`）、`event:"estop"`、
   `stats.torque_offs` 和 armd 日志里；不要把它当无痕操作。

---

## 6. 局域网 / 手机访问（air.my 场景）

目标：手机/平板在同一 LAN 打开页面，一键松臂。air.my 上步骤如下：

### 6.1 配置：bind 0.0.0.0（token 可选）

`~/.config/armd/config.json` 顶层：

```json
{
  "web": {
    "listen": "0.0.0.0:8791",
    "token": null,
    "allow_enable": false
  }
}
```

`token: null` = 无鉴权（默认，适合家庭/可信网络，手机打开即用）；需要收紧时填
`openssl rand -hex 24` 的输出并重启 armd。

```bash
# 可选：需要收紧时才生成 token
openssl rand -hex 24
launchctl kickstart -k gui/$(id -u)/com.armd
tail -5 /tmp/armd.log         # 期望：Web 控制台: http://0.0.0.0:8791/ · 无 token 鉴权（LAN 可直接访问） · allow_enable=false
# 未配 token 且绑 0.0.0.0 时，日志还会有一行安全 WARNING（正常，不是错误）
```

### 6.2 访问

- 本机/手机浏览器：**<http://air.my:8791/>**
  （air.my 的 LAN 名称解析见 `/Users/adam/.home-resources/HOME.md`；解析不了就用本机 LAN IP，
  如 `http://192.168.x.x:8791/`）
- **默认无 token**：手机浏览器打开即可用，页面不会弹 token 框。
- （可选）若配置了 `web.token`，页面提示时输入 §6.1 生成的值。
- 手机与 air.my 需在同一网段；用 `curl http://air.my:8791/api/health` 验证（配了 token 时加 `-H`）。

### 6.3 验证与防火墙

```bash
lsof -nP -iTCP:8791 -sTCP:LISTEN          # 期望：armd … TCP *:8791 (LISTEN)
curl -s http://air.my:8791/api/health     # 默认无 token 直接可用（→ {"ok":true,...}）
# 配了 token 时：curl -s -H "Authorization: Bearer $TOKEN" http://air.my:8791/api/health
```

- **macOS 防火墙**：系统设置 → 网络 → 防火墙，允许 `armd` 接受传入连接；
  第一次监听非 loopback 时可能弹「是否允许 armd 接受传入网络连接」→ 允许。
- 改完配置必须重启 armd；`allow_enable` 保持 `false`。
- 不想上 LAN 时改回 `127.0.0.1:8791`（token 可留可删）并重启。

### 6.4 ARM 下位机（`configs/koch-arm-board.json`）

板上同理：`web.listen` 改成 `0.0.0.0:8791`（token 可选：家庭可信网络可不配；需要收紧时配
`openssl rand -hex 24` 的 token），systemd 管理时确认 `/etc/armd/config.json` 有 `web` 块，
`sudo systemctl restart armd`；用 `http://arm-board.my:8791/` 访问。仓库里的 board 配置默认仍只绑
loopback，需要手机访问时再按上面改（不可信网络务必配 token，或不要绑 `0.0.0.0`）。

---

## 7. 排障

| 症状 | 常见原因 | 处置 |
|---|---|---|
| `curl: (7) Failed to connect / Connection refused` | `web` 字段缺省（Web 未启用）、`listen` 拼错/端口被占、armd 没在跑、bind 失败 | 看 `tail /tmp/armd.log` 是否有「Web 控制台未启动」；`lsof -nP -iTCP:8791 -sTCP:LISTEN` 看占用；确认 `web` 在 config **顶层**；重启 armd |
| 日志 `WARNING(Web 安全)：web.listen=… 不是 loopback 且未设置 web.token…` | 绑了 `0.0.0.0:8791` 且未配 token（v0.4.1 **允许启动**，仅安全警告） | 正常提示：家庭/可信网络可忽略（同 LAN 任何设备可释放 torque）；需要收紧按 §6.1 配 token |
| 日志「bind … 失败」/ `Address already in use` | 8791 被别的进程占用 | `lsof -nP -iTCP:8791 -sTCP:LISTEN` 找出进程；换端口（如 8792）或停掉占用者 |
| 401 `unauthorized` | 仅配置了 `web.token` 才会出现：未带/带错/`Bearer ` 前缀漏空格 | 用 `-H "Authorization: Bearer $TOKEN"` / `-H "X-Armd-Token: $TOKEN"` 重试；页面重新输入 token；确认重启后 token 与配置一致（默认无 token 时不会 401） |
| 403 `forbidden` | 调了 `torque/on`/`/api/torque/on`，而 `allow_enable=false`（默认） | **预期行为**。重新上力矩用本机 Unix socket/CLI：`armd_client torque <arm> 1`；确实要开 Web 使能再改配置（危险，需现场确认） |
| 404 `not_found` | 路径拼错（`/api/arm/…` 少 s、`torque/off` 写成 `torque_off`）、arm id 没 URL-encode（`:` 原样）、arm 不存在 | 按 §3 表核对；arm id 用 `%3A`；`curl /api/status` 确认 arm id 拼写 |
| 405 `method_not_allowed` | 动作接口用了 GET | 动作一律 POST（`-X POST`） |
| 400 `bad_request` | 请求体不是合法 JSON、`motors` 不是数组/越界、缺 `arm` | 用 `-d '{"arm":"…","motors":[3]}'` 形式，注意 shell 引号 |
| 页面打开是空白/一直旧数据 | 浏览器缓存/页面脚本报错/armd 重启过 | 强制刷新（Cmd+Shift+R）；直接开 `http://127.0.0.1:8791/api/health` 验证后端；页面轮询快照，armd 重启后重新打开页面 |
| 页面能开但点按钮 401 | token 没输入/输错；刷新后需重新输入 | 页面提示处重新填 token；或先 curl 验证 token 正确 |
| 手机打不开 `http://air.my:8791/` | 手机不同网段 / 名称解析失败 / 防火墙拦 / 绑的是 127.0.0.1 | 同网段；用 LAN IP；查防火墙；确认 `web.listen` 是 `0.0.0.0`；用 curl 分步定位（见 §6.3） |

---

## 8. 安全注意事项（发布前 checklist）

- [ ] **先托住/固定机械臂**，再点「释放 torque」；torque OFF 后失去保持力，关节会因重力下落。
- [ ] `allow_enable` 保持 `false`；确需 Web 上力矩时，页面必须显式二次确认，且必须现场有人看着。
- [ ] token 可选（v0.4.1）：家庭/可信网络可不配，页面打开即用；同 LAN 不可信时**务必**配置
      `web.token`（`openssl rand -hex 24` 生成；token 不入 git、不截图、不外发）。
- [ ] 不要对公网做 8791 端口映射；远程访问走 SSH 隧道/VPN。
- [ ] Web 只是软件通道，**不能替代物理急停/断电**；总线卡死时 Web 也可能无响应（此时用急停/断电）。
- [ ] 释放后先看 `/api/status` 的 `torque` 全为 `false`，再接近/移动机构。
- [ ] 每次改 `web` 配置后重启 armd 并确认日志；默认配置只绑 loopback，改成 `0.0.0.0`
      前先确认网络是否可信（不可信就配 token；未配 token 时会打印安全 WARNING，功能正常）。

---

## 9. 相关文档

- [`../README.md`](../README.md) —— 项目总览与快速开始（含 Web 控制台小节）
- [`DESIGN.md`](DESIGN.md) §19「内置 Web 控制台（v0.4.0 引入，v0.4.1 token 可选）」—— 进程/线程模型、为何不加依赖、鉴权设计
- [`api.json`](api.json) `web` 段 / [`armd.html`](armd.html) Web 章节 —— 机器可读 + 生成版 API 规范
- [`SAFETY-DESIGN.md`](SAFETY-DESIGN.md) —— 安全层冻结规范（torque/estop 的 RPC 语义）
- [`INCIDENT-2026-11-22.md`](INCIDENT-2026-11-22.md) —— 事故记录（为什么默认只能释放）
- `/tmp/armd-web-contract.md` —— v0.4.0 Web 控制台冻结接口契约（v0.4.1 起 token 部分被用户决定覆盖：token 可选）
