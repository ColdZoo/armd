#![cfg(unix)]
//! armd v0.4.0 内置 Web 控制台 / HTTP API 集成测试（契约：`/tmp/armd-web-contract.md`）。
//!
//! 起**真实 armd 进程**（配置里的 sim 臂 + `web` 块），用 std 手写 HTTP/1.1 客户端
//! （TcpStream 写请求 → 读到 EOF → 解析状态行/头部/JSON 体）验证：
//!
//! 1. `GET /api/health`：200、`ok/service/version/ts`；
//! 2. `GET /api/status`：arms 与 `arm.list`/`arm.state` 同源（sim/connected/hz/torque/safety/stats 等）；
//! 3. `GET /`、`/index.html`、`/armd-web`：200 `text/html`（页面无需 token）；
//! 4. 释放 torque：Unix socket RPC 先上力矩 → `POST /api/arms/sim/torque/off` → 200 且
//!    `arm.state.torque` 全 false、寄存器 Torque_Enable(64) 回读 0；
//! 5. URL 编码 arm id（`sim:test` → `sim%3Atest`）percent-decode；`/api/torque/off` 别名；
//! 6. `POST /api/estop`：200、`results` 映射、所有 torque false；
//! 7. `allow_enable=false`：`torque/on` → 403 forbidden 且不产生任何动作（torque 仍 false）；
//! 8. `allow_enable=true`（第二个 daemon）：`torque/on` → 200 且 torque true；
//! 9. token 鉴权：无/错误 token 401，`Bearer` / `X-Armd-Token` / `?token=` 任一种 200；
//! 10. 未知路径 404；已知动作路径上的非 POST 方法 405（且不执行动作）；
//! 11. 回归：HTTP 轮询期间 Unix socket RPC（arm.state / 订阅）照常工作，`seq` 持续推进。
//!
//! - 只用 std + serde_json（不新增依赖）；临时目录/socket/identity/profile/日志全在
//!   `std::env::temp_dir()` 下，绝不碰生产 `/tmp/armd.sock` 或用户配置；
//! - 运行：`cargo test --test web_control`（cargo 会先构建 `armd`，路径取
//!   `env!("CARGO_BIN_EXE_armd")`）；
//! - 调试：`ARMD_TEST_KEEP=1 cargo test --test web_control -- --nocapture` 保留临时目录。

use serde_json::{json, Value};
use std::fs::{self, File};
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::os::unix::net::UnixStream;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc::{channel, Receiver, RecvTimeoutError};
use std::time::{Duration, Instant};

/// 测试 sim 臂的电机 id。
const MOTORS: [u8; 6] = [1, 2, 3, 4, 5, 6];
/// 测试配置里的 arm label（status 应原样返回）。
const ARM_LABEL: &str = "web 测试臂";
/// Torque_Enable 寄存器地址（Dynamixel X 系列 RAM 区 64）。
const ADDR_TORQUE_ENABLE: u16 = 64;

static NEXT_DAEMON: AtomicU64 = AtomicU64::new(0);

// ---------------------------------------------------------------- 手写 HTTP/1.1 客户端

struct HttpRequest {
    method: &'static str,
    path: String,
    headers: Vec<(String, String)>,
    body: Option<Vec<u8>>,
}

impl HttpRequest {
    fn get(path: impl Into<String>) -> Self {
        Self { method: "GET", path: path.into(), headers: Vec::new(), body: None }
    }

    fn post(path: impl Into<String>) -> Self {
        Self { method: "POST", path: path.into(), headers: Vec::new(), body: None }
    }

    fn post_json(path: impl Into<String>, body: &Value) -> Self {
        Self {
            method: "POST",
            path: path.into(),
            headers: Vec::new(),
            body: Some(body.to_string().into_bytes()),
        }
    }

    fn header(mut self, name: &str, value: &str) -> Self {
        self.headers.push((name.to_string(), value.to_string()));
        self
    }
}

#[derive(Debug)]
struct HttpResponse {
    status: u16,
    reason: String,
    headers: Vec<(String, String)>,
    body: Vec<u8>,
}

impl HttpResponse {
    fn header(&self, name: &str) -> Option<&str> {
        self.headers
            .iter()
            .find(|(k, _)| k.eq_ignore_ascii_case(name))
            .map(|(_, v)| v.as_str())
    }

    fn content_type(&self) -> &str {
        self.header("content-type").unwrap_or("")
    }

    fn text(&self) -> String {
        String::from_utf8_lossy(&self.body).to_string()
    }

    fn json(&self) -> Value {
        serde_json::from_slice(&self.body).unwrap_or_else(|e| {
            panic!(
                "响应体不是合法 JSON: {e}\nHTTP {} {}\nheaders: {:?}\nbody: {}",
                self.status,
                self.reason,
                self.headers,
                self.text()
            )
        })
    }
}

/// 建立 TCP 连接 → 写完整 HTTP/1.1 请求 → 读到 EOF → 解析状态行/头部/体。
fn http(addr: &str, req: &HttpRequest) -> HttpResponse {
    let stream = TcpStream::connect(addr)
        .unwrap_or_else(|e| panic!("连接 HTTP 服务 {addr} 失败: {e}"));
    stream.set_read_timeout(Some(Duration::from_secs(10))).expect("设置 HTTP 读超时");
    stream.set_write_timeout(Some(Duration::from_secs(10))).expect("设置 HTTP 写超时");

    let mut head = format!(
        "{} {} HTTP/1.1\r\nHost: {addr}\r\nConnection: close\r\nAccept: */*\r\n",
        req.method, req.path
    );
    let has_content_type =
        req.headers.iter().any(|(k, _)| k.eq_ignore_ascii_case("content-type"));
    if req.method == "POST" && !has_content_type {
        head.push_str("Content-Type: application/json\r\n");
    }
    for (name, value) in &req.headers {
        head.push_str(&format!("{name}: {value}\r\n"));
    }
    let body = req.body.clone().unwrap_or_default();
    if req.method == "POST" {
        head.push_str(&format!("Content-Length: {}\r\n", body.len()));
    }
    head.push_str("\r\n");

    let mut stream = stream;
    stream
        .write_all(head.as_bytes())
        .unwrap_or_else(|e| panic!("写 HTTP 请求头失败: {e}"));
    if !body.is_empty() {
        stream
            .write_all(&body)
            .unwrap_or_else(|e| panic!("写 HTTP 请求体失败: {e}"));
    }
    stream.flush().expect("flush HTTP 请求");

    let mut raw = Vec::new();
    stream
        .read_to_end(&mut raw)
        .unwrap_or_else(|e| panic!("读 HTTP 响应失败: {e}"));
    parse_http_response(&raw, &req.method, &req.path)
}

fn parse_http_response(raw: &[u8], method: &str, path: &str) -> HttpResponse {
    assert!(!raw.is_empty(), "{method} {path}: HTTP 响应为空（连接被关闭但没有数据）");
    let header_end = raw
        .windows(4)
        .position(|w| w == b"\r\n\r\n")
        .unwrap_or_else(|| {
            panic!(
                "{method} {path}: HTTP 响应缺少 \\r\\n\\r\\n；原始响应: {:?}",
                String::from_utf8_lossy(raw)
            )
        });
    let head = String::from_utf8_lossy(&raw[..header_end]).to_string();
    let body = raw[header_end + 4..].to_vec();
    let mut lines = head.split("\r\n");
    let status_line = lines.next().unwrap_or_default();
    let mut parts = status_line.split_whitespace();
    let _version = parts.next().unwrap_or_default();
    let status: u16 = parts
        .next()
        .and_then(|s| s.parse().ok())
        .unwrap_or_else(|| panic!("{method} {path}: 非法状态行: {status_line:?}"));
    let reason = parts.next().unwrap_or_default().to_string();
    let mut headers = Vec::new();
    for line in lines {
        if let Some((name, value)) = line.split_once(':') {
            headers.push((name.trim().to_string(), value.trim().to_string()));
        }
    }
    let response = HttpResponse { status, reason, headers, body };
    if let Some(len) = response.header("content-length") {
        let len: usize = len.parse().unwrap_or_else(|_| {
            panic!("{method} {path}: 非法 Content-Length {len:?}")
        });
        assert_eq!(
            response.body.len(),
            len,
            "{method} {path}: Content-Length {len} 与实际 body {} 不一致",
            response.body.len()
        );
    }
    response
}

fn http_get(addr: &str, path: impl Into<String>) -> HttpResponse {
    http(addr, &HttpRequest::get(path))
}

fn http_post(addr: &str, path: impl Into<String>) -> HttpResponse {
    http(addr, &HttpRequest::post(path))
}

// ---------------------------------------------------------------- HTTP 断言辅助

fn expect_status(resp: &HttpResponse, want: u16, what: &str) {
    assert_eq!(
        resp.status,
        want,
        "{what}: 期望 HTTP {want}，实际 {} {}\nheaders: {:?}\nbody: {}",
        resp.status,
        resp.reason,
        resp.headers,
        resp.text()
    );
}

fn expect_json_ok(resp: &HttpResponse, what: &str) -> Value {
    expect_status(resp, 200, what);
    assert!(
        resp.content_type().starts_with("application/json"),
        "{what}: Content-Type 应为 application/json，实际 {:?}",
        resp.content_type()
    );
    let v = resp.json();
    assert_eq!(v["ok"], json!(true), "{what}: 响应 ok 应为 true: {v}");
    v
}

fn expect_json_error(resp: &HttpResponse, want_status: u16, want_code: &str, what: &str) -> Value {
    expect_status(resp, want_status, what);
    assert!(
        resp.content_type().starts_with("application/json"),
        "{what}: Content-Type 应为 application/json，实际 {:?}",
        resp.content_type()
    );
    let v = resp.json();
    assert_eq!(v["ok"], json!(false), "{what}: 错误响应 ok 应为 false: {v}");
    let code = v["error"]["code"].as_str().unwrap_or_else(|| {
        panic!("{what}: 错误响应缺少 error.code: {v}")
    });
    assert_eq!(code, want_code, "{what}: error.code 期望 {want_code:?}，实际 {code:?}: {v}");
    assert!(
        v["error"]["message"].as_str().map(|m| !m.is_empty()).unwrap_or(false),
        "{what}: error.message 应为非空字符串: {v}"
    );
    v
}

fn arm_in_status<'a>(status: &'a Value, id: &str) -> &'a Value {
    status["arms"]
        .as_array()
        .and_then(|arms| arms.iter().find(|a| a["id"].as_str() == Some(id)))
        .unwrap_or_else(|| panic!("GET /api/status.arms 里没有 arm {id:?}: {status}"))
}

fn torque_map(obj: &Value, what: &str) -> Vec<(u8, bool)> {
    let map = obj
        .as_object()
        .unwrap_or_else(|| panic!("{what}: 期望 torque 对象，实际 {obj}"));
    assert_eq!(map.len(), MOTORS.len(), "{what}: torque 应有 {} 个电机: {obj}", MOTORS.len());
    MOTORS
        .iter()
        .map(|m| {
            let key = m.to_string();
            let on = map
                .get(&key)
                .and_then(Value::as_bool)
                .unwrap_or_else(|| panic!("{what}: torque 缺少电机 {m} 的 bool: {obj}"));
            (*m, on)
        })
        .collect()
}

fn assert_torque_all(obj: &Value, expected: bool, what: &str) {
    for (motor, on) in torque_map(obj, what) {
        assert_eq!(on, expected, "{what}: 电机 {motor} 的 torque 期望 {expected}，实际 {on}: {obj}");
    }
}

fn is_torque_all(state: &Value, expected: bool) -> bool {
    match state["torque"].as_object() {
        Some(map) => {
            MOTORS.iter().all(|m| map.get(&m.to_string()).and_then(Value::as_bool) == Some(expected))
        }
        None => false,
    }
}

// ---------------------------------------------------------------- Unix socket NDJSON RPC 客户端

struct RpcClient {
    reader: BufReader<UnixStream>,
    next_id: u64,
    socket: PathBuf,
}

impl RpcClient {
    fn connect(socket: &Path) -> RpcClient {
        let mut last_err = None;
        for _ in 0..250 {
            match UnixStream::connect(socket) {
                Ok(stream) => {
                    let _ = stream.set_read_timeout(Some(Duration::from_secs(10)));
                    let _ = stream.set_write_timeout(Some(Duration::from_secs(10)));
                    return RpcClient {
                        reader: BufReader::new(stream),
                        next_id: 1,
                        socket: socket.to_path_buf(),
                    };
                }
                Err(e) => {
                    last_err = Some(e);
                    std::thread::sleep(Duration::from_millis(20));
                }
            }
        }
        panic!("无法连接 armd Unix socket {}: {last_err:?}", socket.display());
    }

    /// 返回 Ok(result) 或 Err(error)（服务端错误对象）。
    fn call(&mut self, method: &str, params: &Value) -> Result<Value, Value> {
        let id = self.next_id;
        self.next_id += 1;
        let request = serde_json::to_string(&json!({"id": id, "method": method, "params": params}))
            .expect("序列化 RPC 请求");
        {
            let stream = self.reader.get_mut();
            stream
                .write_all(request.as_bytes())
                .and_then(|_| stream.write_all(b"\n"))
                .and_then(|_| stream.flush())
                .unwrap_or_else(|e| {
                    panic!("写 RPC {method} 到 {} 失败: {e}", self.socket.display())
                });
        }
        for _ in 0..32 {
            let mut line = String::new();
            match self.reader.read_line(&mut line) {
                Ok(0) => panic!(
                    "等待 {method} 响应时 armd 关闭了连接（{}）",
                    self.socket.display()
                ),
                Ok(_) => {}
                Err(e) => panic!("等待 {method} 响应时读 socket 失败: {e}"),
            }
            let text = line.trim();
            if text.is_empty() {
                continue;
            }
            let frame: Value = serde_json::from_str(text)
                .unwrap_or_else(|e| panic!("{method} 响应不是合法 JSON: {e}\n原文: {text}"));
            if frame["id"].as_u64() != Some(id) {
                // RPC 连接上一般不会有推送帧；出现了就跳过。
                continue;
            }
            if let Some(err) = frame.get("error").filter(|e| !e.is_null()) {
                return Err(err.clone());
            }
            return Ok(frame.get("result").cloned().unwrap_or(Value::Null));
        }
        panic!("{method}: 收到 32 个 id 不匹配的帧，仍未等到 id={id} 的响应");
    }

    fn call_ok(&mut self, method: &str, params: &Value) -> Value {
        match self.call(method, params) {
            Ok(v) => v,
            Err(e) => panic!("RPC {method} 失败: {e}\nparams: {params}"),
        }
    }

    fn state(&mut self, arm: &str) -> Value {
        self.call_ok("arm.state", &json!({"arm": arm}))
    }

    fn read_register(&mut self, arm: &str, motor: u8, address: u16, length: u16) -> i64 {
        let result = self.call_ok(
            "arm.read_register",
            &json!({"arm": arm, "motor": motor, "address": address, "length": length}),
        );
        result["value"].as_i64().unwrap_or_else(|| {
            panic!(
                "arm.read_register(arm={arm}, motor={motor}, addr={address}) 缺少 value: {result}"
            )
        })
    }
}

/// 轮询 arm.state 直到 connected=true 且 joints 非空（sim worker 已有数据）。
fn wait_rpc_connected(rpc: &mut RpcClient, arm: &str, timeout: Duration) -> Value {
    let deadline = Instant::now() + timeout;
    let mut last = Value::Null;
    while Instant::now() < deadline {
        last = rpc.state(arm);
        let connected = last["connected"].as_bool() == Some(true);
        let joints = last["joints"].as_object().map(|o| !o.is_empty()).unwrap_or(false);
        if connected && joints {
            return last;
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    panic!("{timeout:?} 内 arm {arm:?} 未 connected（或 joints 为空）；最后 arm.state: {last}");
}

/// 轮询 arm.state 直到所有电机 torque 等于期望值。
fn wait_rpc_torque(rpc: &mut RpcClient, arm: &str, expected: bool, timeout: Duration) -> Value {
    let deadline = Instant::now() + timeout;
    let mut last = Value::Null;
    while Instant::now() < deadline {
        last = rpc.state(arm);
        if is_torque_all(&last, expected) {
            return last;
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    panic!("{timeout:?} 内 arm {arm:?} 的 torque 未全部变为 {expected}；最后 arm.state: {last}");
}

/// 通过 Unix socket RPC 给全部电机上/下力矩（绕开 Web 的 allow_enable 门控）。
fn rpc_set_torque(rpc: &mut RpcClient, arm: &str, enable: bool) {
    let result = rpc.call_ok("arm.torque", &json!({"arm": arm, "enable": enable}));
    assert_eq!(result["ok"], json!(true), "arm.torque enable={enable} 应成功: {result}");
    wait_rpc_torque(rpc, arm, enable, Duration::from_secs(3));
}

/// 逐个读 Torque_Enable(64) 寄存器并断言全为 0/1（验证真实动作而非仅状态缓存）。
fn assert_torque_register(rpc: &mut RpcClient, arm: &str, expected_on: bool) {
    let want = if expected_on { 1 } else { 0 };
    for motor in MOTORS {
        let value = rpc.read_register(arm, motor, ADDR_TORQUE_ENABLE, 1);
        assert_eq!(
            value, want,
            "arm {arm:?} 电机 {motor} 的 Torque_Enable(64) 应为 {want}，实际 {value}"
        );
    }
}

// ---------------------------------------------------------------- 订阅客户端（回归测试用）

struct Subscriber {
    rx: Receiver<Value>,
}

impl Subscriber {
    fn wait_for(&self, timeout: Duration, pred: impl Fn(&Value) -> bool) -> Option<Value> {
        let deadline = Instant::now() + timeout;
        loop {
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return None;
            }
            match self.rx.recv_timeout(left) {
                Ok(frame) => {
                    if pred(&frame) {
                        return Some(frame);
                    }
                }
                Err(RecvTimeoutError::Timeout) | Err(RecvTimeoutError::Disconnected) => {
                    return None
                }
            }
        }
    }
}

fn subscribe(daemon: &WebDaemon, arms: &[&str]) -> Subscriber {
    let mut stream = UnixStream::connect(&daemon.socket).unwrap_or_else(|e| {
        panic!("订阅连接 armd socket {} 失败: {e}", daemon.socket.display())
    });
    stream
        .set_read_timeout(Some(Duration::from_secs(5)))
        .expect("设置订阅读超时");
    let request = json!({
        "id": 1,
        "method": "sub.subscribe",
        "params": {"arms": arms, "rate_hz": 60.0},
    })
    .to_string();
    stream
        .write_all(request.as_bytes())
        .and_then(|_| stream.write_all(b"\n"))
        .and_then(|_| stream.flush())
        .expect("写 sub.subscribe");

    let mut reader = BufReader::new(stream);
    let mut line = String::new();
    reader.read_line(&mut line).expect("读 sub.subscribe 响应");
    let frame: Value = serde_json::from_str(line.trim()).unwrap_or_else(|e| {
        panic!("sub.subscribe 响应不是合法 JSON: {e}\n原文: {line}")
    });
    assert!(frame.get("error").is_none(), "sub.subscribe 失败: {frame}");

    let (tx, rx) = channel::<Value>();
    std::thread::Builder::new()
        .name("web-test-sub".into())
        .spawn(move || loop {
            let mut line = String::new();
            match reader.read_line(&mut line) {
                Ok(0) => break,
                Ok(_) => {
                    let text = line.trim();
                    if text.is_empty() {
                        continue;
                    }
                    if let Ok(frame) = serde_json::from_str::<Value>(text) {
                        if tx.send(frame).is_err() {
                            break;
                        }
                    }
                }
                Err(_) => break,
            }
        })
        .expect("spawn 订阅线程");
    Subscriber { rx }
}

// ---------------------------------------------------------------- armd 测试进程

struct DaemonOpts {
    arm_id: String,
    token: Option<String>,
    allow_enable: bool,
}

impl Default for DaemonOpts {
    fn default() -> Self {
        Self { arm_id: "sim".into(), token: None, allow_enable: false }
    }
}

struct WebDaemon {
    #[allow(dead_code)] // 仅用于日志/调试定位
    label: String,
    dir: PathBuf,
    socket: PathBuf,
    log: PathBuf,
    listen: String,
    arm_id: String,
    child: Option<Child>,
}

impl WebDaemon {
    /// 起一个独立 armd：唯一临时目录 + 空闲端口，等待 Unix socket 与 HTTP 页面同时就绪。
    fn spawn(label: &str, opts: DaemonOpts) -> WebDaemon {
        let seq = NEXT_DAEMON.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "armd-web-test-{}-{}-{}",
            std::process::id(),
            seq,
            label
        ));
        let log_tail = |dir: &Path| -> String {
            let text = fs::read_to_string(dir.join("daemon.log")).unwrap_or_default();
            let lines: Vec<&str> = text.lines().collect();
            let start = lines.len().saturating_sub(40);
            lines[start..].join("\n")
        };

        for attempt in 0..4 {
            let _ = fs::remove_dir_all(&dir);
            fs::create_dir_all(&dir)
                .unwrap_or_else(|e| panic!("创建临时目录 {} 失败: {e}", dir.display()));
            let socket = dir.join("armd.sock");
            let socket_text = socket.to_string_lossy().to_string();
            // macOS 的 sockaddr_un.sun_path 只有 104 字节。
            assert!(
                socket_text.len() < 100,
                "临时 socket 路径太长（macOS 上限 104 字节）: {socket_text}"
            );
            let identity = dir.join("identity.json");
            let profile = dir.join("profile.json");
            let config_path = dir.join("config.json");
            let log = dir.join("daemon.log");
            let listen = format!("127.0.0.1:{}", free_tcp_port());
            let config = json!({
                "socket": socket_text,
                "identity": identity.to_string_lossy(),
                "web": {
                    "listen": listen,
                    "token": opts.token,
                    "allow_enable": opts.allow_enable,
                },
                "arms": [arm_config_json(&opts.arm_id, &profile.to_string_lossy())],
            });
            fs::write(&config_path, serde_json::to_string_pretty(&config).expect("序列化配置"))
                .unwrap_or_else(|e| panic!("写测试配置 {} 失败: {e}", config_path.display()));

            let log_file = File::create(&log)
                .unwrap_or_else(|e| panic!("创建 daemon 日志 {} 失败: {e}", log.display()));
            let child = Command::new(env!("CARGO_BIN_EXE_armd"))
                .arg("--config")
                .arg(&config_path)
                .stdin(Stdio::null())
                .stdout(Stdio::null())
                .stderr(Stdio::from(log_file))
                .spawn()
                .unwrap_or_else(|e| {
                    panic!(
                        "无法启动 armd（{}）: {e}\n（cargo test 会自动构建并使用 CARGO_BIN_EXE_armd）",
                        env!("CARGO_BIN_EXE_armd")
                    )
                });

            let mut daemon = WebDaemon {
                label: label.to_string(),
                dir: dir.clone(),
                socket: socket.clone(),
                log: log.clone(),
                listen: listen.clone(),
                arm_id: opts.arm_id.clone(),
                child: Some(child),
            };
            match daemon.wait_ready(&socket, &listen, Duration::from_secs(8)) {
                Ok(()) => return daemon,
                Err(msg) => {
                    let tail = log_tail(&dir);
                    daemon.kill_child();
                    // 端口竞争（bind 失败）时换端口重试；其它启动错误直接失败。
                    if tail.contains("Web 控制台未启动") && attempt < 3 {
                        eprintln!(
                            "[web_control] armd[{label}] 第 {} 次启动 web bind 失败，换端口重试",
                            attempt + 1
                        );
                        continue;
                    }
                    panic!("armd[{label}] 启动失败: {msg}\narmd 日志:\n{tail}");
                }
            }
        }
        unreachable!("armd[{label}] 启动重试次数用尽")
    }

    fn wait_ready(
        &mut self,
        socket: &Path,
        listen: &str,
        timeout: Duration,
    ) -> Result<(), String> {
        let deadline = Instant::now() + timeout;
        loop {
            if let Some(status) = self
                .child
                .as_mut()
                .expect("child")
                .try_wait()
                .unwrap_or_else(|e| panic!("waitpid armd 失败: {e}"))
            {
                return Err(format!("armd 启动即退出（{status}）"));
            }
            let socket_ok = UnixStream::connect(socket).is_ok();
            let http_ok = http_page_ready(listen);
            if socket_ok && http_ok {
                return Ok(());
            }
            if Instant::now() >= deadline {
                return Err(format!(
                    "{:?} 内未就绪（{listen}）：unix_socket_ok={socket_ok}, http_page_ok={http_ok}",
                    timeout
                ));
            }
            std::thread::sleep(Duration::from_millis(20));
        }
    }

    fn addr(&self) -> &str {
        &self.listen
    }

    fn rpc(&self) -> RpcClient {
        RpcClient::connect(&self.socket)
    }

    fn connected_rpc(&self) -> RpcClient {
        let mut rpc = self.rpc();
        wait_rpc_connected(&mut rpc, &self.arm_id, Duration::from_secs(5));
        rpc
    }

    fn log_tail(&self) -> String {
        let text = fs::read_to_string(&self.log).unwrap_or_default();
        let lines: Vec<&str> = text.lines().collect();
        let start = lines.len().saturating_sub(40);
        lines[start..].join("\n")
    }

    fn kill_child(&mut self) {
        if let Some(mut child) = self.child.take() {
            let _ = child.kill();
            let _ = child.wait();
        }
    }

    fn stop(&mut self) {
        self.kill_child();
        if std::env::var_os("ARMD_TEST_KEEP").is_some() {
            eprintln!("[web_control] 保留测试目录: {}", self.dir.display());
        } else {
            let _ = fs::remove_dir_all(&self.dir);
        }
    }
}

impl Drop for WebDaemon {
    fn drop(&mut self) {
        self.stop();
    }
}

/// 用空闲端口起 TcpListener 再立即释放（监听地址由 daemon 自己 bind）。
fn free_tcp_port() -> u16 {
    let listener =
        TcpListener::bind(("127.0.0.1", 0)).unwrap_or_else(|e| panic!("bind 127.0.0.1:0 失败: {e}"));
    let port = listener.local_addr().expect("local_addr").port();
    drop(listener);
    port
}

/// 探测 HTTP 服务是否已经能返回 200 text/html 页面（不 panic，仅用于等待就绪）。
fn http_page_ready(addr: &str) -> bool {
    let Ok(mut stream) = TcpStream::connect(addr) else {
        return false;
    };
    let _ = stream.set_read_timeout(Some(Duration::from_millis(500)));
    let _ = stream.set_write_timeout(Some(Duration::from_millis(500)));
    if stream
        .write_all(b"GET / HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        .is_err()
    {
        return false;
    }
    let mut raw = Vec::new();
    let mut buf = [0u8; 1024];
    loop {
        match stream.read(&mut buf) {
            Ok(0) => break,
            Ok(n) => {
                raw.extend_from_slice(&buf[..n]);
                if raw.len() > 16 * 1024 {
                    break;
                }
            }
            Err(_) => break,
        }
    }
    let text = String::from_utf8_lossy(&raw);
    text.starts_with("HTTP/1.1 200") && text.to_ascii_lowercase().contains("text/html")
}

/// sim 臂配置（测试最小集；安全层用默认值）。
fn arm_config_json(id: &str, profile: &str) -> Value {
    let joint_names: serde_json::Map<String, Value> = [
        ("1", "shoulder_pan"),
        ("2", "shoulder_lift"),
        ("3", "elbow_flex"),
        ("4", "wrist_flex"),
        ("5", "wrist_roll"),
        ("6", "gripper"),
    ]
    .iter()
    .map(|(k, v)| (k.to_string(), json!(v)))
    .collect();
    json!({
        "id": id,
        "label": ARM_LABEL,
        "sim": true,
        "port": "",
        "poll_hz": 60,
        "read_timeout_ms": 30,
        "reconnect_sec": 0.1,
        "motors": MOTORS,
        "joint_names": joint_names,
        "profile": profile,
        "stall_protection": true,
        "stall_timeout_ms": 250,
        "stall_tolerance": 60,
        "soft_limits": true,
        "shutdown_audit": true,
    })
}

// ================================================================ 测试 1：health

#[test]
fn health_endpoint_ok() {
    let daemon = WebDaemon::spawn("health", DaemonOpts::default());
    let resp = http_get(daemon.addr(), "/api/health");
    expect_status(&resp, 200, "GET /api/health");
    assert!(
        resp.content_type().starts_with("application/json"),
        "health Content-Type 应为 application/json，实际 {:?}",
        resp.content_type()
    );
    assert_eq!(resp.header("cache-control"), Some("no-store"), "health 应带 Cache-Control: no-store");
    assert_eq!(resp.header("connection"), Some("close"), "health 应带 Connection: close");
    let body = resp.json();
    assert_eq!(body["ok"], json!(true), "health.ok: {body}");
    assert_eq!(body["service"], json!("armd"), "health.service: {body}");
    assert_eq!(
        body["version"],
        json!(env!("CARGO_PKG_VERSION")),
        "health.version 应来自 CARGO_PKG_VERSION: {body}"
    );
    assert!(
        body["ts"].as_u64().map(|ts| ts > 0).unwrap_or(false),
        "health.ts 应为正数毫秒时间戳: {body}"
    );
}

// ================================================================ 测试 2：status

#[test]
fn status_endpoint_reports_arms_and_safety() {
    let daemon = WebDaemon::spawn("status", DaemonOpts::default());
    let _rpc = daemon.connected_rpc();

    // hz 由 worker 在第一次完整轮询后才有值；轮询 status 直到 hz > 0（最多 3s）。
    let deadline = Instant::now() + Duration::from_secs(3);
    let mut status = Value::Null;
    while Instant::now() < deadline {
        status = expect_json_ok(&http_get(daemon.addr(), "/api/status"), "GET /api/status");
        if arm_in_status(&status, "sim")["hz"].as_f64().map(|hz| hz > 0.0).unwrap_or(false) {
            break;
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    assert_eq!(status["service"], json!("armd"), "status.service: {status}");
    assert_eq!(
        status["version"],
        json!(env!("CARGO_PKG_VERSION")),
        "status.version: {status}"
    );
    assert!(status["ts"].as_u64().is_some(), "status.ts 应为数字: {status}");
    assert!(status["uptime_sec"].as_u64().is_some(), "status.uptime_sec 应为非负整数: {status}");
    assert_eq!(status["allow_enable"], json!(false), "默认 allow_enable 应 false: {status}");
    assert_eq!(
        status["listen"].as_str(),
        Some(daemon.addr()),
        "status.listen 应为配置的监听地址: {status}"
    );

    let arms = status["arms"].as_array().unwrap_or_else(|| panic!("status.arms 应为数组: {status}"));
    assert_eq!(arms.len(), 1, "测试配置只有一个 sim 臂: {status}");
    let arm = arm_in_status(&status, "sim");
    assert_eq!(arm["label"], json!(ARM_LABEL), "arms[].label: {arm}");
    assert_eq!(arm["sim"], json!(true), "arms[].sim 应为 true: {arm}");
    assert_eq!(arm["port"], json!(""), "sim 臂 port 应为空: {arm}");
    assert_eq!(arm["connected"], json!(true), "arms[].connected 应为 true: {arm}");
    assert!(arm["hz"].as_f64().map(|hz| hz > 0.0).unwrap_or(false), "arms[].hz 应 > 0: {arm}");
    assert!(arm["error"].is_null(), "正常 sim 臂 error 应为 null: {arm}");

    let motors: Vec<u64> = arm["motors"]
        .as_array()
        .unwrap_or_else(|| panic!("arms[].motors 应为数组: {arm}"))
        .iter()
        .filter_map(Value::as_u64)
        .collect();
    assert_eq!(motors, MOTORS.iter().map(|m| *m as u64).collect::<Vec<_>>(), "arms[].motors: {arm}");

    // 契约要求 arms[] 至少含这些字段（与 arm.list/arm.state 同源）。
    for key in [
        "id", "label", "connected", "error", "hz", "sim", "port", "joints", "torque",
        "motor_errors", "stalls", "protections", "safety", "stats",
    ] {
        assert!(arm.get(key).is_some(), "arms[] 缺少契约字段 {key}: {arm}");
    }
    assert_eq!(
        arm["joints"].as_object().map(|o| o.len()),
        Some(MOTORS.len()),
        "arms[].joints 应有 6 个电机: {arm}"
    );
    let torque = torque_map(&arm["torque"], "status.arms[].torque");
    assert!(
        torque.iter().all(|(m, _)| MOTORS.contains(m)),
        "status.arms[].torque 电机集合应完整: {arm}"
    );
    assert!(
        arm["safety"].as_object().map(|o| !o.is_empty()).unwrap_or(false),
        "arms[].safety 应为非空对象: {arm}"
    );
    assert!(
        arm["stats"].as_object().map(|o| !o.is_empty()).unwrap_or(false),
        "arms[].stats 应为非空对象: {arm}"
    );
    assert!(arm["motor_errors"].as_object().is_some(), "motor_errors 应为对象: {arm}");
    assert!(arm["stalls"].as_object().is_some(), "stalls 应为对象: {arm}");
    assert!(arm["protections"].as_object().is_some(), "protections 应为对象: {arm}");
}

// ================================================================ 测试 3：页面

#[test]
fn page_served_without_token() {
    let daemon = WebDaemon::spawn("page", DaemonOpts::default());
    for path in ["/", "/index.html", "/armd-web"] {
        let resp = http_get(daemon.addr(), path);
        expect_status(&resp, 200, &format!("GET {path}"));
        assert!(
            resp.content_type().starts_with("text/html"),
            "GET {path}: Content-Type 应为 text/html，实际 {:?}",
            resp.content_type()
        );
        assert!(!resp.body.is_empty(), "GET {path}: 页面 body 不应为空");
    }
}

// ================================================================ 测试 4：页面内容（等 web-ui 页面落地）

#[test]
fn page_content_has_release_ui() {
    let daemon = WebDaemon::spawn("page-content", DaemonOpts::default());
    let resp = http_get(daemon.addr(), "/");
    expect_status(&resp, 200, "GET /");
    assert!(
        resp.content_type().starts_with("text/html"),
        "GET /: Content-Type 应为 text/html，实际 {:?}",
        resp.content_type()
    );
    let html = resp.text();
    for needle in ["释放", "/api/status", "estop"] {
        assert!(
            html.contains(needle),
            "页面应包含关键串 {needle:?}（快速释放 torque 的控制台）\n页面内容:\n{html}"
        );
    }
}

// ================================================================ 测试 5：释放 torque

#[test]
fn release_torque_via_http() {
    let daemon = WebDaemon::spawn("release", DaemonOpts::default());
    let mut rpc = daemon.connected_rpc();
    let arm = daemon.arm_id.clone();

    // 先经 Unix socket RPC 上力矩（HTTP 在 allow_enable=false 时不能上力矩）。
    rpc_set_torque(&mut rpc, &arm, true);
    let status = expect_json_ok(&http_get(daemon.addr(), "/api/status"), "GET /api/status");
    assert_torque_all(&arm_in_status(&status, &arm)["torque"], true, "释放前 status.torque");

    // 核心安全动作：POST /api/arms/sim/torque/off（无请求体 = 全部电机）。
    let resp = http_post(daemon.addr(), "/api/arms/sim/torque/off");
    let body = expect_json_ok(&resp, "POST /api/arms/sim/torque/off");
    assert_eq!(body["arm"], json!(arm), "释放响应 arm: {body}");
    assert_eq!(body["enable"], json!(false), "释放响应 enable 应 false: {body}");
    let released: Vec<u64> = body["motors"]
        .as_array()
        .unwrap_or_else(|| panic!("释放响应 motors 应为数组: {body}"))
        .iter()
        .filter_map(Value::as_u64)
        .collect();
    assert_eq!(
        released,
        MOTORS.iter().map(|m| *m as u64).collect::<Vec<_>>(),
        "释放响应 motors 应回填该臂全部电机: {body}"
    );
    assert!(body["result"].is_object(), "释放响应 result 应为 RPC arm.torque 结果: {body}");
    assert!(body["elapsed_ms"].as_u64().is_some(), "释放响应 elapsed_ms 应为整数: {body}");

    // 状态 + 寄存器双确认：torque 全 false / Torque_Enable(64) 全 0。
    wait_rpc_torque(&mut rpc, &arm, false, Duration::from_secs(3));
    assert_torque_register(&mut rpc, &arm, false);
    let status = expect_json_ok(&http_get(daemon.addr(), "/api/status"), "GET /api/status（释放后）");
    assert_torque_all(&arm_in_status(&status, &arm)["torque"], false, "释放后 status.torque");
    let state = rpc.state(&arm);
    assert_torque_all(&state["torque"], false, "释放后 arm.state.torque");
}

// ================================================================ 测试 6：URL 编码 arm id（含 `:`）

#[test]
fn release_with_url_encoded_arm_id() {
    let opts = DaemonOpts { arm_id: "sim:test".into(), ..Default::default() };
    let daemon = WebDaemon::spawn("encoded-arm", opts);
    let mut rpc = daemon.connected_rpc();
    let arm = "sim:test";

    rpc_set_torque(&mut rpc, arm, true);
    // 路径里的 `:` 编码成 %3A，服务端必须 percent-decode。
    let resp = http_post(daemon.addr(), "/api/arms/sim%3Atest/torque/off");
    let body = expect_json_ok(&resp, "POST /api/arms/sim%3Atest/torque/off");
    assert_eq!(body["arm"], json!(arm), "解码后的 arm 应为 {arm:?}: {body}");
    wait_rpc_torque(&mut rpc, arm, false, Duration::from_secs(3));
    assert_torque_register(&mut rpc, arm, false);

    // 便利别名：POST /api/torque/off + body.arm（body 里是原始 arm id）。
    rpc_set_torque(&mut rpc, arm, true);
    let resp = http_post_json(daemon.addr(), "/api/torque/off", &json!({"arm": arm, "motors": MOTORS}));
    let body = expect_json_ok(&resp, "POST /api/torque/off（arm 别名）");
    assert_eq!(body["arm"], json!(arm), "别名响应 arm: {body}");
    wait_rpc_torque(&mut rpc, arm, false, Duration::from_secs(3));
}

fn http_post_json(addr: &str, path: impl Into<String>, body: &Value) -> HttpResponse {
    http(addr, &HttpRequest::post_json(path, body))
}

// ================================================================ 测试 7：estop

#[test]
fn estop_via_http() {
    let daemon = WebDaemon::spawn("estop", DaemonOpts::default());
    let mut rpc = daemon.connected_rpc();
    let arm = daemon.arm_id.clone();

    rpc_set_torque(&mut rpc, &arm, true);
    let resp = http_post(daemon.addr(), "/api/estop");
    let body = expect_json_ok(&resp, "POST /api/estop");
    let results = body["results"]
        .as_object()
        .unwrap_or_else(|| panic!("estop 响应 results 应为对象: {body}"));
    assert_eq!(results.len(), 1, "缺省 = 全部臂，results 应含 sim: {body}");
    let sim_result = results
        .get(arm.as_str())
        .unwrap_or_else(|| panic!("estop results 缺少 arm {arm:?}: {body}"));
    assert_eq!(sim_result["ok"], json!(true), "estop results[{arm:?}].ok 应为 true: {body}");
    assert!(
        sim_result["result"].is_object(),
        "estop results[{arm:?}].result 应为 RPC arm.estop 结果: {body}"
    );
    assert!(body["elapsed_ms"].as_u64().is_some(), "estop elapsed_ms 应为整数: {body}");

    wait_rpc_torque(&mut rpc, &arm, false, Duration::from_secs(3));
    assert_torque_register(&mut rpc, &arm, false);
    let state = rpc.state(&arm);
    assert_torque_all(&state["torque"], false, "estop 后 arm.state.torque");
    assert_eq!(state["connected"], json!(true), "estop 不应断开连接: {state}");

    // 显式指定 arms 的形态。
    rpc_set_torque(&mut rpc, &arm, true);
    let resp = http_post_json(daemon.addr(), "/api/estop", &json!({"arms": [arm]}));
    let body = expect_json_ok(&resp, "POST /api/estop（显式 arms）");
    let results = body["results"].as_object().expect("estop results 对象");
    assert_eq!(results.keys().collect::<Vec<_>>(), vec![&arm], "显式 arms 的 results: {body}");
    wait_rpc_torque(&mut rpc, &arm, false, Duration::from_secs(3));
}

// ================================================================ 测试 8：allow_enable=false（默认）

#[test]
fn enable_forbidden_when_allow_enable_false() {
    let daemon = WebDaemon::spawn("enable-forbidden", DaemonOpts::default());
    let mut rpc = daemon.connected_rpc();
    let arm = daemon.arm_id.clone();

    // 先经 RPC 上力矩，再经 Web 释放（Web 的 fail-safe 动作）。
    rpc_set_torque(&mut rpc, &arm, true);
    expect_json_ok(&http_post(daemon.addr(), "/api/arms/sim/torque/off"), "POST torque/off");
    wait_rpc_torque(&mut rpc, &arm, false, Duration::from_secs(3));

    // allow_enable=false：HTTP 重新上力矩必须 403 forbidden，且不产生任何动作。
    let resp = http_post(daemon.addr(), "/api/arms/sim/torque/on");
    let body = expect_json_error(&resp, 403, "forbidden", "POST /api/arms/sim/torque/on");
    assert!(
        body["error"]["message"].as_str().unwrap_or("").contains("allow_enable"),
        "403 错误信息应提到 allow_enable: {body}"
    );
    let resp = http_post_json(daemon.addr(), "/api/torque/on", &json!({"arm": arm}));
    expect_json_error(&resp, 403, "forbidden", "POST /api/torque/on（别名）");

    // 等待一段时间确认没有任何异步动作；寄存器仍为 0。
    std::thread::sleep(Duration::from_millis(150));
    assert_torque_register(&mut rpc, &arm, false);
    let state = rpc.state(&arm);
    assert_torque_all(&state["torque"], false, "403 后 arm.state.torque 应保持 false");
    let status = expect_json_ok(&http_get(daemon.addr(), "/api/status"), "GET /api/status");
    assert_eq!(status["allow_enable"], json!(false), "status.allow_enable 应 false: {status}");
    assert_torque_all(&arm_in_status(&status, &arm)["torque"], false, "403 后 status.torque");
}

// ================================================================ 测试 9：allow_enable=true

#[test]
fn enable_allowed_when_allow_enable_true() {
    let opts = DaemonOpts { allow_enable: true, ..Default::default() };
    let daemon = WebDaemon::spawn("enable-allowed", opts);
    let mut rpc = daemon.connected_rpc();
    let arm = daemon.arm_id.clone();

    // 先释放，再经 HTTP 重新上力矩。
    expect_json_ok(&http_post(daemon.addr(), "/api/arms/sim/torque/off"), "POST torque/off");
    wait_rpc_torque(&mut rpc, &arm, false, Duration::from_secs(3));

    let resp = http_post(daemon.addr(), "/api/arms/sim/torque/on");
    let body = expect_json_ok(&resp, "POST /api/arms/sim/torque/on");
    assert_eq!(body["arm"], json!(arm), "enable 响应 arm: {body}");
    assert_eq!(body["enable"], json!(true), "enable 响应 enable 应 true: {body}");
    let enabled: Vec<u64> = body["motors"]
        .as_array()
        .unwrap_or_else(|| panic!("enable 响应 motors 应为数组: {body}"))
        .iter()
        .filter_map(Value::as_u64)
        .collect();
    assert_eq!(
        enabled,
        MOTORS.iter().map(|m| *m as u64).collect::<Vec<_>>(),
        "enable 响应 motors: {body}"
    );
    assert!(body["result"].is_object(), "enable 响应 result: {body}");

    wait_rpc_torque(&mut rpc, &arm, true, Duration::from_secs(3));
    assert_torque_register(&mut rpc, &arm, true);
    let status = expect_json_ok(&http_get(daemon.addr(), "/api/status"), "GET /api/status");
    assert_eq!(status["allow_enable"], json!(true), "status.allow_enable 应 true: {status}");
    assert_torque_all(&arm_in_status(&status, &arm)["torque"], true, "enable 后 status.torque");
}

// ================================================================ 测试 10：token 鉴权

#[test]
fn token_auth_required_for_api() {
    const TOKEN: &str = "s3cr3t-token";
    let opts = DaemonOpts { token: Some(TOKEN.into()), ..Default::default() };
    let daemon = WebDaemon::spawn("auth", opts);
    let addr = daemon.addr();

    // 页面不需要 token（方便浏览器直接打开）。
    let page = http_get(addr, "/");
    expect_status(&page, 200, "GET /（带 token 配置，页面免鉴权）");
    assert!(page.content_type().starts_with("text/html"), "页面 Content-Type: {:?}", page.content_type());

    let unauthorized_requests = [
        ("GET /api/status 无 token", HttpRequest::get("/api/status")),
        (
            "GET /api/status Bearer 错误",
            HttpRequest::get("/api/status").header("Authorization", "Bearer wrong-token"),
        ),
        (
            "GET /api/status X-Armd-Token 错误",
            HttpRequest::get("/api/status").header("X-Armd-Token", "wrong-token"),
        ),
        ("GET /api/status ?token= 错误", HttpRequest::get("/api/status?token=wrong-token")),
        ("GET /api/health 无 token", HttpRequest::get("/api/health")),
        (
            "POST torque/off 无 token",
            HttpRequest::post("/api/arms/sim/torque/off"),
        ),
    ];
    for (label, req) in unauthorized_requests {
        let resp = http(addr, &req);
        let body = expect_json_error(&resp, 401, "unauthorized", label);
        assert!(
            body["error"]["message"].as_str().unwrap_or("").contains("token"),
            "401 信息应提到 token: {body}"
        );
    }

    // 三种合法的 token 传递方式都必须 200。
    let cases = [
        (
            "Authorization: Bearer",
            HttpRequest::get("/api/status").header("Authorization", &format!("Bearer {TOKEN}")),
        ),
        (
            "X-Armd-Token",
            HttpRequest::get("/api/status").header("X-Armd-Token", TOKEN),
        ),
        ("?token=", HttpRequest::get(format!("/api/status?token={TOKEN}"))),
    ];
    for (label, req) in cases {
        let resp = http(addr, &req);
        let status = expect_json_ok(&resp, &format!("GET /api/status（{label}）"));
        assert_eq!(status["arms"].as_array().map(|a| a.len()), Some(1), "{label}: {status}");
    }
    // /api/health 带正确 token 也应 200。
    let resp = http(addr, &HttpRequest::get("/api/health").header("Authorization", &format!("Bearer {TOKEN}")));
    expect_json_ok(&resp, "GET /api/health（Bearer）");
    // 错误 token 的写动作必须 401 且不执行（torque 保持原状）。
    let mut rpc = daemon.connected_rpc();
    rpc_set_torque(&mut rpc, &daemon.arm_id, true);
    let resp = http(
        addr,
        &HttpRequest::post("/api/arms/sim/torque/off")
            .header("Authorization", "Bearer wrong-token"),
    );
    expect_json_error(&resp, 401, "unauthorized", "POST torque/off 错误 token");
    wait_rpc_torque(&mut rpc, &daemon.arm_id, true, Duration::from_secs(2));
}

// ================================================================ 测试 11：404 / 405

#[test]
fn unknown_path_404_and_wrong_method_405() {
    let daemon = WebDaemon::spawn("routing", DaemonOpts::default());
    let addr = daemon.addr();

    for path in ["/nope", "/armd-web/extra", "/api/nope", "/api/arms/sim/torque/reboot"] {
        expect_json_error(&http_get(addr, path), 404, "not_found", &format!("GET {path}"));
    }
    expect_json_error(
        &http_post(addr, "/api/arms/sim/torque/reboot"),
        404,
        "not_found",
        "POST 未知动作 /api/arms/sim/torque/reboot",
    );

    // 已知动作路径上的非 POST 方法 → 405，且不能执行任何动作。
    let mut rpc = daemon.connected_rpc();
    let arm = daemon.arm_id.clone();
    rpc_set_torque(&mut rpc, &arm, true);
    for path in ["/api/estop", "/api/arms/sim/torque/off", "/api/torque/on"] {
        let resp = http_get(addr, path);
        expect_json_error(&resp, 405, "method_not_allowed", &format!("GET {path}"));
    }
    std::thread::sleep(Duration::from_millis(100));
    wait_rpc_torque(&mut rpc, &arm, true, Duration::from_secs(2));
    assert_torque_register(&mut rpc, &arm, true);
}

// ================================================================ 测试 12：与 Unix RPC 共存回归

#[test]
fn http_polling_does_not_break_unix_rpc_or_state_stream() {
    let daemon = WebDaemon::spawn("regression", DaemonOpts::default());
    let addr = daemon.addr();
    let arm = daemon.arm_id.clone();

    let mut rpc = daemon.connected_rpc();
    let state_before = rpc.state(&arm);
    let seq_before = state_before["seq"]
        .as_u64()
        .unwrap_or_else(|| panic!("arm.state 缺少 seq: {state_before}"));

    // 同时建立 Unix socket 订阅 + HTTP 轮询（契约：两者可同时使用）。
    let sub = subscribe(&daemon, &[&arm]);
    std::thread::sleep(Duration::from_millis(50));

    for _ in 0..10 {
        let resp = http_get(addr, "/api/status");
        let status = expect_json_ok(&resp, "HTTP 轮询期间 GET /api/status");
        assert_eq!(
            arm_in_status(&status, &arm)["id"],
            json!(arm),
            "HTTP status 应仍能访问 sim 臂"
        );
        let state = rpc.state(&arm);
        assert_eq!(state["connected"], json!(true), "HTTP 轮询期间 RPC arm.state 仍应正常");
    }
    expect_json_ok(&http_get(addr, "/api/health"), "HTTP 轮询期间 GET /api/health");

    // HTTP 释放动作不应破坏 Unix RPC/状态流。
    expect_json_ok(&http_post(addr, "/api/arms/sim/torque/off"), "HTTP 轮询期间 POST torque/off");
    wait_rpc_torque(&mut rpc, &arm, false, Duration::from_secs(3));

    let state_after = rpc.state(&arm);
    let seq_after = state_after["seq"]
        .as_u64()
        .unwrap_or_else(|| panic!("arm.state 缺少 seq: {state_after}"));
    assert!(
        seq_after > seq_before,
        "HTTP 轮询/动作期间 arm.state.seq 应持续推进: before={seq_before}, after={seq_after}"
    );

    // 订阅流仍活着：应持续收到 seq 前进的 state 事件。
    let event = sub
        .wait_for(Duration::from_secs(3), |frame| {
            frame["event"].as_str() == Some("state")
                && frame["seq"].as_u64().map(|seq| seq > seq_before).unwrap_or(false)
        })
        .unwrap_or_else(|| {
            panic!(
                "HTTP 轮询期间 Unix 订阅流中断（3s 内没有 seq > {seq_before} 的 state 事件）；armd 日志:\n{}",
                daemon.log_tail()
            )
        });
    assert!(
        event["torque"].as_object().is_some(),
        "订阅 state 事件应带 torque 信息: {event}"
    );
}
