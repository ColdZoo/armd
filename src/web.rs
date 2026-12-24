//! 内置 Web 控制台 + HTTP API（v0.4.0）。
//!
//! 目标：**一键快速释放每条机械臂的 torque**（fail-safe 动作），作为物理急停/松臂的软件通道。
//!
//! 设计要点（详见 `docs/WEB-CONTROL.md`、`/tmp/armd-web-contract.md`）：
//! - 不引入任何 HTTP 框架：`std::net::TcpListener` + 每连接一线程，页面/API 都编进二进制；
//! - 动作复用 Unix socket 的 RPC dispatch（`Daemon::web_call`），语义/安全层完全一致；
//! - 默认只能做"释放/断扭"（`allow_enable=false`，HTTP 不能重新上力矩）；
//! - 非 loopback 监听必须设置 token，否则拒绝启动 Web 服务；
//! - 页面 GET 不需要 token（方便打开），所有 `/api/*` 在配置 token 后需要鉴权。

use crate::config::WebConfig;
use crate::server::{Daemon, VERSION};
use serde_json::{json, Value};
use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::Arc;
use std::time::{Duration, Instant};

/// 单页控制台（HTML 内联 CSS/JS，无外部依赖；由 `web/armd-control.html` 编入）。
const PAGE: &str = include_str!("../web/armd-control.html");

const MAX_HEADER: usize = 16 * 1024;
const MAX_BODY: usize = 64 * 1024;
const SOCKET_TIMEOUT: Duration = Duration::from_secs(5);

/// 启动内置 Web 服务（同步 bind，失败只记日志、不影响 daemon 其余功能）。
pub fn spawn(daemon: Arc<Daemon>, cfg: WebConfig) {
    let warning = match check_security(&cfg) {
        Ok(w) => w,
        Err(e) => {
            eprintln!("[armd] Web 控制台未启动：{e}");
            return;
        }
    };
    if let Some(w) = warning {
        eprintln!("[armd] WARNING(Web 安全)：{w}");
    }
    let listener = match TcpListener::bind(&cfg.listen) {
        Ok(l) => l,
        Err(e) => {
            eprintln!("[armd] Web 控制台未启动：bind {} 失败: {e}", cfg.listen);
            return;
        }
    };
    let token_note = match cfg.token.as_deref() {
        Some(t) if !t.is_empty() => format!("token 已设置（{} 字符）", t.chars().count()),
        _ => "无 token 鉴权（LAN 可直接访问）".to_string(),
    };
    eprintln!(
        "[armd] Web 控制台: http://{}/ · {} · allow_enable={} · 动作 API: POST /api/arms/<arm>/torque/off",
        cfg.listen, token_note, cfg.allow_enable
    );
    std::thread::Builder::new()
        .name("armd-web".into())
        .spawn(move || {
            for stream in listener.incoming() {
                match stream {
                    Ok(s) => {
                        let daemon = daemon.clone();
                        let cfg = cfg.clone();
                        std::thread::Builder::new()
                            .name("armd-web-conn".into())
                            .spawn(move || {
                                if let Err(e) = handle_conn(daemon, &cfg, s) {
                                    eprintln!("[armd] web 连接处理失败: {e}");
                                }
                            })
                            .ok();
                    }
                    Err(e) => {
                        eprintln!("[armd] web accept error: {e}");
                        // 客户端泄漏等原因把 fd 用尽时，accept 会持续失败；退避避免空转刷日志
                        std::thread::sleep(Duration::from_millis(500));
                    }
                }
            }
        })
        .ok();
}

/// 配置校验 + 安全提示。
///
/// v0.4.1 起 token 完全可选：非 loopback 监听且未配置 token 时**允许启动**（用户明确要求页面
/// 不需要 token 验证），但会打印醒目警告——此时同 LAN 任何人都能调用 `torque/off`/E-STOP
/// （只能释放、不能上力矩，因为 allow_enable 默认 false）。
fn check_security(cfg: &WebConfig) -> Result<Option<String>, String> {
    if cfg.listen.trim().is_empty() {
        return Err("web.listen 为空".into());
    }
    let host = listen_host(&cfg.listen)?;
    let has_token = cfg.token.as_deref().map(|t| !t.is_empty()).unwrap_or(false);
    let warning = if !is_loopback_host(host) && !has_token {
        Some(format!(
            "web.listen={} 不是 loopback 且未设置 web.token：同局域网内任何设备都可访问控制台并释放 torque（仅 fail-safe 方向；如需收紧请配置 web.token）",
            cfg.listen
        ))
    } else {
        None
    };
    Ok(warning)
}

fn listen_host(listen: &str) -> Result<&str, String> {
    let s = listen.trim();
    if let Some(rest) = s.strip_prefix('[') {
        // [::1]:8791 / [::]:8791
        return rest.split(']').next().ok_or_else(|| format!("非法监听地址 {listen}"));
    }
    let (host, port) = s
        .rsplit_once(':')
        .ok_or_else(|| format!("非法监听地址 {listen}（应为 host:port）"))?;
    if port.parse::<u16>().is_err() {
        return Err(format!("非法端口 {port}"));
    }
    Ok(host)
}

fn is_loopback_host(host: &str) -> bool {
    matches!(host, "127.0.0.1" | "localhost" | "::1" | "0:0:0:0:0:0:0:1")
        || host.starts_with("127.")
}

// ---------------------------------------------------------------- HTTP

struct Request {
    method: String,
    path: String,
    query: String,
    headers: Vec<(String, String)>,
    body: Vec<u8>,
}

fn handle_conn(daemon: Arc<Daemon>, cfg: &WebConfig, mut stream: TcpStream) -> std::io::Result<()> {
    let _ = stream.set_read_timeout(Some(SOCKET_TIMEOUT));
    let _ = stream.set_write_timeout(Some(SOCKET_TIMEOUT));
    let req = match read_request(&mut stream) {
        Ok(r) => r,
        Err(e) => {
            let body = json!({"ok": false, "error": {"code": "bad_request", "message": e}});
            return write_response(&mut stream, 400, &body.to_string(), "application/json; charset=utf-8", None);
        }
    };
    let started = Instant::now();
    let (status, body, ctype) = route(&daemon, cfg, &req, started);
    let cors = cors_headers();
    write_response(&mut stream, status, &body, ctype, Some(cors.as_str()))
}

fn is_api_path(path: &str) -> bool {
    path.starts_with("/api/") || path == "/api"
}

fn cors_headers() -> String {
    "Access-Control-Allow-Origin: *\r\n\
     Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n\
     Access-Control-Allow-Headers: Content-Type, Authorization, X-Armd-Token\r\n\
     Access-Control-Max-Age: 600\r\n"
        .to_string()
}

fn read_request(stream: &mut TcpStream) -> Result<Request, String> {
    let mut buf: Vec<u8> = Vec::with_capacity(1024);
    let mut header_end = None;
    let mut chunk = [0u8; 2048];
    while header_end.is_none() {
        if buf.len() > MAX_HEADER {
            return Err("请求头过大".into());
        }
        let n = stream.read(&mut chunk).map_err(|e| format!("read: {e}"))?;
        if n == 0 {
            return Err("连接在请求头结束前关闭".into());
        }
        buf.extend_from_slice(&chunk[..n]);
        if let Some(pos) = find_subslice(&buf, b"\r\n\r\n") {
            header_end = Some(pos);
        }
    }
    let header_end = header_end.unwrap();
    let head = String::from_utf8_lossy(&buf[..header_end]).to_string();
    let mut lines = head.split("\r\n");
    let request_line = lines.next().ok_or("空请求")?;
    let mut parts = request_line.split_whitespace();
    let method = parts.next().ok_or("缺少 method")?.to_ascii_uppercase();
    let target = parts.next().ok_or("缺少 path")?;
    let (path, query) = match target.split_once('?') {
        Some((p, q)) => (p.to_string(), q.to_string()),
        None => (target.to_string(), String::new()),
    };
    let mut headers = Vec::new();
    for line in lines {
        if let Some((k, v)) = line.split_once(':') {
            headers.push((k.trim().to_ascii_lowercase(), v.trim().to_string()));
        }
    }
    let header = |name: &str| -> Option<&str> {
        headers.iter().find(|(k, _)| k == name).map(|(_, v)| v.as_str())
    };
    let content_len: usize = header("content-length")
        .and_then(|v| v.parse().ok())
        .unwrap_or(0);
    if content_len > MAX_BODY {
        return Err(format!("请求体过大（{content_len} > {MAX_BODY}）"));
    }
    let mut body = buf[(header_end + 4).min(buf.len())..].to_vec();
    while body.len() < content_len {
        let n = stream.read(&mut chunk).map_err(|e| format!("read body: {e}"))?;
        if n == 0 {
            break;
        }
        body.extend_from_slice(&chunk[..n]);
    }
    body.truncate(content_len);
    Ok(Request { method, path, query, headers, body })
}

fn find_subslice(hay: &[u8], needle: &[u8]) -> Option<usize> {
    if needle.is_empty() || hay.len() < needle.len() {
        return None;
    }
    hay.windows(needle.len()).position(|w| w == needle)
}

fn write_response(
    stream: &mut TcpStream,
    status: u16,
    body: &str,
    ctype: &str,
    extra_headers: Option<&str>,
) -> std::io::Result<()> {
    let reason = match status {
        200 => "OK",
        204 => "No Content",
        400 => "Bad Request",
        401 => "Unauthorized",
        403 => "Forbidden",
        404 => "Not Found",
        405 => "Method Not Allowed",
        500 => "Internal Server Error",
        _ => "OK",
    };
    let extra = extra_headers.unwrap_or("");
    let head = format!(
        "HTTP/1.1 {status} {reason}\r\n\
         Content-Type: {ctype}\r\n\
         Content-Length: {}\r\n\
         Cache-Control: no-store\r\n\
         Connection: close\r\n\
         {}\r\n",
        body.as_bytes().len(),
        extra
    );
    stream.write_all(head.as_bytes())?;
    stream.write_all(body.as_bytes())?;
    stream.flush()
}

// ---------------------------------------------------------------- 路由

fn json_response(status: u16, v: &Value) -> (u16, String, &'static str) {
    (status, v.to_string(), "application/json; charset=utf-8")
}

fn route(
    daemon: &Arc<Daemon>,
    cfg: &WebConfig,
    req: &Request,
    started: Instant,
) -> (u16, String, &'static str) {
    let method = req.method.as_str();
    if method == "OPTIONS" {
        return (204, String::new(), "text/plain; charset=utf-8");
    }
    // 页面（不需要 token）
    if matches!(req.path.as_str(), "/" | "/index.html" | "/armd-web") {
        if method != "GET" {
            return json_response(405, &err_json("method_not_allowed", "只支持 GET"));
        }
        return (200, PAGE.to_string(), "text/html; charset=utf-8");
    }
    if !is_api_path(&req.path) {
        return json_response(404, &err_json("not_found", format!("未知路径 {}", req.path)));
    }
    // 鉴权
    if let Some(token) = cfg.token.as_deref().filter(|t| !t.is_empty()) {
        let provided = extract_token(req);
        if provided
            .as_deref()
            .map(|p| constant_time_eq(p.as_bytes(), token.as_bytes()))
            .unwrap_or(false)
            == false
        {
            return json_response(
                401,
                &err_json("unauthorized", "缺少或错误的访问 token（Authorization: Bearer <token> / X-Armd-Token / ?token=）"),
            );
        }
    }
    match (method, req.path.as_str()) {
        ("GET", "/api/health") => json_response(
            200,
            &json!({"ok": true, "service": "armd", "version": VERSION, "ts": crate::arm::now_ms()}),
        ),
        ("GET", "/api/status") => json_response(200, &status_json(daemon, cfg)),
        ("POST", "/api/estop") => {
            let body = match parse_body(req) {
                Ok(v) => v,
                Err(e) => return json_response(400, &err_json("bad_request", e)),
            };
            let arms = body
                .get("arms")
                .and_then(|v| v.as_array())
                .map(|a| {
                    a.iter()
                        .filter_map(|v| v.as_str().map(|s| s.to_string()))
                        .collect::<Vec<_>>()
                })
                .unwrap_or_else(|| daemon.arm_ids());
            let mut results = serde_json::Map::new();
            let mut all_ok = true;
            for arm in arms {
                match daemon.web_call("arm.estop", &json!({"arm": arm})) {
                    Ok(v) => {
                        results.insert(arm, json!({"ok": true, "result": v}));
                    }
                    Err(e) => {
                        all_ok = false;
                        results.insert(arm, json!({"ok": false, "error": e.to_json()}));
                    }
                }
            }
            json_response(
                200,
                &json!({
                    "ok": all_ok,
                    "results": Value::Object(results),
                    "elapsed_ms": started.elapsed().as_millis() as u64,
                }),
            )
        }
        ("POST", p) if p.starts_with("/api/arms/") => {
            let (arm, action) = match parse_arm_action(p) {
                Some(x) => x,
                None => return json_response(404, &err_json("not_found", format!("未知路径 {p}"))),
            };
            let enable = match action.as_str() {
                "off" => false,
                "on" => true,
                other => {
                    return json_response(
                        404,
                        &err_json("not_found", format!("未知动作 torque/{other}")),
                    )
                }
            };
            let body = match parse_body(req) {
                Ok(v) => v,
                Err(e) => return json_response(400, &err_json("bad_request", e)),
            };
            torque_action(daemon, cfg, &arm, enable, &body, started)
        }
        ("POST", "/api/torque/off") | ("POST", "/api/torque/on") => {
            let enable = req.path.ends_with("/on");
            let body = match parse_body(req) {
                Ok(v) => v,
                Err(e) => return json_response(400, &err_json("bad_request", e)),
            };
            let arm = match body.get("arm").and_then(|v| v.as_str()) {
                Some(a) => a.to_string(),
                None => {
                    return json_response(400, &err_json("bad_request", "缺少 arm 参数"))
                }
            };
            torque_action(daemon, cfg, &arm, enable, &body, started)
        }
        (m, p) if known_action_path(p) && m != "POST" => {
            json_response(405, &err_json("method_not_allowed", "动作接口只支持 POST"))
        }
        _ => json_response(404, &err_json("not_found", format!("未知路径 {}", req.path))),
    }
}

fn known_action_path(path: &str) -> bool {
    path == "/api/estop"
        || path == "/api/torque/off"
        || path == "/api/torque/on"
        || (path.starts_with("/api/arms/")
            && (path.ends_with("/torque/off") || path.ends_with("/torque/on")))
}

/// 解析 `/api/arms/{arm}/torque/{off|on}`，返回 (解码后的 arm, "off"|"on")。
fn parse_arm_action(path: &str) -> Option<(String, String)> {
    let rest = path.strip_prefix("/api/arms/")?;
    let (arm_enc, tail) = rest.rsplit_once("/torque/")?;
    let arm = percent_decode(arm_enc, false);
    if arm.is_empty() {
        return None;
    }
    let action = tail.to_string();
    if action != "off" && action != "on" {
        return None;
    }
    Some((arm, action))
}

fn torque_action(
    daemon: &Arc<Daemon>,
    cfg: &WebConfig,
    arm: &str,
    enable: bool,
    body: &Value,
    started: Instant,
) -> (u16, String, &'static str) {
    if enable && !cfg.allow_enable {
        return json_response(
            403,
            &err_json(
                "forbidden",
                "Web API 未允许重新使能 torque（配置 web.allow_enable=false）；请用 arm.torque（Unix socket/CLI）显式操作",
            ),
        );
    }
    let motors: Option<Vec<u8>> = match body.get("motors") {
        None | Some(Value::Null) => None,
        Some(Value::Array(arr)) => {
            if arr.is_empty() {
                return json_response(400, &err_json("bad_request", "motors 不能为空数组（省略=全部电机）"));
            }
            let mut out = Vec::with_capacity(arr.len());
            for v in arr {
                match v.as_u64() {
                    Some(n) if n <= 253 => out.push(n as u8),
                    _ => {
                        return json_response(
                            400,
                            &err_json("bad_request", "motors 必须是 0~253 的整数数组"),
                        )
                    }
                }
            }
            Some(out)
        }
        _ => return json_response(400, &err_json("bad_request", "motors 必须是数组")),
    };
    let mut params = json!({"arm": arm, "enable": enable});
    if let Some(m) = &motors {
        params["motors"] = json!(m);
    }
    match daemon.web_call("arm.torque", &params) {
        Ok(v) => {
            // 未显式指定 motors 时，回填该臂配置的全部电机，方便客户端/页面显示
            let motors_out = motors.unwrap_or_else(|| configured_motors(daemon, arm));
            json_response(
                200,
                &json!({
                    "ok": true,
                    "arm": arm,
                    "enable": enable,
                    "motors": motors_out,
                    "result": v,
                    "elapsed_ms": started.elapsed().as_millis() as u64,
                }),
            )
        }
        Err(e) => rpc_error_response(e),
    }
}

fn configured_motors(daemon: &Arc<Daemon>, arm: &str) -> Vec<u8> {
    if let Ok(Value::Array(list)) = daemon.web_call("arm.list", &json!({})) {
        for item in list {
            if item.get("id").and_then(|v| v.as_str()) == Some(arm) {
                if let Some(arr) = item.get("motors").and_then(|v| v.as_array()) {
                    return arr
                        .iter()
                        .filter_map(|v| v.as_u64().map(|n| n as u8))
                        .collect();
                }
            }
        }
    }
    Vec::new()
}

fn rpc_error_response(e: crate::server::RpcError) -> (u16, String, &'static str) {
    let status = match e.code.as_str() {
        "no_such_arm" => 404,
        "bad_request" | "queue_full" => 400,
        "unauthorized" => 401,
        "unknown_method" => 404,
        _ => 500,
    };
    json_response(status, &json!({"ok": false, "error": e.to_json()}))
}

fn status_json(daemon: &Arc<Daemon>, cfg: &WebConfig) -> Value {
    let mut arms: Vec<Value> = Vec::new();
    if let Ok(Value::Array(list)) = daemon.web_call("arm.list", &json!({})) {
        for item in list {
            let mut merged = item.as_object().cloned().unwrap_or_default();
            let id = merged
                .get("id")
                .and_then(|v| v.as_str())
                .unwrap_or("")
                .to_string();
            if !id.is_empty() {
                if let Ok(Value::Object(state)) =
                    daemon.web_call("arm.state", &json!({"arm": id}))
                {
                    for (k, v) in state {
                        merged.insert(k, v);
                    }
                }
            }
            arms.push(Value::Object(merged));
        }
    }
    json!({
        "ok": true,
        "service": "armd",
        "version": VERSION,
        "ts": crate::arm::now_ms(),
        "uptime_sec": daemon.uptime_secs(),
        "allow_enable": cfg.allow_enable,
        "token_required": cfg.token.as_deref().map(|t| !t.is_empty()).unwrap_or(false),
        "listen": cfg.listen,
        "arms": arms,
    })
}

fn err_json(code: &str, message: impl Into<String>) -> Value {
    json!({"ok": false, "error": {"code": code, "message": message.into()}})
}

fn parse_body(req: &Request) -> Result<Value, String> {
    if req.body.is_empty() {
        return Ok(json!({}));
    }
    serde_json::from_slice::<Value>(&req.body).map_err(|e| format!("请求体不是合法 JSON: {e}"))
}

fn extract_token(req: &Request) -> Option<String> {
    for (k, v) in &req.headers {
        if k == "authorization" {
            if let Some(rest) = v.strip_prefix("Bearer ").or_else(|| v.strip_prefix("bearer ")) {
                return Some(rest.trim().to_string());
            }
        }
        if k == "x-armd-token" {
            return Some(v.clone());
        }
    }
    for pair in req.query.split('&') {
        if let Some((k, v)) = pair.split_once('=') {
            if k == "token" {
                return Some(percent_decode(v, true));
            }
        }
    }
    None
}

fn constant_time_eq(a: &[u8], b: &[u8]) -> bool {
    if a.len() != b.len() {
        return false;
    }
    let mut diff = 0u8;
    for (x, y) in a.iter().zip(b.iter()) {
        diff |= x ^ y;
    }
    diff == 0
}

fn percent_decode(s: &str, plus_as_space: bool) -> String {
    let bytes = s.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        match bytes[i] {
            b'%' if i + 2 < bytes.len() => {
                let hi = (bytes[i + 1] as char).to_digit(16);
                let lo = (bytes[i + 2] as char).to_digit(16);
                if let (Some(h), Some(l)) = (hi, lo) {
                    out.push((h * 16 + l) as u8);
                    i += 3;
                    continue;
                }
                out.push(bytes[i]);
                i += 1;
            }
            b'+' if plus_as_space => {
                out.push(b' ');
                i += 1;
            }
            b => {
                out.push(b);
                i += 1;
            }
        }
    }
    String::from_utf8_lossy(&out).to_string()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn listen_host_parses_v4_v6() {
        assert_eq!(listen_host("127.0.0.1:8791").unwrap(), "127.0.0.1");
        assert_eq!(listen_host("0.0.0.0:8791").unwrap(), "0.0.0.0");
        assert_eq!(listen_host("[::1]:8791").unwrap(), "::1");
        assert!(listen_host("bad").is_err());
        assert!(listen_host("127.0.0.1:notaport").is_err());
    }

    #[test]
    fn loopback_detection() {
        assert!(is_loopback_host("127.0.0.1"));
        assert!(is_loopback_host("127.8.8.8"));
        assert!(is_loopback_host("localhost"));
        assert!(is_loopback_host("::1"));
        assert!(!is_loopback_host("0.0.0.0"));
        assert!(!is_loopback_host("192.168.6.35"));
    }

    #[test]
    fn security_token_is_optional_but_warned_for_non_loopback() {
        // v0.4.1：token 可选，非 loopback 无 token 只警告、不拒绝启动
        let mut cfg = WebConfig { listen: "0.0.0.0:8791".into(), token: None, allow_enable: false };
        let w = check_security(&cfg).expect("应允许启动");
        assert!(w.is_some(), "非 loopback 无 token 应返回安全警告");
        cfg.token = Some("secret".into());
        assert!(check_security(&cfg).unwrap().is_none());
        let loop_cfg = WebConfig { listen: "127.0.0.1:8791".into(), token: None, allow_enable: false };
        assert!(check_security(&loop_cfg).unwrap().is_none());
        let bad = WebConfig { listen: "".into(), token: None, allow_enable: false };
        assert!(check_security(&bad).is_err());
    }

    #[test]
    fn percent_and_token_helpers() {
        assert_eq!(percent_decode("sim%3Atest", false), "sim:test");
        assert_eq!(percent_decode("a%20b", false), "a b");
        assert_eq!(percent_decode("a+b", true), "a b");
        assert!(constant_time_eq(b"abc", b"abc"));
        assert!(!constant_time_eq(b"abc", b"abd"));
        assert!(!constant_time_eq(b"abc", b"ab"));
    }

    #[test]
    fn parse_arm_action_routes() {
        assert_eq!(
            parse_arm_action("/api/arms/sim%3Atest/torque/off"),
            Some(("sim:test".into(), "off".into()))
        );
        assert_eq!(
            parse_arm_action("/api/arms/sim/torque/on"),
            Some(("sim".into(), "on".into()))
        );
        assert_eq!(parse_arm_action("/api/arms/sim/torque/reboot"), None);
        assert_eq!(parse_arm_action("/api/estop"), None);
    }

    #[test]
    fn page_is_embedded_and_has_release_ui() {
        assert!(PAGE.contains("armd"), "页面应包含 armd 文案");
        assert!(PAGE.contains("/api/status"), "页面应轮询 /api/status");
        assert!(PAGE.contains("torque/off"), "页面应调用释放 torque API");
    }
}
