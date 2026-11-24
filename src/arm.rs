//! 每个机械臂一个 worker 线程：独占一条串口总线 + 自己的命令/响应/发布队列。
//!
//! 队列设计（性能/实时性关键）：
//! - `urgent`（有界 64）：写寄存器、扭矩、sync_write 等"要立刻执行"的命令，优先处理
//! - `normal`（有界 256）：读快照、ping、改速率等，每轮最多消费 16 个，保证轮询不被饿死
//! - 轮询：按 `poll_hz` 合并为一次 sync_read，不排队；读到的位置进入状态缓存
//! - 发布：每个订阅者一个有界通道（容量 32），满了就丢最旧帧并计数（慢客户端不拖累总线）
//!
//! 安全层（v0.2.0，见 `docs/SAFETY-DESIGN.md`）：
//! - 堵转/限位保护：Goal-Present 持续偏差 + 速度为 0 → 该电机 torque OFF + goal 回退；
//! - 单电机故障隔离：硬件 error / 无响应只标记该电机，整臂仍 connected、继续轮询；
//! - 串口 fd 生命周期：`Link` 保证 open 前先 close，读失败先释放 fd 再重连；
//! - `arm.reboot` / `arm.clear_error` / `arm.torque_off` / `arm.sim.inject` RPC。

use crate::config::ArmConfig;
use crate::dxl;
use crate::port::{ArmIo, DxlPort, IoError, Link, SimPort, SyncReadResult};
use crate::profile::{joint_degrees, ProfileStore};
use crate::safety::{self, SoftLimitConfig, StallConfig, StallTracker, StallTrigger};
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet, HashSet};
use std::sync::atomic::{AtomicBool, AtomicI64, AtomicU64, Ordering};
use std::sync::mpsc::{sync_channel, Receiver, SyncSender, TryRecvError};
use std::sync::{Arc, Mutex, RwLock};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

pub fn now_ms() -> u64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_millis() as u64).unwrap_or(0)
}

// ---------------------------------------------------------------- 安全状态

/// 按电机上报的故障（硬件错误或连续无响应）。
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MotorError {
    /// 状态包 ERROR 字节（alert=0x80 + 指令错误码）；`None` 表示连续无响应
    pub code: Option<u8>,
    /// Hardware_Error_Status(70) 的硬件错误位（读到时才有）
    pub hardware_bits: Option<u8>,
    pub names: Vec<String>,
    pub message: String,
    pub ts_ms: u64,
    /// 首次出现时间（同一错误持续期间不变）
    pub since_ms: u64,
}

impl MotorError {
    pub fn hardware(id: u8, status_code: u8, hardware_bits: Option<u8>, ts_ms: u64) -> Self {
        let mut names: Vec<String> = Vec::new();
        if let Some(bits) = hardware_bits {
            names.extend(safety::hardware_status_names(bits).iter().map(|s| s.to_string()));
        }
        if names.is_empty() {
            names.extend(safety::status_error_names(status_code).iter().map(|s| s.to_string()));
        }
        let message = match hardware_bits {
            Some(bits) => format!(
                "motor {id}: {}；{}",
                safety::hardware_status_message(bits),
                safety::status_error_message(status_code)
            ),
            None => format!("motor {id}: {}", safety::status_error_message(status_code)),
        };
        Self {
            code: Some(status_code),
            hardware_bits,
            names,
            message,
            ts_ms,
            since_ms: ts_ms,
        }
    }

    pub fn no_response(id: u8, ts_ms: u64) -> Self {
        Self {
            code: None,
            hardware_bits: None,
            names: vec!["no_response".into()],
            message: format!("motor {id}: 连续无响应（总线上读不到该舵机，可能掉线/未上电）"),
            ts_ms,
            since_ms: ts_ms,
        }
    }

    pub fn to_json(&self) -> Value {
        json!({
            "code": self.code,
            "hardware_bits": self.hardware_bits,
            "names": self.names,
            "message": self.message,
            "ts": self.ts_ms,
            "since_ms": self.since_ms,
        })
    }
}

/// 一次堵转保护事件（触发后保留到上层显式清除/重新使能）。
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StallEvent {
    pub motor: u8,
    pub reason: String,
    pub position: i64,
    pub goal: i64,
    pub stall_ms: u64,
    pub ts_ms: u64,
    pub torque_off: bool,
    pub action: String,
    pub reverted_goal: i64,
}

impl StallEvent {
    pub fn to_json(&self) -> Value {
        json!({
            "motor": self.motor,
            "reason": self.reason,
            "position": self.position,
            "goal": self.goal,
            "stall_ms": self.stall_ms,
            "ts": self.ts_ms,
            "torque_off": self.torque_off,
            "action": self.action,
            "reverted_goal": self.reverted_goal,
        })
    }
}

/// v0.3.0：除堵转之外的硬件保护事件（过温 / 欠压 / 硬件错误 / Bus Watchdog / E-stop）。
#[derive(Debug, Clone, PartialEq)]
pub struct ProtectionEvent {
    pub motor: u8,
    /// "hardware_error" | "overheat" | "undervoltage" | "bus_watchdog" | "servo_shutdown" | "estop" | "goal_delta"
    pub reason: String,
    /// "torque_off" | "warn"
    pub action: String,
    pub torque_off: bool,
    /// 触发时的观测值（温度 ℃ / 电压 V / 错误码等）
    pub value: Option<Value>,
    pub ts_ms: u64,
}

impl ProtectionEvent {
    pub fn to_json(&self) -> Value {
        json!({
            "motor": self.motor,
            "reason": self.reason,
            "action": self.action,
            "torque_off": self.torque_off,
            "value": self.value,
            "ts": self.ts_ms,
        })
    }
}

/// 每电机健康数据（电压 / 温度来自 144/146；电流/负载来自 126，按型号解释）。
#[derive(Debug, Clone, PartialEq)]
pub struct MotorHealth {
    pub voltage: f64,
    pub temp: i64,
    /// XL330 系列：Present Current(126) 单位 mA
    pub current_ma: Option<i64>,
    /// XL430：Present Load(126) 单位 0.1%
    pub load_pct: Option<f64>,
}

impl MotorHealth {
    pub fn to_json(&self) -> Value {
        let mut v = json!({"voltage": self.voltage, "temp": self.temp});
        if let (Value::Object(map), Some(cur)) = (&mut v, self.current_ma) {
            map.insert("current_ma".into(), json!(cur));
        }
        if let (Value::Object(map), Some(load)) = (&mut v, self.load_pct) {
            map.insert("load_pct".into(), json!((load * 10.0).round() / 10.0));
        }
        v
    }
}

/// 当前生效的安全配置摘要（随状态帧下发，方便客户端展示）。
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SafetyInfo {
    pub stall_protection: bool,
    pub stall_timeout_ms: u64,
    pub stall_tolerance: i64,
    pub auto_torque_off: bool,
    pub soft_limits: bool,
    pub stall_exclude_motors: Vec<u8>,
    pub torque_off_on_hardware_error: bool,
    pub max_temperature_c: f64,
    pub bus_watchdog_ms: u64,
    pub goal_max_delta: i64,
    pub voltage_protection: bool,
    pub shutdown_audit: bool,
    pub goal_pwm: i64,
    pub profile_velocity_limit: i64,
    pub profile_acceleration_limit: i64,
    pub stall_load_pct: f64,
    pub stall_current_ma: i64,
    pub temperature_warn_c: f64,
    /// 人工标定的多圈绝对行程（motor id → [min,max]），对所有 mode 生效
    pub joint_limits: std::collections::BTreeMap<u8, [i64; 2]>,
}

impl SafetyInfo {
    pub fn to_json(&self) -> Value {
        json!({
            "stall_protection": self.stall_protection,
            "stall_timeout_ms": self.stall_timeout_ms,
            "stall_tolerance": self.stall_tolerance,
            "auto_torque_off": self.auto_torque_off,
            "soft_limits": self.soft_limits,
            "stall_exclude_motors": self.stall_exclude_motors,
            "torque_off_on_hardware_error": self.torque_off_on_hardware_error,
            "max_temperature_c": self.max_temperature_c,
            "bus_watchdog_ms": self.bus_watchdog_ms,
            "goal_max_delta": self.goal_max_delta,
            "voltage_protection": self.voltage_protection,
            "shutdown_audit": self.shutdown_audit,
            "goal_pwm": self.goal_pwm,
            "profile_velocity_limit": self.profile_velocity_limit,
            "profile_acceleration_limit": self.profile_acceleration_limit,
            "stall_load_pct": self.stall_load_pct,
            "stall_current_ma": self.stall_current_ma,
            "temperature_warn_c": self.temperature_warn_c,
            "joint_limits": self.joint_limits.iter()
                .map(|(id, r)| (id.to_string(), serde_json::json!([r[0], r[1]])))
                .collect::<serde_json::Map<String, Value>>(),
        })
    }
}

#[derive(Debug, Clone, Default)]
pub struct ArmState {
    pub seq: u64,
    pub ts_ms: u64,
    pub connected: bool,
    pub joints: BTreeMap<u8, i64>,
    pub velocity: BTreeMap<u8, i64>,
    pub hz: f64,
    pub error: Option<String>,
    pub read_us: u64,
    /// 监控数据（每舵机电压/温度/电流或负载），健康轮询时更新
    pub health: BTreeMap<u8, MotorHealth>,
    /// 有 profile 时的关节角（度）
    pub deg: BTreeMap<String, f64>,
    /// 舵机 id -> 关节名
    pub joint_names: BTreeMap<String, String>,
    pub profile_saved_at: Option<i64>,
    // ------------------------------------------------------------ 安全层
    /// 按电机上报的故障（latched 硬件错误 / 连续无响应）
    pub motor_errors: BTreeMap<u8, MotorError>,
    /// 堵转保护事件（按电机，清除前一直保留）
    pub stalls: BTreeMap<u8, StallEvent>,
    /// 已知的 Torque_Enable 状态
    pub torque: BTreeMap<u8, bool>,
    /// EEPROM Min/Max Position Limit（读到才出现）
    pub limits: BTreeMap<u8, (i64, i64)>,
    /// armd 最后接受的目标（软限位后）
    pub goals: BTreeMap<u8, i64>,
    /// v0.3.0：硬件保护事件（按电机保留最近一次）
    pub protections: BTreeMap<u8, ProtectionEvent>,
    /// 连接时读到的 Shutdown(63) 掩码（审计用）
    pub shutdown: BTreeMap<u8, u8>,
    /// 当前 Bus Watchdog(98) 寄存器回读值（0=关闭，1..127=启用，255=看门狗错误）
    pub bus_watchdog: BTreeMap<u8, u8>,
    pub safety: SafetyInfo,
}

impl ArmState {
    pub fn to_json(&self) -> Value {
        let joints: serde_json::Map<String, Value> =
            self.joints.iter().map(|(k, v)| (k.to_string(), json!(v))).collect();
        json!({
            "seq": self.seq,
            "ts": self.ts_ms,
            "connected": self.connected,
            "joints": Value::Object(joints),
            "velocity": self.velocity.iter().map(|(k, v)| (k.to_string(), json!(v)))
                .collect::<serde_json::Map<String, Value>>(),
            "hz": (self.hz * 10.0).round() / 10.0,
            "error": self.error,
            "read_us": self.read_us,
            "health": self.health.iter().map(|(id, h)| (id.to_string(), h.to_json()))
                .collect::<serde_json::Map<String, Value>>(),
            "joint_names": self.joint_names.iter().map(|(k, v)| (k.clone(), json!(v)))
                .collect::<serde_json::Map<String, Value>>(),
            "deg": self.deg.iter().map(|(k, v)| (k.clone(), json!((v * 100.0).round() / 100.0)))
                .collect::<serde_json::Map<String, Value>>(),
            "profile_saved_at": self.profile_saved_at,
            "motor_errors": self.motor_errors.iter().map(|(id, e)| (id.to_string(), e.to_json()))
                .collect::<serde_json::Map<String, Value>>(),
            "stalls": self.stalls.iter().map(|(id, e)| (id.to_string(), e.to_json()))
                .collect::<serde_json::Map<String, Value>>(),
            "torque": self.torque.iter().map(|(id, on)| (id.to_string(), json!(on)))
                .collect::<serde_json::Map<String, Value>>(),
            "limits": self.limits.iter().map(|(id, (lo, hi))| {
                (id.to_string(), json!({"min": lo, "max": hi}))
            }).collect::<serde_json::Map<String, Value>>(),
            "goals": self.goals.iter().map(|(id, g)| (id.to_string(), json!(g)))
                .collect::<serde_json::Map<String, Value>>(),
            "protections": self.protections.iter().map(|(id, e)| (id.to_string(), e.to_json()))
                .collect::<serde_json::Map<String, Value>>(),
            "shutdown": self.shutdown.iter().map(|(id, mask)| (id.to_string(), json!(mask)))
                .collect::<serde_json::Map<String, Value>>(),
            "bus_watchdog": self.bus_watchdog.iter().map(|(id, v)| (id.to_string(), json!(v)))
                .collect::<serde_json::Map<String, Value>>(),
            "safety": self.safety.to_json(),
        })
    }
}

#[derive(Default)]
pub struct Stats {
    pub polls: AtomicU64,
    pub read_errors: AtomicU64,
    pub writes: AtomicU64,
    pub frames_published: AtomicU64,
    pub frames_dropped: AtomicU64,
    pub reconnects: AtomicU64,
    pub urgent_queued: AtomicI64,
    pub normal_queued: AtomicI64,
    // 安全层
    pub stalls: AtomicU64,
    pub torque_offs: AtomicU64,
    pub opens: AtomicU64,
    pub closes: AtomicU64,
    pub protections: AtomicU64,
}

impl Stats {
    pub fn to_json(&self) -> Value {
        json!({
            "polls": self.polls.load(Ordering::Relaxed),
            "read_errors": self.read_errors.load(Ordering::Relaxed),
            "writes": self.writes.load(Ordering::Relaxed),
            "frames_published": self.frames_published.load(Ordering::Relaxed),
            "frames_dropped": self.frames_dropped.load(Ordering::Relaxed),
            "reconnects": self.reconnects.load(Ordering::Relaxed),
            "urgent_queued": self.urgent_queued.load(Ordering::Relaxed),
            "normal_queued": self.normal_queued.load(Ordering::Relaxed),
            "stalls": self.stalls.load(Ordering::Relaxed),
            "torque_offs": self.torque_offs.load(Ordering::Relaxed),
            "opens": self.opens.load(Ordering::Relaxed),
            "closes": self.closes.load(Ordering::Relaxed),
            "protections": self.protections.load(Ordering::Relaxed),
        })
    }
}

/// 一个订阅者：有界发送队列 + 速率限制 + 关闭标记。
pub struct Sub {
    pub id: u64,
    pub arms: HashSet<String>,
    rate_mhz: AtomicU64, // Hz * 1000
    /// 订阅频率 >= 54Hz 时直通（不按时间丢帧），避免轮询抖动导致 60Hz 订阅掉到 50fps
    passthrough: AtomicBool,
    last: Mutex<Instant>,
    tx: SyncSender<String>,
    pub closed: AtomicBool,
    pub dropped: AtomicU64,
}

impl Sub {
    pub fn new(id: u64, arms: HashSet<String>, rate_hz: f64, tx: SyncSender<String>) -> Self {
        Self {
            id,
            arms,
            rate_mhz: AtomicU64::new((rate_hz.clamp(0.1, 1000.0) * 1000.0) as u64),
            passthrough: AtomicBool::new(rate_hz >= 54.0),
            last: Mutex::new(Instant::now() - Duration::from_secs(3600)),
            tx,
            closed: AtomicBool::new(false),
            dropped: AtomicU64::new(0),
        }
    }

    pub fn wants(&self, arm: &str) -> bool {
        !self.closed.load(Ordering::Relaxed) && self.arms.contains(arm)
    }

    pub fn set_rate(&self, rate_hz: f64) {
        self.rate_mhz.store((rate_hz.clamp(0.1, 1000.0) * 1000.0) as u64, Ordering::Relaxed);
        self.passthrough.store(rate_hz >= 54.0, Ordering::Relaxed);
    }

    pub fn due(&self) -> bool {
        if self.passthrough.load(Ordering::Relaxed) {
            return true;
        }
        let mut last = self.last.lock().unwrap();
        let rate = self.rate_mhz.load(Ordering::Relaxed) as f64 / 1000.0;
        // 留 3ms 容差：轮询抖动（比如某次晚 2ms、下次立刻补）时不至于隔帧丢
        let need = (1.0 / rate - 0.003).max(0.001);
        if last.elapsed().as_secs_f64() < need {
            return false;
        }
        *last = Instant::now();
        true
    }

    fn send(&self, frame: String) -> bool {
        match self.tx.try_send(frame) {
            Ok(()) => true,
            Err(_) => {
                self.dropped.fetch_add(1, Ordering::Relaxed);
                false
            }
        }
    }
}

pub enum Cmd {
    SyncRead { addr: u16, len: u16, ids: Vec<u8>, timeout_ms: u64 },
    ReadRegister { id: u8, addr: u16, len: u16 },
    WriteRegister { id: u8, addr: u16, data: Vec<u8> },
    SyncWrite { addr: u16, len: u16, values: Vec<(u8, Vec<u8>)> },
    Ping { id: u8 },
    Reconnect,
    SetRate { hz: f64 },
    /// Dynamixel Reboot(0x08)：清除 latched 硬件错误
    Reboot { ids: Vec<u8> },
    /// 清除 armd 侧的按电机故障/堵转标记（latched 硬件错误仍需 reboot）
    ClearError { ids: Vec<u8> },
    /// 仿真故障注入（仅 sim 臂）：stall / hardware_error / no_response /
    /// overheat / undervoltage / bus_watchdog / servo_shutdown / transport_error / clear
    SimInject { kind: String, ids: Vec<u8>, enable: bool },
    /// E-stop：全部（或指定）电机 torque OFF + 清目标，需要上层显式重新使能
    EStop { ids: Vec<u8> },
    /// 修复 Shutdown(63) 掩码到官方默认值（扭矩必须先 OFF；写 EEPROM）
    RestoreSafety { ids: Vec<u8> },
}

pub type Reply = SyncSender<Result<Value, IoError>>;

pub struct Request {
    pub cmd: Cmd,
    pub reply: Option<Reply>,
}

pub struct ArmHandle {
    pub cfg: ArmConfig,
    pub profile_store: ProfileStore,
    pub profile: Arc<Mutex<Option<Value>>>,
    pub urgent: SyncSender<Request>,
    pub normal: SyncSender<Request>,
    pub state: Arc<RwLock<ArmState>>,
    pub subs: Arc<Mutex<Vec<Arc<Sub>>>>,
    pub stats: Arc<Stats>,
    stop: Arc<AtomicBool>,
}

impl ArmHandle {
    pub fn spawn(cfg: ArmConfig) -> Arc<Self> {
        let (urgent_tx, urgent_rx) = sync_channel(64);
        let (normal_tx, normal_rx) = sync_channel(256);
        let state = Arc::new(RwLock::new(ArmState::default()));
        let subs: Arc<Mutex<Vec<Arc<Sub>>>> = Arc::new(Mutex::new(Vec::new()));
        let stats = Arc::new(Stats::default());
        let stop = Arc::new(AtomicBool::new(false));
        let profile_store = ProfileStore::new(
            cfg.profile.clone().map(Into::into)
                .unwrap_or_else(|| ProfileStore::default_path(&cfg.id)));
        let profile = Arc::new(Mutex::new(profile_store.load()));

        let joint_limits: std::collections::BTreeMap<u8, (i64, i64)> = cfg
            .joint_limits
            .iter()
            .filter_map(|(k, v)| k.parse::<u8>().ok().map(|id| (id, (v[0], v[1]))))
            .collect();
        let joint_limits_json: std::collections::BTreeMap<u8, [i64; 2]> = joint_limits
            .iter()
            .map(|(id, (lo, hi))| (*id, [*lo, *hi]))
            .collect();
        let safety_info = SafetyInfo {
            stall_protection: cfg.stall_protection,
            stall_timeout_ms: cfg.stall_timeout_ms,
            stall_tolerance: cfg.stall_tolerance,
            auto_torque_off: cfg.auto_torque_off,
            soft_limits: cfg.soft_limits,
            stall_exclude_motors: cfg.stall_exclude_motors.clone(),
            torque_off_on_hardware_error: cfg.torque_off_on_hardware_error,
            max_temperature_c: cfg.max_temperature_c,
            bus_watchdog_ms: cfg.bus_watchdog_ms,
            goal_max_delta: cfg.goal_max_delta,
            voltage_protection: !cfg.min_voltage_v.is_empty(),
            shutdown_audit: cfg.shutdown_audit,
            goal_pwm: cfg.goal_pwm,
            profile_velocity_limit: cfg.profile_velocity_limit,
            profile_acceleration_limit: cfg.profile_acceleration_limit,
            stall_load_pct: cfg.stall_load_pct,
            stall_current_ma: cfg.stall_current_ma,
            temperature_warn_c: cfg.temperature_warn_c,
            joint_limits: joint_limits_json,
        };
        {
            let mut st = state.write().unwrap();
            st.safety = safety_info.clone();
            st.joint_names = cfg.joint_names.clone();
        }

        let stall_cfg = StallConfig {
            enabled: cfg.stall_detection_active(),
            timeout: Duration::from_millis(cfg.stall_timeout_ms.max(50)),
            tolerance: cfg.stall_tolerance.max(1),
            velocity_epsilon: cfg.stall_velocity_epsilon.max(0),
        };
        let soft_limit_cfg = SoftLimitConfig {
            enabled: cfg.soft_limits,
            margin: cfg.soft_limit_margin,
            joint_limits: joint_limits.clone(),
        };

        let worker = Worker {
            cfg: cfg.clone(),
            link: Link::new(),
            connected: false,
            hz: 0.0,
            last_monitor: Instant::now() - Duration::from_secs(3600),
            polls_in_window: 0,
            window_start: Instant::now(),
            next_poll: Instant::now(),
            last_poll_at: None,
            last_reconnect: Instant::now() - Duration::from_secs(3600),
            transport_errors_in_row: 0,
            state: state.clone(),
            subs: subs.clone(),
            stats: stats.clone(),
            profile: profile.clone(),
            goals: BTreeMap::new(),
            torque: BTreeMap::new(),
            modes: BTreeMap::new(),
            limits: BTreeMap::new(),
            motor_errors: BTreeMap::new(),
            stalls: BTreeMap::new(),
            read_fails: BTreeMap::new(),
            stall_tracker: StallTracker::new(stall_cfg),
            soft_limit_cfg,
            safety_info,
            warned_velocity: false,
            warned_limits: false,
            suppress_missing_until: None,
            last_refresh: Instant::now() - Duration::from_secs(3600),
            last_safety_refresh: Instant::now() - Duration::from_secs(3600),
            last_bus_activity: Instant::now() - Duration::from_secs(3600),
            models: BTreeMap::new(),
            firmware: BTreeMap::new(),
            velocity_limits: BTreeMap::new(),
            profile_velocity: BTreeMap::new(),
            profile_acceleration: BTreeMap::new(),
            goal_pwm_state: BTreeMap::new(),
            shutdown_masks: BTreeMap::new(),
            temp_limits: BTreeMap::new(),
            voltage_limits: BTreeMap::new(),
            protections: BTreeMap::new(),
            overheated: BTreeSet::new(),
            warned_hot: BTreeSet::new(),
            low_voltage_since: BTreeMap::new(),
            overload_since: BTreeMap::new(),
            warned_shutdown: false,
            present: BTreeMap::new(),
            bus_watchdog_vals: BTreeMap::new(),
        };
        if !cfg.sim && !cfg.port.is_empty() {
            // 启动时打一条便于排障的连接目标日志
            eprintln!("[armd] arm {} 串口 {} @ {}", cfg.id, cfg.port, cfg.baud);
        }

        let worker_cfg = cfg.clone();
        let stop_thread = stop.clone();
        std::thread::Builder::new()
            .name(format!("arm-{}", cfg.id))
            .spawn(move || worker.run(worker_cfg, urgent_rx, normal_rx, stop_thread))
            .expect("spawn arm worker");

        Arc::new(Self {
            cfg,
            profile_store,
            profile,
            urgent: urgent_tx,
            normal: normal_tx,
            state,
            subs,
            stats,
            stop,
        })
    }

    pub fn submit(&self, req: Request, urgent: bool) -> Result<(), &'static str> {
        let (tx, depth, name) = if urgent {
            (&self.urgent, &self.stats.urgent_queued, "urgent")
        } else {
            (&self.normal, &self.stats.normal_queued, "normal")
        };
        match tx.try_send(req) {
            Ok(()) => {
                depth.fetch_add(1, Ordering::Relaxed);
                Ok(())
            }
            Err(std::sync::mpsc::TrySendError::Full(_)) => Err(name),
            Err(std::sync::mpsc::TrySendError::Disconnected(_)) => Err(name),
        }
    }

    pub fn stop(&self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

struct Worker {
    cfg: ArmConfig,
    link: Link,
    connected: bool,
    hz: f64,
    last_monitor: Instant,
    polls_in_window: u32,
    window_start: Instant,
    next_poll: Instant,
    last_poll_at: Option<Instant>,
    last_reconnect: Instant,
    transport_errors_in_row: u32,
    state: Arc<RwLock<ArmState>>,
    subs: Arc<Mutex<Vec<Arc<Sub>>>>,
    stats: Arc<Stats>,
    profile: Arc<Mutex<Option<Value>>>,
    // ------------------------------------------------------------ 安全层
    goals: BTreeMap<u8, i64>,
    torque: BTreeMap<u8, bool>,
    modes: BTreeMap<u8, u16>,
    limits: BTreeMap<u8, (i64, i64)>,
    motor_errors: BTreeMap<u8, MotorError>,
    stalls: BTreeMap<u8, StallEvent>,
    read_fails: BTreeMap<u8, u32>,
    stall_tracker: StallTracker,
    soft_limit_cfg: SoftLimitConfig,
    safety_info: SafetyInfo,
    warned_velocity: bool,
    warned_limits: bool,
    suppress_missing_until: Option<Instant>,
    last_refresh: Instant,
    // ------------------------------------------------------------ 硬件保护（v0.3.0）
    /// 型号（握手 ping 得到）
    models: BTreeMap<u8, u16>,
    velocity_limits: BTreeMap<u8, i64>,
    profile_velocity: BTreeMap<u8, i64>,
    profile_acceleration: BTreeMap<u8, i64>,
    goal_pwm_state: BTreeMap<u8, i64>,
    firmware: BTreeMap<u8, u8>,
    shutdown_masks: BTreeMap<u8, u8>,
    temp_limits: BTreeMap<u8, i64>,
    voltage_limits: BTreeMap<u8, (f64, f64)>,
    protections: BTreeMap<u8, ProtectionEvent>,
    overheated: BTreeSet<u8>,
    warned_hot: BTreeSet<u8>,
    low_voltage_since: BTreeMap<u8, Instant>,
    overload_since: BTreeMap<u8, Instant>,
    last_safety_refresh: Instant,
    last_bus_activity: Instant,
    warned_shutdown: bool,
    /// 最近一次轮询到的 Present Position（goal 回退/增量保护用）
    present: BTreeMap<u8, i64>,
    /// Bus Watchdog(98) 最近回读值（0=关闭，1..127=启用，255=看门狗错误）
    bus_watchdog_vals: BTreeMap<u8, u8>,
}

impl Worker {
    // ------------------------------------------------------------ 串口生命周期

    fn close_io(&mut self) -> bool {
        let closed = self.link.close();
        if closed {
            self.stats.closes.fetch_add(1, Ordering::Relaxed);
            self.connected = false;
        }
        closed
    }

    /// 打开串口。注意 [`Link::open_with`] 会先关闭旧句柄——这是修复 fd 泄漏的关键。
    fn open_io(&mut self) -> Result<(), IoError> {
        self.close_io(); // 防御性：确保进入 open 前没有旧 fd
        let sim = self.cfg.sim;
        let port = self.cfg.port.clone();
        let baud = self.cfg.baud;
        let motors = self.cfg.motors.clone();
        let res = self.link.open_with(|| {
            if sim {
                Ok(Box::new(SimPort::new(&motors)) as Box<dyn ArmIo>)
            } else {
                Ok(Box::new(DxlPort::open(&port, baud)?) as Box<dyn ArmIo>)
            }
        });
        if res.is_ok() {
            self.stats.opens.fetch_add(1, Ordering::Relaxed);
        }
        res
    }

    fn set_state_connected(&self, connected: bool, error: Option<String>) {
        let mut st = self.state.write().unwrap();
        st.connected = connected;
        st.error = error;
        st.ts_ms = now_ms();
    }

    fn sync_safety_state(&self) {
        let mut st = self.state.write().unwrap();
        st.motor_errors = self.motor_errors.clone();
        st.stalls = self.stalls.clone();
        st.torque = self.torque.clone();
        st.limits = self.limits.clone();
        st.goals = self.goals.clone();
        st.protections = self.protections.clone();
        st.shutdown = self.shutdown_masks.clone();
        st.bus_watchdog = self.bus_watchdog_vals.clone();
        st.safety = self.safety_info.clone();
    }

    // ------------------------------------------------------------ 发布

    fn publish(&self, frame: Value) -> String {
        let line = frame.to_string();
        let subs = self.subs.lock().unwrap();
        for s in subs.iter() {
            if !s.wants(&self.cfg.id) || !s.due() {
                continue;
            }
            let mut f = frame.clone();
            if let Value::Object(map) = &mut f {
                map.insert("sub".into(), json!(s.id));
            }
            if s.send(f.to_string()) {
                self.stats.frames_published.fetch_add(1, Ordering::Relaxed);
            } else {
                self.stats.frames_dropped.fetch_add(1, Ordering::Relaxed);
            }
        }
        line
    }

    fn publish_state(&self) {
        let frame = {
            let st = self.state.read().unwrap();
            let mut v = st.to_json();
            if let Value::Object(map) = &mut v {
                map.insert("event".into(), json!("state"));
                map.insert("arm".into(), json!(self.cfg.id));
            }
            v
        };
        self.publish(frame);
    }

    fn publish_event(&self, connected: bool, error: Option<&str>) {
        let frame = json!({
            "event": "arm", "arm": self.cfg.id, "connected": connected,
            "error": error, "ts": now_ms(),
        });
        self.publish(frame);
    }

    fn publish_motor_error(&self, id: u8, err: &MotorError) {
        let frame = json!({
            "event": "motor_error", "arm": self.cfg.id, "motor": id,
            "code": err.code, "names": err.names, "message": err.message, "ts": err.ts_ms,
        });
        self.publish(frame);
    }

    fn publish_motor_recovered(&self, id: u8) {
        let frame = json!({
            "event": "motor_recovered", "arm": self.cfg.id, "motor": id, "ts": now_ms(),
        });
        self.publish(frame);
    }

    fn publish_stall(&self, ev: &StallEvent) {
        let mut frame = ev.to_json();
        if let Value::Object(map) = &mut frame {
            map.insert("event".into(), json!("stall"));
            map.insert("arm".into(), json!(self.cfg.id));
        }
        self.publish(frame);
    }

    fn publish_estop(&self, motors: &[u8]) {
        let frame = json!({
            "event": "estop", "arm": self.cfg.id, "motors": motors, "ts": now_ms(),
        });
        self.publish(frame);
    }

    // ------------------------------------------------------------ 按电机故障

    fn mark_hardware_error(&mut self, id: u8, status_code: u8, hardware_bits: Option<u8>) {
        let now = now_ms();
        let next = MotorError::hardware(id, status_code, hardware_bits, now);
        let same = self
            .motor_errors
            .get(&id)
            .map(|old| old.code == next.code && old.hardware_bits == next.hardware_bits)
            .unwrap_or(false);
        if same {
            if let Some(old) = self.motor_errors.get_mut(&id) {
                old.ts_ms = now;
            }
            return;
        }
        let since = self.motor_errors.get(&id).map(|old| old.since_ms).unwrap_or(now);
        let mut next = next;
        next.since_ms = since;
        self.motor_errors.insert(id, next.clone());
        self.publish_motor_error(id, &next);
    }

    fn mark_no_response(&mut self, id: u8) {
        if self.motor_errors.get(&id).map(|old| old.code.is_none()).unwrap_or(false) {
            return;
        }
        let now = now_ms();
        let next = MotorError::no_response(id, now);
        let since = self.motor_errors.get(&id).map(|old| old.since_ms).unwrap_or(now);
        let mut next = next;
        next.since_ms = since;
        self.motor_errors.insert(id, next.clone());
        self.publish_motor_error(id, &next);
    }

    /// 读 Hardware_Error_Status(70)，返回 id -> 硬件错误位（只返回非 0 的）。
    fn read_hw_status_bits(&mut self, ids: &[u8]) -> BTreeMap<u8, u8> {
        let mut out = BTreeMap::new();
        if ids.is_empty() {
            return out;
        }
        let timeout = Duration::from_millis(self.cfg.read_timeout_ms.max(20));
        let res = match self.link.io() {
            Some(io) => io.sync_read(dxl::ADDR_HARDWARE_ERROR_STATUS, 1, ids, timeout),
            None => return out,
        };
        if let Ok(res) = res {
            for (id, data) in res.data {
                let bits = dxl::le_int(&data) as u8;
                if bits != 0 {
                    out.insert(id, bits);
                }
            }
        }
        self.touch_bus();
        out
    }

    /// 读所有电机的 Hardware_Error_Status(70)：有位的标记硬件错误并（按配置）torque OFF；
    /// 无位的清除之前的硬件标记（复位/reboot 后该寄存器为 0）。
    fn refresh_hardware_errors(&mut self) {
        let motors = self.cfg.motors.clone();
        let bits = self.read_hw_status_bits(&motors);
        for id in &motors {
            match bits.get(id).copied() {
                Some(b) => self.mark_hardware_error(*id, 0x80, Some(b)),
                None => {
                    let is_hw = self
                        .motor_errors
                        .get(id)
                        .map(|e| e.code.is_some())
                        .unwrap_or(false);
                    if is_hw {
                        self.clear_motor_error(*id);
                    }
                }
            }
        }
        self.enforce_hardware_error_torque_off();
    }

    /// 状态包 alert 只给 0x80，真正原因要读 70；首次发现时补读一次。
    fn handle_hardware_alert(&mut self, id: u8, status_code: u8) -> bool {
        let known = self
            .motor_errors
            .get(&id)
            .map(|e| e.code.is_some() && e.hardware_bits.is_some())
            .unwrap_or(false);
        let hw_bits = if known {
            self.motor_errors.get(&id).and_then(|e| e.hardware_bits)
        } else {
            self.read_hw_status_bits(&[id]).get(&id).copied()
        };
        let was = self.motor_errors.get(&id).filter(|e| e.code.is_some()).is_some();
        self.mark_hardware_error(id, status_code, hw_bits);
        !was
    }

    fn clear_motor_error(&mut self, id: u8) {
        if self.motor_errors.remove(&id).is_some() {
            self.publish_motor_recovered(id);
        }
    }

    fn clear_stall_marker(&mut self, id: u8) {
        self.stalls.remove(&id);
        self.stall_tracker.reset(id);
    }

    // ------------------------------------------------------------ 连接 / 握手

    fn reset_link_state(&mut self) {
        self.read_fails.clear();
        self.suppress_missing_until = None;
        self.transport_errors_in_row = 0;
        // 重连后不保留旧目标/堵转标记：舵机可能已经断电重启，绝不自动把旧目标再推一遍。
        self.goals.clear();
        self.stalls.clear();
        self.stall_tracker.reset_all();
        // torque / limits / motor_errors 由握手 + refresh 重新发现
        self.torque.clear();
        self.modes.clear();
        self.motor_errors.clear();
        self.present.clear();
        self.protections.clear();
        self.overheated.clear();
        self.warned_hot.clear();
        self.low_voltage_since.clear();
        self.overload_since.clear();
        self.bus_watchdog_vals.clear();
    }

    fn ensure_connected(&mut self, stop: &AtomicBool) {
        if self.connected {
            return;
        }
        if self.last_reconnect.elapsed().as_secs_f64() < self.cfg.reconnect_sec {
            return;
        }
        self.last_reconnect = Instant::now();
        if stop.load(Ordering::Relaxed) {
            return;
        }
        match self.open_io() {
            Ok(()) => self.handshake(),
            Err(e) => {
                self.connected = false;
                self.set_state_connected(false, Some(e.to_string()));
                self.publish_event(false, Some(&e.to_string()));
            }
        }
    }

    /// 握手：ping 所有电机。≥1 个响应即认为总线活着（单电机故障不拖垮整臂）。
    fn handshake(&mut self) {
        let motors = self.cfg.motors.clone();
        let mut responded = 0usize;
        let mut hw_errors: Vec<(u8, u8)> = Vec::new();
        let mut missing: Vec<u8> = Vec::new();
        let mut port_error: Option<IoError> = None;
        for id in &motors {
            let r = match self.link.io() {
                Some(io) => io.ping(*id),
                None => Err(IoError::Busy),
            };
            match r {
                Ok(model) => {
                    responded += 1;
                    self.models.insert(*id, model);
                }
                Err(IoError::Device { id, error }) => {
                    responded += 1;
                    hw_errors.push((id, error));
                }
                Err(e) if e.is_transport() => {
                    port_error = Some(e);
                    break;
                }
                Err(_) => missing.push(*id),
            }
        }
        if let Some(e) = port_error {
            self.close_io();
            self.set_state_connected(false, Some(e.to_string()));
            self.publish_event(false, Some(&e.to_string()));
            return;
        }
        if responded == 0 {
            self.close_io(); // 一个都没响应：释放 fd，等下一轮重连（避免占着串口）
            self.set_state_connected(
                false,
                Some(format!("握手失败：0/{} 个舵机响应", motors.len())),
            );
            self.publish_event(false, Some("握手失败：0 个舵机响应"));
            return;
        }
        self.reset_link_state();
        for id in missing {
            self.mark_no_response(id);
        }
        for (id, code) in &hw_errors {
            if code & 0x80 != 0 {
                self.handle_hardware_alert(*id, *code);
            } else {
                eprintln!(
                    "[armd] arm {} motor {id} 握手状态错误：{}",
                    self.cfg.id,
                    safety::status_error_message(*code)
                );
            }
        }
        self.connected = true;
        self.last_poll_at = None;
        self.next_poll = Instant::now();
        self.stats.reconnects.fetch_add(1, Ordering::Relaxed);
        self.set_state_connected(true, None);
        self.publish_event(true, None);
        self.refresh_motor_state();
        self.read_safety_registers();
        self.arm_bus_watchdog(&self.cfg.motors.clone());
        self.enforce_hardware_error_torque_off();
        self.sync_safety_state();
        let models: Vec<String> = motors
            .iter()
            .filter_map(|id| {
                self.models.get(id).map(|m| format!("{id}:{} fw{}", dxl::model_name(*m), self.firmware.get(id).copied().unwrap_or(0)))
            })
            .collect();
        eprintln!(
            "[armd] arm {} 已连接：{}/{} 个舵机响应，per-motor errors={}，型号 {:?}",
            self.cfg.id,
            responded,
            motors.len(),
            self.motor_errors.len(),
            models
        );
    }

    /// 是否还有电机的 torque/limits/mode 未知（需要重试读取）。
    fn motor_state_incomplete(&self) -> bool {
        self.cfg.motors.iter().any(|id| {
            !self.torque.contains_key(id)
                || !self.limits.contains_key(id)
                || !self.modes.contains_key(id)
        })
    }

    /// 读 Operating_Mode(11)、Torque_Enable(64) 与 EEPROM Min/Max Position Limit(48/52)，并落状态。
    fn refresh_motor_state(&mut self) {
        self.last_refresh = Instant::now();
        let motors = self.cfg.motors.clone();
        let timeout = Duration::from_millis(self.cfg.read_timeout_ms.max(20));
        let torque_res = match self.link.io() {
            Some(io) => io.sync_read(dxl::ADDR_TORQUE_ENABLE, 1, &motors, timeout),
            None => return,
        };
        if let Ok(res) = torque_res {
            for (id, data) in res.data {
                self.torque.insert(id, dxl::le_int(&data) != 0);
            }
        }
        let mode_res = match self.link.io() {
            Some(io) => io.sync_read(dxl::ADDR_OPERATING_MODE, 1, &motors, timeout),
            None => return,
        };
        if let Ok(res) = mode_res {
            for (id, data) in res.data {
                self.modes.insert(id, dxl::le_int(&data) as u16);
            }
        }
        // X 系列：Max Position Limit(48,4B)、Min Position Limit(52,4B)（不是 2B+2B，也不是地址 50）
        let max_res = match self.link.io() {
            Some(io) => io.sync_read(dxl::ADDR_MAX_POSITION_LIMIT, 4, &motors, timeout),
            None => return,
        };
        let mut maxes: BTreeMap<u8, i64> = BTreeMap::new();
        if let Ok(res) = max_res {
            for (id, data) in res.data {
                if let Some(max) = dxl::position_limit(&data) {
                    maxes.insert(id, max);
                }
            }
        }
        let min_res = match self.link.io() {
            Some(io) => io.sync_read(dxl::ADDR_MIN_POSITION_LIMIT, 4, &motors, timeout),
            None => return,
        };
        if let Ok(res) = min_res {
            for (id, data) in res.data {
                if let Some(min) = dxl::position_limit(&data) {
                    let max = maxes.get(&id).copied().unwrap_or(4095);
                    self.limits.insert(id, (min, max));
                }
            }
        }
        for (id, max) in maxes {
            let min = self.limits.get(&id).map(|v| v.0).unwrap_or(0);
            self.limits.insert(id, (min, max));
        }
        self.touch_bus();
        if self.cfg.soft_limits && !self.warned_limits {
            let unknown: Vec<u8> = motors
                .iter()
                .copied()
                .filter(|id| !self.limits.contains_key(id))
                .collect();
            if !unknown.is_empty() {
                self.warned_limits = true;
                eprintln!(
                    "[armd] arm {} 警告：motor {:?} 的 EEPROM Min/Max Position Limit 读取失败，软限位暂时只能做绝对范围夹紧",
                    self.cfg.id, unknown
                );
            }
        }
        self.sync_safety_state();
    }

    /// 连接时读取型号/固件/Shutdown/温度与电压上限/Bus Watchdog，并做 Shutdown 审计。
    fn read_safety_registers(&mut self) {
        let motors = self.cfg.motors.clone();
        let timeout = Duration::from_millis(self.cfg.read_timeout_ms.max(20));
        let read = |link: &mut Link, addr: u16, len: u16, ids: &[u8]| -> BTreeMap<u8, Vec<u8>> {
            match link.io() {
                Some(io) => io.sync_read(addr, len, ids, timeout).map(|r| r.data).unwrap_or_default(),
                None => BTreeMap::new(),
            }
        };
        for (id, data) in read(&mut self.link, dxl::ADDR_FIRMWARE_VERSION, 1, &motors) {
            self.firmware.insert(id, dxl::le_int(&data) as u8);
        }
        for (id, data) in read(&mut self.link, dxl::ADDR_SHUTDOWN, 1, &motors) {
            self.shutdown_masks.insert(id, dxl::le_int(&data) as u8);
        }
        for (id, data) in read(&mut self.link, dxl::ADDR_TEMPERATURE_LIMIT, 1, &motors) {
            self.temp_limits.insert(id, dxl::le_int(&data));
        }
        let max_v = read(&mut self.link, dxl::ADDR_MAX_VOLTAGE_LIMIT, 2, &motors);
        let min_v = read(&mut self.link, dxl::ADDR_MIN_VOLTAGE_LIMIT, 2, &motors);
        for id in &motors {
            if let (Some(mx), Some(mn)) = (max_v.get(id), min_v.get(id)) {
                self.voltage_limits
                    .insert(*id, (dxl::le_int(mn) as f64 / 10.0, dxl::le_int(mx) as f64 / 10.0));
            }
        }
        for (id, data) in read(&mut self.link, dxl::ADDR_BUS_WATCHDOG, 1, &motors) {
            self.bus_watchdog_vals.insert(id, dxl::le_int(&data) as u8);
        }
        for (id, data) in read(&mut self.link, dxl::ADDR_VELOCITY_LIMIT, 4, &motors) {
            self.velocity_limits.insert(id, dxl::le_int(&data));
        }
        for (id, data) in read(&mut self.link, dxl::ADDR_PROFILE_VELOCITY, 4, &motors) {
            self.profile_velocity.insert(id, dxl::le_int(&data));
        }
        for (id, data) in read(&mut self.link, dxl::ADDR_PROFILE_ACCELERATION, 4, &motors) {
            self.profile_acceleration.insert(id, dxl::le_int(&data));
        }
        for (id, data) in read(&mut self.link, dxl::ADDR_GOAL_PWM, 2, &motors) {
            self.goal_pwm_state.insert(id, dxl::le_int(&data));
        }
        self.touch_bus();
        if self.cfg.shutdown_audit && !self.warned_shutdown {
            let bad: Vec<(u8, u8, Vec<&'static str>)> = motors
                .iter()
                .filter_map(|id| {
                    let mask = self.shutdown_masks.get(id).copied()?;
                    let required = dxl::SHUTDOWN_REQUIRED_MASK;
                    if mask & required != required {
                        Some((*id, mask, safety::shutdown_mask_missing(mask)))
                    } else {
                        None
                    }
                })
                .collect();
            if !bad.is_empty() {
                self.warned_shutdown = true;
                eprintln!(
                    "[armd] arm {} 警告：Shutdown(63) 掩码缺少硬件保护位 {:?}（建议 arm.restore_safety 恢复官方默认值）",
                    self.cfg.id, bad
                );
            }
        }
        self.refresh_hardware_errors();
        self.apply_output_limits(&self.cfg.motors.clone());
        self.sync_safety_state();
    }

    // ------------------------------------------------------------ 硬件保护动作

    fn publish_protection(&self, ev: &ProtectionEvent) {
        let mut frame = ev.to_json();
        if let Value::Object(map) = &mut frame {
            map.insert("event".into(), json!("protection"));
            map.insert("arm".into(), json!(self.cfg.id));
        }
        self.publish(frame);
    }

    /// 记录一次硬件保护事件（同电机同 reason 去重，不重复发事件）。
    fn record_protection(
        &mut self,
        motor: u8,
        reason: &str,
        torque_off: bool,
        value: Option<Value>,
    ) {
        let ev = ProtectionEvent {
            motor,
            reason: reason.to_string(),
            action: if torque_off { "torque_off".into() } else { "warn".into() },
            torque_off,
            value,
            ts_ms: now_ms(),
        };
        let duplicate = self
            .protections
            .get(&motor)
            .map(|old| old.reason == ev.reason)
            .unwrap_or(false);
        self.protections.insert(motor, ev.clone());
        if !duplicate {
            self.stats.protections.fetch_add(1, Ordering::Relaxed);
            self.publish_protection(&ev);
            eprintln!(
                "[armd] arm {} 硬件保护：motor {} reason={} value={:?} action={}",
                self.cfg.id, motor, ev.reason, ev.value, ev.action
            );
        }
        self.sync_safety_state();
    }

    /// 对单个电机 torque OFF（sync_write，不阻塞等 ack）。
    fn torque_off_motor(&mut self, id: u8) -> bool {
        let res = match self.link.io() {
            Some(io) => io.sync_write(dxl::ADDR_TORQUE_ENABLE, &[(id, dxl::le_bytes(0, 1))]),
            None => return false,
        };
        if res.is_ok() {
            self.torque.insert(id, false);
            self.stats.torque_offs.fetch_add(1, Ordering::Relaxed);
            self.touch_bus();
            true
        } else {
            false
        }
    }

    /// 把该电机目标回退到当前 Present（限位内侧余量），避免重新使能时飞向旧目标。
    fn revert_goal_to_present(&mut self, id: u8) {
        let Some(&present) = self.present.get(&id) else { return };
        let target = match self.limits.get(&id).copied() {
            Some((lo, hi)) if lo < hi => {
                let margin = self.cfg.stall_recover_margin.max(0);
                let (a, b) = (lo + margin, hi - margin);
                if a <= b {
                    present.clamp(a, b)
                } else {
                    present
                }
            }
            _ => present,
        };
        if let Some(io) = self.link.io() {
            let _ = io.sync_write(
                dxl::ADDR_GOAL_POSITION,
                &[(id, dxl::le_bytes(target, 4))],
            );
            self.touch_bus();
        }
        self.goals.insert(id, target);
    }

    /// 硬件错误自动 torque OFF（对已标记 latched 错误的电机）。
    fn enforce_hardware_error_torque_off(&mut self) {
        let ids: Vec<u8> = self
            .motor_errors
            .iter()
            .filter(|(_, e)| e.code.is_some())
            .map(|(id, _)| *id)
            .collect();
        for id in ids {
            let on = self.torque.get(&id).copied().unwrap_or(true);
            let torque_off = if self.cfg.torque_off_on_hardware_error {
                if on {
                    self.torque_off_motor(id);
                }
                self.revert_goal_to_present(id);
                true
            } else {
                false
            };
            let code = self.motor_errors.get(&id).and_then(|e| e.code);
            self.record_protection(
                id,
                "hardware_error",
                torque_off,
                code.map(|c| json!({"code": c})),
            );
        }
    }

    /// 配置了 Bus Watchdog 时，对目标电机写入 20ms 单位的看门狗值。
    fn arm_bus_watchdog(&mut self, ids: &[u8]) {
        let Some(units) = dxl::bus_watchdog_value(self.cfg.bus_watchdog_ms) else { return };
        let values: Vec<(u8, Vec<u8>)> =
            ids.iter().map(|id| (*id, dxl::le_bytes(units as i64, 1))).collect();
        if values.is_empty() {
            return;
        }
        if let Some(io) = self.link.io() {
            if io.sync_write(dxl::ADDR_BUS_WATCHDOG, &values).is_ok() {
                for (id, _) in &values {
                    self.bus_watchdog_vals.insert(*id, units);
                }
                self.touch_bus();
            }
        }
    }

    /// Bus Watchdog 错误（寄存器 0xFF）恢复：先 torque off、再清错、回退目标、重新武装。
    fn check_and_recover_bus_watchdog(&mut self) {
        let ids: Vec<u8> = self
            .bus_watchdog_vals
            .iter()
            .filter(|(_, v)| **v == 0xFF)
            .map(|(id, _)| *id)
            .collect();
        for id in ids {
            self.torque_off_motor(id);
            self.revert_goal_to_present(id);
            // 0 = 清除 Bus Watchdog Error
            if let Some(io) = self.link.io() {
                let _ = io.sync_write(dxl::ADDR_BUS_WATCHDOG, &[(id, dxl::le_bytes(0, 1))]);
                self.touch_bus();
            }
            self.bus_watchdog_vals.insert(id, 0);
            self.record_protection(id, "bus_watchdog", true, Some(json!({"watchdog": "error"})));
            // 清错后重新武装，供下一次 torque ON 保护
            self.arm_bus_watchdog(&[id]);
        }
    }

    /// 写入/刷新输出限制（RAM 寄存器）：
    /// - Goal PWM(100)：位置模式下最终输出 PWM 限制，限制最大力矩/冲击；reboot/切模式后会丢失，需重写
    /// - Profile Velocity(112)/Acceleration(108)：为 0（无限）或超过配置上限时写入安全值
    fn apply_output_limits(&mut self, ids: &[u8]) {
        if ids.is_empty() {
            return;
        }
        let pwm_limit = self.cfg.goal_pwm.clamp(0, dxl::PWM_LIMIT_MAX);
        let mut pwm_vals: Vec<(u8, Vec<u8>)> = Vec::new();
        let mut vel_vals: Vec<(u8, Vec<u8>)> = Vec::new();
        let mut acc_vals: Vec<(u8, Vec<u8>)> = Vec::new();
        if pwm_limit > 0 {
            pwm_vals = ids.iter().map(|id| (*id, dxl::le_bytes(pwm_limit, 2))).collect();
        }
        if self.cfg.profile_velocity_limit > 0 {
            for id in ids {
                let cur = self.profile_velocity.get(id).copied().unwrap_or(0);
                if cur == 0 || cur > self.cfg.profile_velocity_limit {
                    vel_vals.push((*id, dxl::le_bytes(self.cfg.profile_velocity_limit, 4)));
                }
            }
        }
        if self.cfg.profile_acceleration_limit > 0 {
            for id in ids {
                let cur = self.profile_acceleration.get(id).copied().unwrap_or(0);
                if cur == 0 || cur > self.cfg.profile_acceleration_limit {
                    acc_vals.push((*id, dxl::le_bytes(self.cfg.profile_acceleration_limit, 4)));
                }
            }
        }
        if pwm_vals.is_empty() && vel_vals.is_empty() && acc_vals.is_empty() {
            return;
        }
        let ok = {
            let io = match self.link.io() {
                Some(io) => io,
                None => return,
            };
            let mut ok = true;
            if !pwm_vals.is_empty() {
                ok &= io.sync_write(dxl::ADDR_GOAL_PWM, &pwm_vals).is_ok();
            }
            if !vel_vals.is_empty() {
                ok &= io.sync_write(dxl::ADDR_PROFILE_VELOCITY, &vel_vals).is_ok();
            }
            if !acc_vals.is_empty() {
                ok &= io.sync_write(dxl::ADDR_PROFILE_ACCELERATION, &acc_vals).is_ok();
            }
            ok
        };
        self.touch_bus();
        if !ok {
            return;
        }
        for (id, _) in &pwm_vals {
            self.goal_pwm_state.insert(*id, pwm_limit);
        }
        for (id, _) in &vel_vals {
            self.profile_velocity.insert(*id, self.cfg.profile_velocity_limit);
        }
        for (id, _) in &acc_vals {
            self.profile_acceleration.insert(*id, self.cfg.profile_acceleration_limit);
        }
    }

    /// 对已连接总线做一次「安全状态」周期刷新：Torque_Enable(64) + Bus Watchdog(98)。
    /// 舵机自身 Shutdown / Bus Watchdog 会改变 Torque 状态，必须定期回读才能发现。
    fn refresh_safety_state(&mut self) {
        self.last_safety_refresh = Instant::now();
        let motors = self.cfg.motors.clone();
        let timeout = Duration::from_millis(self.cfg.read_timeout_ms.max(20));
        let torque_res = match self.link.io() {
            Some(io) => io.sync_read(dxl::ADDR_TORQUE_ENABLE, 1, &motors, timeout),
            None => return,
        };
        if let Ok(res) = torque_res {
            for (id, data) in res.data {
                let now_on = dxl::le_int(&data) != 0;
                let was_on = self.torque.get(&id).copied();
                if was_on == Some(true) && !now_on {
                    // 舵机自己把 torque 清了（Shutdown）或外部状态变化
                    if self.motor_errors.get(&id).and_then(|e| e.code).is_some() {
                        self.record_protection(
                            id,
                            "servo_shutdown",
                            false,
                            Some(json!({"torque": 0})),
                        );
                    } else {
                        eprintln!(
                            "[armd] arm {} 警告：motor {id} Torque_Enable 由 1 变为 0（非 armd 命令）",
                            self.cfg.id
                        );
                    }
                }
                self.torque.insert(id, now_on);
            }
        }
        let wd_res = match self.link.io() {
            Some(io) => io.sync_read(dxl::ADDR_BUS_WATCHDOG, 1, &motors, timeout),
            None => return,
        };
        if let Ok(res) = wd_res {
            for (id, data) in res.data {
                self.bus_watchdog_vals.insert(id, dxl::le_int(&data) as u8);
            }
        }
        self.check_and_recover_bus_watchdog();
        self.sync_safety_state();
    }

    fn touch_bus(&mut self) {
        self.last_bus_activity = Instant::now();
    }

    /// 慢轮询（poll_hz 很低）时也要给 Bus Watchdog 喂指令包。
    fn bus_keepalive(&mut self) {
        if dxl::bus_watchdog_value(self.cfg.bus_watchdog_ms).is_none() || !self.connected {
            return;
        }
        let idle = self.last_bus_activity.elapsed();
        let period = Duration::from_millis((self.cfg.bus_watchdog_ms / 3).max(50));
        if idle < period {
            return;
        }
        let motors = self.cfg.motors.clone();
        if let Some(io) = self.link.io() {
            let _ = io.sync_read(
                dxl::ADDR_TORQUE_ENABLE,
                1,
                &motors,
                Duration::from_millis(self.cfg.read_timeout_ms.max(20)),
            );
            self.touch_bus();
        }
    }

    // ------------------------------------------------------------ 轮询

    fn poll(&mut self) {
        let (addr, len) = self.cfg.poll_window();
        let motors = self.cfg.motors.clone();
        let timeout = Duration::from_millis(self.cfg.read_timeout_ms);
        let t0 = Instant::now();
        let result = match self.link.io() {
            Some(io) => io.sync_read(addr, len, &motors, timeout),
            None => Err(IoError::Busy),
        };
        let elapsed_us = t0.elapsed().as_micros() as u64;
        self.touch_bus();
        match result {
            Ok(res) if !res.is_empty() => self.on_poll_ok(res, elapsed_us),
            Ok(_) => self.on_poll_transport_failure("全部舵机无响应（sync_read 空结果）"),
            Err(e) => self.on_poll_transport_failure(&e.to_string()),
        }
    }

    fn on_poll_ok(&mut self, res: SyncReadResult, elapsed_us: u64) {
        self.transport_errors_in_row = 0;
        self.stats.polls.fetch_add(1, Ordering::Relaxed);
        self.polls_in_window += 1;
        if self.polls_in_window >= 30 {
            let dt = self.window_start.elapsed().as_secs_f64();
            if dt > 0.0 {
                self.hz = self.polls_in_window as f64 / dt;
            }
            self.polls_in_window = 0;
            self.window_start = Instant::now();
        }
        self.last_poll_at = Some(Instant::now());

        let (addr, len) = self.cfg.poll_window();
        let mut joints: BTreeMap<u8, i64> = BTreeMap::new();
        let mut velocity: BTreeMap<u8, i64> = BTreeMap::new();
        for (id, data) in &res.data {
            if res.errors.contains_key(id) {
                continue; // 该电机处于硬件错误状态，位置数据不可信
            }
            if len >= 8 && addr <= dxl::ADDR_PRESENT_VELOCITY {
                let offset = (dxl::ADDR_PRESENT_VELOCITY.saturating_sub(addr)) as usize;
                if data.len() >= offset + 8 {
                    if let Some((v, p)) = dxl::velocity_position(&data[offset..]) {
                        velocity.insert(*id, v);
                        joints.insert(*id, p);
                        continue;
                    }
                }
            }
            joints.insert(*id, dxl::le_int(data));
        }

        // 记录最新 Present（goal 增量保护 / 回退目标用）
        self.present = joints.clone();

        // 按电机更新故障状态：有数据的恢复、有 error 的标记、缺失的累计
        let now = Instant::now();
        let suppress_missing =
            self.suppress_missing_until.map(|t| now < t).unwrap_or(false);
        let configured_motors = self.cfg.motors.clone();
        let mut new_hw_error = false;
        for id in &configured_motors {
            if res.data.contains_key(id) && !res.errors.contains_key(id) {
                self.read_fails.remove(id);
                self.clear_motor_error(*id);
            } else if let Some(code) = res.errors.get(id) {
                self.read_fails.remove(id);
                if code & 0x80 != 0 {
                    // bit7 = alert：舵机 latched 硬件错误，原因读 70
                    if self.handle_hardware_alert(*id, *code) {
                        new_hw_error = true;
                    }
                } else {
                    // 低 7 位是指令/协议错误（Data Range/Length/Limit/Access…），
                    // 不是硬件 latch：不 torque OFF、不标记硬件错误。
                    eprintln!(
                        "[armd] arm {} motor {id} 指令错误：{}",
                        self.cfg.id,
                        safety::status_error_message(*code)
                    );
                }
            } else if !suppress_missing {
                let fails = self.read_fails.entry(*id).or_insert(0);
                *fails += 1;
                if *fails >= 10 {
                    self.mark_no_response(*id);
                }
            }
        }
        if new_hw_error {
            // 舵机 overload/overheat/encoder 等 latched 错误：立即对该电机 torque OFF，
            // 防止持续出力继续发热/损坏（舵机自身 Shutdown 只是第一层保护）。
            self.enforce_hardware_error_torque_off();
        }

        // 堵转保护（最后一道防线）
        if self.cfg.stall_detection_active() {
            self.run_stall_protection(&joints, &velocity, now);
        } else if !self.warned_velocity && self.cfg.stall_protection {
            self.warned_velocity = true;
            eprintln!(
                "[armd] arm {} 警告：显式配置了 poll_addr/poll_len 导致读不到 Present_Velocity，堵转保护自动跳过",
                self.cfg.id
            );
        }

        // 写状态缓存
        let profile = self.profile.lock().unwrap().clone();
        {
            let mut st = self.state.write().unwrap();
            st.seq += 1;
            st.ts_ms = now_ms();
            st.connected = true;
            st.error = None;
            st.joints = joints.clone();
            st.velocity = velocity.clone();
            st.hz = self.hz;
            st.read_us = elapsed_us;
            st.joint_names = self.cfg.joint_names.clone();
            st.motor_errors = self.motor_errors.clone();
            st.stalls = self.stalls.clone();
            st.torque = self.torque.clone();
            st.limits = self.limits.clone();
            st.goals = self.goals.clone();
            st.safety = self.safety_info.clone();
            if let Some(p) = &profile {
                st.deg = joint_degrees(&joints, &self.cfg.joint_names, p);
                st.profile_saved_at = p.get("savedAt").and_then(|v| v.as_i64());
            }
        }
        if !self.connected {
            self.connected = true;
            self.publish_event(true, None);
        }
        self.poll_health();
        // torque/limits/mode 正常在连接时读一次、之后由 armd 的写入跟踪维护；
        // 只有还没读到的电机才每秒重试一次（避免每秒额外 3 次 sync_read 占用总线）。
        if self.last_refresh.elapsed() >= Duration::from_secs(1) && self.motor_state_incomplete() {
            self.refresh_motor_state();
        }
        self.publish_state();
    }

    fn on_poll_transport_failure(&mut self, msg: &str) {
        self.stats.read_errors.fetch_add(1, Ordering::Relaxed);
        self.transport_errors_in_row += 1;
        {
            let mut st = self.state.write().unwrap();
            st.error = Some(msg.to_string());
        }
        if self.transport_errors_in_row >= 3 {
            // 关键：立即释放串口 fd。否则下一次 open 会因为旧 handle 仍占着而永远 EBUSY。
            self.close_io();
            self.last_reconnect = Instant::now();
            self.last_poll_at = None;
            self.set_state_connected(false, Some(msg.to_string()));
            self.publish_event(false, Some(msg));
        }
    }

    /// 堵转保护：对每个电机检测，触发时**只**处理该电机（torque OFF + goal 回退 + 事件）。
    fn run_stall_protection(
        &mut self,
        present: &BTreeMap<u8, i64>,
        velocity: &BTreeMap<u8, i64>,
        now: Instant,
    ) {
        let motors = self.cfg.motors.clone();
        let excluded: HashSet<u8> = self.cfg.stall_exclude_motors.iter().copied().collect();
        let mut triggers: Vec<StallTrigger> = Vec::new();
        for id in motors {
            if excluded.contains(&id) {
                continue;
            }
            let Some(&pos) = present.get(&id) else { continue };
            if let Some(t) = self.stall_tracker.observe(
                id,
                pos,
                velocity.get(&id).copied(),
                self.goals.get(&id).copied(),
                self.torque.get(&id).copied(),
                now,
            ) {
                triggers.push(t);
            }
        }
        for t in triggers {
            self.on_stall(t);
        }
    }

    fn on_stall(&mut self, t: StallTrigger) {
        // 回退目标：当前 Present 夹到限位内侧余量（未知限位时直接用 Present）
        let revert = match self.limits.get(&t.motor).copied() {
            Some((lo, hi)) if lo < hi => {
                let margin = self.cfg.stall_recover_margin.max(0);
                let (a, b) = (lo + margin, hi - margin);
                if a <= b {
                    t.position.clamp(a, b)
                } else {
                    t.position
                }
            }
            _ => t.position,
        }
        .clamp(safety::POSITION_MIN, safety::POSITION_MAX);

        let torque_off = self.cfg.auto_torque_off;
        {
            if let Some(io) = self.link.io() {
                if torque_off {
                    // 先卸力矩（sync_write 不等 ack，最快生效），只写这一个电机
                    let _ = io.sync_write(
                        dxl::ADDR_TORQUE_ENABLE,
                        &[(t.motor, dxl::le_bytes(0, 1))],
                    );
                }
                // 再回退目标，保证之后重新使能时不会飞向旧目标
                let _ = io.sync_write(
                    dxl::ADDR_GOAL_POSITION,
                    &[(t.motor, dxl::le_bytes(revert, 4))],
                );
            }
        }
        if torque_off {
            self.torque.insert(t.motor, false);
            self.stats.torque_offs.fetch_add(1, Ordering::Relaxed);
        }
        self.goals.insert(t.motor, revert);
        self.stats.stalls.fetch_add(1, Ordering::Relaxed);
        let ev = StallEvent {
            motor: t.motor,
            reason: "stall".into(),
            position: t.position,
            goal: t.goal,
            stall_ms: t.stall_ms,
            ts_ms: now_ms(),
            torque_off,
            action: if torque_off {
                "torque_off+goal_revert".into()
            } else {
                "goal_revert".into()
            },
            reverted_goal: revert,
        };
        self.stalls.insert(t.motor, ev.clone());
        self.stall_tracker.reset(t.motor);
        self.sync_safety_state();
        self.publish_stall(&ev);
        eprintln!(
            "[armd] arm {} 堵转保护：motor {} 卡在 {}（目标 {}，持续 {}ms）→ {}",
            self.cfg.id,
            t.motor,
            t.position,
            t.goal,
            t.stall_ms,
            ev.action
        );
    }

    /// 每秒读一次健康数据（电压/温度 + XL330 电流 / XL430 负载），并执行过温/欠压保护。
    fn poll_health(&mut self) {
        let protection_needed =
            self.cfg.max_temperature_c > 0.0 || !self.cfg.min_voltage_v.is_empty();
        if !self.cfg.monitor && !protection_needed {
            return;
        }
        if self.last_monitor.elapsed().as_secs_f64() < 1.0 {
            return;
        }
        self.last_monitor = Instant::now();
        let motors = self.cfg.motors.clone();
        let timeout = Duration::from_millis(self.cfg.read_timeout_ms.max(20));
        let base_res = match self.link.io() {
            Some(io) => io.sync_read(
                dxl::ADDR_PRESENT_INPUT_VOLTAGE,
                3,
                &motors,
                timeout,
            ),
            None => return,
        };
        let mut health: BTreeMap<u8, MotorHealth> = BTreeMap::new();
        if let Ok(res) = base_res {
            for (id, data) in res.data {
                if data.len() >= 3 {
                    let raw_v = (data[0] as u16) | ((data[1] as u16) << 8);
                    health.insert(
                        id,
                        MotorHealth {
                            voltage: raw_v as f64 / 10.0,
                            temp: data[2] as i64,
                            current_ma: None,
                            load_pct: None,
                        },
                    );
                }
            }
        }
        if health.is_empty() {
            return;
        }
        // 126：XL330 = Present Current(mA)，XL430 = Present Load(0.1%)
        let load_res = match self.link.io() {
            Some(io) => Some(io.sync_read(dxl::ADDR_PRESENT_LOAD_OR_CURRENT, 2, &motors, timeout)),
            None => None,
        };
        if let Some(Ok(res)) = load_res {
            for (id, data) in res.data {
                let val = dxl::le_int(&data);
                if let Some(h) = health.get_mut(&id) {
                    let model = self.models.get(&id).copied().unwrap_or(0);
                    if dxl::is_xl330(model) {
                        h.current_ma = Some(val);
                    } else {
                        h.load_pct = Some(val as f64 / 10.0);
                    }
                }
            }
        }
        self.touch_bus();
        self.state.write().unwrap().health = health.clone();
        let now = Instant::now();
        self.run_health_protections(&health, now);
        self.sync_safety_state();
    }

    /// 过温 / 欠压保护：到阈值就对**该电机** torque OFF + goal 回退 + protection 事件。
    fn run_health_protections(&mut self, health: &BTreeMap<u8, MotorHealth>, now: Instant) {
        let ids: Vec<u8> = health.keys().copied().collect();
        for id in ids {
            let Some(h) = health.get(&id) else { continue };
            // ---- 过温 ----
            if self.cfg.max_temperature_c > 0.0 {
                let threshold = self.cfg.max_temperature_c;
                if h.temp as f64 >= threshold && !self.overheated.contains(&id) {
                    self.overheated.insert(id);
                    self.torque_off_motor(id);
                    self.revert_goal_to_present(id);
                    self.record_protection(
                        id,
                        "overheat",
                        true,
                        Some(json!({"temp": h.temp, "limit_c": threshold})),
                    );
                } else if (h.temp as f64) < threshold - 5.0 {
                    self.overheated.remove(&id);
                }
            }
            // ---- 温度预警（只告警，不 torque off；高于过温保护阈值时交给 overheat 逻辑）----
            if self.cfg.temperature_warn_c > 0.0 {
                let warn = self.cfg.temperature_warn_c;
                let below_hard_limit = self.cfg.max_temperature_c <= 0.0
                    || (h.temp as f64) < self.cfg.max_temperature_c;
                if below_hard_limit
                    && h.temp as f64 >= warn
                    && !self.warned_hot.contains(&id)
                    && !self.overheated.contains(&id)
                {
                    self.warned_hot.insert(id);
                    self.record_protection(
                        id,
                        "temperature_warn",
                        false,
                        Some(json!({"temp": h.temp, "warn_c": warn})),
                    );
                } else if (h.temp as f64) < warn - 5.0 {
                    self.warned_hot.remove(&id);
                }
            }
            // ---- 负载/电流维度过载（与目标偏差联合判定）----
            let goal_err = match (self.goals.get(&id), self.present.get(&id)) {
                (Some(g), Some(p)) => (g - p).abs() > self.cfg.stall_tolerance.max(1),
                _ => false,
            };
            let overloaded = goal_err
                && ((self.cfg.stall_load_pct > 0.0
                    && h.load_pct.map(|l| l.abs() >= self.cfg.stall_load_pct).unwrap_or(false))
                    || (self.cfg.stall_current_ma > 0
                        && h.current_ma.map(|c| c.abs() >= self.cfg.stall_current_ma).unwrap_or(false)));
            if overloaded {
                let since = *self.overload_since.entry(id).or_insert(now);
                let need = Duration::from_millis(self.cfg.stall_timeout_ms.max(100));
                if now.saturating_duration_since(since) >= need {
                    self.torque_off_motor(id);
                    self.revert_goal_to_present(id);
                    self.record_protection(
                        id,
                        "overload",
                        true,
                        Some(json!({"load_pct": h.load_pct, "current_ma": h.current_ma})),
                    );
                }
            } else {
                self.overload_since.remove(&id);
            }
            // ---- 欠压 ----
            if let Some(&threshold) = self.cfg.min_voltage_v.get(&id) {
                if h.voltage < threshold {
                    let since = *self.low_voltage_since.entry(id).or_insert(now);
                    if now.saturating_duration_since(since)
                        >= Duration::from_millis(self.cfg.voltage_timeout_ms.max(10))
                    {
                        self.torque_off_motor(id);
                        self.revert_goal_to_present(id);
                        self.record_protection(
                            id,
                            "undervoltage",
                            true,
                            Some(json!({"voltage": h.voltage, "min_voltage": threshold})),
                        );
                    }
                } else {
                    self.low_voltage_since.remove(&id);
                }
            }
        }
    }

    // ------------------------------------------------------------ 写命令（带安全校验）

    fn soft_limit_reject(&self) -> bool {
        self.cfg.soft_limit_mode.eq_ignore_ascii_case("reject")
    }

    /// 单次目标增量保护：把目标夹到 `present ± goal_max_delta` 内（0 = 关闭）。
    fn apply_goal_delta_limit(&self, id: u8, target: i64) -> (i64, Option<String>) {
        let limit = self.cfg.goal_max_delta;
        if limit <= 0 {
            return (target, None);
        }
        let Some(&present) = self.present.get(&id) else {
            return (target, None);
        };
        let clamped = target.clamp(present - limit, present + limit);
        if clamped != target {
            (
                clamped,
                Some(format!(
                    "motor {id} 目标 {target} 单次变化超过 goal_max_delta={limit}（present={present}），已夹紧到 {clamped}"
                )),
            )
        } else {
            (target, None)
        }
    }

    fn write_register_checked(&mut self, id: u8, addr: u16, data: Vec<u8>) -> Result<Value, IoError> {
        let mut data = data;
        let mut warnings: Vec<String> = Vec::new();
        let mut applied: Option<i64> = None;
        let mut clamped: Option<Value> = None;
        // latched 硬件错误下禁止 Torque ON（e-Manual: Shutdown 后只有 REBOOT 能恢复）
        if addr == dxl::ADDR_TORQUE_ENABLE && data.len() == 1 && dxl::le_int(&data) != 0 {
            if let Some(code) = self.motor_errors.get(&id).and_then(|e| e.code) {
                return Err(IoError::Port(format!(
                    "motor {id} 仍处于 latched 硬件错误 0x{code:02X}，Torque ON 需先 arm.reboot"
                )));
            }
        }
        // 客户端写入 profile/goal-pwm 时也不能突破安全上限
        if addr == dxl::ADDR_PROFILE_VELOCITY && data.len() == 4 {
            let limit = self.cfg.profile_velocity_limit;
            let v = dxl::le_int(&data);
            if limit > 0 && (v == 0 || v > limit) {
                warnings.push(format!(
                    "motor {id} Profile_Velocity={v} 为无限/超限，已限制为 {limit}（0.229 rev/min）"
                ));
                data = dxl::le_bytes(limit, 4);
            }
        }
        if addr == dxl::ADDR_PROFILE_ACCELERATION && data.len() == 4 {
            let limit = self.cfg.profile_acceleration_limit;
            let v = dxl::le_int(&data);
            if limit > 0 && (v == 0 || v > limit) {
                warnings.push(format!(
                    "motor {id} Profile_Acceleration={v} 为无限/超限，已限制为 {limit}（214.577 rev/min²）"
                ));
                data = dxl::le_bytes(limit, 4);
            }
        }
        if addr == dxl::ADDR_GOAL_PWM && data.len() == 2 {
            let limit = self.cfg.goal_pwm;
            let v = dxl::le_int(&data).abs();
            if limit > 0 && v > limit {
                warnings.push(format!(
                    "motor {id} Goal_PWM={v} 超过配置上限 {limit}，已夹紧"
                ));
                let sign = if dxl::le_int(&data) < 0 { -1 } else { 1 };
                data = dxl::le_bytes(sign * limit, 2);
            }
        }
        if addr == dxl::ADDR_MIN_VOLTAGE_LIMIT && data.len() == 2 {
            let v = dxl::le_int(&data);
            let max_v = self.voltage_limits.get(&id).map(|x| x.1 * 10.0).unwrap_or(150.0);
            if v as f64 >= max_v {
                warnings.push(format!("motor {id} Min_Voltage_Limit={v} 不低于 Max_Voltage_Limit，已忽略该写入"));
                return Ok(json!({"ok": false, "warnings": warnings}));
            }
        }
        if addr == dxl::ADDR_GOAL_POSITION && data.len() >= 4 {
            let requested = dxl::le_int(&data);
            let out = safety::apply_soft_limit(
                id,
                requested,
                self.limits.get(&id).copied(),
                self.modes.get(&id).copied(),
                &self.soft_limit_cfg,
                self.present.get(&id).copied(),
            );
            if out.clamped && self.soft_limit_reject() {
                return Err(IoError::SoftLimit {
                    motor: id,
                    value: requested,
                    min: out.min,
                    max: out.max,
                });
            }
            warnings.extend(out.warnings.iter().cloned());
            let (target, delta_warn) = self.apply_goal_delta_limit(id, out.applied);
            if let Some(w) = delta_warn {
                warnings.push(w);
            }
            if target != requested {
                let mut entry = serde_json::Map::new();
                entry.insert("requested".into(), json!(requested));
                entry.insert("applied".into(), json!(target));
                if let Some(min) = out.min {
                    entry.insert("min".into(), json!(min));
                }
                if let Some(max) = out.max {
                    entry.insert("max".into(), json!(max));
                }
                clamped = Some(Value::Object(entry));
            }
            applied = Some(target);
            data = dxl::le_bytes(target, data.len());
        }
        let res = match self.link.io() {
            Some(io) => io.write_register(id, addr, &data),
            None => Err(IoError::Busy),
        };
        match res {
            Ok(()) => {
                self.stats.writes.fetch_add(1, Ordering::Relaxed);
                self.touch_bus();
                if let Some(applied) = applied {
                    self.goals.insert(id, applied);
                    self.clear_stall_marker(id);
                }
                if addr == dxl::ADDR_TORQUE_ENABLE && data.len() == 1 {
                    let on = dxl::le_int(&data) != 0;
                    self.torque.insert(id, on);
                    if on {
                        self.clear_stall_marker(id);
                        self.protections.remove(&id);
                        self.arm_bus_watchdog(&[id]);
                    }
                }
                self.track_register_write(id, addr, &data);
                if addr == dxl::ADDR_OPERATING_MODE {
                    self.apply_output_limits(&[id]);
                }
                if addr == dxl::ADDR_TORQUE_ENABLE && data.len() == 1 && dxl::le_int(&data) != 0 {
                    self.apply_output_limits(&[id]);
                }
                self.sync_safety_state();
                Ok(json!({"ok": true, "applied": applied, "clamped": clamped, "warnings": warnings}))
            }
            Err(e) => {
                if let IoError::Device { id, error } = &e {
                    if error & 0x80 != 0 {
                        self.handle_hardware_alert(*id, *error);
                        if self.cfg.torque_off_on_hardware_error {
                            self.enforce_hardware_error_torque_off();
                        }
                    }
                    self.sync_safety_state();
                }
                Err(e)
            }
        }
    }

    /// armd 自己写寄存器后同步本地缓存（mode/torque/限位/Shutdown/Bus Watchdog 等）。
    fn track_register_write(&mut self, id: u8, addr: u16, data: &[u8]) {
        match (addr, data.len()) {
            (dxl::ADDR_OPERATING_MODE, 1) => {
                self.modes.insert(id, dxl::le_int(data) as u16);
            }
            (dxl::ADDR_TEMPERATURE_LIMIT, 1) => {
                self.temp_limits.insert(id, dxl::le_int(data));
            }
            (dxl::ADDR_MAX_VOLTAGE_LIMIT, 2) => {
                let max = dxl::le_int(data) as f64 / 10.0;
                let min = self.voltage_limits.get(&id).map(|v| v.0).unwrap_or(0.0);
                self.voltage_limits.insert(id, (min, max));
            }
            (dxl::ADDR_MIN_VOLTAGE_LIMIT, 2) => {
                let min = dxl::le_int(data) as f64 / 10.0;
                let max = self.voltage_limits.get(&id).map(|v| v.1).unwrap_or(15.0);
                self.voltage_limits.insert(id, (min, max));
            }
            (dxl::ADDR_SHUTDOWN, 1) => {
                self.shutdown_masks.insert(id, dxl::le_int(data) as u8);
            }
            (dxl::ADDR_GOAL_PWM, 2) => {
                self.goal_pwm_state.insert(id, dxl::le_int(data));
            }
            (dxl::ADDR_PROFILE_VELOCITY, 4) => {
                self.profile_velocity.insert(id, dxl::le_int(data));
            }
            (dxl::ADDR_PROFILE_ACCELERATION, 4) => {
                self.profile_acceleration.insert(id, dxl::le_int(data));
            }
            (dxl::ADDR_VELOCITY_LIMIT, 4) => {
                self.velocity_limits.insert(id, dxl::le_int(data));
            }
            (dxl::ADDR_BUS_WATCHDOG, 1) => {
                self.bus_watchdog_vals.insert(id, dxl::le_int(data) as u8);
            }
            (dxl::ADDR_MAX_POSITION_LIMIT, 4) => {
                if let Some(max) = dxl::position_limit(data) {
                    let min = self.limits.get(&id).map(|v| v.0).unwrap_or(0);
                    self.limits.insert(id, (min, max));
                }
            }
            (dxl::ADDR_MIN_POSITION_LIMIT, 4) => {
                if let Some(min) = dxl::position_limit(data) {
                    let max = self.limits.get(&id).map(|v| v.1).unwrap_or(4095);
                    self.limits.insert(id, (min, max));
                }
            }
            (dxl::ADDR_MAX_POSITION_LIMIT, 2) => {
                let max = dxl::le_int(data);
                let min = self.limits.get(&id).map(|v| v.0).unwrap_or(0);
                self.limits.insert(id, (min, max));
            }
            (dxl::ADDR_MIN_POSITION_LIMIT, 2) => {
                let min = dxl::le_int(data);
                let max = self.limits.get(&id).map(|v| v.1).unwrap_or(4095);
                self.limits.insert(id, (min, max));
            }
            _ => {}
        }
    }

    fn sync_write_checked(
        &mut self,
        addr: u16,
        values: Vec<(u8, Vec<u8>)>,
    ) -> Result<Value, IoError> {
        let mut warnings: Vec<String> = Vec::new();
        let mut clamped = serde_json::Map::new();
        let mut goal_ids: Vec<u8> = Vec::new();
        let mut torque_updates: BTreeMap<u8, bool> = BTreeMap::new();
        let mut values = values;
        if addr == dxl::ADDR_GOAL_POSITION {
            for (id, data) in values.iter_mut() {
                if data.len() < 4 {
                    continue;
                }
                let requested = dxl::le_int(data);
                let out = safety::apply_soft_limit(
                    *id,
                    requested,
                    self.limits.get(id).copied(),
                    self.modes.get(id).copied(),
                    &self.soft_limit_cfg,
                    self.present.get(id).copied(),
                );
                if out.clamped && self.soft_limit_reject() {
                    return Err(IoError::SoftLimit {
                        motor: *id,
                        value: requested,
                        min: out.min,
                        max: out.max,
                    });
                }
                warnings.extend(out.warnings.iter().cloned());
                let (target, delta_warn) = self.apply_goal_delta_limit(*id, out.applied);
                if let Some(w) = delta_warn {
                    warnings.push(w);
                }
                if target != requested {
                    let mut entry = serde_json::Map::new();
                    entry.insert("requested".into(), json!(requested));
                    entry.insert("applied".into(), json!(target));
                    if let Some(min) = out.min {
                        entry.insert("min".into(), json!(min));
                    }
                    if let Some(max) = out.max {
                        entry.insert("max".into(), json!(max));
                    }
                    clamped.insert(id.to_string(), Value::Object(entry));
                }
                *data = dxl::le_bytes(target, data.len());
                goal_ids.push(*id);
            }
        } else if addr == dxl::ADDR_PROFILE_VELOCITY
            || addr == dxl::ADDR_PROFILE_ACCELERATION
            || addr == dxl::ADDR_GOAL_PWM
        {
            for (id, data) in values.iter_mut() {
                if addr == dxl::ADDR_PROFILE_VELOCITY && data.len() == 4 {
                    let limit = self.cfg.profile_velocity_limit;
                    let v = dxl::le_int(data);
                    if limit > 0 && (v == 0 || v > limit) {
                        warnings.push(format!(
                            "motor {id} Profile_Velocity={v} 为无限/超限，已限制为 {limit}"
                        ));
                        *data = dxl::le_bytes(limit, 4);
                    }
                } else if addr == dxl::ADDR_PROFILE_ACCELERATION && data.len() == 4 {
                    let limit = self.cfg.profile_acceleration_limit;
                    let v = dxl::le_int(data);
                    if limit > 0 && (v == 0 || v > limit) {
                        warnings.push(format!(
                            "motor {id} Profile_Acceleration={v} 为无限/超限，已限制为 {limit}"
                        ));
                        *data = dxl::le_bytes(limit, 4);
                    }
                } else if addr == dxl::ADDR_GOAL_PWM && data.len() == 2 {
                    let limit = self.cfg.goal_pwm;
                    let v = dxl::le_int(data);
                    if limit > 0 && v.abs() > limit {
                        warnings.push(format!("motor {id} Goal_PWM={v} 超过配置上限 {limit}，已夹紧"));
                        let sign = if v < 0 { -1 } else { 1 };
                        *data = dxl::le_bytes(sign * limit, 2);
                    }
                }
            }
        } else if addr == dxl::ADDR_TORQUE_ENABLE {
            let mut kept: Vec<(u8, Vec<u8>)> = Vec::with_capacity(values.len());
            for (id, data) in values.into_iter() {
                if data.len() != 1 {
                    kept.push((id, data));
                    continue;
                }
                let on = dxl::le_int(&data) != 0;
                if on {
                    if let Some(code) = self.motor_errors.get(&id).and_then(|e| e.code) {
                        warnings.push(format!(
                            "motor {id} 仍处于 latched 硬件错误 0x{code:02X}，已跳过 Torque ON（需 arm.reboot）"
                        ));
                        continue;
                    }
                }
                torque_updates.insert(id, on);
                kept.push((id, data));
            }
            values = kept;
        }
        let res = match self.link.io() {
            Some(io) => io.sync_write(addr, &values),
            None => Err(IoError::Busy),
        };
        match res {
            Ok(()) => {
                self.stats.writes.fetch_add(1, Ordering::Relaxed);
                self.touch_bus();
                for id in goal_ids {
                    if let Some((_, data)) = values.iter().find(|(vid, _)| *vid == id) {
                        self.goals.insert(id, dxl::le_int(data));
                    }
                    self.clear_stall_marker(id);
                }
                for (id, on) in &torque_updates {
                    self.torque.insert(*id, *on);
                    if *on {
                        self.clear_stall_marker(*id);
                        self.protections.remove(id);
                    }
                }
                for (id, data) in &values {
                    self.track_register_write(*id, addr, data);
                }
                // 重新使能后给这些电机重新武装 Bus Watchdog / 输出限制
                let on_ids: Vec<u8> =
                    torque_updates.iter().filter(|(_, on)| **on).map(|(id, _)| *id).collect();
                if !on_ids.is_empty() {
                    self.arm_bus_watchdog(&on_ids);
                    self.apply_output_limits(&on_ids);
                }
                if addr == dxl::ADDR_OPERATING_MODE {
                    let mode_ids: Vec<u8> = values.iter().map(|(id, _)| *id).collect();
                    self.apply_output_limits(&mode_ids);
                }
                self.sync_safety_state();
                let mut out = json!({"ok": true, "clamped": clamped, "warnings": warnings});
                if !torque_updates.is_empty() {
                    if let Value::Object(map) = &mut out {
                        map.insert(
                            "torque".into(),
                            json!(torque_updates
                                .iter()
                                .map(|(k, v)| (k.to_string(), json!(v)))
                                .collect::<serde_json::Map<String, Value>>()),
                        );
                    }
                }
                Ok(out)
            }
            Err(e) => {
                if let IoError::Device { id, error } = &e {
                    if error & 0x80 != 0 {
                        self.handle_hardware_alert(*id, *error);
                        if self.cfg.torque_off_on_hardware_error {
                            self.enforce_hardware_error_torque_off();
                        }
                    }
                    self.sync_safety_state();
                }
                Err(e)
            }
        }
    }

    // ------------------------------------------------------------ reboot / clear_error

    fn handle_reboot(&mut self, ids: Vec<u8>) -> Result<Value, IoError> {
        let configured = self.cfg.motors.clone();
        let mut ids: Vec<u8> = if ids.is_empty() { configured.clone() } else { ids };
        ids.retain(|id| configured.contains(id));
        ids.sort_unstable();
        ids.dedup();
        if ids.is_empty() {
            return Err(IoError::Port("reboot: motors 为空或不在配置的 motors 里".into()));
        }
        let broadcast = ids.len() == configured.len();
        let mut errors: BTreeMap<u8, String> = BTreeMap::new();
        {
            let io = self.link.io().ok_or(IoError::Busy)?;
            if broadcast {
                io.reboot(dxl::BROADCAST_ID)?;
            } else {
                for id in &ids {
                    if let Err(e) = io.reboot(*id) {
                        if e.is_transport() {
                            return Err(e);
                        }
                        errors.insert(*id, e.to_string());
                    }
                }
            }
        }
        // 舵机重启需要时间；期间轮询缺包不要误判成 no_response，
        // 同时每 200ms 发一次 keepalive，避免其它 torque ON 的电机被 Bus Watchdog 误停。
        self.suppress_missing_until = Some(Instant::now() + Duration::from_millis(2500));
        for _ in 0..3 {
            std::thread::sleep(Duration::from_millis(200));
            self.send_keepalive_packet();
        }

        let mut rebooted: Vec<u8> = Vec::new();
        let mut failed: BTreeMap<u8, String> = BTreeMap::new();
        let mut pending: Vec<u8> = ids.clone();
        let deadline = Instant::now() + Duration::from_millis(2500);
        while !pending.is_empty() && Instant::now() < deadline {
            let mut still: Vec<u8> = Vec::new();
            for id in pending.drain(..) {
                let r = match self.link.io() {
                    Some(io) => io.ping(id),
                    None => Err(IoError::Busy),
                };
                match r {
                    Ok(_) => rebooted.push(id),
                    Err(IoError::Device { id, error }) => {
                        failed.insert(id, format!("reboot 后仍报硬件错误 0x{error:02X}"));
                    }
                    Err(e) if e.is_transport() => return Err(e),
                    Err(_) => still.push(id),
                }
            }
            if !still.is_empty() && Instant::now() < deadline {
                std::thread::sleep(Duration::from_millis(150));
                self.send_keepalive_packet();
            }
            pending = still;
        }
        for id in pending {
            failed.insert(id, "reboot 后无响应".into());
        }
        for id in &rebooted {
            self.motor_errors.remove(id);
            self.stalls.remove(id);
            self.protections.remove(id);
            self.overheated.remove(id);
            self.low_voltage_since.remove(id);
            self.stall_tracker.reset(*id);
            self.goals.remove(id);
            self.torque.insert(*id, false); // Reboot 后 RAM 复位：torque 默认 OFF
            self.bus_watchdog_vals.insert(*id, 0);
        }
        self.arm_bus_watchdog(&rebooted);
        self.apply_output_limits(&rebooted);
        self.read_safety_registers();
        self.refresh_motor_state();
        self.sync_safety_state();
        let torque: BTreeMap<String, bool> =
            rebooted.iter().map(|id| (id.to_string(), false)).collect();
        let limits: serde_json::Map<String, Value> = rebooted
            .iter()
            .filter_map(|id| {
                self.limits.get(id).map(|(lo, hi)| (id.to_string(), json!({"min": lo, "max": hi})))
            })
            .collect();
        eprintln!(
            "[armd] arm {} reboot：成功 {:?}，失败 {:?}",
            self.cfg.id, rebooted, failed
        );
        Ok(json!({
            "ok": rebooted.len() == ids.len(),
            "rebooted": rebooted,
            "failed": failed.keys().copied().collect::<Vec<u8>>(),
            "errors": errors,
            "failures": failed,
            "torque": torque,
            "limits": limits,
            "warnings": if failed.is_empty() { Vec::<String>::new() } else { vec!["部分电机 reboot 失败，可能仍处于 latched 错误/掉线".to_string()] },
        }))
    }

    fn handle_clear_error(&mut self, ids: Vec<u8>) -> Result<Value, IoError> {
        let configured = self.cfg.motors.clone();
        let mut ids: Vec<u8> = if ids.is_empty() { configured.clone() } else { ids };
        ids.retain(|id| configured.contains(id));
        ids.sort_unstable();
        ids.dedup();
        let mut cleared: Vec<u8> = Vec::new();
        for id in &ids {
            let had_error = self.motor_errors.remove(id).is_some();
            let had_stall = self.stalls.remove(id).is_some();
            let had_protection = self.protections.remove(id).is_some();
            self.overheated.remove(id);
            self.low_voltage_since.remove(id);
            self.stall_tracker.reset(*id);
            if had_error || had_stall || had_protection {
                cleared.push(*id);
            }
        }
        self.touch_bus();
        let mut statuses: BTreeMap<u8, u8> = BTreeMap::new();
        let mut warnings: Vec<String> = Vec::new();
        let res = match self.link.io() {
            Some(io) => io.sync_read(
                dxl::ADDR_HARDWARE_ERROR_STATUS,
                1,
                &ids,
                Duration::from_millis(self.cfg.read_timeout_ms.max(20)),
            ),
            None => Err(IoError::Busy),
        };
        if let Ok(res) = res {
            for (id, data) in &res.data {
                statuses.insert(*id, dxl::le_int(data) as u8);
            }
            for (id, code) in &res.errors {
                statuses.entry(*id).or_insert(*code);
            }
        }
        for (id, code) in &statuses {
            if *code != 0 {
                warnings.push(format!(
                    "motor {id} 仍报告 latched 硬件错误 0x{code:02X}，armd 标记已清除但舵机需要 arm.reboot（或断电）"
                ));
            }
        }
        self.sync_safety_state();
        Ok(json!({
            "ok": true,
            "cleared": cleared,
            "hardware_error_status": statuses
                .iter().map(|(k, v)| (k.to_string(), json!(v)))
                .collect::<serde_json::Map<String, Value>>(),
            "warnings": warnings,
        }))
    }

    /// 发一次轻量 keepalive（sync_read Torque_Enable 所有电机）喂 Bus Watchdog。
    fn send_keepalive_packet(&mut self) {
        let motors = self.cfg.motors.clone();
        if let Some(io) = self.link.io() {
            let _ = io.sync_read(
                dxl::ADDR_TORQUE_ENABLE,
                1,
                &motors,
                Duration::from_millis(self.cfg.read_timeout_ms.max(20)),
            );
            self.touch_bus();
        }
    }

    /// E-stop：对该臂全部（或指定）电机 torque OFF + 清目标/堵转标记，需要上层显式重新使能。
    fn handle_estop(&mut self, ids: Vec<u8>) -> Result<Value, IoError> {
        let configured = self.cfg.motors.clone();
        let mut ids: Vec<u8> = if ids.is_empty() { configured.clone() } else { ids };
        ids.retain(|id| configured.contains(id));
        ids.sort_unstable();
        ids.dedup();
        if ids.is_empty() {
            return Err(IoError::Port("estop: motors 为空".into()));
        }
        let values: Vec<(u8, Vec<u8>)> =
            ids.iter().map(|id| (*id, dxl::le_bytes(0, 1))).collect();
        {
            let io = self.link.io().ok_or(IoError::Busy)?;
            io.sync_write(dxl::ADDR_TORQUE_ENABLE, &values)?;
        }
        self.touch_bus();
        for id in &ids {
            self.torque.insert(*id, false);
            self.goals.remove(id);
            self.stalls.remove(id);
            self.stall_tracker.reset(*id);
            self.stats.torque_offs.fetch_add(1, Ordering::Relaxed);
        }
        self.sync_safety_state();
        self.publish_estop(&ids);
        eprintln!("[armd] arm {} E-STOP：motor {:?} torque OFF", self.cfg.id, ids);
        Ok(json!({
            "ok": true,
            "motors": ids,
            "torque": ids.iter().map(|id| (id.to_string(), json!(false)))
                .collect::<serde_json::Map<String, Value>>(),
        }))
    }

    /// 把 Shutdown(63) 恢复成官方默认掩码（torque 必须先 OFF；写 EEPROM 生效需要几 ms）。
    fn handle_restore_safety(&mut self, ids: Vec<u8>) -> Result<Value, IoError> {
        let configured = self.cfg.motors.clone();
        let mut ids: Vec<u8> = if ids.is_empty() { configured.clone() } else { ids };
        ids.retain(|id| configured.contains(id));
        ids.sort_unstable();
        ids.dedup();
        if ids.is_empty() {
            return Err(IoError::Port("restore_safety: motors 为空".into()));
        }
        // EEPROM(Shutdown) 只能在 Torque OFF 时写
        let on: Vec<u8> = ids
            .iter()
            .copied()
            .filter(|id| self.torque.get(id).copied().unwrap_or(false))
            .collect();
        if !on.is_empty() {
            let values: Vec<(u8, Vec<u8>)> =
                on.iter().map(|id| (*id, dxl::le_bytes(0, 1))).collect();
            if let Some(io) = self.link.io() {
                let _ = io.sync_write(dxl::ADDR_TORQUE_ENABLE, &values);
                self.touch_bus();
            }
            for id in &on {
                self.torque.insert(*id, false);
            }
            std::thread::sleep(Duration::from_millis(50));
        }
        let mut motors = serde_json::Map::new();
        let mut warnings: Vec<String> = Vec::new();
        let mut failures = 0usize;
        for id in &ids {
            let model = self.models.get(id).copied().unwrap_or(dxl::MODEL_XL430_W250);
            let target = dxl::default_shutdown_mask(model);
            let old = self.shutdown_masks.get(id).copied();
            let mut entry = serde_json::Map::new();
            entry.insert("model".into(), json!(model));
            entry.insert("model_name".into(), json!(dxl::model_name(model)));
            let res = match self.link.io() {
                Some(io) => io.write_register(*id, dxl::ADDR_SHUTDOWN, &[target]),
                None => Err(IoError::Busy),
            };
            let mut ok = true;
            match res {
                Ok(()) => {
                    self.shutdown_masks.insert(*id, target);
                    entry.insert("shutdown".into(), json!({"old": old, "new": target, "ok": true}));
                }
                Err(e) => {
                    failures += 1;
                    ok = false;
                    warnings.push(format!("motor {id} 写 Shutdown 失败: {e}"));
                    entry.insert(
                        "shutdown".into(),
                        json!({"old": old, "new": target, "ok": false, "error": e.to_string()}),
                    );
                }
            }
            // Temperature Limit 不允许被调高（调高会削弱过温保护）
            let default_temp = dxl::default_temperature_limit(model);
            if let Some(old_temp) = self.temp_limits.get(id).copied() {
                if old_temp > default_temp {
                    let res = match self.link.io() {
                        Some(io) => io.write_register(*id, dxl::ADDR_TEMPERATURE_LIMIT, &[default_temp as u8]),
                        None => Err(IoError::Busy),
                    };
                    match res {
                        Ok(()) => {
                            self.temp_limits.insert(*id, default_temp);
                            entry.insert(
                                "temperature_limit".into(),
                                json!({"old": old_temp, "new": default_temp, "ok": true}),
                            );
                        }
                        Err(e) => {
                            ok = false;
                            warnings.push(format!("motor {id} 恢复 Temperature Limit 失败: {e}"));
                        }
                    }
                }
            }
            // Velocity Limit 不允许高于官方默认
            let default_vel = dxl::default_velocity_limit(model);
            if let Some(old_vel) = self.velocity_limits.get(id).copied() {
                if old_vel > default_vel {
                    let data = dxl::le_bytes(default_vel, 4);
                    let res = match self.link.io() {
                        Some(io) => io.write_register(*id, dxl::ADDR_VELOCITY_LIMIT, &data),
                        None => Err(IoError::Busy),
                    };
                    match res {
                        Ok(()) => {
                            self.velocity_limits.insert(*id, default_vel);
                            entry.insert(
                                "velocity_limit".into(),
                                json!({"old": old_vel, "new": default_vel, "ok": true}),
                            );
                        }
                        Err(e) => {
                            ok = false;
                            warnings.push(format!("motor {id} 恢复 Velocity Limit 失败: {e}"));
                        }
                    }
                }
            }
            entry.insert("ok".into(), json!(ok));
            motors.insert(id.to_string(), Value::Object(entry));
        }
        self.touch_bus();
        self.warned_shutdown = false;
        self.read_safety_registers();
        self.sync_safety_state();
        eprintln!(
            "[armd] arm {} restore_safety：恢复 Shutdown 掩码 {:?}",
            self.cfg.id, ids
        );
        Ok(json!({
            "ok": failures == 0,
            "motors": motors,
            "warnings": warnings,
        }))
    }

    // ------------------------------------------------------------ 命令分发

    fn dispatch(&mut self, req: Request) {
        let reply = req.reply;
        let respond = |res: Result<Value, IoError>| {
            if let Some(tx) = reply.as_ref() {
                let _ = tx.send(res);
            }
        };
        if !self.link.is_open() {
            if let Err(e) = self.open_io() {
                respond(Err(e));
                return;
            }
        }
        match req.cmd {
            Cmd::SyncRead { addr, len, ids, timeout_ms } => {
                let res = match self.link.io() {
                    Some(io) => io.sync_read(addr, len, &ids, Duration::from_millis(timeout_ms.max(1))),
                    None => Err(IoError::Busy),
                };
                respond(res.and_then(|out| {
                    let mut positions = serde_json::Map::new();
                    for (id, data) in &out.data {
                        positions.insert(id.to_string(), json!(dxl::le_int(data)));
                    }
                    Ok(json!({
                        "positions": Value::Object(positions),
                        "errors": out.errors.iter().map(|(k, v)| (k.to_string(), json!(v)))
                            .collect::<serde_json::Map<String, Value>>(),
                    }))
                }));
            }
            Cmd::ReadRegister { id, addr, len } => {
                let res = match self.link.io() {
                    Some(io) => io.sync_read(addr, len, &[id], Duration::from_millis(self.cfg.read_timeout_ms.max(20))),
                    None => Err(IoError::Busy),
                };
                let out = res.and_then(|out| {
                    if let Some(code) = out.errors.get(&id) {
                        return Err(IoError::Device { id, error: *code });
                    }
                    let data = out.data.get(&id).cloned().unwrap_or_default();
                    Ok(json!({ "model": Value::Null, "data": data, "value": dxl::le_int(&data) }))
                });
                respond(out);
            }
            Cmd::WriteRegister { id, addr, data } => {
                let res = self.write_register_checked(id, addr, data);
                respond(res);
            }
            Cmd::SyncWrite { addr, len, values } => {
                let _ = len;
                let res = self.sync_write_checked(addr, values);
                respond(res);
            }
            Cmd::Ping { id } => {
                let res = match self.link.io() {
                    Some(io) => io.ping(id),
                    None => Err(IoError::Busy),
                };
                match res {
                    Ok(model) => respond(Ok(json!({ "model": model }))),
                    Err(e) => {
                        if let IoError::Device { id, error } = &e {
                            if error & 0x80 != 0 {
                                self.handle_hardware_alert(*id, *error);
                                if self.cfg.torque_off_on_hardware_error {
                                    self.enforce_hardware_error_torque_off();
                                }
                            }
                        }
                        respond(Err(e));
                    }
                }
            }
            Cmd::SetRate { hz } => {
                let hz = hz.clamp(0.5, 500.0);
                self.cfg.poll_hz = hz;
                self.next_poll = Instant::now();
                respond(Ok(json!({ "ok": true, "hz": hz })));
            }
            Cmd::Reconnect => {
                // 立刻释放 fd；下一轮 ensure_connected 会马上重开（last_reconnect 已过期）
                self.close_io();
                self.last_reconnect = Instant::now() - Duration::from_secs(3600);
                self.last_poll_at = None;
                self.set_state_connected(false, Some("手动重连中".into()));
                respond(Ok(json!({ "ok": true })));
            }
            Cmd::Reboot { ids } => {
                let res = self.handle_reboot(ids);
                respond(res);
            }
            Cmd::ClearError { ids } => {
                let res = self.handle_clear_error(ids);
                respond(res);
            }
            Cmd::EStop { ids } => {
                let res = self.handle_estop(ids);
                respond(res);
            }
            Cmd::RestoreSafety { ids } => {
                let res = self.handle_restore_safety(ids);
                respond(res);
            }
            Cmd::SimInject { kind, ids, enable } => {
                let valid = matches!(
                    kind.as_str(),
                    "stall"
                        | "hardware_error"
                        | "no_response"
                        | "transport_error"
                        | "overheat"
                        | "overload"
                        | "undervoltage"
                        | "bus_watchdog"
                        | "servo_shutdown"
                        | "clear"
                );
                if !valid {
                    respond(Err(IoError::Port(format!("unknown sim fault '{kind}'"))));
                    return;
                }
                let ids = if ids.is_empty() { self.cfg.motors.clone() } else { ids };
                let res = match self.link.io() {
                    Some(io) => io.inject_fault(&kind, &ids, enable),
                    None => Err(IoError::Busy),
                };
                let out = res.map(|_| {
                    json!({"ok": true, "kind": kind, "motors": ids, "enable": enable, "sim": true})
                });
                respond(out);
            }
        }
        self.touch_bus();
    }

    // ------------------------------------------------------------ 主循环

    fn run(
        mut self,
        cfg: ArmConfig,
        urgent_rx: Receiver<Request>,
        normal_rx: Receiver<Request>,
        stop: Arc<AtomicBool>,
    ) {
        let _ = &cfg;
        self.ensure_connected(&stop);
        loop {
            if stop.load(Ordering::Relaxed) {
                break;
            }
            // 1) 急命令优先（写/扭矩/同步写），全清
            loop {
                match urgent_rx.try_recv() {
                    Ok(req) => {
                        self.stats.urgent_queued.fetch_sub(1, Ordering::Relaxed);
                        self.dispatch(req);
                    }
                    Err(TryRecvError::Empty) => break,
                    Err(TryRecvError::Disconnected) => return,
                }
            }
            self.ensure_connected(&stop);
            // 2) 普通命令，一轮最多 16 个
            for _ in 0..16 {
                match normal_rx.try_recv() {
                    Ok(req) => {
                        self.stats.normal_queued.fetch_sub(1, Ordering::Relaxed);
                        self.dispatch(req);
                    }
                    Err(_) => break,
                }
            }
            // 3) 轮询（按 poll_hz，合并为一次 sync_read）
            if self.connected && Instant::now() >= self.next_poll {
                self.poll();
                // 漂移无关的节拍：以上一次计划点为基准推进，避免睡眠误差累积
                let interval = self.cfg.poll_interval();
                self.next_poll += interval;
                if self.next_poll < Instant::now() {
                    self.next_poll = Instant::now() + interval;
                }
            }
            // 3b) 每秒回读 Torque_Enable / Bus Watchdog（舵机自身 Shutdown 会改变这些状态），
            //     并给 Bus Watchdog 喂 keepalive（慢轮询/长操作时也不会误触发）
            if self.connected && self.last_safety_refresh.elapsed() >= Duration::from_secs(1) {
                self.refresh_safety_state();
            }
            self.bus_keepalive();
            // 4) 睡到下一个轮询点附近；留出 2ms 内的响应窗口给写命令。
            //    断线时也至少睡 2ms：v0.1.0 里 next_poll 永不过期会导致 100% CPU 自旋。
            let wait = self.next_poll.saturating_duration_since(Instant::now());
            let cap = Duration::from_millis(2);
            let mut sleep_for = if wait > cap { cap } else { wait };
            if !self.connected {
                sleep_for = sleep_for.max(Duration::from_millis(2));
            }
            if sleep_for > Duration::from_micros(150) {
                std::thread::sleep(sleep_for);
            } else if self.connected {
                std::hint::spin_loop();
            } else {
                std::thread::sleep(Duration::from_millis(1));
            }
        }
        // 退出前释放串口
        self.close_io();
        self.set_state_connected(false, Some("worker stopped".into()));
    }
}
