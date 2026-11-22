//! Dynamixel Protocol 2.0：帧构造与解析。
//!
//! 帧格式（真机字节流验证过）：
//! - 指令包：`FF FF FD 00 | ID | LEN_L LEN_H | INST | PARAM... | CRC_L CRC_H`，LEN = params + 3
//! - 状态包：`FF FF FD 00 | ID | LEN_L LEN_H | 0x55 | ERR | PARAM... | CRC_L CRC_H`，LEN = params + 4
//! - CRC 为 CRC-16（poly 0x8005，init 0，非反射），覆盖整帧除最后 2 字节 CRC 外全部

pub const HEADER: [u8; 4] = [0xFF, 0xFF, 0xFD, 0x00];
pub const STATUS_MARKER: u8 = 0x55;
pub const BROADCAST_ID: u8 = 0xFE;

pub const INST_PING: u8 = 0x01;
pub const INST_READ: u8 = 0x02;
pub const INST_WRITE: u8 = 0x03;
/// Dynamixel Reboot：清除 latched 硬件错误（0x80），舵机复位后 RAM 恢复默认
pub const INST_REBOOT: u8 = 0x08;
pub const INST_SYNC_READ: u8 = 0x82;
pub const INST_SYNC_WRITE: u8 = 0x83;

// 常用控制表地址（X 系列 / XL330 / XL430 通用；以 ROBOTIS e-Manual 为准）
pub const ADDR_MODEL_NUMBER: u16 = 0;
pub const ADDR_FIRMWARE_VERSION: u16 = 6;
pub const ADDR_DRIVE_MODE: u16 = 10;
pub const ADDR_OPERATING_MODE: u16 = 11;
pub const ADDR_HOMING_OFFSET: u16 = 20;
pub const ADDR_TEMPERATURE_LIMIT: u16 = 31; // EEPROM, 1B, ℃
pub const ADDR_MAX_VOLTAGE_LIMIT: u16 = 32; // EEPROM, 2B, 0.1V
pub const ADDR_MIN_VOLTAGE_LIMIT: u16 = 34; // EEPROM, 2B, 0.1V
pub const ADDR_PWM_LIMIT: u16 = 36; // EEPROM, 2B
pub const ADDR_CURRENT_LIMIT: u16 = 38; // EEPROM, 2B, mA（仅 XL330 系列支持）
pub const ADDR_VELOCITY_LIMIT: u16 = 44; // EEPROM, 4B
pub const ADDR_MAX_POSITION_LIMIT: u16 = 48; // EEPROM, 4B（单圈 0..4095）
pub const ADDR_MIN_POSITION_LIMIT: u16 = 52; // EEPROM, 4B（旧代码误写 50，X 系列是 52）
pub const ADDR_SHUTDOWN: u16 = 63; // EEPROM, 1B：哪些错误触发 torque OFF（REBOOT 才能恢复）
pub const ADDR_TORQUE_ENABLE: u16 = 64;
pub const ADDR_HARDWARE_ERROR_STATUS: u16 = 70;
pub const ADDR_BUS_WATCHDOG: u16 = 98; // RAM, 1B：20ms 单位；0=关闭/清错；1..127=启用；0xFF=看门狗错误
pub const ADDR_GOAL_PWM: u16 = 100; // RAM, 2B：位置模式下作为最终输出 PWM 限制（0 = 不限制）
pub const ADDR_GOAL_POSITION: u16 = 116;
pub const ADDR_PROFILE_ACCELERATION: u16 = 108; // RAM, 4B；0 = 无限加速度（危险默认）
pub const ADDR_PROFILE_VELOCITY: u16 = 112; // RAM, 4B；0 = 无限速度
pub const ADDR_PRESENT_PWM: u16 = 124;
/// XL330：Present Current(126, 2B, mA)；XL430：Present Load(126, 2B, 0.1%)
pub const ADDR_PRESENT_LOAD_OR_CURRENT: u16 = 126;
pub const ADDR_PRESENT_VELOCITY: u16 = 128;
pub const ADDR_PRESENT_POSITION: u16 = 132;
pub const ADDR_PRESENT_INPUT_VOLTAGE: u16 = 144;
pub const ADDR_PRESENT_TEMPERATURE: u16 = 146;

// 型号（Model Number, 地址 0）
pub const MODEL_XL430_W250: u16 = 1060;
pub const MODEL_XL330_M077: u16 = 1190;
pub const MODEL_XL330_M288: u16 = 1200;

/// Shutdown(63) 的错误位：这些位意味着对应硬件错误会清 torque 并 lock 到 REBOOT。
pub const SHUTDOWN_BIT_INPUT_VOLTAGE: u8 = 0x01;
pub const SHUTDOWN_BIT_OVERHEATING: u8 = 0x04;
pub const SHUTDOWN_BIT_ELECTRICAL_SHOCK: u8 = 0x10;
pub const SHUTDOWN_BIT_OVERLOAD: u8 = 0x20;
/// 硬件损坏风险最高的必须位（缺任何一个都应在审计里告警）
pub const SHUTDOWN_REQUIRED_MASK: u8 = SHUTDOWN_BIT_OVERLOAD | SHUTDOWN_BIT_ELECTRICAL_SHOCK | SHUTDOWN_BIT_OVERHEATING;

/// 官方默认 Shutdown 值：XL430=52(0x34)，XL330=53(0x35，多一个输入电压保护)。
pub fn default_shutdown_mask(model: u16) -> u8 {
    if is_xl330(model) { 0x35 } else { 0x34 }
}

pub fn is_xl330(model: u16) -> bool {
    matches!(model, MODEL_XL330_M077 | MODEL_XL330_M288 | 1210 /* XL330-M181 */ | 1220 /* XL330-M288 变体 */)
}

pub fn model_name(model: u16) -> &'static str {
    match model {
        MODEL_XL430_W250 => "XL430-W250",
        MODEL_XL330_M077 => "XL330-M077",
        MODEL_XL330_M288 => "XL330-M288",
        1210 => "XL330-M181",
        _ => "unknown",
    }
}

/// 官方默认 Temperature Limit(31)：XL430=72℃，XL330=70℃。恢复安全配置时不允许把阈值调高。
pub fn default_temperature_limit(model: u16) -> i64 {
    if is_xl330(model) { 70 } else { 72 }
}

/// 官方默认 Velocity Limit(44)（0.229 rev/min 单位）。
pub fn default_velocity_limit(model: u16) -> i64 {
    match model {
        MODEL_XL430_W250 => 265,
        MODEL_XL330_M077 => 1620,
        MODEL_XL330_M288 => 445,
        _ => 445,
    }
}

/// PWM Limit(36) 的官方最大值（所有 X 系列）。
pub const PWM_LIMIT_MAX: i64 = 885;

/// 把毫秒换算成 Bus Watchdog(98) 的寄存器值（20ms 单位，1..127）；0 表示关闭。
pub fn bus_watchdog_value(ms: u64) -> Option<u8> {
    if ms == 0 {
        return None;
    }
    let units = ((ms + 10) / 20).clamp(1, 127) as u8;
    Some(units)
}

const fn crc_table() -> [u16; 256] {
    let mut table = [0u16; 256];
    let mut i = 0usize;
    while i < 256 {
        let mut crc = (i as u16) << 8;
        let mut bit = 0;
        while bit < 8 {
            crc = if crc & 0x8000 != 0 { (crc << 1) ^ 0x8005 } else { crc << 1 };
            bit += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
}

static CRC_TABLE: [u16; 256] = crc_table();

pub fn crc16(data: &[u8]) -> u16 {
    let mut crc = 0u16;
    for &b in data {
        crc = (crc << 8) ^ CRC_TABLE[((crc >> 8) ^ (b as u16)) as usize & 0xFF];
    }
    crc
}

/// 构造指令包。
pub fn packet(inst: u8, id: u8, params: &[u8]) -> Vec<u8> {
    let mut v = Vec::with_capacity(params.len() + 10);
    v.extend_from_slice(&HEADER);
    v.push(id);
    let len = (params.len() + 3) as u16;
    v.push((len & 0xFF) as u8);
    v.push((len >> 8) as u8);
    v.push(inst);
    v.extend_from_slice(params);
    let crc = crc16(&v);
    v.push((crc & 0xFF) as u8);
    v.push((crc >> 8) as u8);
    v
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Status {
    pub id: u8,
    pub error: u8,
    pub data: Vec<u8>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DecodeError {
    /// 数据还不够一帧，继续读
    NeedMore,
    /// 不是以合法帧头开始（可丢弃 1 字节后重试）
    BadHeader,
    /// 帧头对但状态标记/CRC 不对（丢弃该帧）
    Corrupt,
}

/// 从字节流开头解析一帧状态包，返回 (状态包, 消耗字节数)。
pub fn decode(buf: &[u8]) -> Result<(Status, usize), DecodeError> {
    if buf.len() < HEADER.len() {
        return Err(DecodeError::NeedMore);
    }
    if buf[..4] != HEADER {
        return Err(DecodeError::BadHeader);
    }
    if buf.len() < 7 {
        return Err(DecodeError::NeedMore);
    }
    let id = buf[4];
    let len = (buf[5] as usize) | ((buf[6] as usize) << 8);
    let total = 7 + len;
    if buf.len() < total {
        return Err(DecodeError::NeedMore);
    }
    if len < 4 || buf[7] != STATUS_MARKER {
        return Err(DecodeError::Corrupt);
    }
    let error = buf[8];
    let data = buf[9..total - 2].to_vec();
    let crc = (buf[total - 2] as u16) | ((buf[total - 1] as u16) << 8);
    if crc16(&buf[..total - 2]) != crc {
        return Err(DecodeError::Corrupt);
    }
    Ok((Status { id, error, data }, total))
}

pub fn ping_packet(id: u8) -> Vec<u8> {
    packet(INST_PING, id, &[])
}

pub fn read_packet(id: u8, addr: u16, len: u16) -> Vec<u8> {
    packet(INST_READ, id, &[(addr & 0xFF) as u8, (addr >> 8) as u8, (len & 0xFF) as u8, (len >> 8) as u8])
}

pub fn write_packet(id: u8, addr: u16, data: &[u8]) -> Vec<u8> {
    let mut p = vec![(addr & 0xFF) as u8, (addr >> 8) as u8];
    p.extend_from_slice(data);
    packet(INST_WRITE, id, &p)
}

pub fn reboot_packet(id: u8) -> Vec<u8> {
    packet(INST_REBOOT, id, &[])
}

pub fn sync_read_packet(id: u8, addr: u16, len: u16, motors: &[u8]) -> Vec<u8> {
    let mut p = vec![(addr & 0xFF) as u8, (addr >> 8) as u8, (len & 0xFF) as u8, (len >> 8) as u8];
    p.extend_from_slice(motors);
    packet(INST_SYNC_READ, id, &p)
}

pub fn sync_write_packet(id: u8, addr: u16, len: u16, values: &[(u8, Vec<u8>)]) -> Vec<u8> {
    let mut p = vec![(addr & 0xFF) as u8, (addr >> 8) as u8, (len & 0xFF) as u8, (len >> 8) as u8];
    for (mid, v) in values {
        p.push(*mid);
        p.extend_from_slice(v);
    }
    packet(INST_SYNC_WRITE, id, &p)
}

/// 轮询窗口 `addr=128, len=8`：前 4 字节 Present_Velocity，后 4 字节 Present_Position。
pub fn velocity_position(data: &[u8]) -> Option<(i64, i64)> {
    if data.len() < 8 {
        return None;
    }
    Some((le_int(&data[0..4]), le_int(&data[4..8])))
}

/// 单个 EEPROM Position Limit 的 4 字节值（Max=48，Min=52；X 系列是 4B 而不是 2B）。
pub fn position_limit(data: &[u8]) -> Option<i64> {
    if data.len() < 4 {
        return None;
    }
    Some(le_int(&data[0..4]))
}

/// 有符号小端编码（长度 1/2/4 字节）。
pub fn le_bytes(value: i64, len: usize) -> Vec<u8> {
    let mut out = vec![0u8; len];
    let raw = (value as u64).to_le_bytes();
    for i in 0..len.min(8) {
        out[i] = raw[i];
    }
    out
}

/// 有符号小端解码。
pub fn le_int(data: &[u8]) -> i64 {
    if data.is_empty() {
        return 0;
    }
    let mut raw = [0u8; 8];
    for (i, b) in data.iter().take(8).enumerate() {
        raw[i] = *b;
    }
    let v = i64::from_le_bytes(raw);
    // 符号扩展
    let bits = (data.len().min(8) * 8) as u32;
    if bits < 64 && v & (1i64 << (bits - 1)) != 0 {
        v - (1i64 << bits)
    } else {
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_matches_real_device() {
        // 真机抓包：ping ID1 的指令包，CRC = 0x4E19
        let p = ping_packet(1);
        assert_eq!(p, vec![0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x03, 0x00, 0x01, 0x19, 0x4E]);
        assert_eq!(crc16(&p[..p.len() - 2]), 0x4E19);
    }

    #[test]
    fn decode_real_ping_reply() {
        // 真机抓包：ping 回复（XL430，model 1060=0x0424，固件 50）
        let bytes = [
            0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x07, 0x00, 0x55, 0x00, 0x24, 0x04, 0x32, 0xB5, 0x5F,
        ];
        let (st, used) = decode(&bytes).unwrap();
        assert_eq!(used, bytes.len());
        assert_eq!(st.id, 1);
        assert_eq!(st.error, 0);
        assert_eq!(le_int(&st.data[0..2]), 1060);
    }

    #[test]
    fn decode_real_position_reply() {
        // 真机抓包：读 Present_Position(ID1) → 0x05E7 = 1511
        let bytes = [
            0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x08, 0x00, 0x55, 0x00, 0xE7, 0x05, 0x00, 0x00, 0xD6, 0xD4,
        ];
        let (st, used) = decode(&bytes).unwrap();
        assert_eq!(used, bytes.len());
        assert_eq!(le_int(&st.data), 1511);
    }

    #[test]
    fn decode_is_incremental() {
        let bytes = [
            0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x08, 0x00, 0x55, 0x00, 0xE7, 0x05, 0x00, 0x00, 0xD6, 0xD4,
        ];
        for n in 0..bytes.len() {
            assert_eq!(decode(&bytes[..n]), Err(DecodeError::NeedMore), "n={n}");
        }
        assert!(decode(&bytes).is_ok());
    }

    #[test]
    fn sync_read_packet_layout() {
        let p = sync_read_packet(BROADCAST_ID, ADDR_PRESENT_POSITION, 4, &[1, 2, 3, 4, 5, 6]);
        // 帧头 + ID + LEN(2) + INST + addr(2)+len(2)+ids(6) + CRC
        assert_eq!(&p[..4], &HEADER);
        assert_eq!(p[4], BROADCAST_ID);
        assert_eq!(p[7], INST_SYNC_READ);
        assert_eq!(&p[8..12], &[0x84, 0x00, 0x04, 0x00]);
        assert_eq!(&p[12..18], &[1, 2, 3, 4, 5, 6]);
        assert_eq!(&p[p.len() - 2..], &crc16(&p[..p.len() - 2]).to_le_bytes());
    }

    #[test]
    fn reboot_packet_layout() {
        let p = reboot_packet(3);
        assert_eq!(&p[..4], &HEADER);
        assert_eq!(p[4], 3);
        assert_eq!(p[7], INST_REBOOT);
        // LEN = params(0) + 3 = 3
        assert_eq!(&p[5..7], &[3, 0]);
        assert_eq!(&p[p.len() - 2..], &crc16(&p[..p.len() - 2]).to_le_bytes());
        // 广播 reboot（0xFE）也是合法帧
        let b = reboot_packet(BROADCAST_ID);
        assert_eq!(b[4], BROADCAST_ID);
        assert_eq!(&b[b.len() - 2..], &crc16(&b[..b.len() - 2]).to_le_bytes());
    }

    #[test]
    fn velocity_position_window() {
        // Present_Velocity = 0, Present_Position = 1511
        let mut data = le_bytes(0, 4);
        data.extend_from_slice(&le_bytes(1511, 4));
        assert_eq!(velocity_position(&data), Some((0, 1511)));
        // 负速度（反向）
        let mut neg = le_bytes(-7, 4);
        neg.extend_from_slice(&le_bytes(3300, 4));
        assert_eq!(velocity_position(&neg), Some((-7, 3300)));
        assert_eq!(velocity_position(&data[..7]), None);
    }

    #[test]
    fn position_limit_4byte_values() {
        // X 系列：Max Position Limit(48,4B)、Min Position Limit(52,4B)（旧代码误当 2B+2B / 地址 50）
        assert_eq!(position_limit(&le_bytes(3309, 4)), Some(3309));
        assert_eq!(position_limit(&le_bytes(1607, 4)), Some(1607));
        assert_eq!(position_limit(&le_bytes(0, 4)), Some(0));
        assert_eq!(position_limit(&[1, 2, 3]), None);
    }

    #[test]
    fn model_and_shutdown_defaults() {
        assert_eq!(default_shutdown_mask(MODEL_XL430_W250), 0x34);
        assert_eq!(default_shutdown_mask(MODEL_XL330_M077), 0x35);
        assert_eq!(default_shutdown_mask(MODEL_XL330_M288), 0x35);
        assert!(is_xl330(MODEL_XL330_M077) && is_xl330(MODEL_XL330_M288));
        assert!(!is_xl330(MODEL_XL430_W250));
        assert_eq!(model_name(MODEL_XL430_W250), "XL430-W250");
        assert_eq!(model_name(MODEL_XL330_M288), "XL330-M288");
        // 必须位：overload/electrical shock/overheating
        assert_eq!(
            default_shutdown_mask(MODEL_XL430_W250) & SHUTDOWN_REQUIRED_MASK,
            SHUTDOWN_REQUIRED_MASK
        );
    }

    #[test]
    fn bus_watchdog_units() {
        assert_eq!(bus_watchdog_value(0), None);
        assert_eq!(bus_watchdog_value(20), Some(1));
        assert_eq!(bus_watchdog_value(1000), Some(50));
        assert_eq!(bus_watchdog_value(2000), Some(100));
        assert_eq!(bus_watchdog_value(100_000), Some(127), "上限 127*20ms=2540ms");
    }

    #[test]
    fn le_roundtrip() {
        assert_eq!(le_int(&le_bytes(-1511, 4)), -1511);
        assert_eq!(le_int(&le_bytes(2047, 4)), 2047);
        assert_eq!(le_bytes(-1, 1), vec![0xFF]);
    }
}
