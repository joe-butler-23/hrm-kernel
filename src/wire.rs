//! Exact v2 32-byte USB Raw HID wire codec matching `firmware/hrm_protocol.h`.
//! Includes Stage-0 lossless physical switch edges (`RawEdge`), `boot_epoch`, `press_id`,
//! and parameter-table `param_hash` verification.

pub const HID_PACKET_SIZE: usize = 32;
pub const HID_MAGIC: u8 = 0x48;
pub const HID_VERSION: u8 = 0x02;

pub const QMK_RAW_USAGE_PAGE: u16 = 0xFF60;
pub const QMK_RAW_USAGE: u16 = 0x0061;

pub const MSG_TELEMETRY_DECISION: u8 = 0x01;
pub const MSG_TELEMETRY_REPAIR: u8 = 0x02;
pub const MSG_RAW_EDGE: u8 = 0x03;
pub const MSG_STATS_SLOT_DELTA: u8 = 0x04;
pub const MSG_HOST_CONTEXT: u8 = 0x10;
pub const MSG_AB_CONFIG: u8 = 0x11;
pub const MSG_PING: u8 = 0x20;
pub const MSG_PONG: u8 = 0x21;

pub const CTX_TEXT_REVERSIBLE: u8 = 1 << 0;
pub const CTX_POINTER_ACTIVE: u8 = 1 << 1;
pub const CTX_REGIME_SHIFT: u8 = 2;
pub const CTX_REGIME_MASK: u8 = 0x07 << CTX_REGIME_SHIFT;

pub const DEC_FLAG_HOLD: u8 = 1 << 0;
pub const DEC_FLAG_SPECULATED: u8 = 1 << 1;
pub const DEC_FLAG_ROLLED_BACK: u8 = 1 << 2;
pub const DEC_FLAG_FIFO: u8 = 1 << 3;
pub const DEC_FLAG_NESTED: u8 = 1 << 4;
pub const DEC_FLAG_MULTIMOD: u8 = 1 << 5;
pub const DEC_FLAG_NEAR_BOUNDARY: u8 = 1 << 6;

pub const EDGE_FLAG_PRESSED: u8 = 1 << 0;
pub const EDGE_FLAG_OVERFLOW: u8 = 1 << 1;
pub const EDGE_FLAG_INCUMBENT_DEC: u8 = 1 << 2;
pub const EDGE_FLAG_INCUMBENT_HOLD: u8 = 1 << 3;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Outcome {
    Pending = 0,
    Confirmed = 1,
    FalseTap = 2,
    FalseHoldShift = 3,
    FalseHoldUndo = 4,
    ManualMark = 5,
    Ambiguous = 6,
}

impl Outcome {
    pub fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::Confirmed,
            2 => Self::FalseTap,
            3 => Self::FalseHoldShift,
            4 => Self::FalseHoldUndo,
            5 => Self::ManualMark,
            6 => Self::Ambiguous,
            _ => Self::Pending,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum AppRegime {
    Unknown = 0,
    EmptyWm = 1,
    Terminal = 2,
    EditorNormal = 3,
    EditorInsert = 4,
    Browser = 5,
}

impl AppRegime {
    pub fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::EmptyWm,
            2 => Self::Terminal,
            3 => Self::EditorNormal,
            4 => Self::EditorInsert,
            5 => Self::Browser,
            _ => Self::Unknown,
        }
    }
}

pub const fn pack_host_ctx(text_rev: bool, pointer_active: bool, regime: AppRegime) -> u8 {
    (if text_rev { CTX_TEXT_REVERSIBLE } else { 0 })
        | (if pointer_active {
            CTX_POINTER_ACTIVE
        } else {
            0
        })
        | (((regime as u8) & 0x07) << CTX_REGIME_SHIFT)
}

pub const fn ctx_text_reversible(ctx: u8) -> bool {
    (ctx & CTX_TEXT_REVERSIBLE) != 0
}

pub const fn ctx_pointer_active(ctx: u8) -> bool {
    (ctx & CTX_POINTER_ACTIVE) != 0
}

pub fn ctx_regime(ctx: u8) -> AppRegime {
    AppRegime::from_u8((ctx & CTX_REGIME_MASK) >> CTX_REGIME_SHIFT)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TelemetryDecision {
    pub press_id: u32,
    pub boot_epoch: u16,
    pub arm_id: u8,
    pub hrm_slot: u8,
    pub partner_pos: u8,
    pub prev_pos: u8,
    pub flags: u8,
    pub host_ctx: u8,
    pub decision_latency_ms: u16,
    pub dwell_ms: u16,
    pub pre_gap_ms: u16,
    pub lag_ms: u16,
    pub overlap_ms: u16,
    pub rel_skew_ms: i16,
    pub ewma_iki_ms: u16,
    pub final_log_odds_q8: i16,
    pub outcome: Outcome,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TelemetryRepair {
    pub press_id: u32,
    pub boot_epoch: u16,
    pub outcome: Outcome,
    pub repair_delay_ms: u16,
    pub partner_pos: Option<u8>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RawSwitchEdge {
    pub boot_epoch: u16,
    pub seq_id: u16,
    pub timestamp_ms: u32,
    pub press_id: u32,
    pub pos_id: u8,
    pub edge_flags: u8,
    pub host_ctx: u8,
    pub arm_id: u8,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StatsSlotDelta {
    pub boot_epoch: u16,
    pub param_hash: u32,
    pub taps_delta: [u8; 8],
    pub confirmed_delta: [u8; 8],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HidMessage {
    Decision(TelemetryDecision),
    Repair(TelemetryRepair),
    RawEdge(RawSwitchEdge),
    StatsSlotDelta(StatsSlotDelta),
    HostContext {
        ctx_byte: u8,
    },
    AbConfig {
        arm_id: u8,
        block_id: u16,
    },
    Ping {
        nonce: u16,
    },
    Pong {
        nonce: u16,
        abi_version: u8,
        boot_epoch: u16,
        param_hash: u32,
        capture_rem_s: u16,
    },
}

pub fn crc8(buf: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &b in buf {
        crc ^= b;
        for _ in 0..8 {
            if (crc & 0x80) != 0 {
                crc = (crc << 1) ^ 0x07;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

pub fn encode_packet(msg: &HidMessage) -> [u8; HID_PACKET_SIZE] {
    let mut out = [0u8; HID_PACKET_SIZE];
    out[0] = HID_MAGIC;
    out[1] = HID_VERSION;
    match *msg {
        HidMessage::Decision(d) => {
            out[2] = MSG_TELEMETRY_DECISION;
            out[3] = d.arm_id;
            out[4..6].copy_from_slice(&d.boot_epoch.to_le_bytes());
            out[6..10].copy_from_slice(&d.press_id.to_le_bytes());
            out[10] = d.hrm_slot;
            out[11] = d.partner_pos;
            out[12] = d.prev_pos;
            out[13] = d.flags;
            out[14] = d.host_ctx;
            out[15] = d.outcome as u8;
            out[16..18].copy_from_slice(&d.decision_latency_ms.to_le_bytes());
            out[18..20].copy_from_slice(&d.dwell_ms.to_le_bytes());
            out[20..22].copy_from_slice(&d.pre_gap_ms.to_le_bytes());
            out[22..24].copy_from_slice(&d.lag_ms.to_le_bytes());
            out[24..26].copy_from_slice(&d.overlap_ms.to_le_bytes());
            out[26..28].copy_from_slice(&d.rel_skew_ms.to_le_bytes());
            out[28..30].copy_from_slice(&d.final_log_odds_q8.to_le_bytes());
            out[30] = d.ewma_iki_ms.min(255) as u8;
        }
        HidMessage::Repair(r) => {
            out[2] = MSG_TELEMETRY_REPAIR;
            out[3] = r.outcome as u8;
            out[4..6].copy_from_slice(&r.boot_epoch.to_le_bytes());
            out[6..10].copy_from_slice(&r.press_id.to_le_bytes());
            out[10..12].copy_from_slice(&r.repair_delay_ms.to_le_bytes());
            out[12] = r.partner_pos.map_or(0, |p| p.saturating_add(1));
        }
        HidMessage::RawEdge(e) => {
            out[2] = MSG_RAW_EDGE;
            out[3] = e.arm_id;
            out[4..6].copy_from_slice(&e.boot_epoch.to_le_bytes());
            out[6..8].copy_from_slice(&e.seq_id.to_le_bytes());
            out[8..12].copy_from_slice(&e.timestamp_ms.to_le_bytes());
            out[12..16].copy_from_slice(&e.press_id.to_le_bytes());
            out[16] = e.pos_id;
            out[17] = e.edge_flags;
            out[18] = e.host_ctx;
        }
        HidMessage::StatsSlotDelta(s) => {
            out[2] = MSG_STATS_SLOT_DELTA;
            out[3] = 0;
            out[4..6].copy_from_slice(&s.boot_epoch.to_le_bytes());
            out[6..10].copy_from_slice(&s.param_hash.to_le_bytes());
            out[10..18].copy_from_slice(&s.taps_delta);
            out[18..26].copy_from_slice(&s.confirmed_delta);
        }
        HidMessage::HostContext { ctx_byte } => {
            out[2] = MSG_HOST_CONTEXT;
            out[3] = ctx_byte;
        }
        HidMessage::AbConfig { arm_id, block_id } => {
            out[2] = MSG_AB_CONFIG;
            out[3] = arm_id;
            out[4..6].copy_from_slice(&block_id.to_le_bytes());
        }
        HidMessage::Ping { nonce } => {
            out[2] = MSG_PING;
            out[4..6].copy_from_slice(&nonce.to_le_bytes());
        }
        HidMessage::Pong {
            nonce,
            abi_version,
            boot_epoch,
            param_hash,
            capture_rem_s,
        } => {
            out[2] = MSG_PONG;
            out[3] = abi_version;
            out[4..6].copy_from_slice(&nonce.to_le_bytes());
            out[6..8].copy_from_slice(&boot_epoch.to_le_bytes());
            out[8..12].copy_from_slice(&param_hash.to_le_bytes());
            out[12..14].copy_from_slice(&capture_rem_s.to_le_bytes());
        }
    }
    out[31] = crc8(&out[..31]);
    out
}

pub fn decode_packet(buf: &[u8; HID_PACKET_SIZE]) -> Result<HidMessage, &'static str> {
    if buf[0] != HID_MAGIC {
        return Err("invalid magic");
    }
    if buf[1] != HID_VERSION {
        return Err("unsupported protocol version");
    }
    if crc8(&buf[..31]) != buf[31] {
        return Err("crc8 mismatch");
    }
    let u16_at = |i: usize| u16::from_le_bytes([buf[i], buf[i + 1]]);
    let i16_at = |i: usize| i16::from_le_bytes([buf[i], buf[i + 1]]);
    let u32_at = |i: usize| u32::from_le_bytes([buf[i], buf[i + 1], buf[i + 2], buf[i + 3]]);
    match buf[2] {
        MSG_TELEMETRY_DECISION => Ok(HidMessage::Decision(TelemetryDecision {
            boot_epoch: u16_at(4),
            press_id: u32_at(6),
            arm_id: buf[3],
            hrm_slot: buf[10],
            partner_pos: buf[11],
            prev_pos: buf[12],
            flags: buf[13],
            host_ctx: buf[14],
            outcome: Outcome::from_u8(buf[15]),
            decision_latency_ms: u16_at(16),
            dwell_ms: u16_at(18),
            pre_gap_ms: u16_at(20),
            lag_ms: u16_at(22),
            overlap_ms: u16_at(24),
            rel_skew_ms: i16_at(26),
            final_log_odds_q8: i16_at(28),
            ewma_iki_ms: buf[30] as u16,
        })),
        MSG_TELEMETRY_REPAIR => Ok(HidMessage::Repair(TelemetryRepair {
            boot_epoch: u16_at(4),
            press_id: u32_at(6),
            outcome: Outcome::from_u8(buf[3]),
            repair_delay_ms: u16_at(10),
            partner_pos: buf[12].checked_sub(1),
        })),
        MSG_RAW_EDGE => Ok(HidMessage::RawEdge(RawSwitchEdge {
            arm_id: buf[3],
            boot_epoch: u16_at(4),
            seq_id: u16_at(6),
            timestamp_ms: u32_at(8),
            press_id: u32_at(12),
            pos_id: buf[16],
            edge_flags: buf[17],
            host_ctx: buf[18],
        })),
        MSG_STATS_SLOT_DELTA => {
            let mut taps_delta = [0u8; 8];
            let mut confirmed_delta = [0u8; 8];
            taps_delta.copy_from_slice(&buf[10..18]);
            confirmed_delta.copy_from_slice(&buf[18..26]);
            Ok(HidMessage::StatsSlotDelta(StatsSlotDelta {
                boot_epoch: u16_at(4),
                param_hash: u32_at(6),
                taps_delta,
                confirmed_delta,
            }))
        }
        MSG_HOST_CONTEXT => Ok(HidMessage::HostContext { ctx_byte: buf[3] }),
        MSG_AB_CONFIG => Ok(HidMessage::AbConfig {
            arm_id: buf[3],
            block_id: u16_at(4),
        }),
        MSG_PING => Ok(HidMessage::Ping { nonce: u16_at(4) }),
        MSG_PONG => Ok(HidMessage::Pong {
            abi_version: buf[3],
            nonce: u16_at(4),
            boot_epoch: u16_at(6),
            param_hash: u32_at(8),
            capture_rem_s: u16_at(12),
        }),
        _ => Err("unknown message type"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip_all_v2_messages() {
        let msgs = [
            HidMessage::Decision(TelemetryDecision {
                press_id: 90001,
                boot_epoch: 7,
                arm_id: 1,
                hrm_slot: 1,
                partner_pos: 20,
                prev_pos: 26,
                flags: DEC_FLAG_HOLD | DEC_FLAG_NESTED,
                host_ctx: pack_host_ctx(false, false, AppRegime::Terminal),
                decision_latency_ms: 88,
                dwell_ms: 145,
                pre_gap_ms: 520,
                lag_ms: 25,
                overlap_ms: 20,
                rel_skew_ms: -12,
                ewma_iki_ms: 108,
                final_log_odds_q8: -312,
                outcome: Outcome::Pending,
            }),
            HidMessage::Repair(TelemetryRepair {
                press_id: 90001,
                boot_epoch: 7,
                outcome: Outcome::FalseTap,
                repair_delay_ms: 410,
                partner_pos: Some(8),
            }),
            HidMessage::RawEdge(RawSwitchEdge {
                boot_epoch: 7,
                seq_id: 1234,
                timestamp_ms: 0xFFFF_FFF0,
                press_id: 90001,
                pos_id: 41,
                edge_flags: EDGE_FLAG_PRESSED,
                host_ctx: pack_host_ctx(false, true, AppRegime::Browser),
                arm_id: 1,
            }),
            HidMessage::StatsSlotDelta(StatsSlotDelta {
                boot_epoch: 7,
                param_hash: 0x932F_3EDA,
                taps_delta: [12, 3, 4, 255, 0, 7, 1, 0],
                confirmed_delta: [10, 2, 4, 200, 0, 5, 1, 0],
            }),
            HidMessage::HostContext {
                ctx_byte: pack_host_ctx(false, true, AppRegime::EmptyWm),
            },
            HidMessage::AbConfig {
                arm_id: 1,
                block_id: 7,
            },
            HidMessage::Ping { nonce: 0xBEEF },
            HidMessage::Pong {
                nonce: 0xBEEF,
                abi_version: 2,
                boot_epoch: 7,
                param_hash: 0x1234_5678,
                capture_rem_s: 900,
            },
        ];
        for m in msgs {
            let mut pkt = encode_packet(&m);
            assert_eq!(decode_packet(&pkt).unwrap(), m);
            pkt[12] ^= 0xFF;
            assert!(decode_packet(&pkt).is_err());
        }
    }
}
