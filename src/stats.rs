//! Privacy-safe aggregate misfire and calibration summary (`stats.json`).
//!
//! Privacy & security invariants:
//!   - Zero raw keystrokes, zero prose bigrams, zero wall-clock or monotonic timestamps.
//!   - Normal clean prose taps increment only the per-slot scalar `taps` counter; `(slot, partner)`
//!     pair entries are recorded ONLY for actual modifier holds, near-boundary calls, or repaired
//!     misfires.
//!   - `recent_misfires` retains at most 32 kinematic records of repaired misfires only.
//!   - Zero external crate dependencies: self-contained deterministic JSON serializer and
//!     depth-bounded panic-free parser.

use std::fmt::Write as _;

use crate::corne::{
    NUM_SLOTS, POS_L_ENT, POS_L_MO1, POS_L_MO2, POS_L_MO3, POS_OTHER, POS_R_MO1, POS_R_MO2_HOME,
    POS_R_MO2_THM, POS_R_MO3, slot_name,
};
use crate::fitted::CORNE_FITTED_HASH;
use crate::laptop::{evkey, pos_to_evdev};
use crate::wire::{
    DEC_FLAG_HOLD, DEC_FLAG_NEAR_BOUNDARY, HidMessage, Outcome, TelemetryDecision, TelemetryRepair,
};

pub const STATS_SCHEMA_VERSION: u32 = 1;
pub const MAX_PAIR_ANOMALIES: usize = 64;
pub const MAX_RECENT_MISFIRES: usize = 32;
pub const NEAR_BOUNDARY_MARGIN_Q8: i32 = 96;

pub const CORNE_KEY_L_ENT: u16 = 0xF01B;
pub const CORNE_KEY_L_MO1: u16 = 0xF026;
pub const CORNE_KEY_R_MO1: u16 = 0xF027;
pub const CORNE_KEY_L_MO2: u16 = 0xF028;
pub const CORNE_KEY_R_MO2_HOME: u16 = 0xF029;
pub const CORNE_KEY_R_MO2_THM: u16 = 0xF02A;
pub const CORNE_KEY_L_MO3: u16 = 0xF02B;
pub const CORNE_KEY_R_MO3: u16 = 0xF02C;

pub const fn corne_pos_to_partner_code(pos_id: u8) -> u16 {
    match pos_id {
        POS_L_ENT => CORNE_KEY_L_ENT,
        POS_L_MO1 => CORNE_KEY_L_MO1,
        POS_R_MO1 => CORNE_KEY_R_MO1,
        POS_L_MO2 => CORNE_KEY_L_MO2,
        POS_R_MO2_HOME => CORNE_KEY_R_MO2_HOME,
        POS_R_MO2_THM => CORNE_KEY_R_MO2_THM,
        POS_L_MO3 => CORNE_KEY_L_MO3,
        POS_R_MO3 => CORNE_KEY_R_MO3,
        POS_OTHER.. => 0,
        _ => match pos_to_evdev(pos_id) {
            Some(c) => c,
            None => 0,
        },
    }
}

pub fn evdev_key_name(code: u16) -> String {
    use evkey::*;
    let static_name = match code {
        0 => Some("NONE"),
        KEY_ESC => Some("KEY_ESC"),
        KEY_1 => Some("KEY_1"),
        KEY_2 => Some("KEY_2"),
        KEY_3 => Some("KEY_3"),
        KEY_4 => Some("KEY_4"),
        KEY_5 => Some("KEY_5"),
        KEY_6 => Some("KEY_6"),
        KEY_7 => Some("KEY_7"),
        KEY_8 => Some("KEY_8"),
        KEY_9 => Some("KEY_9"),
        KEY_0 => Some("KEY_0"),
        KEY_MINUS => Some("KEY_MINUS"),
        KEY_EQUAL => Some("KEY_EQUAL"),
        KEY_BACKSPACE => Some("KEY_BACKSPACE"),
        KEY_TAB => Some("KEY_TAB"),
        KEY_Q => Some("KEY_Q"),
        KEY_W => Some("KEY_W"),
        KEY_E => Some("KEY_E"),
        KEY_R => Some("KEY_R"),
        KEY_T => Some("KEY_T"),
        KEY_Y => Some("KEY_Y"),
        KEY_U => Some("KEY_U"),
        KEY_I => Some("KEY_I"),
        KEY_O => Some("KEY_O"),
        KEY_P => Some("KEY_P"),
        KEY_LEFTBRACE => Some("KEY_LEFTBRACE"),
        KEY_RIGHTBRACE => Some("KEY_RIGHTBRACE"),
        KEY_ENTER => Some("KEY_ENTER"),
        KEY_LEFTCTRL => Some("KEY_LEFTCTRL"),
        KEY_A => Some("KEY_A"),
        KEY_S => Some("KEY_S"),
        KEY_D => Some("KEY_D"),
        KEY_F => Some("KEY_F"),
        KEY_G => Some("KEY_G"),
        KEY_H => Some("KEY_H"),
        KEY_J => Some("KEY_J"),
        KEY_K => Some("KEY_K"),
        KEY_L => Some("KEY_L"),
        KEY_SEMICOLON => Some("KEY_SEMICOLON"),
        KEY_APOSTROPHE => Some("KEY_APOSTROPHE"),
        KEY_GRAVE => Some("KEY_GRAVE"),
        KEY_LEFTSHIFT => Some("KEY_LEFTSHIFT"),
        KEY_BACKSLASH => Some("KEY_BACKSLASH"),
        KEY_Z => Some("KEY_Z"),
        KEY_X => Some("KEY_X"),
        KEY_C => Some("KEY_C"),
        KEY_V => Some("KEY_V"),
        KEY_B => Some("KEY_B"),
        KEY_N => Some("KEY_N"),
        KEY_M => Some("KEY_M"),
        KEY_COMMA => Some("KEY_COMMA"),
        KEY_DOT => Some("KEY_DOT"),
        KEY_SLASH => Some("KEY_SLASH"),
        KEY_RIGHTSHIFT => Some("KEY_RIGHTSHIFT"),
        KEY_LEFTALT => Some("KEY_LEFTALT"),
        KEY_SPACE => Some("KEY_SPACE"),
        KEY_102ND => Some("KEY_102ND"),
        KEY_RIGHTCTRL => Some("KEY_RIGHTCTRL"),
        KEY_RIGHTALT => Some("KEY_RIGHTALT"),
        KEY_UP => Some("KEY_UP"),
        KEY_PAGEUP => Some("KEY_PAGEUP"),
        KEY_LEFT => Some("KEY_LEFT"),
        KEY_RIGHT => Some("KEY_RIGHT"),
        KEY_DOWN => Some("KEY_DOWN"),
        KEY_PAGEDOWN => Some("KEY_PAGEDOWN"),
        KEY_DELETE => Some("KEY_DELETE"),
        KEY_LEFTMETA => Some("KEY_LEFTMETA"),
        KEY_RIGHTMETA => Some("KEY_RIGHTMETA"),
        CORNE_KEY_L_ENT => Some("CORNE_L_ENT"),
        CORNE_KEY_L_MO1 => Some("CORNE_L_MO1"),
        CORNE_KEY_R_MO1 => Some("CORNE_R_MO1"),
        CORNE_KEY_L_MO2 => Some("CORNE_L_MO2"),
        CORNE_KEY_R_MO2_HOME => Some("CORNE_R_MO2_HOME"),
        CORNE_KEY_R_MO2_THM => Some("CORNE_R_MO2_THM"),
        CORNE_KEY_L_MO3 => Some("CORNE_L_MO3"),
        CORNE_KEY_R_MO3 => Some("CORNE_R_MO3"),
        _ => None,
    };
    match static_name {
        Some(s) => s.to_string(),
        None => format!("KEY_{code}"),
    }
}

pub fn parse_evdev_key_name(name: &str) -> u16 {
    use evkey::*;
    match name {
        "NONE" => 0,
        "KEY_ESC" => KEY_ESC,
        "KEY_1" => KEY_1,
        "KEY_2" => KEY_2,
        "KEY_3" => KEY_3,
        "KEY_4" => KEY_4,
        "KEY_5" => KEY_5,
        "KEY_6" => KEY_6,
        "KEY_7" => KEY_7,
        "KEY_8" => KEY_8,
        "KEY_9" => KEY_9,
        "KEY_0" => KEY_0,
        "KEY_MINUS" => KEY_MINUS,
        "KEY_EQUAL" => KEY_EQUAL,
        "KEY_BACKSPACE" => KEY_BACKSPACE,
        "KEY_TAB" => KEY_TAB,
        "KEY_Q" => KEY_Q,
        "KEY_W" => KEY_W,
        "KEY_E" => KEY_E,
        "KEY_R" => KEY_R,
        "KEY_T" => KEY_T,
        "KEY_Y" => KEY_Y,
        "KEY_U" => KEY_U,
        "KEY_I" => KEY_I,
        "KEY_O" => KEY_O,
        "KEY_P" => KEY_P,
        "KEY_LEFTBRACE" => KEY_LEFTBRACE,
        "KEY_RIGHTBRACE" => KEY_RIGHTBRACE,
        "KEY_ENTER" => KEY_ENTER,
        "KEY_LEFTCTRL" => KEY_LEFTCTRL,
        "KEY_A" => KEY_A,
        "KEY_S" => KEY_S,
        "KEY_D" => KEY_D,
        "KEY_F" => KEY_F,
        "KEY_G" => KEY_G,
        "KEY_H" => KEY_H,
        "KEY_J" => KEY_J,
        "KEY_K" => KEY_K,
        "KEY_L" => KEY_L,
        "KEY_SEMICOLON" => KEY_SEMICOLON,
        "KEY_APOSTROPHE" => KEY_APOSTROPHE,
        "KEY_GRAVE" => KEY_GRAVE,
        "KEY_LEFTSHIFT" => KEY_LEFTSHIFT,
        "KEY_BACKSLASH" => KEY_BACKSLASH,
        "KEY_Z" => KEY_Z,
        "KEY_X" => KEY_X,
        "KEY_C" => KEY_C,
        "KEY_V" => KEY_V,
        "KEY_B" => KEY_B,
        "KEY_N" => KEY_N,
        "KEY_M" => KEY_M,
        "KEY_COMMA" => KEY_COMMA,
        "KEY_DOT" => KEY_DOT,
        "KEY_SLASH" => KEY_SLASH,
        "KEY_RIGHTSHIFT" => KEY_RIGHTSHIFT,
        "KEY_LEFTALT" => KEY_LEFTALT,
        "KEY_SPACE" => KEY_SPACE,
        "KEY_102ND" => KEY_102ND,
        "KEY_RIGHTCTRL" => KEY_RIGHTCTRL,
        "KEY_RIGHTALT" => KEY_RIGHTALT,
        "KEY_UP" => KEY_UP,
        "KEY_PAGEUP" => KEY_PAGEUP,
        "KEY_LEFT" => KEY_LEFT,
        "KEY_RIGHT" => KEY_RIGHT,
        "KEY_DOWN" => KEY_DOWN,
        "KEY_PAGEDOWN" => KEY_PAGEDOWN,
        "KEY_DELETE" => KEY_DELETE,
        "KEY_LEFTMETA" => KEY_LEFTMETA,
        "KEY_RIGHTMETA" => KEY_RIGHTMETA,
        "CORNE_L_ENT" => CORNE_KEY_L_ENT,
        "CORNE_L_MO1" => CORNE_KEY_L_MO1,
        "CORNE_R_MO1" => CORNE_KEY_R_MO1,
        "CORNE_L_MO2" => CORNE_KEY_L_MO2,
        "CORNE_R_MO2_HOME" => CORNE_KEY_R_MO2_HOME,
        "CORNE_R_MO2_THM" => CORNE_KEY_R_MO2_THM,
        "CORNE_L_MO3" => CORNE_KEY_L_MO3,
        "CORNE_R_MO3" => CORNE_KEY_R_MO3,
        other => other
            .strip_prefix("KEY_")
            .and_then(|s| s.parse::<u16>().ok())
            .unwrap_or(0),
    }
}

fn outcome_str(outcome: Outcome) -> &'static str {
    match outcome {
        Outcome::Pending => "Pending",
        Outcome::Confirmed => "Confirmed",
        Outcome::FalseTap => "FalseTap",
        Outcome::FalseHoldShift => "FalseHoldShift",
        Outcome::FalseHoldUndo => "FalseHoldUndo",
        Outcome::ManualMark => "ManualMark",
        Outcome::Ambiguous => "Ambiguous",
    }
}

fn parse_outcome_str(s: &str) -> Option<Outcome> {
    match s {
        "Pending" => Some(Outcome::Pending),
        "Confirmed" => Some(Outcome::Confirmed),
        "FalseTap" => Some(Outcome::FalseTap),
        "FalseHoldShift" => Some(Outcome::FalseHoldShift),
        "FalseHoldUndo" => Some(Outcome::FalseHoldUndo),
        "ManualMark" => Some(Outcome::ManualMark),
        "Ambiguous" => Some(Outcome::Ambiguous),
        _ => None,
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SlotStats {
    pub taps: u64,
    pub holds: u64,
    pub confirmed: u64,
    pub false_tap: u64,
    pub false_hold_shift: u64,
    pub false_hold_undo: u64,
    pub manual_mark: u64,
    pub near_boundary: u64,
}

impl SlotStats {
    pub fn total_decisions(&self) -> u64 {
        self.taps.saturating_add(self.holds)
    }

    pub fn total_misfires(&self) -> u64 {
        self.false_tap
            .saturating_add(self.false_hold_shift)
            .saturating_add(self.false_hold_undo)
            .saturating_add(self.manual_mark)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PairStats {
    pub slot: u8,
    pub partner_code: u16,
    pub holds: u64,
    pub taps_with_partner: u64,
    pub false_tap: u64,
    pub false_hold_shift: u64,
    pub false_hold_undo: u64,
    pub manual_mark: u64,
    pub near_boundary: u64,
}

impl PairStats {
    fn new(slot: u8, partner_code: u16) -> Self {
        Self {
            slot,
            partner_code,
            holds: 0,
            taps_with_partner: 0,
            false_tap: 0,
            false_hold_shift: 0,
            false_hold_undo: 0,
            manual_mark: 0,
            near_boundary: 0,
        }
    }

    pub fn total_misfires(&self) -> u64 {
        self.false_tap
            .saturating_add(self.false_hold_shift)
            .saturating_add(self.false_hold_undo)
            .saturating_add(self.manual_mark)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MisfireSample {
    pub slot: u8,
    pub partner_code: u16,
    pub outcome: Outcome,
    pub decided_hold: bool,
    pub dwell_ms: u16,
    pub lag_ms: u16,
    pub overlap_ms: u16,
    pub pre_gap_ms: u16,
    pub rel_skew_ms: i16,
    pub final_log_odds_q8: i16,
    pub repair_delay_ms: u16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PreviousProfileSummary {
    pub param_hash: u32,
    pub boot_sessions: u64,
    pub total_decisions: u64,
    pub total_holds: u64,
    pub total_misfires: u64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MisfireStats {
    pub schema_version: u32,
    pub param_hash: u32,
    pub boot_sessions: u64,
    pub last_boot_epoch: Option<u16>,
    pub previous_profile: Option<PreviousProfileSummary>,
    pub slots: [SlotStats; NUM_SLOTS],
    pub pair_anomalies: Vec<PairStats>,
    pub recent_misfires: Vec<MisfireSample>,
}

impl MisfireStats {
    pub fn new(param_hash: u32) -> Self {
        Self {
            schema_version: STATS_SCHEMA_VERSION,
            param_hash,
            boot_sessions: 0,
            last_boot_epoch: None,
            previous_profile: None,
            slots: [SlotStats::default(); NUM_SLOTS],
            pair_anomalies: Vec::new(),
            recent_misfires: Vec::new(),
        }
    }

    pub fn roll_or_resume(loaded: Option<Self>, active_param_hash: u32) -> Self {
        match loaded {
            Some(mut s) if s.param_hash == active_param_hash => {
                s.schema_version = STATS_SCHEMA_VERSION;
                s.boot_sessions = s.boot_sessions.saturating_add(1);
                s
            }
            Some(s) => {
                let mut next = Self::new(active_param_hash);
                next.boot_sessions = 1;
                next.previous_profile = if s.total_decisions() > 0 {
                    Some(PreviousProfileSummary {
                        param_hash: s.param_hash,
                        boot_sessions: s.boot_sessions,
                        total_decisions: s.total_decisions(),
                        total_holds: s.total_holds(),
                        total_misfires: s.total_misfires(),
                    })
                } else {
                    s.previous_profile
                };
                next
            }
            None => {
                let mut s = Self::new(active_param_hash);
                s.boot_sessions = 1;
                s
            }
        }
    }

    pub fn roll_for_new_params(&mut self, new_param_hash: u32) {
        if self.param_hash == new_param_hash {
            return;
        }
        let prev = if self.total_decisions() > 0 {
            Some(PreviousProfileSummary {
                param_hash: self.param_hash,
                boot_sessions: self.boot_sessions,
                total_decisions: self.total_decisions(),
                total_holds: self.total_holds(),
                total_misfires: self.total_misfires(),
            })
        } else {
            self.previous_profile
        };
        *self = Self::new(new_param_hash);
        self.boot_sessions = 1;
        self.previous_profile = prev;
    }

    pub fn total_decisions(&self) -> u64 {
        self.slots
            .iter()
            .fold(0u64, |acc, s| acc.saturating_add(s.total_decisions()))
    }

    pub fn total_holds(&self) -> u64 {
        self.slots
            .iter()
            .fold(0u64, |acc, s| acc.saturating_add(s.holds))
    }

    pub fn total_confirmed(&self) -> u64 {
        self.slots
            .iter()
            .fold(0u64, |acc, s| acc.saturating_add(s.confirmed))
    }

    pub fn total_misfires(&self) -> u64 {
        self.slots
            .iter()
            .fold(0u64, |acc, s| acc.saturating_add(s.total_misfires()))
    }

    fn pair_entry_mut(
        &mut self,
        slot: u8,
        partner_code: u16,
        is_misfire: bool,
    ) -> Option<&mut PairStats> {
        if let Some(idx) = self
            .pair_anomalies
            .iter()
            .position(|p| p.slot == slot && p.partner_code == partner_code)
        {
            return Some(&mut self.pair_anomalies[idx]);
        }
        if self.pair_anomalies.len() < MAX_PAIR_ANOMALIES {
            self.pair_anomalies.push(PairStats::new(slot, partner_code));
            return self.pair_anomalies.last_mut();
        }
        // Evict the lowest-signal zero-misfire entry; never evict a pair with misfires.
        let victim = self
            .pair_anomalies
            .iter()
            .enumerate()
            .filter(|(_, p)| p.total_misfires() == 0)
            .min_by_key(|(_, p)| p.holds.saturating_add(p.near_boundary))
            .map(|(i, _)| i);
        if let Some(i) = victim {
            if is_misfire || self.pair_anomalies[i].holds <= 1 {
                self.pair_anomalies[i] = PairStats::new(slot, partner_code);
                return Some(&mut self.pair_anomalies[i]);
            }
        }
        None
    }

    pub fn record_decision(
        &mut self,
        dec: &TelemetryDecision,
        partner_code: u16,
        near_boundary: bool,
    ) {
        let s_idx = dec.hrm_slot as usize;
        if s_idx >= NUM_SLOTS {
            return;
        }
        let decided_hold = (dec.flags & DEC_FLAG_HOLD) != 0;
        let slot = &mut self.slots[s_idx];
        if decided_hold {
            slot.holds = slot.holds.saturating_add(1);
        } else {
            slot.taps = slot.taps.saturating_add(1);
        }
        if near_boundary {
            slot.near_boundary = slot.near_boundary.saturating_add(1);
        }

        // Privacy invariant: clean, confident prose taps never create (slot, partner) bigram rows.
        if decided_hold || near_boundary {
            if let Some(pair) = self.pair_entry_mut(dec.hrm_slot, partner_code, false) {
                if decided_hold {
                    pair.holds = pair.holds.saturating_add(1);
                } else {
                    pair.taps_with_partner = pair.taps_with_partner.saturating_add(1);
                }
                if near_boundary {
                    pair.near_boundary = pair.near_boundary.saturating_add(1);
                }
            }
        }
    }

    pub fn record_repair(
        &mut self,
        dec: &TelemetryDecision,
        partner_code: u16,
        rep: &TelemetryRepair,
    ) {
        let s_idx = dec.hrm_slot as usize;
        if s_idx >= NUM_SLOTS {
            return;
        }
        match rep.outcome {
            Outcome::Confirmed => {
                self.slots[s_idx].confirmed = self.slots[s_idx].confirmed.saturating_add(1);
            }
            Outcome::FalseTap
            | Outcome::FalseHoldShift
            | Outcome::FalseHoldUndo
            | Outcome::ManualMark => {
                let slot = &mut self.slots[s_idx];
                match rep.outcome {
                    Outcome::FalseTap => slot.false_tap = slot.false_tap.saturating_add(1),
                    Outcome::FalseHoldShift => {
                        slot.false_hold_shift = slot.false_hold_shift.saturating_add(1)
                    }
                    Outcome::FalseHoldUndo => {
                        slot.false_hold_undo = slot.false_hold_undo.saturating_add(1)
                    }
                    Outcome::ManualMark => slot.manual_mark = slot.manual_mark.saturating_add(1),
                    _ => {}
                }
                let decided_hold = (dec.flags & DEC_FLAG_HOLD) != 0;
                if let Some(pair) = self.pair_entry_mut(dec.hrm_slot, partner_code, true) {
                    match rep.outcome {
                        Outcome::FalseTap => {
                            pair.false_tap = pair.false_tap.saturating_add(1);
                            if !decided_hold {
                                pair.taps_with_partner = pair.taps_with_partner.saturating_add(1);
                            }
                        }
                        Outcome::FalseHoldShift => {
                            pair.false_hold_shift = pair.false_hold_shift.saturating_add(1);
                        }
                        Outcome::FalseHoldUndo => {
                            pair.false_hold_undo = pair.false_hold_undo.saturating_add(1);
                        }
                        Outcome::ManualMark => {
                            pair.manual_mark = pair.manual_mark.saturating_add(1);
                        }
                        _ => {}
                    }
                }
                if self.recent_misfires.len() >= MAX_RECENT_MISFIRES {
                    self.recent_misfires.remove(0);
                }
                self.recent_misfires.push(MisfireSample {
                    slot: dec.hrm_slot,
                    partner_code,
                    outcome: rep.outcome,
                    decided_hold,
                    dwell_ms: dec.dwell_ms,
                    lag_ms: dec.lag_ms,
                    overlap_ms: dec.overlap_ms,
                    pre_gap_ms: dec.pre_gap_ms,
                    rel_skew_ms: dec.rel_skew_ms,
                    final_log_odds_q8: dec.final_log_odds_q8,
                    repair_delay_ms: rep.repair_delay_ms,
                });
            }
            Outcome::Pending | Outcome::Ambiguous => {}
        }
    }

    pub fn to_json_pretty(&self) -> String {
        let mut out = String::with_capacity(2048);
        let _ = writeln!(out, "{{");
        let _ = writeln!(out, "  \"schema_version\": {},", self.schema_version);
        let _ = writeln!(out, "  \"param_hash\": \"0x{:08X}\",", self.param_hash);
        let _ = writeln!(out, "  \"boot_sessions\": {},", self.boot_sessions);
        if let Some(ep) = self.last_boot_epoch {
            let _ = writeln!(out, "  \"last_boot_epoch\": {},", ep);
        }
        match self.previous_profile {
            Some(prev) => {
                let _ = writeln!(
                    out,
                    "  \"previous_profile\": {{\"param_hash\": \"0x{:08X}\", \"boot_sessions\": {}, \"total_decisions\": {}, \"total_holds\": {}, \"total_misfires\": {}}},",
                    prev.param_hash,
                    prev.boot_sessions,
                    prev.total_decisions,
                    prev.total_holds,
                    prev.total_misfires,
                );
            }
            None => {
                let _ = writeln!(out, "  \"previous_profile\": null,");
            }
        }
        let _ = writeln!(out, "  \"slots\": [");
        for (i, s) in self.slots.iter().enumerate() {
            let comma = if i + 1 < self.slots.len() { "," } else { "" };
            let _ = writeln!(
                out,
                "    {{\"slot\": {}, \"name\": \"{}\", \"taps\": {}, \"holds\": {}, \"confirmed\": {}, \"false_tap\": {}, \"false_hold_shift\": {}, \"false_hold_undo\": {}, \"manual_mark\": {}, \"near_boundary\": {}}}{comma}",
                i,
                slot_name(i as u8),
                s.taps,
                s.holds,
                s.confirmed,
                s.false_tap,
                s.false_hold_shift,
                s.false_hold_undo,
                s.manual_mark,
                s.near_boundary,
            );
        }
        let _ = writeln!(out, "  ],");

        let mut pairs = self.pair_anomalies.clone();
        pairs.sort_by(|a, b| {
            b.total_misfires()
                .cmp(&a.total_misfires())
                .then_with(|| b.near_boundary.cmp(&a.near_boundary))
                .then_with(|| b.holds.cmp(&a.holds))
                .then_with(|| a.slot.cmp(&b.slot))
                .then_with(|| a.partner_code.cmp(&b.partner_code))
        });
        let _ = writeln!(out, "  \"pair_anomalies\": [");
        for (i, p) in pairs.iter().enumerate() {
            let comma = if i + 1 < pairs.len() { "," } else { "" };
            let _ = writeln!(
                out,
                "    {{\"slot\": {}, \"partner_code\": {}, \"partner_key\": \"{}\", \"holds\": {}, \"taps_with_partner\": {}, \"false_tap\": {}, \"false_hold_shift\": {}, \"false_hold_undo\": {}, \"manual_mark\": {}, \"near_boundary\": {}}}{comma}",
                p.slot,
                p.partner_code,
                evdev_key_name(p.partner_code),
                p.holds,
                p.taps_with_partner,
                p.false_tap,
                p.false_hold_shift,
                p.false_hold_undo,
                p.manual_mark,
                p.near_boundary,
            );
        }
        let _ = writeln!(out, "  ],");

        let _ = writeln!(out, "  \"recent_misfires\": [");
        for (i, m) in self.recent_misfires.iter().enumerate() {
            let comma = if i + 1 < self.recent_misfires.len() {
                ","
            } else {
                ""
            };
            let _ = writeln!(
                out,
                "    {{\"slot\": {}, \"partner_code\": {}, \"partner_key\": \"{}\", \"outcome\": \"{}\", \"decided_hold\": {}, \"dwell_ms\": {}, \"lag_ms\": {}, \"overlap_ms\": {}, \"pre_gap_ms\": {}, \"rel_skew_ms\": {}, \"final_log_odds_q8\": {}, \"repair_delay_ms\": {}}}{comma}",
                m.slot,
                m.partner_code,
                evdev_key_name(m.partner_code),
                outcome_str(m.outcome),
                m.decided_hold,
                m.dwell_ms,
                m.lag_ms,
                m.overlap_ms,
                m.pre_gap_ms,
                m.rel_skew_ms,
                m.final_log_odds_q8,
                m.repair_delay_ms,
            );
        }
        let _ = writeln!(out, "  ]");
        let _ = writeln!(out, "}}");
        out
    }

    pub fn from_json(input: &str) -> Result<Self, String> {
        let root = parse_json(input)?;
        let obj = root.as_object().ok_or("root JSON must be an object")?;
        let schema_version = obj_u64(obj, "schema_version")? as u32;
        if schema_version != STATS_SCHEMA_VERSION {
            return Err(format!("unsupported stats schema_version {schema_version}"));
        }
        let param_hash = parse_hex_u32(obj_str(obj, "param_hash")?)?;
        let boot_sessions = obj_u64(obj, "boot_sessions")?;
        let last_boot_epoch = obj_u64_opt(obj, "last_boot_epoch").map(|v| v as u16);

        let previous_profile = match obj_get(obj, "previous_profile") {
            Some(JsonVal::Null) | None => None,
            Some(v) => {
                let po = v
                    .as_object()
                    .ok_or("previous_profile must be object or null")?;
                Some(PreviousProfileSummary {
                    param_hash: parse_hex_u32(obj_str(po, "param_hash")?)?,
                    boot_sessions: obj_u64(po, "boot_sessions")?,
                    total_decisions: obj_u64(po, "total_decisions")?,
                    total_holds: obj_u64(po, "total_holds")?,
                    total_misfires: obj_u64(po, "total_misfires")?,
                })
            }
        };

        let mut slots = [SlotStats::default(); NUM_SLOTS];
        let slots_arr = obj_array(obj, "slots")?;
        for item in slots_arr {
            let so = item.as_object().ok_or("slot entry must be object")?;
            let idx = obj_u64(so, "slot")? as usize;
            if idx >= NUM_SLOTS {
                continue;
            }
            slots[idx] = SlotStats {
                taps: obj_u64(so, "taps")?,
                holds: obj_u64(so, "holds")?,
                confirmed: obj_u64(so, "confirmed")?,
                false_tap: obj_u64(so, "false_tap")?,
                false_hold_shift: obj_u64(so, "false_hold_shift")?,
                false_hold_undo: obj_u64(so, "false_hold_undo")?,
                manual_mark: obj_u64(so, "manual_mark")?,
                near_boundary: obj_u64(so, "near_boundary")?,
            };
        }

        let mut pair_anomalies = Vec::new();
        for item in obj_array(obj, "pair_anomalies")? {
            if pair_anomalies.len() >= MAX_PAIR_ANOMALIES {
                break;
            }
            let po = item.as_object().ok_or("pair entry must be object")?;
            let slot = obj_u64(po, "slot")? as u8;
            if slot as usize >= NUM_SLOTS {
                continue;
            }
            let partner_code = match obj_u64_opt(po, "partner_code") {
                Some(c) => c as u16,
                None => parse_evdev_key_name(obj_str(po, "partner_key")?),
            };
            pair_anomalies.push(PairStats {
                slot,
                partner_code,
                holds: obj_u64(po, "holds")?,
                taps_with_partner: obj_u64_opt(po, "taps_with_partner").unwrap_or(0),
                false_tap: obj_u64(po, "false_tap")?,
                false_hold_shift: obj_u64(po, "false_hold_shift")?,
                false_hold_undo: obj_u64(po, "false_hold_undo")?,
                manual_mark: obj_u64_opt(po, "manual_mark").unwrap_or(0),
                near_boundary: obj_u64(po, "near_boundary")?,
            });
        }

        let mut recent_misfires = Vec::new();
        for item in obj_array(obj, "recent_misfires")? {
            if recent_misfires.len() >= MAX_RECENT_MISFIRES {
                break;
            }
            let mo = item.as_object().ok_or("misfire entry must be object")?;
            let slot = obj_u64(mo, "slot")? as u8;
            if slot as usize >= NUM_SLOTS {
                continue;
            }
            let partner_code = match obj_u64_opt(mo, "partner_code") {
                Some(c) => c as u16,
                None => parse_evdev_key_name(obj_str(mo, "partner_key")?),
            };
            let outcome = parse_outcome_str(obj_str(mo, "outcome")?)
                .ok_or("invalid outcome in recent_misfires")?;
            recent_misfires.push(MisfireSample {
                slot,
                partner_code,
                outcome,
                decided_hold: obj_bool(mo, "decided_hold")?,
                dwell_ms: obj_u64(mo, "dwell_ms")? as u16,
                lag_ms: obj_u64(mo, "lag_ms")? as u16,
                overlap_ms: obj_u64(mo, "overlap_ms")? as u16,
                pre_gap_ms: obj_u64(mo, "pre_gap_ms")? as u16,
                rel_skew_ms: obj_i64(mo, "rel_skew_ms")? as i16,
                final_log_odds_q8: obj_i64(mo, "final_log_odds_q8")? as i16,
                repair_delay_ms: obj_u64(mo, "repair_delay_ms")? as u16,
            });
        }

        Ok(Self {
            schema_version,
            param_hash,
            boot_sessions,
            last_boot_epoch,
            previous_profile,
            slots,
            pair_anomalies,
            recent_misfires,
        })
    }

    pub fn format_report(&self) -> String {
        let mut out = String::with_capacity(1536);
        let total = self.total_decisions();
        let holds = self.total_holds();
        let misfires = self.total_misfires();
        let rate_pct = if total > 0 {
            (misfires as f64) * 100.0 / (total as f64)
        } else {
            0.0
        };
        let _ = writeln!(
            out,
            "HRM Calibration Summary | param_hash=0x{:08X} | sessions={} | decisions={} (holds={}, confirmed={}) | misfires={} ({:.3}%)",
            self.param_hash,
            self.boot_sessions,
            total,
            holds,
            self.total_confirmed(),
            misfires,
            rate_pct,
        );
        if let Some(prev) = self.previous_profile {
            let prev_pct = if prev.total_decisions > 0 {
                (prev.total_misfires as f64) * 100.0 / (prev.total_decisions as f64)
            } else {
                0.0
            };
            let _ = writeln!(
                out,
                "Previous profile        | param_hash=0x{:08X} | sessions={} | decisions={} (holds={}) | misfires={} ({:.3}%)",
                prev.param_hash,
                prev.boot_sessions,
                prev.total_decisions,
                prev.total_holds,
                prev.total_misfires,
                prev_pct,
            );
        }
        let _ = writeln!(
            out,
            "\nPer-slot breakdown:\n  Slot     Taps    Holds   Conf   FT   FHS  FHU  Mark  NearBnd"
        );
        for (i, s) in self.slots.iter().enumerate() {
            let _ = writeln!(
                out,
                "  {:<8} {:>6} {:>7} {:>6} {:>4} {:>4} {:>4} {:>5} {:>8}",
                slot_name(i as u8),
                s.taps,
                s.holds,
                s.confirmed,
                s.false_tap,
                s.false_hold_shift,
                s.false_hold_undo,
                s.manual_mark,
                s.near_boundary,
            );
        }

        let mut pairs: Vec<&PairStats> = self
            .pair_anomalies
            .iter()
            .filter(|p| p.total_misfires() > 0 || p.near_boundary > 0 || p.holds > 0)
            .collect();
        pairs.sort_by(|a, b| {
            b.total_misfires()
                .cmp(&a.total_misfires())
                .then_with(|| b.near_boundary.cmp(&a.near_boundary))
                .then_with(|| b.holds.cmp(&a.holds))
        });
        if !pairs.is_empty() {
            let _ = writeln!(
                out,
                "\nTop (slot, partner) pairs (holds / near-boundary / misfires):"
            );
            for p in pairs.iter().take(12) {
                let _ = writeln!(
                    out,
                    "  {:<8} + {:<14} holds={:<5} ft={:<3} fhs={:<3} fhu={:<3} near={:<3}",
                    slot_name(p.slot),
                    evdev_key_name(p.partner_code),
                    p.holds,
                    p.false_tap,
                    p.false_hold_shift,
                    p.false_hold_undo,
                    p.near_boundary,
                );
            }
        }

        if !self.recent_misfires.is_empty() {
            let _ = writeln!(
                out,
                "\nRecent repaired misfires (most recent last, max {}):",
                MAX_RECENT_MISFIRES
            );
            for m in &self.recent_misfires {
                let _ = writeln!(
                    out,
                    "  {:<8} + {:<14} {:<14} dec={} dwell={}ms lag={}ms ovl={}ms gap={}ms skew={:+}ms ell={:+.2} delay={}ms",
                    slot_name(m.slot),
                    evdev_key_name(m.partner_code),
                    outcome_str(m.outcome),
                    if m.decided_hold { "HOLD" } else { "TAP " },
                    m.dwell_ms,
                    m.lag_ms,
                    m.overlap_ms,
                    m.pre_gap_ms,
                    m.rel_skew_ms,
                    (m.final_log_odds_q8 as f64) / 256.0,
                    m.repair_delay_ms,
                );
            }
        }
        out
    }
}

/// Pure host-side aggregator for idle-flushed Corne Raw HID stats packets (`HRM_STAGE1_STATS_HID`).
pub struct CorneStatsSession {
    stats: Option<MisfireStats>,
    recent_decisions: [Option<(TelemetryDecision, u16)>; 16],
    recent_dec_head: usize,
    dirty: bool,
}

impl CorneStatsSession {
    pub fn from_persisted(loaded: Option<MisfireStats>) -> Self {
        Self {
            stats: loaded,
            recent_decisions: [None; 16],
            recent_dec_head: 0,
            dirty: false,
        }
    }

    pub fn stats(&self) -> Option<&MisfireStats> {
        self.stats.as_ref()
    }

    pub fn dirty(&self) -> bool {
        self.dirty
    }

    pub fn clear_dirty(&mut self) {
        self.dirty = false;
    }

    fn observe_epoch(&mut self, boot_epoch: u16, param_hash: u32) {
        if param_hash == 0 {
            return;
        }
        match &mut self.stats {
            None => {
                let mut s = MisfireStats::new(param_hash);
                s.boot_sessions = 1;
                s.last_boot_epoch = Some(boot_epoch);
                self.stats = Some(s);
                self.dirty = true;
            }
            Some(s) if s.param_hash != param_hash => {
                s.roll_for_new_params(param_hash);
                s.last_boot_epoch = Some(boot_epoch);
                self.recent_decisions = [None; 16];
                self.dirty = true;
            }
            Some(s) if s.last_boot_epoch != Some(boot_epoch) => {
                s.boot_sessions = s.boot_sessions.saturating_add(1);
                s.last_boot_epoch = Some(boot_epoch);
                self.recent_decisions = [None; 16];
                self.dirty = true;
            }
            Some(_) => {}
        }
    }

    pub fn ingest(&mut self, msg: &HidMessage) {
        match msg {
            HidMessage::Pong {
                boot_epoch,
                param_hash,
                ..
            } => {
                self.observe_epoch(*boot_epoch, *param_hash);
            }
            HidMessage::StatsSlotDelta(d) => {
                self.observe_epoch(d.boot_epoch, d.param_hash);
                if let Some(s) = &mut self.stats {
                    let mut changed = false;
                    for i in 0..NUM_SLOTS {
                        if d.taps_delta[i] > 0 {
                            s.slots[i].taps =
                                s.slots[i].taps.saturating_add(u64::from(d.taps_delta[i]));
                            changed = true;
                        }
                        if d.confirmed_delta[i] > 0 {
                            s.slots[i].confirmed = s.slots[i]
                                .confirmed
                                .saturating_add(u64::from(d.confirmed_delta[i]));
                            changed = true;
                        }
                    }
                    if changed {
                        self.dirty = true;
                    }
                }
            }
            HidMessage::Decision(dec) => {
                if self.stats.is_none() {
                    self.observe_epoch(dec.boot_epoch, CORNE_FITTED_HASH);
                }
                let partner_code = corne_pos_to_partner_code(dec.partner_pos);
                let near_boundary = (dec.flags & DEC_FLAG_NEAR_BOUNDARY) != 0;
                if let Some(s) = &mut self.stats {
                    s.record_decision(dec, partner_code, near_boundary);
                }
                self.recent_decisions[self.recent_dec_head] = Some((*dec, partner_code));
                self.recent_dec_head = (self.recent_dec_head + 1) % self.recent_decisions.len();
                self.dirty = true;
            }
            HidMessage::Repair(rep) => {
                let found = self
                    .recent_decisions
                    .iter()
                    .flatten()
                    .find(|(d, _)| d.boot_epoch == rep.boot_epoch && d.press_id == rep.press_id)
                    .copied();
                if let Some((dec, orig_partner)) = found {
                    let partner_code = rep
                        .partner_pos
                        .map_or(orig_partner, corne_pos_to_partner_code);
                    if let Some(s) = &mut self.stats {
                        s.record_repair(&dec, partner_code, rep);
                        self.dirty = true;
                    }
                }
            }
            HidMessage::RawEdge(_)
            | HidMessage::HostContext { .. }
            | HidMessage::AbConfig { .. }
            | HidMessage::Ping { .. } => {}
        }
    }
}

// --- Minimal zero-dependency, depth-bounded JSON parser ---

#[derive(Debug)]
enum JsonVal {
    Null,
    Bool(bool),
    Int(i64),
    Str(String),
    Array(Vec<JsonVal>),
    Object(Vec<(String, JsonVal)>),
}

impl JsonVal {
    fn as_object(&self) -> Option<&[(String, JsonVal)]> {
        match self {
            JsonVal::Object(m) => Some(m),
            _ => None,
        }
    }
}

struct JsonParser<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> JsonParser<'a> {
    fn new(s: &'a str) -> Self {
        Self {
            bytes: s.as_bytes(),
            pos: 0,
        }
    }

    fn skip_ws(&mut self) {
        while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_whitespace() {
            self.pos += 1;
        }
    }

    fn peek(&self) -> Option<u8> {
        self.bytes.get(self.pos).copied()
    }

    fn expect_byte(&mut self, expected: u8) -> Result<(), String> {
        self.skip_ws();
        match self.peek() {
            Some(b) if b == expected => {
                self.pos += 1;
                Ok(())
            }
            _ => Err(format!(
                "expected '{}' at byte {}",
                expected as char, self.pos
            )),
        }
    }

    fn parse_val(&mut self, depth: usize) -> Result<JsonVal, String> {
        if depth > 16 {
            return Err("JSON nesting depth exceeded".into());
        }
        self.skip_ws();
        match self.peek() {
            Some(b'{') => self.parse_object(depth + 1),
            Some(b'[') => self.parse_array(depth + 1),
            Some(b'"') => self.parse_string().map(JsonVal::Str),
            Some(b't') => {
                self.consume_lit(b"true")?;
                Ok(JsonVal::Bool(true))
            }
            Some(b'f') => {
                self.consume_lit(b"false")?;
                Ok(JsonVal::Bool(false))
            }
            Some(b'n') => {
                self.consume_lit(b"null")?;
                Ok(JsonVal::Null)
            }
            Some(b'-' | b'0'..=b'9') => self.parse_int().map(JsonVal::Int),
            _ => Err(format!("unexpected JSON token at byte {}", self.pos)),
        }
    }

    fn consume_lit(&mut self, lit: &[u8]) -> Result<(), String> {
        if self.bytes[self.pos..].starts_with(lit) {
            self.pos += lit.len();
            Ok(())
        } else {
            Err(format!("invalid JSON literal at byte {}", self.pos))
        }
    }

    fn parse_string(&mut self) -> Result<String, String> {
        self.expect_byte(b'"')?;
        let mut s = String::new();
        while self.pos < self.bytes.len() {
            let b = self.bytes[self.pos];
            self.pos += 1;
            match b {
                b'"' => return Ok(s),
                b'\\' => {
                    if self.pos >= self.bytes.len() {
                        return Err("unterminated escape in JSON string".into());
                    }
                    let esc = self.bytes[self.pos];
                    self.pos += 1;
                    match esc {
                        b'"' => s.push('"'),
                        b'\\' => s.push('\\'),
                        b'/' => s.push('/'),
                        b'n' => s.push('\n'),
                        b'r' => s.push('\r'),
                        b't' => s.push('\t'),
                        _ => return Err("unsupported JSON escape sequence".into()),
                    }
                }
                c if c.is_ascii() => s.push(c as char),
                _ => return Err("non-ASCII byte in stats JSON string".into()),
            }
        }
        Err("unterminated JSON string".into())
    }

    fn parse_int(&mut self) -> Result<i64, String> {
        let start = self.pos;
        if self.peek() == Some(b'-') {
            self.pos += 1;
        }
        let digits_start = self.pos;
        while matches!(self.peek(), Some(b'0'..=b'9')) {
            self.pos += 1;
        }
        if self.pos == digits_start {
            return Err(format!("invalid integer at byte {start}"));
        }
        let s = std::str::from_utf8(&self.bytes[start..self.pos])
            .map_err(|_| "invalid UTF-8 integer".to_string())?;
        s.parse::<i64>()
            .map_err(|_| format!("integer out of range at byte {start}"))
    }

    fn parse_array(&mut self, depth: usize) -> Result<JsonVal, String> {
        self.expect_byte(b'[')?;
        let mut items = Vec::new();
        self.skip_ws();
        if self.peek() == Some(b']') {
            self.pos += 1;
            return Ok(JsonVal::Array(items));
        }
        loop {
            items.push(self.parse_val(depth)?);
            self.skip_ws();
            match self.peek() {
                Some(b',') => self.pos += 1,
                Some(b']') => {
                    self.pos += 1;
                    return Ok(JsonVal::Array(items));
                }
                _ => return Err(format!("expected ',' or ']' at byte {}", self.pos)),
            }
        }
    }

    fn parse_object(&mut self, depth: usize) -> Result<JsonVal, String> {
        self.expect_byte(b'{')?;
        let mut pairs = Vec::new();
        self.skip_ws();
        if self.peek() == Some(b'}') {
            self.pos += 1;
            return Ok(JsonVal::Object(pairs));
        }
        loop {
            self.skip_ws();
            let key = self.parse_string()?;
            self.expect_byte(b':')?;
            let val = self.parse_val(depth)?;
            pairs.push((key, val));
            self.skip_ws();
            match self.peek() {
                Some(b',') => self.pos += 1,
                Some(b'}') => {
                    self.pos += 1;
                    return Ok(JsonVal::Object(pairs));
                }
                _ => return Err(format!("expected ',' or '}}' at byte {}", self.pos)),
            }
        }
    }
}

fn parse_json(s: &str) -> Result<JsonVal, String> {
    let mut p = JsonParser::new(s);
    let v = p.parse_val(0)?;
    p.skip_ws();
    if p.pos != p.bytes.len() {
        return Err(format!("trailing JSON bytes at offset {}", p.pos));
    }
    Ok(v)
}

fn obj_get<'a>(obj: &'a [(String, JsonVal)], key: &str) -> Option<&'a JsonVal> {
    obj.iter().find_map(|(k, v)| (k == key).then_some(v))
}

fn obj_str<'a>(obj: &'a [(String, JsonVal)], key: &str) -> Result<&'a str, String> {
    match obj_get(obj, key) {
        Some(JsonVal::Str(s)) => Ok(s.as_str()),
        _ => Err(format!("missing or non-string field '{key}'")),
    }
}

fn obj_i64(obj: &[(String, JsonVal)], key: &str) -> Result<i64, String> {
    match obj_get(obj, key) {
        Some(JsonVal::Int(n)) => Ok(*n),
        _ => Err(format!("missing or non-integer field '{key}'")),
    }
}

fn obj_u64(obj: &[(String, JsonVal)], key: &str) -> Result<u64, String> {
    let v = obj_i64(obj, key)?;
    u64::try_from(v).map_err(|_| format!("negative integer in unsigned field '{key}'"))
}

fn obj_u64_opt(obj: &[(String, JsonVal)], key: &str) -> Option<u64> {
    match obj_get(obj, key) {
        Some(JsonVal::Int(n)) => u64::try_from(*n).ok(),
        _ => None,
    }
}

fn obj_bool(obj: &[(String, JsonVal)], key: &str) -> Result<bool, String> {
    match obj_get(obj, key) {
        Some(JsonVal::Bool(b)) => Ok(*b),
        _ => Err(format!("missing or non-bool field '{key}'")),
    }
}

fn obj_array<'a>(obj: &'a [(String, JsonVal)], key: &str) -> Result<&'a [JsonVal], String> {
    match obj_get(obj, key) {
        Some(JsonVal::Array(a)) => Ok(a.as_slice()),
        _ => Err(format!("missing or non-array field '{key}'")),
    }
}

fn parse_hex_u32(s: &str) -> Result<u32, String> {
    let hex = s
        .strip_prefix("0x")
        .or_else(|| s.strip_prefix("0X"))
        .unwrap_or(s);
    u32::from_str_radix(hex, 16).map_err(|_| format!("invalid hex u32 '{s}'"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::corne::{NUM_POS, POS_D, POS_F, POS_I, POS_J, SLOT_D, SLOT_F, SLOT_J};
    use crate::wire::{StatsSlotDelta, TelemetryDecision, TelemetryRepair};

    #[test]
    fn corne_partner_codes_round_trip_all_46_positions() {
        for pos in 0..NUM_POS as u8 {
            let code = corne_pos_to_partner_code(pos);
            let name = evdev_key_name(code);
            let parsed = parse_evdev_key_name(&name);
            assert_eq!(parsed, code, "pos {pos} ({name}) failed round-trip");
            if pos == POS_OTHER {
                assert_eq!(code, 0);
                assert_eq!(name, "NONE");
            } else {
                assert_ne!(code, 0, "pos {pos} must map to non-zero partner code");
            }
        }
    }

    #[test]
    fn corne_stats_session_matches_parity_and_rolls_profiles() {
        let mut sess = CorneStatsSession::from_persisted(None);
        assert!(sess.stats().is_none());
        assert!(!sess.dirty());

        // Handshake Pong initializes profile and increments boot_sessions once per boot_epoch.
        sess.ingest(&HidMessage::Pong {
            nonce: 1,
            abi_version: 2,
            boot_epoch: 4,
            param_hash: CORNE_FITTED_HASH,
            capture_rem_s: 0,
        });
        // Same boot_epoch should not double-count.
        sess.ingest(&HidMessage::Pong {
            nonce: 2,
            abi_version: 2,
            boot_epoch: 4,
            param_hash: CORNE_FITTED_HASH,
            capture_rem_s: 0,
        });
        assert_eq!(sess.stats().unwrap().boot_sessions, 1);

        // Clean taps + confirmed via StatsSlotDelta produce zero pair_anomalies.
        let mut taps = [0u8; 8];
        let mut conf = [0u8; 8];
        taps[SLOT_J as usize] = 12;
        conf[SLOT_J as usize] = 10;
        sess.ingest(&HidMessage::StatsSlotDelta(StatsSlotDelta {
            boot_epoch: 4,
            param_hash: CORNE_FITTED_HASH,
            taps_delta: taps,
            confirmed_delta: conf,
        }));
        assert!(sess.stats().unwrap().pair_anomalies.is_empty());
        assert_eq!(sess.stats().unwrap().slots[SLOT_J as usize].taps, 12);
        assert_eq!(sess.stats().unwrap().slots[SLOT_J as usize].confirmed, 10);

        // Hold decision + near-boundary tap decision + promoted FalseTap with early-tap partner.
        sess.ingest(&HidMessage::Decision(TelemetryDecision {
            press_id: 100,
            boot_epoch: 4,
            arm_id: 1,
            hrm_slot: SLOT_F,
            partner_pos: POS_I,
            prev_pos: POS_OTHER,
            flags: DEC_FLAG_HOLD,
            host_ctx: 0,
            decision_latency_ms: 95,
            dwell_ms: 140,
            pre_gap_ms: 420,
            lag_ms: 30,
            overlap_ms: 80,
            rel_skew_ms: 20,
            ewma_iki_ms: 90,
            final_log_odds_q8: 400,
            outcome: Outcome::Pending,
        }));
        sess.ingest(&HidMessage::Decision(TelemetryDecision {
            press_id: 101,
            boot_epoch: 4,
            arm_id: 1,
            hrm_slot: SLOT_D,
            partner_pos: POS_OTHER,
            prev_pos: POS_OTHER,
            flags: 0,
            host_ctx: 0,
            decision_latency_ms: 40,
            dwell_ms: 60,
            pre_gap_ms: 90,
            lag_ms: 0,
            overlap_ms: 0,
            rel_skew_ms: 0,
            ewma_iki_ms: 90,
            final_log_odds_q8: -320,
            outcome: Outcome::Pending,
        }));
        sess.ingest(&HidMessage::Repair(TelemetryRepair {
            press_id: 101,
            boot_epoch: 4,
            outcome: Outcome::FalseTap,
            repair_delay_ms: 520,
            partner_pos: Some(POS_F),
        }));

        let st = sess.stats().unwrap();
        assert_eq!(st.slots[SLOT_F as usize].holds, 1);
        assert_eq!(st.slots[SLOT_D as usize].taps, 1);
        assert_eq!(st.slots[SLOT_D as usize].false_tap, 1);
        assert_eq!(st.recent_misfires.len(), 1);
        assert_eq!(st.recent_misfires[0].slot, SLOT_D);
        assert_eq!(st.recent_misfires[0].partner_code, evkey::KEY_F);
        assert_eq!(st.recent_misfires[0].outcome, Outcome::FalseTap);

        // JSON round-trip preserves canonical serialized output, counters, and last_boot_epoch.
        let json = st.to_json_pretty();
        let parsed = MisfireStats::from_json(&json).unwrap();
        assert_eq!(parsed.to_json_pretty(), json);
        assert_eq!(parsed.slots, st.slots);
        assert_eq!(parsed.recent_misfires, st.recent_misfires);
        assert_eq!(parsed.last_boot_epoch, Some(4));

        // Simulated service restart with same hardware boot_epoch must not inflate boot_sessions.
        let mut restarted = CorneStatsSession::from_persisted(Some(parsed));
        restarted.ingest(&HidMessage::Pong {
            nonce: 9,
            abi_version: 2,
            boot_epoch: 4,
            param_hash: CORNE_FITTED_HASH,
            capture_rem_s: 0,
        });
        assert_eq!(restarted.stats().unwrap().boot_sessions, 1);
        assert!(!restarted.dirty());

        // New boot_epoch increments sessions; new param_hash archives previous_profile.
        sess.ingest(&HidMessage::Pong {
            nonce: 3,
            abi_version: 2,
            boot_epoch: 5,
            param_hash: CORNE_FITTED_HASH,
            capture_rem_s: 0,
        });
        assert_eq!(sess.stats().unwrap().boot_sessions, 2);
        sess.ingest(&HidMessage::Pong {
            nonce: 4,
            abi_version: 2,
            boot_epoch: 6,
            param_hash: 0xDEAD_BEEF,
            capture_rem_s: 0,
        });
        let rolled = sess.stats().unwrap();
        assert_eq!(rolled.param_hash, 0xDEAD_BEEF);
        assert_eq!(rolled.boot_sessions, 1);
        let prev = rolled.previous_profile.unwrap();
        assert_eq!(prev.param_hash, CORNE_FITTED_HASH);
        assert_eq!(prev.boot_sessions, 2);
        assert_eq!(prev.total_decisions, 14);
        assert_eq!(prev.total_holds, 1);
        assert_eq!(prev.total_misfires, 1);
        let _ = POS_D;
        let _ = POS_J;
    }
}
