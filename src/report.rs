//! Corne rev4.1 action and HID report renderer matching `corne/keymap.c`:
//!   - Layer 0: Letters, punctuation, dedicated outer `LSFT`, distinct `MO(1/2/3)` switches,
//!     and dual refcounted Enter (`POS_L_ENT`, `POS_R_ENT`).
//!   - Layer 1 (`L_MO1` or `R_MO1` held): `U/I/O -> 1/2/3`, `J/K/L -> 4/5/6`, `M/,/. -> 7/8/9`, `R_MO1/SPC -> ...`.
//!   - Layer 4 (`A` held): `H/J/K/L -> Left/Down/Up/Right`, `D -> LCTL`, `F -> LSFT`, `; -> LALT`,
//!     `Y/U/I/O -> Home/PgUp/PgDn/End`.
//!   - `A + S` dual-hold: suppresses `RGUI` completely; `H -> Ctrl+Shift+Tab`, `L -> Ctrl+Tab`,
//!     `J -> Ctrl+Down`, `K -> Ctrl+Up`; releasing `S` restores Layer 4 arrows, releasing `A` restores `RGUI`.
//!   - Key override: `Shift + Backspace` -> `Delete`.
//!   - Never emits `MOD_LGUI` (`SUPER_L`).

use crate::corne::*;
use crate::kernel::{EmitEvent, EmitKind};

pub const MOD_LCTL: u8 = 1 << 0;
pub const MOD_LSFT: u8 = 1 << 1;
pub const MOD_LALT: u8 = 1 << 2;
pub const MOD_LGUI: u8 = 1 << 3;
pub const MOD_RCTL: u8 = 1 << 4;
pub const MOD_RSFT: u8 = 1 << 5;
pub const MOD_RALT: u8 = 1 << 6;
pub const MOD_RGUI: u8 = 1 << 7;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum HidKey {
    Letter(u8), // 0..25 -> A..Z
    Spc,
    Ent,
    Bspc,
    Del,
    Tab,
    Esc,
    Scln,
    Quot,
    Comm,
    Dot,
    Slsh,
    Left,
    Down,
    Up,
    Right,
    Home,
    PgUp,
    PgDn,
    End,
    Num0,
    Num1,
    Num2,
    Num3,
    Num4,
    Num5,
    Num6,
    Num7,
    Num8,
    Num9,
    Other,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HidStroke {
    pub key: HidKey,
    pub mods: u8,
    pub press_id: u32,
    pub time_ms: u32,
}

#[derive(Debug, Clone)]
pub struct CorneReportRenderer {
    pub layer4_held: bool,
    pub nav_s_held: bool,
    pub rgui_l_held: bool,
    pub active_mo_mask: u8,
    pub mods: u8,
    /// Per-physical-switch active rendered key (for clean refcounted releases of dual Enter etc.)
    pos_active_key: [Option<HidKey>; NUM_POS],
    /// Per-physical-switch active plain modifier bit (e.g., outer LSFT or Layer-4 D/F/; so
    /// releasing A before D/F/; still cleanly releases the modifier!)
    pos_active_mod: [u8; NUM_POS],
    ent_refcount: u8,
    pub strokes: Vec<HidStroke>,
    pub mod_reports: Vec<u8>,
}

impl Default for CorneReportRenderer {
    fn default() -> Self {
        Self::new()
    }
}

impl CorneReportRenderer {
    pub fn new() -> Self {
        Self {
            layer4_held: false,
            nav_s_held: false,
            rgui_l_held: false,
            active_mo_mask: 0,
            mods: 0,
            pos_active_key: [None; NUM_POS],
            pos_active_mod: [0; NUM_POS],
            ent_refcount: 0,
            strokes: Vec::new(),
            mod_reports: Vec::new(),
        }
    }

    fn mo1_active(&self) -> bool {
        (self.active_mo_mask & ((1 << 0) | (1 << 1))) != 0
    }

    fn sync_rgui(&mut self) {
        let want_rgui = (self.nav_s_held && !self.layer4_held) || self.rgui_l_held;
        let next = if want_rgui {
            self.mods | MOD_RGUI
        } else {
            self.mods & !MOD_RGUI
        };
        if next != self.mods {
            self.mods = next;
            self.mod_reports.push(self.mods);
        }
    }

    fn resolve_layer_key(&self, pos_id: u8) -> Option<HidKey> {
        if self.mo1_active() {
            return match pos_id {
                POS_U => Some(HidKey::Num1),
                POS_I => Some(HidKey::Num2),
                POS_O => Some(HidKey::Num3),
                POS_J => Some(HidKey::Num4),
                POS_K => Some(HidKey::Num5),
                POS_L => Some(HidKey::Num6),
                POS_M => Some(HidKey::Num7),
                POS_COMM => Some(HidKey::Num8),
                POS_DOT => Some(HidKey::Num9),
                POS_H => Some(HidKey::Scln),
                POS_BSPC => Some(HidKey::Bspc),
                POS_R_ENT => Some(HidKey::Ent),
                _ => Some(HidKey::Other),
            };
        }
        if self.layer4_held {
            return match pos_id {
                POS_H => Some(HidKey::Left),
                POS_J => Some(HidKey::Down),
                POS_K => Some(HidKey::Up),
                POS_L => Some(HidKey::Right),
                POS_Y => Some(HidKey::Home),
                POS_U => Some(HidKey::PgUp),
                POS_I => Some(HidKey::PgDn),
                POS_O => Some(HidKey::End),
                POS_BSPC => Some(HidKey::Bspc),
                POS_TAB => Some(HidKey::Tab),
                POS_ESC => Some(HidKey::Esc),
                POS_L_ENT | POS_R_ENT => Some(HidKey::Ent),
                POS_SPC => Some(HidKey::Spc),
                _ => None,
            };
        }
        Some(match pos_id {
            0..=25 => HidKey::Letter(pos_id),
            POS_SPC => HidKey::Spc,
            POS_L_ENT | POS_R_ENT => HidKey::Ent,
            POS_BSPC => HidKey::Bspc,
            POS_TAB => HidKey::Tab,
            POS_ESC => HidKey::Esc,
            POS_SCLN => HidKey::Scln,
            POS_QUOT => HidKey::Quot,
            POS_COMM => HidKey::Comm,
            POS_DOT => HidKey::Dot,
            POS_SLSH => HidKey::Slsh,
            _ => HidKey::Other,
        })
    }

    pub fn apply(&mut self, ev: &EmitEvent) {
        match ev.kind {
            EmitKind::HoldDown => match ev.hrm_slot {
                SLOT_A => {
                    self.layer4_held = true;
                    self.sync_rgui();
                }
                SLOT_S => {
                    self.nav_s_held = true;
                    self.sync_rgui();
                }
                SLOT_L => {
                    self.rgui_l_held = true;
                    self.sync_rgui();
                }
                SLOT_D => {
                    self.mods |= MOD_LCTL;
                    self.mod_reports.push(self.mods);
                }
                SLOT_F => {
                    self.mods |= MOD_LSFT;
                    self.mod_reports.push(self.mods);
                }
                SLOT_J => {
                    self.mods |= MOD_RSFT;
                    self.mod_reports.push(self.mods);
                }
                SLOT_K => {
                    self.mods |= MOD_RCTL;
                    self.mod_reports.push(self.mods);
                }
                SLOT_SCLN => {
                    self.mods |= MOD_LALT;
                    self.mod_reports.push(self.mods);
                }
                _ => {}
            },
            EmitKind::HoldUp => match ev.hrm_slot {
                SLOT_A => {
                    self.layer4_held = false;
                    self.sync_rgui();
                }
                SLOT_S => {
                    self.nav_s_held = false;
                    self.sync_rgui();
                }
                SLOT_L => {
                    self.rgui_l_held = false;
                    self.sync_rgui();
                }
                SLOT_D => {
                    self.mods &= !MOD_LCTL;
                    self.mod_reports.push(self.mods);
                }
                SLOT_F => {
                    self.mods &= !MOD_LSFT;
                    self.mod_reports.push(self.mods);
                }
                SLOT_J => {
                    self.mods &= !MOD_RSFT;
                    self.mod_reports.push(self.mods);
                }
                SLOT_K => {
                    self.mods &= !MOD_RCTL;
                    self.mod_reports.push(self.mods);
                }
                SLOT_SCLN => {
                    self.mods &= !MOD_LALT;
                    self.mod_reports.push(self.mods);
                }
                _ => {}
            },
            EmitKind::TapDown | EmitKind::SpecTapDown => {
                // Physical MO(1/2/3) switches
                if let Some(bit) = pos_mo_switch_bit(ev.pos_id) {
                    self.active_mo_mask |= 1 << bit;
                    return;
                }
                // Dedicated outer Shift switch
                if ev.pos_id == POS_LSFT {
                    self.mods |= MOD_LSFT;
                    self.pos_active_mod[ev.pos_id as usize] = MOD_LSFT;
                    self.mod_reports.push(self.mods);
                    return;
                }
                // Layer 4 plain D/F/; act as instant LCTL/LSFT/LALT
                if self.layer4_held && !self.mo1_active() {
                    let plain_mod = match ev.pos_id {
                        POS_D => MOD_LCTL,
                        POS_F => MOD_LSFT,
                        POS_SCLN => MOD_LALT,
                        _ => 0,
                    };
                    if plain_mod != 0 {
                        self.mods |= plain_mod;
                        self.pos_active_mod[ev.pos_id as usize] = plain_mod;
                        self.mod_reports.push(self.mods);
                        return;
                    }
                }
                // Live corne/keymap.c:177-197: A+S dual-hold intercepts arrows into Tab/workspace shortcuts!
                if self.layer4_held && self.nav_s_held && !self.mo1_active() {
                    let shortcut = match ev.pos_id {
                        POS_H => Some((HidKey::Tab, MOD_LCTL | MOD_LSFT)),
                        POS_L => Some((HidKey::Tab, MOD_LCTL)),
                        POS_J => Some((HidKey::Down, MOD_LCTL)),
                        POS_K => Some((HidKey::Up, MOD_LCTL)),
                        _ => None,
                    };
                    if let Some((k, m)) = shortcut {
                        self.strokes.push(HidStroke {
                            key: k,
                            mods: m,
                            press_id: ev.press_id,
                            time_ms: ev.time_ms,
                        });
                        return;
                    }
                }

                let Some(mut key) = self.resolve_layer_key(ev.pos_id) else {
                    return;
                };
                let mut stroke_mods = self.mods;

                if key == HidKey::Bspc && (stroke_mods & (MOD_LSFT | MOD_RSFT)) != 0 {
                    key = HidKey::Del;
                    stroke_mods &= !(MOD_LSFT | MOD_RSFT);
                }

                if key == HidKey::Ent {
                    self.ent_refcount = self.ent_refcount.saturating_add(1);
                }
                if (ev.pos_id as usize) < NUM_POS {
                    self.pos_active_key[ev.pos_id as usize] = Some(key);
                }
                self.strokes.push(HidStroke {
                    key,
                    mods: stroke_mods,
                    press_id: ev.press_id,
                    time_ms: ev.time_ms,
                });
            }
            EmitKind::TapUp => {
                if let Some(bit) = pos_mo_switch_bit(ev.pos_id) {
                    self.active_mo_mask &= !(1 << bit);
                    return;
                }
                if (ev.pos_id as usize) < NUM_POS {
                    let pm = self.pos_active_mod[ev.pos_id as usize];
                    if pm != 0 {
                        self.pos_active_mod[ev.pos_id as usize] = 0;
                        self.mods &= !pm;
                        self.mod_reports.push(self.mods);
                        return;
                    }
                    if let Some(k) = self.pos_active_key[ev.pos_id as usize].take()
                        && k == HidKey::Ent
                    {
                        self.ent_refcount = self.ent_refcount.saturating_sub(1);
                    }
                }
            }
            EmitKind::RollbackBspc => {
                self.strokes.push(HidStroke {
                    key: HidKey::Bspc,
                    mods: 0,
                    press_id: 0,
                    time_ms: ev.time_ms,
                });
            }
        }
    }

    pub fn ever_emitted_lgui(&self) -> bool {
        self.mod_reports.iter().any(|&m| (m & MOD_LGUI) != 0)
            || self.strokes.iter().any(|s| (s.mods & MOD_LGUI) != 0)
    }

    pub fn enter_refcount(&self) -> u8 {
        self.ent_refcount
    }
}
