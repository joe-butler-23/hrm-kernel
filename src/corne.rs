//! Physical switch topology for Corne rev4.1 (`LAYOUT_split_3x6_3_ex2`, live `corne/keymap.c`).
//!
//! ALL 46 physical switches on the Corne rev4.1 have a strictly unique 1-to-1 `pos_id` in `0..45`:
//!   - `0..25`: A..Z
//!   - `26..37`: SPC, L_ENT, BSPC, TAB, ESC, SCLN, QUOT, COMM, DOT, SLSH, LSFT, R_ENT
//!   - `38..44`: L_MO1, R_MO1, L_MO2, R_MO2_HOME, R_MO2_THM, L_MO3, R_MO3 (all 7 MO switches distinct!)
//!   - `45`: L_INNER_TOP (`POS_OTHER`, bound to `KC_NO` across all 5 layers of live `keymap.c`)
//!
//! Layer-aware slot mapping matches live `corne/keymap.c`:
//!   - Layer 0: 8 home-row mod-taps (`A=LT(4), S=RGUI, D=LCTL, F=LSFT, J=RSFT, K=RCTL, L=RGUI, ;=LALT`)
//!   - Layer 4 (`A` held): ONLY `S` remains `RGUI_T(KC_S)`; `D/F/;` are plain instant modifiers and
//!     `H/J/K/L` are plain instant arrows (auto-repeat at 0ms, NEVER mod-tap!).
//!   - Layers 1, 2, 3 (`MO(1/2/3)` held): ZERO home-row mod-taps (`J/K/L` = `4/5/6` on Layer 1, etc.).

pub const NUM_SLOTS: usize = 8;
pub const NUM_POS: usize = 46;
pub const NUM_FINGERS: usize = 4;
pub const NUM_FLOW_CLASSES: usize = 2;
pub const SURVIVAL_BINS: usize = 16;
pub const NUM_REGIMES: usize = 6;
pub const NUM_DP_CLASSES: usize = 6; // Shift, Nav4/Alt, SuperStd, CtrlStd, SuperHigh, CtrlHigh
pub const NUM_DP_PHASES: usize = 3; // 0=Lone, 1=PartnerDown, 2=PartnerReleased
pub const SLOT_NONE: u8 = 0xFF;

pub const POS_A: u8 = 0;
pub const POS_B: u8 = 1;
pub const POS_C: u8 = 2;
pub const POS_D: u8 = 3;
pub const POS_E: u8 = 4;
pub const POS_F: u8 = 5;
pub const POS_G: u8 = 6;
pub const POS_H: u8 = 7;
pub const POS_I: u8 = 8;
pub const POS_J: u8 = 9;
pub const POS_K: u8 = 10;
pub const POS_L: u8 = 11;
pub const POS_M: u8 = 12;
pub const POS_N: u8 = 13;
pub const POS_O: u8 = 14;
pub const POS_P: u8 = 15;
pub const POS_Q: u8 = 16;
pub const POS_R: u8 = 17;
pub const POS_S: u8 = 18;
pub const POS_T: u8 = 19;
pub const POS_U: u8 = 20;
pub const POS_V: u8 = 21;
pub const POS_W: u8 = 22;
pub const POS_X: u8 = 23;
pub const POS_Y: u8 = 24;
pub const POS_Z: u8 = 25;

pub const POS_SPC: u8 = 26;
pub const POS_L_ENT: u8 = 27;
pub const POS_BSPC: u8 = 28;
pub const POS_TAB: u8 = 29;
pub const POS_ESC: u8 = 30;
pub const POS_SCLN: u8 = 31;
pub const POS_QUOT: u8 = 32;
pub const POS_COMM: u8 = 33;
pub const POS_DOT: u8 = 34;
pub const POS_SLSH: u8 = 35;
pub const POS_LSFT: u8 = 36;
pub const POS_R_ENT: u8 = 37;

pub const POS_L_MO1: u8 = 38;
pub const POS_R_MO1: u8 = 39;
pub const POS_L_MO2: u8 = 40;
pub const POS_R_MO2_HOME: u8 = 41;
pub const POS_R_MO2_THM: u8 = 42;
pub const POS_L_MO3: u8 = 43;
pub const POS_R_MO3: u8 = 44;
pub const POS_OTHER: u8 = 45; // Left inner top (`KC_NO` on all 5 layers)

pub const SLOT_A: u8 = 0;
pub const SLOT_S: u8 = 1;
pub const SLOT_D: u8 = 2;
pub const SLOT_F: u8 = 3;
pub const SLOT_J: u8 = 4;
pub const SLOT_K: u8 = 5;
pub const SLOT_L: u8 = 6;
pub const SLOT_SCLN: u8 = 7;

pub const LAYER_BIT_1: u8 = 1 << 1;
pub const LAYER_BIT_2: u8 = 1 << 2;
pub const LAYER_BIT_3: u8 = 1 << 3;
pub const LAYER_BIT_4: u8 = 1 << 4;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Hand {
    Neutral = 0,
    Left = 1,
    Right = 2,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum HoldAction {
    None = 0,
    Layer4 = 1,
    RGui = 2,
    LCtl = 3,
    LSft = 4,
    RSft = 5,
    RCtl = 6,
    LAlt = 7,
}

pub const fn pos_to_slot(pos_id: u8) -> u8 {
    match pos_id {
        POS_A => SLOT_A,
        POS_S => SLOT_S,
        POS_D => SLOT_D,
        POS_F => SLOT_F,
        POS_J => SLOT_J,
        POS_K => SLOT_K,
        POS_L => SLOT_L,
        POS_SCLN => SLOT_SCLN,
        _ => SLOT_NONE,
    }
}

/// Exact layer-aware HRM slot lookup matching live `corne/keymap.c`:
///   - Layers 1/2/3 (`MO(1/2/3)` held): ZERO tap-hold slots on home row.
///   - Layer 4 (`A` held): ONLY `S` (`RGUI_T(KC_S)`) remains tap-hold; `D/F/;` are plain mods,
///     `J/K/L` are plain arrows (`KC_DOWN/UP/RIGHT`).
///   - Layer 0: all 8 home-row slots active.
pub const fn pos_to_slot_on_layer(pos_id: u8, layer_mask: u8) -> u8 {
    if (layer_mask & (LAYER_BIT_1 | LAYER_BIT_2 | LAYER_BIT_3)) != 0 {
        return SLOT_NONE;
    }
    if (layer_mask & LAYER_BIT_4) != 0 {
        return if pos_id == POS_S { SLOT_S } else { SLOT_NONE };
    }
    pos_to_slot(pos_id)
}

/// Bit index (0..6) inside `active_mo_mask` if `pos_id` is one of the 7 physical `MO` switches.
pub const fn pos_mo_switch_bit(pos_id: u8) -> Option<u8> {
    match pos_id {
        POS_L_MO1 => Some(0),
        POS_R_MO1 => Some(1),
        POS_L_MO2 => Some(2),
        POS_R_MO2_HOME => Some(3),
        POS_R_MO2_THM => Some(4),
        POS_L_MO3 => Some(5),
        POS_R_MO3 => Some(6),
        _ => None,
    }
}

/// Derive active layer bitmask from the 7 physical `MO` switch bits + `active_holds_mask` (`SLOT_A`).
pub const fn compute_layer_mask(active_mo_mask: u8, active_holds_mask: u8) -> u8 {
    let mut lm = 0u8;
    if (active_mo_mask & ((1 << 0) | (1 << 1))) != 0 {
        lm |= LAYER_BIT_1;
    }
    if (active_mo_mask & ((1 << 2) | (1 << 3) | (1 << 4))) != 0 {
        lm |= LAYER_BIT_2;
    }
    if (active_mo_mask & ((1 << 5) | (1 << 6))) != 0 {
        lm |= LAYER_BIT_3;
    }
    if (active_holds_mask & (1 << SLOT_A)) != 0 {
        lm |= LAYER_BIT_4;
    }
    lm
}

pub const fn slot_to_pos(slot: u8) -> u8 {
    match slot {
        SLOT_A => POS_A,
        SLOT_S => POS_S,
        SLOT_D => POS_D,
        SLOT_F => POS_F,
        SLOT_J => POS_J,
        SLOT_K => POS_K,
        SLOT_L => POS_L,
        SLOT_SCLN => POS_SCLN,
        _ => POS_OTHER,
    }
}

pub const fn pos_hand(pos_id: u8) -> Hand {
    match pos_id {
        POS_Q | POS_W | POS_E | POS_R | POS_T | POS_A | POS_S | POS_D | POS_F | POS_G | POS_Z
        | POS_X | POS_C | POS_V | POS_B | POS_TAB | POS_ESC | POS_LSFT | POS_L_ENT => Hand::Left,
        POS_Y | POS_U | POS_I | POS_O | POS_P | POS_H | POS_J | POS_K | POS_L | POS_N | POS_M
        | POS_BSPC | POS_SCLN | POS_QUOT | POS_COMM | POS_DOT | POS_SLSH | POS_SPC | POS_R_ENT => {
            Hand::Right
        }
        _ => Hand::Neutral,
    }
}

pub const fn slot_finger(slot: u8) -> usize {
    match slot {
        SLOT_A | SLOT_SCLN => 0,
        SLOT_S | SLOT_L => 1,
        SLOT_D | SLOT_K => 2,
        SLOT_F | SLOT_J => 3,
        _ => 0,
    }
}

pub const fn slot_action(slot: u8) -> HoldAction {
    match slot {
        SLOT_A => HoldAction::Layer4,
        SLOT_S => HoldAction::RGui,
        SLOT_D => HoldAction::LCtl,
        SLOT_F => HoldAction::LSft,
        SLOT_J => HoldAction::RSft,
        SLOT_K => HoldAction::RCtl,
        SLOT_L => HoldAction::RGui,
        SLOT_SCLN => HoldAction::LAlt,
        _ => HoldAction::None,
    }
}

/// Exact DP loss-ratio class matching the kernel's actual `(L_HT(slot, partner), L_TH(slot))`:
///   0 = Shift (1.5 / 1.2)
///   1 = Nav4/Alt (8.0 / 2.0)
///   2 = Super-Std (12.0 / 2.0)
///   3 = Ctrl-Std (14.0 / 2.0)
///   4 = Super-High (25.0 / 2.0: S/L + U/Q/C)
///   5 = Ctrl-High (35.0 / 2.0: D/K + W/Q/C)
pub const fn dp_class_for_slot_partner(slot: u8, partner_pos: u8) -> usize {
    match slot {
        SLOT_F | SLOT_J => 0,
        SLOT_A | SLOT_SCLN => 1,
        SLOT_S | SLOT_L => match partner_pos {
            POS_U | POS_Q | POS_C => 4,
            _ => 2,
        },
        SLOT_D | SLOT_K => match partner_pos {
            POS_W | POS_Q | POS_C => 5,
            _ => 3,
        },
        _ => 1,
    }
}

pub const fn is_alpha_pos(pos_id: u8) -> bool {
    pos_id <= POS_Z
}

pub const fn is_flow_pos(pos_id: u8) -> bool {
    pos_id <= POS_Z
        || matches!(
            pos_id,
            POS_SPC | POS_DOT | POS_COMM | POS_SCLN | POS_SLSH | POS_QUOT
        )
}

pub const fn is_shift_slot(slot: u8) -> bool {
    slot == SLOT_F || slot == SLOT_J
}

pub fn pos_name(pos_id: u8) -> &'static str {
    const NAMES: [&str; NUM_POS] = [
        "A", "B", "C", "D", "E", "F", "G", "H", "I", "J", "K", "L", "M", "N", "O", "P", "Q", "R",
        "S", "T", "U", "V", "W", "X", "Y", "Z", "SPC", "L_ENT", "BSPC", "TAB", "ESC", ";", "'",
        ",", ".", "/", "LSFT", "R_ENT", "L_MO1", "R_MO1", "L_MO2", "R_MO2_H", "R_MO2_T", "L_MO3",
        "R_MO3", "OTHER",
    ];
    NAMES.get(pos_id as usize).copied().unwrap_or("OTHER")
}

pub fn slot_name(slot: u8) -> &'static str {
    match slot {
        SLOT_A => "A(Nav4)",
        SLOT_S => "S(RGui)",
        SLOT_D => "D(LCtl)",
        SLOT_F => "F(LSft)",
        SLOT_J => "J(RSft)",
        SLOT_K => "K(RCtl)",
        SLOT_L => "L(RGui)",
        SLOT_SCLN => ";(LAlt)",
        _ => "NONE",
    }
}

/// Asymmetric blast-radius cost L(Hold, Tap) for deciding Hold when user intended Tap.
pub fn false_hold_cost(slot: u8, partner_pos: u8) -> f64 {
    match slot {
        SLOT_F | SLOT_J => 1.5,
        SLOT_A => 8.0,
        SLOT_SCLN => 10.0,
        SLOT_S | SLOT_L => match partner_pos {
            POS_U | POS_Q | POS_C => 25.0,
            POS_SPC => 15.0,
            POS_R if slot == SLOT_L => 6.0,
            _ => 12.0,
        },
        SLOT_D | SLOT_K => match partner_pos {
            POS_W | POS_Q | POS_C => 35.0,
            POS_A | POS_Z | POS_X => 18.0,
            _ => 14.0,
        },
        _ => 1.0,
    }
}

/// Cost L(Tap, Hold) for deciding Tap when user intended Hold.
pub const fn false_tap_cost(slot: u8) -> f64 {
    match slot {
        SLOT_F | SLOT_J => 1.2,
        _ => 2.0,
    }
}

/// Explicit cost charged for every speculative-tap Backspace rollback (never free!).
pub const SPEC_ROLLBACK_COST: f64 = 0.35;
