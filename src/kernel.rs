//! Rust interface and parameter codec around the canonical C99 engine (`firmware/hrm_kernel.c`).

use std::fmt;

use crate::corne::*;
use crate::dp_policy::{GenerativeModel, derive_multiphase_dp_luts_from_model};
use crate::wire::*;

pub const Q_ONE: i16 = 256;
pub const Q_MAX: i16 = 16384;
pub const Q_MIN: i16 = -16384;
pub const SLSH_INVERT_MS: u32 = 40;

pub const MAX_PENDING: usize = 6;
pub const MAX_PARENTS: usize = 8;
pub const MAX_DEFERRED_REL: usize = 8;
pub const HISTORY_LEN: usize = 8;
pub const MAX_EMIT_EVENTS: usize = 24;
pub const MAX_REPAIR_EVENTS: usize = HISTORY_LEN + MAX_PENDING;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum EmitKind {
    TapDown = 1,
    TapUp = 2,
    HoldDown = 3,
    HoldUp = 4,
    SpecTapDown = 5,
    RollbackBspc = 6,
}

impl EmitKind {
    fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::TapDown,
            2 => Self::TapUp,
            3 => Self::HoldDown,
            4 => Self::HoldUp,
            5 => Self::SpecTapDown,
            _ => Self::RollbackBspc,
        }
    }
}

fn hold_action_from_u8(v: u8) -> HoldAction {
    match v {
        1 => HoldAction::Layer4,
        2 => HoldAction::RGui,
        3 => HoldAction::LCtl,
        4 => HoldAction::LSft,
        5 => HoldAction::RSft,
        6 => HoldAction::RCtl,
        7 => HoldAction::LAlt,
        _ => HoldAction::None,
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EmitEvent {
    pub kind: EmitKind,
    pub pos_id: u8,
    pub hrm_slot: u8,
    pub action: HoldAction,
    pub press_id: u32,
    pub time_ms: u32,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HrmParams {
    pub param_hash: u32,
    pub base_prior_q8: [i16; NUM_SLOTS],
    pub pair_log_lr_q4: [[i8; NUM_POS]; NUM_SLOTS],
    pub flow_lut_q4: [[i8; SURVIVAL_BINS]; NUM_FLOW_CLASSES],
    pub survival_lut_q4: [[i8; SURVIVAL_BINS]; NUM_FINGERS],
    pub release_lut_q4: [[i8; SURVIVAL_BINS]; NUM_FINGERS],
    pub regime_bias_q4: [[i8; NUM_SLOTS]; NUM_REGIMES],
    pub pointer_hold_boost_q8: i16,
    pub theta_star_pair_q4: [[i8; NUM_POS]; NUM_SLOTS],
    pub theta_star_lone_q8: [i16; NUM_SLOTS],
    pub dp_hold_margin_lut_q4: [[[u8; SURVIVAL_BINS]; NUM_DP_PHASES]; NUM_DP_CLASSES],
    pub dp_tap_margin_lut_q4: [[[u8; SURVIVAL_BINS]; NUM_DP_PHASES]; NUM_DP_CLASSES],
    pub ovl_surv_lut_q4: [i8; SURVIVAL_BINS],
    pub trail_surv_lut_q4: [i8; SURVIVAL_BINS],
    pub fifo_lut_q4: [i8; SURVIVAL_BINS],
    pub nested_rel_q8: i16,
    pub same_hand_ht_pen_q8: i16,
    pub multimod_hh_bonus_q8: i16,
    pub trailing_cap_ms: i16,
    pub allow_speculative_tap: bool,
}

impl HrmParams {
    pub fn compute_hash(&self) -> u32 {
        let mut h = 2166136261u32;
        let mut mix = |bytes: &[u8]| {
            for &b in bytes {
                h ^= b as u32;
                h = h.wrapping_mul(16777619);
            }
        };
        for &v in &self.base_prior_q8 {
            mix(&v.to_le_bytes());
        }
        for row in &self.pair_log_lr_q4 {
            for &v in row {
                mix(&[v as u8]);
            }
        }
        for row in &self.flow_lut_q4 {
            for &v in row {
                mix(&[v as u8]);
            }
        }
        for row in &self.survival_lut_q4 {
            for &v in row {
                mix(&[v as u8]);
            }
        }
        for row in &self.release_lut_q4 {
            for &v in row {
                mix(&[v as u8]);
            }
        }
        for row in &self.regime_bias_q4 {
            for &v in row {
                mix(&[v as u8]);
            }
        }
        mix(&self.pointer_hold_boost_q8.to_le_bytes());
        for row in &self.theta_star_pair_q4 {
            for &v in row {
                mix(&[v as u8]);
            }
        }
        for &v in &self.theta_star_lone_q8 {
            mix(&v.to_le_bytes());
        }
        for cls in &self.dp_hold_margin_lut_q4 {
            for ph in cls {
                mix(ph);
            }
        }
        for cls in &self.dp_tap_margin_lut_q4 {
            for ph in cls {
                mix(ph);
            }
        }
        for &v in &self.ovl_surv_lut_q4 {
            mix(&[v as u8]);
        }
        for &v in &self.trail_surv_lut_q4 {
            mix(&[v as u8]);
        }
        for &v in &self.fifo_lut_q4 {
            mix(&[v as u8]);
        }
        mix(&self.nested_rel_q8.to_le_bytes());
        mix(&self.same_hand_ht_pen_q8.to_le_bytes());
        mix(&self.multimod_hh_bonus_q8.to_le_bytes());
        mix(&self.trailing_cap_ms.to_le_bytes());
        mix(&[u8::from(self.allow_speculative_tap)]);
        h
    }

    pub fn apply_generative_model(&mut self, gm: &GenerativeModel) {
        let luts = gm.compile_kinematic_luts();
        let (dp_hold, dp_tap) = derive_multiphase_dp_luts_from_model(gm);
        self.survival_lut_q4 = luts.survival_lut_q4;
        self.release_lut_q4 = luts.release_lut_q4;
        self.ovl_surv_lut_q4 = luts.ovl_surv_lut_q4;
        self.trail_surv_lut_q4 = luts.trail_surv_lut_q4;
        self.fifo_lut_q4 = luts.fifo_lut_q4;
        self.nested_rel_q8 = luts.nested_rel_q8;
        self.dp_hold_margin_lut_q4 = dp_hold;
        self.dp_tap_margin_lut_q4 = dp_tap;
        self.param_hash = self.compute_hash();
    }

    pub fn corne_default() -> Self {
        let theta_star_lone_q8 = [355, 459, 498, 57, 57, 498, 459, 412];
        let mut theta_star_pair_q4 = [[0i8; NUM_POS]; NUM_SLOTS];
        for (s, row) in theta_star_pair_q4.iter_mut().enumerate() {
            let su = s as u8;
            for (k, cell) in row.iter_mut().enumerate() {
                let ku = k as u8;
                let mut th = (theta_star_lone_q8[s] / 16) as i8;
                if su == SLOT_S || su == SLOT_L {
                    if matches!(ku, POS_U | POS_Q | POS_C) {
                        th = 40;
                    } else if ku == POS_SPC {
                        th = 32;
                    } else if ku == POS_R && su == SLOT_L {
                        th = 18;
                    }
                } else if su == SLOT_D || su == SLOT_K {
                    if matches!(ku, POS_W | POS_Q | POS_C) {
                        th = 46;
                    } else if matches!(ku, POS_A | POS_Z | POS_X) {
                        th = 35;
                    }
                }
                *cell = th;
            }
        }

        let mut pair_log_lr_q4 = [[0i8; NUM_POS]; NUM_SLOTS];
        for (s, row) in pair_log_lr_q4.iter_mut().enumerate() {
            let sh = pos_hand(slot_to_pos(s as u8));
            for (k, cell) in row.iter_mut().enumerate() {
                let ku = k as u8;
                let kh = pos_hand(ku);
                let thumb_ent = ku == POS_L_ENT || ku == POS_R_ENT;
                *cell = if kh != Hand::Neutral && kh == sh && !thumb_ent {
                    -48
                } else {
                    -6
                };
            }
            row[POS_SPC as usize] = -36;
        }

        pair_log_lr_q4[SLOT_S as usize][POS_U as usize] = -28;
        pair_log_lr_q4[SLOT_S as usize][POS_H as usize] = -8;
        pair_log_lr_q4[SLOT_S as usize][POS_O as usize] = -14;
        pair_log_lr_q4[SLOT_S as usize][POS_I as usize] = -14;
        pair_log_lr_q4[SLOT_S as usize][POS_P as usize] = -10;
        pair_log_lr_q4[SLOT_S as usize][POS_J as usize] = 24;
        pair_log_lr_q4[SLOT_S as usize][POS_K as usize] = 20;
        pair_log_lr_q4[SLOT_S as usize][POS_L as usize] = 18;

        pair_log_lr_q4[SLOT_L as usize][POS_R as usize] = 36;
        pair_log_lr_q4[SLOT_L as usize][POS_C as usize] = 24;
        pair_log_lr_q4[SLOT_L as usize][POS_Q as usize] = 20;
        pair_log_lr_q4[SLOT_A as usize][POS_H as usize] = 24;
        pair_log_lr_q4[SLOT_A as usize][POS_J as usize] = 28;
        pair_log_lr_q4[SLOT_A as usize][POS_K as usize] = 28;
        pair_log_lr_q4[SLOT_A as usize][POS_L as usize] = 22;
        pair_log_lr_q4[SLOT_D as usize][POS_U as usize] = 18;
        pair_log_lr_q4[SLOT_D as usize][POS_K as usize] = 24;
        pair_log_lr_q4[SLOT_D as usize][POS_P as usize] = 20;
        pair_log_lr_q4[SLOT_K as usize][POS_C as usize] = 28;
        pair_log_lr_q4[SLOT_K as usize][POS_W as usize] = 22;
        pair_log_lr_q4[SLOT_K as usize][POS_D as usize] = 24;

        for k in 0..NUM_POS as u8 {
            if pos_hand(k) == Hand::Right && k != POS_SPC {
                pair_log_lr_q4[SLOT_F as usize][k as usize] = 18;
            }
            if pos_hand(k) == Hand::Left {
                pair_log_lr_q4[SLOT_J as usize][k as usize] = 18;
            }
        }
        pair_log_lr_q4[SLOT_F as usize][POS_BSPC as usize] = 28;

        let mut regime_bias_q4 = [[0i8; NUM_SLOTS]; NUM_REGIMES];
        regime_bias_q4[AppRegime::EmptyWm as usize][SLOT_S as usize] = 36;
        regime_bias_q4[AppRegime::EmptyWm as usize][SLOT_L as usize] = 36;
        regime_bias_q4[AppRegime::EmptyWm as usize][SLOT_A as usize] = 20;
        regime_bias_q4[AppRegime::EditorInsert as usize][SLOT_S as usize] = -12;
        regime_bias_q4[AppRegime::EditorInsert as usize][SLOT_L as usize] = -12;
        regime_bias_q4[AppRegime::EditorInsert as usize][SLOT_D as usize] = -8;
        regime_bias_q4[AppRegime::EditorInsert as usize][SLOT_K as usize] = -8;
        regime_bias_q4[AppRegime::EditorNormal as usize][SLOT_D as usize] = 12;
        regime_bias_q4[AppRegime::EditorNormal as usize][SLOT_K as usize] = 12;
        regime_bias_q4[AppRegime::EditorNormal as usize][SLOT_A as usize] = 12;

        let gm = GenerativeModel::corne_default();
        let luts = gm.compile_kinematic_luts();
        let (dp_hold_margin_lut_q4, dp_tap_margin_lut_q4) =
            derive_multiphase_dp_luts_from_model(&gm);

        let mut p = Self {
            param_hash: 0,
            base_prior_q8: [-416, -448, -448, -320, -320, -448, -448, -416],
            pair_log_lr_q4,
            flow_lut_q4: [
                [
                    -80, -80, -80, -80, -80, -80, -72, -48, -24, -14, -8, -4, 0, 0, 0, 0,
                ],
                [
                    -20, -20, -20, -20, -20, -18, -14, -10, -6, -3, 0, 0, 0, 0, 0, 0,
                ],
            ],
            survival_lut_q4: luts.survival_lut_q4,
            release_lut_q4: luts.release_lut_q4,
            regime_bias_q4,
            pointer_hold_boost_q8: 1152,
            theta_star_pair_q4,
            theta_star_lone_q8,
            dp_hold_margin_lut_q4,
            dp_tap_margin_lut_q4,
            ovl_surv_lut_q4: luts.ovl_surv_lut_q4,
            trail_surv_lut_q4: luts.trail_surv_lut_q4,
            fifo_lut_q4: luts.fifo_lut_q4,
            nested_rel_q8: luts.nested_rel_q8,
            same_hand_ht_pen_q8: -1152,
            multimod_hh_bonus_q8: 640,
            trailing_cap_ms: 80,
            allow_speculative_tap: false,
        };
        p.param_hash = p.compute_hash();
        p
    }

    pub fn to_c_header(&self) -> String {
        fn fmt_i8_slice(vals: &[i8]) -> String {
            vals.iter()
                .map(|v| v.to_string())
                .collect::<Vec<_>>()
                .join(", ")
        }
        fn fmt_i16_slice(vals: &[i16]) -> String {
            vals.iter()
                .map(|v| v.to_string())
                .collect::<Vec<_>>()
                .join(", ")
        }
        fn fmt_u8_slice(vals: &[u8]) -> String {
            vals.iter()
                .map(|v| format!("{v}u"))
                .collect::<Vec<_>>()
                .join(", ")
        }

        let hash = self.compute_hash();
        let mut s = String::with_capacity(6144);
        s.push_str("/* Generated by `hrm-kernel export-header` */\n");
        s.push_str("#ifndef HRM_FITTED_PARAMS_H\n#define HRM_FITTED_PARAMS_H\n\n");
        s.push_str("#include \"hrm_corne_default.h\"\n\n");
        s.push_str(&format!("#define HRM_FITTED_PARAM_HASH 0x{hash:08X}u\n\n"));
        s.push_str("static inline void hrm_init_fitted_params(hrm_params_t *p) {\n");
        s.push_str("    static const hrm_params_t kFitted = {\n");
        s.push_str("        .param_hash = HRM_FITTED_PARAM_HASH,\n");
        s.push_str(&format!(
            "        .base_prior_q8 = {{ {} }},\n",
            fmt_i16_slice(&self.base_prior_q8)
        ));
        s.push_str("        .pair_log_lr_q4 = {\n");
        for row in &self.pair_log_lr_q4 {
            s.push_str(&format!("            {{ {} }},\n", fmt_i8_slice(row)));
        }
        s.push_str("        },\n");
        s.push_str("        .flow_lut_q4 = {\n");
        for row in &self.flow_lut_q4 {
            s.push_str(&format!("            {{ {} }},\n", fmt_i8_slice(row)));
        }
        s.push_str("        },\n");
        s.push_str("        .survival_lut_q4 = {\n");
        for row in &self.survival_lut_q4 {
            s.push_str(&format!("            {{ {} }},\n", fmt_i8_slice(row)));
        }
        s.push_str("        },\n");
        s.push_str("        .release_lut_q4 = {\n");
        for row in &self.release_lut_q4 {
            s.push_str(&format!("            {{ {} }},\n", fmt_i8_slice(row)));
        }
        s.push_str("        },\n");
        s.push_str("        .regime_bias_q4 = {\n");
        for row in &self.regime_bias_q4 {
            s.push_str(&format!("            {{ {} }},\n", fmt_i8_slice(row)));
        }
        s.push_str("        },\n");
        s.push_str(&format!(
            "        .pointer_hold_boost_q8 = {},\n",
            self.pointer_hold_boost_q8
        ));
        s.push_str("        .theta_star_pair_q4 = {\n");
        for row in &self.theta_star_pair_q4 {
            s.push_str(&format!("            {{ {} }},\n", fmt_i8_slice(row)));
        }
        s.push_str("        },\n");
        s.push_str(&format!(
            "        .theta_star_lone_q8 = {{ {} }},\n",
            fmt_i16_slice(&self.theta_star_lone_q8)
        ));
        s.push_str("        .dp_hold_margin_lut_q4 = {\n");
        for cls in &self.dp_hold_margin_lut_q4 {
            s.push_str("            {\n");
            for ph in cls {
                s.push_str(&format!("                {{ {} }},\n", fmt_u8_slice(ph)));
            }
            s.push_str("            },\n");
        }
        s.push_str("        },\n");
        s.push_str("        .dp_tap_margin_lut_q4 = {\n");
        for cls in &self.dp_tap_margin_lut_q4 {
            s.push_str("            {\n");
            for ph in cls {
                s.push_str(&format!("                {{ {} }},\n", fmt_u8_slice(ph)));
            }
            s.push_str("            },\n");
        }
        s.push_str("        },\n");
        s.push_str(&format!(
            "        .ovl_surv_lut_q4 = {{ {} }},\n",
            fmt_i8_slice(&self.ovl_surv_lut_q4)
        ));
        s.push_str(&format!(
            "        .trail_surv_lut_q4 = {{ {} }},\n",
            fmt_i8_slice(&self.trail_surv_lut_q4)
        ));
        s.push_str(&format!(
            "        .fifo_lut_q4 = {{ {} }},\n",
            fmt_i8_slice(&self.fifo_lut_q4)
        ));
        s.push_str(&format!(
            "        .nested_rel_q8 = {},\n",
            self.nested_rel_q8
        ));
        s.push_str(&format!(
            "        .same_hand_ht_pen_q8 = {},\n",
            self.same_hand_ht_pen_q8
        ));
        s.push_str(&format!(
            "        .multimod_hh_bonus_q8 = {},\n",
            self.multimod_hh_bonus_q8
        ));
        s.push_str(&format!(
            "        .trailing_cap_ms = {},\n",
            self.trailing_cap_ms
        ));
        s.push_str(&format!(
            "        .allow_speculative_tap = {}u\n",
            u8::from(self.allow_speculative_tap)
        ));
        s.push_str("    };\n    *p = kFitted;\n}\n\n#endif /* HRM_FITTED_PARAMS_H */\n");
        s
    }

    pub fn to_bytes(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(1152);
        out.extend_from_slice(b"HRMP");
        out.push(5u8);
        for &v in &self.base_prior_q8 {
            out.extend_from_slice(&v.to_le_bytes());
        }
        for row in &self.pair_log_lr_q4 {
            for &v in row {
                out.push(v as u8);
            }
        }
        for row in &self.flow_lut_q4 {
            for &v in row {
                out.push(v as u8);
            }
        }
        for row in &self.survival_lut_q4 {
            for &v in row {
                out.push(v as u8);
            }
        }
        for row in &self.release_lut_q4 {
            for &v in row {
                out.push(v as u8);
            }
        }
        for row in &self.regime_bias_q4 {
            for &v in row {
                out.push(v as u8);
            }
        }
        out.extend_from_slice(&self.pointer_hold_boost_q8.to_le_bytes());
        for row in &self.theta_star_pair_q4 {
            for &v in row {
                out.push(v as u8);
            }
        }
        for &v in &self.theta_star_lone_q8 {
            out.extend_from_slice(&v.to_le_bytes());
        }
        for cls in &self.dp_hold_margin_lut_q4 {
            for ph in cls {
                out.extend_from_slice(ph);
            }
        }
        for cls in &self.dp_tap_margin_lut_q4 {
            for ph in cls {
                out.extend_from_slice(ph);
            }
        }
        for &v in &self.ovl_surv_lut_q4 {
            out.push(v as u8);
        }
        for &v in &self.trail_surv_lut_q4 {
            out.push(v as u8);
        }
        for &v in &self.fifo_lut_q4 {
            out.push(v as u8);
        }
        out.extend_from_slice(&self.nested_rel_q8.to_le_bytes());
        out.extend_from_slice(&self.same_hand_ht_pen_q8.to_le_bytes());
        out.extend_from_slice(&self.multimod_hh_bonus_q8.to_le_bytes());
        out.extend_from_slice(&self.trailing_cap_ms.to_le_bytes());
        out.push(u8::from(self.allow_speculative_tap));
        let hash = self.compute_hash();
        out.extend_from_slice(&hash.to_le_bytes());
        out
    }

    pub fn from_bytes(bytes: &[u8]) -> Result<Self, &'static str> {
        if bytes.len() < 9 || &bytes[..4] != b"HRMP" {
            return Err("invalid HRMP magic");
        }
        if bytes[4] != 5u8 {
            return Err("unsupported HRMP schema version");
        }
        let mut idx = 5usize;
        let read_u8 = |b: &[u8], i: &mut usize| -> Result<u8, &'static str> {
            let v = *b.get(*i).ok_or("truncated HRMP payload")?;
            *i += 1;
            Ok(v)
        };
        let read_i16 = |b: &[u8], i: &mut usize| -> Result<i16, &'static str> {
            if *i + 2 > b.len() {
                return Err("truncated HRMP payload");
            }
            let v = i16::from_le_bytes([b[*i], b[*i + 1]]);
            *i += 2;
            Ok(v)
        };
        let mut p = Self::corne_default();
        for slot in &mut p.base_prior_q8 {
            *slot = read_i16(bytes, &mut idx)?;
        }
        for row in &mut p.pair_log_lr_q4 {
            for cell in row.iter_mut() {
                *cell = read_u8(bytes, &mut idx)? as i8;
            }
        }
        for row in &mut p.flow_lut_q4 {
            for cell in row.iter_mut() {
                *cell = read_u8(bytes, &mut idx)? as i8;
            }
        }
        for row in &mut p.survival_lut_q4 {
            for cell in row.iter_mut() {
                *cell = read_u8(bytes, &mut idx)? as i8;
            }
        }
        for row in &mut p.release_lut_q4 {
            for cell in row.iter_mut() {
                *cell = read_u8(bytes, &mut idx)? as i8;
            }
        }
        for row in &mut p.regime_bias_q4 {
            for cell in row.iter_mut() {
                *cell = read_u8(bytes, &mut idx)? as i8;
            }
        }
        p.pointer_hold_boost_q8 = read_i16(bytes, &mut idx)?;
        for row in &mut p.theta_star_pair_q4 {
            for cell in row.iter_mut() {
                *cell = read_u8(bytes, &mut idx)? as i8;
            }
        }
        for slot in &mut p.theta_star_lone_q8 {
            *slot = read_i16(bytes, &mut idx)?;
        }
        for cls in &mut p.dp_hold_margin_lut_q4 {
            for ph in cls.iter_mut() {
                for cell in ph.iter_mut() {
                    *cell = read_u8(bytes, &mut idx)?;
                }
            }
        }
        for cls in &mut p.dp_tap_margin_lut_q4 {
            for ph in cls.iter_mut() {
                for cell in ph.iter_mut() {
                    *cell = read_u8(bytes, &mut idx)?;
                }
            }
        }
        for cell in &mut p.ovl_surv_lut_q4 {
            *cell = read_u8(bytes, &mut idx)? as i8;
        }
        for cell in &mut p.trail_surv_lut_q4 {
            *cell = read_u8(bytes, &mut idx)? as i8;
        }
        for cell in &mut p.fifo_lut_q4 {
            *cell = read_u8(bytes, &mut idx)? as i8;
        }
        p.nested_rel_q8 = read_i16(bytes, &mut idx)?;
        p.same_hand_ht_pen_q8 = read_i16(bytes, &mut idx)?;
        p.multimod_hh_bonus_q8 = read_i16(bytes, &mut idx)?;
        p.trailing_cap_ms = read_i16(bytes, &mut idx)?;
        p.allow_speculative_tap = read_u8(bytes, &mut idx)? != 0;
        if idx + 4 != bytes.len() {
            return Err("unexpected HRMP payload length");
        }
        let stored_hash =
            u32::from_le_bytes([bytes[idx], bytes[idx + 1], bytes[idx + 2], bytes[idx + 3]]);
        let computed = p.compute_hash();
        if stored_hash != computed {
            return Err("HRMP param_hash mismatch");
        }
        if !(0..=5000).contains(&p.trailing_cap_ms) {
            return Err("HRMP trailing_cap_ms out of [0, 5000]");
        }
        for cls in 0..NUM_DP_CLASSES {
            for ph in 0..NUM_DP_PHASES {
                if p.dp_hold_margin_lut_q4[cls][ph][SURVIVAL_BINS - 1] != 0
                    || p.dp_tap_margin_lut_q4[cls][ph][SURVIVAL_BINS - 1] != 0
                {
                    return Err("HRMP terminal DP margin must be 0");
                }
            }
        }
        for row in &p.flow_lut_q4 {
            if row[SURVIVAL_BINS - 1] != 0 || row.iter().any(|&v| v > 0) {
                return Err("HRMP flow_lut_q4 must be non-positive with 0 terminal bin");
            }
        }
        p.param_hash = computed;
        Ok(p)
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
struct CHrmParams {
    param_hash: u32,
    base_prior_q8: [i16; NUM_SLOTS],
    pair_log_lr_q4: [[i8; NUM_POS]; NUM_SLOTS],
    flow_lut_q4: [[i8; SURVIVAL_BINS]; NUM_FLOW_CLASSES],
    survival_lut_q4: [[i8; SURVIVAL_BINS]; NUM_FINGERS],
    release_lut_q4: [[i8; SURVIVAL_BINS]; NUM_FINGERS],
    regime_bias_q4: [[i8; NUM_SLOTS]; NUM_REGIMES],
    pointer_hold_boost_q8: i16,
    theta_star_pair_q4: [[i8; NUM_POS]; NUM_SLOTS],
    theta_star_lone_q8: [i16; NUM_SLOTS],
    dp_hold_margin_lut_q4: [[[u8; SURVIVAL_BINS]; NUM_DP_PHASES]; NUM_DP_CLASSES],
    dp_tap_margin_lut_q4: [[[u8; SURVIVAL_BINS]; NUM_DP_PHASES]; NUM_DP_CLASSES],
    ovl_surv_lut_q4: [i8; SURVIVAL_BINS],
    trail_surv_lut_q4: [i8; SURVIVAL_BINS],
    fifo_lut_q4: [i8; SURVIVAL_BINS],
    nested_rel_q8: i16,
    same_hand_ht_pen_q8: i16,
    multimod_hh_bonus_q8: i16,
    trailing_cap_ms: i16,
    allow_speculative_tap: u8,
}

impl CHrmParams {
    fn from_rust(p: &HrmParams) -> Self {
        Self {
            param_hash: p.param_hash,
            base_prior_q8: p.base_prior_q8,
            pair_log_lr_q4: p.pair_log_lr_q4,
            flow_lut_q4: p.flow_lut_q4,
            survival_lut_q4: p.survival_lut_q4,
            release_lut_q4: p.release_lut_q4,
            regime_bias_q4: p.regime_bias_q4,
            pointer_hold_boost_q8: p.pointer_hold_boost_q8,
            theta_star_pair_q4: p.theta_star_pair_q4,
            theta_star_lone_q8: p.theta_star_lone_q8,
            dp_hold_margin_lut_q4: p.dp_hold_margin_lut_q4,
            dp_tap_margin_lut_q4: p.dp_tap_margin_lut_q4,
            ovl_surv_lut_q4: p.ovl_surv_lut_q4,
            trail_surv_lut_q4: p.trail_surv_lut_q4,
            fifo_lut_q4: p.fifo_lut_q4,
            nested_rel_q8: p.nested_rel_q8,
            same_hand_ht_pen_q8: p.same_hand_ht_pen_q8,
            multimod_hh_bonus_q8: p.multimod_hh_bonus_q8,
            trailing_cap_ms: p.trailing_cap_ms,
            allow_speculative_tap: u8::from(p.allow_speculative_tap),
        }
    }
}

#[repr(C, align(8))]
#[derive(Clone)]
struct CHrmStateBuf([u64; 256]);

#[repr(C)]
#[derive(Clone, Copy)]
struct CEmit {
    kind: u8,
    pos_id: u8,
    hrm_slot: u8,
    action: u8,
    press_id: u32,
    time_ms: u32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct CDecision {
    press_id: u32,
    boot_epoch: u16,
    arm_id: u8,
    hrm_slot: u8,
    partner_pos: u8,
    prev_pos: u8,
    flags: u8,
    host_ctx: u8,
    decision_latency_ms: u16,
    dwell_ms: u16,
    pre_gap_ms: u16,
    lag_ms: u16,
    overlap_ms: u16,
    rel_skew_ms: i16,
    ewma_iki_ms: u16,
    final_log_odds_q8: i16,
    outcome: u8,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct CRepair {
    press_id: u32,
    boot_epoch: u16,
    outcome: u8,
    repair_delay_ms: u16,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct CRawEdge {
    boot_epoch: u16,
    seq_id: u16,
    timestamp_ms: u32,
    press_id: u32,
    pos_id: u8,
    edge_flags: u8,
    host_ctx: u8,
    arm_id: u8,
}

unsafe extern "C" {
    fn hrm_sizeof_params() -> u32;
    fn hrm_sizeof_state() -> u32;
    fn hrm_init(st: *mut u8, params: *const CHrmParams, boot_epoch: u16, arm_id: u8);
    fn hrm_bind_params(st: *mut u8, params: *const CHrmParams);
    fn hrm_clear_outputs(st: *mut u8);
    fn hrm_set_host_context(st: *mut u8, ctx_byte: u8, now_ms: u32);
    fn hrm_set_external_nonshift_mod(st: *mut u8, active: bool);
    fn hrm_record_external_raw_edge(st: *mut u8, pos_id: u8, pressed: bool, now_ms: u32, pid: u32);
    fn hrm_mark_annoyance(st: *mut u8, now_ms: u32);
    fn hrm_on_key_event_with_pid(
        st: *mut u8,
        pos_id: u8,
        pressed: bool,
        now_ms: u32,
        caller_press_id: u32,
    );
    fn hrm_on_ext_mod_event_with_pid(
        st: *mut u8,
        pos_id: u8,
        ext_action: u8,
        pressed: bool,
        now_ms: u32,
        caller_press_id: u32,
    );
    fn hrm_history_target_pid(st: *const u8, press_id: u32) -> u32;
    fn hrm_on_tick(st: *mut u8, now_ms: u32);
    fn hrm_on_usb_suspend_resume(st: *mut u8);
    fn hrm_reset_transient_state(st: *mut u8);
    fn hrm_has_pending(st: *const u8) -> bool;
    fn hrm_next_housekeeping_ms_bounded(
        st: *const u8,
        now_ms: u32,
        max_lookahead: u32,
        out_ms: *mut u32,
    ) -> bool;
    fn hrm_logsumexp_pair_q8(a: i16, b: i16) -> i16;
    fn hrm_eval_marginals_q8(
        st: *const u8,
        now_ms: u32,
        marg_out: *mut i16,
        nvars_out: *mut u8,
    ) -> bool;
    fn hrm_eval_conditional_on_head_q8(
        st: *const u8,
        now_ms: u32,
        assume_hold: bool,
        cond_out: *mut i16,
    ) -> u8;
    fn hrm_ffi_set_output_lens(st: *mut u8, emit_len: u8, dec_len: u8, rep_len: u8, edge_len: u8);
    fn hrm_ffi_read_status(
        st: *const u8,
        active_holds_mask: *mut u8,
        ewma_iki_ms: *mut u16,
        overflow_drops: *mut u16,
        emit_len: *mut u8,
        dec_len: *mut u8,
        rep_len: *mut u8,
        edge_len: *mut u8,
    );
    fn hrm_ffi_emits(st: *const u8) -> *const CEmit;
    fn hrm_ffi_decisions(st: *const u8) -> *const CDecision;
    fn hrm_ffi_repairs(st: *const u8) -> *const CRepair;
    fn hrm_ffi_raw_edges(st: *const u8) -> *const CRawEdge;
}

#[inline]
pub fn elapsed_u32(later: u32, earlier: u32) -> u32 {
    let diff = later.wrapping_sub(earlier);
    if (diff & 0x8000_0000) != 0 { 0 } else { diff }
}

pub fn logsumexp_pair_q8(a: i16, b: i16) -> i16 {
    unsafe { hrm_logsumexp_pair_q8(a, b) }
}

pub struct HrmKernel {
    pub params: HrmParams,
    params_c: Box<CHrmParams>,
    state_c: Box<CHrmStateBuf>,
    pub active_holds_mask: u8,
    pub ewma_iki_ms: u16,
    pub boot_epoch: u16,
    pub arm_id: u8,
    pub overflow_drops: u16,
    pub emits: Vec<EmitEvent>,
    pub decisions: Vec<TelemetryDecision>,
    pub repairs: Vec<TelemetryRepair>,
    pub raw_edges: Vec<RawSwitchEdge>,
}

impl Clone for HrmKernel {
    fn clone(&self) -> Self {
        let mut params_c = self.params_c.clone();
        *params_c = CHrmParams::from_rust(&self.params);
        let mut state_c = self.state_c.clone();
        unsafe {
            hrm_bind_params(state_c.0.as_mut_ptr() as *mut u8, params_c.as_ref());
        }
        Self {
            params: self.params.clone(),
            params_c,
            state_c,
            active_holds_mask: self.active_holds_mask,
            ewma_iki_ms: self.ewma_iki_ms,
            boot_epoch: self.boot_epoch,
            arm_id: self.arm_id,
            overflow_drops: self.overflow_drops,
            emits: self.emits.clone(),
            decisions: self.decisions.clone(),
            repairs: self.repairs.clone(),
            raw_edges: self.raw_edges.clone(),
        }
    }
}

impl fmt::Debug for HrmKernel {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("HrmKernel")
            .field("param_hash", &self.params.param_hash)
            .field("active_holds_mask", &self.active_holds_mask)
            .field("ewma_iki_ms", &self.ewma_iki_ms)
            .field("boot_epoch", &self.boot_epoch)
            .field("arm_id", &self.arm_id)
            .field("overflow_drops", &self.overflow_drops)
            .finish()
    }
}

impl HrmKernel {
    pub fn new(params: HrmParams, boot_epoch: u16, arm_id: u8) -> Self {
        unsafe {
            assert_eq!(
                std::mem::size_of::<CHrmParams>(),
                hrm_sizeof_params() as usize,
                "CHrmParams ABI mismatch with hrm_params_t"
            );
            assert!(
                (hrm_sizeof_state() as usize) <= std::mem::size_of::<CHrmStateBuf>(),
                "CHrmStateBuf too small for hrm_state_t"
            );
        }
        let params_c = Box::new(CHrmParams::from_rust(&params));
        let mut state_c = Box::new(CHrmStateBuf([0u64; 256]));
        unsafe {
            hrm_init(
                state_c.0.as_mut_ptr() as *mut u8,
                params_c.as_ref(),
                boot_epoch,
                arm_id,
            );
        }
        Self {
            params,
            params_c,
            state_c,
            active_holds_mask: 0,
            ewma_iki_ms: 115,
            boot_epoch,
            arm_id,
            overflow_drops: 0,
            emits: Vec::new(),
            decisions: Vec::new(),
            repairs: Vec::new(),
            raw_edges: Vec::new(),
        }
    }

    #[inline]
    fn state_ptr(&self) -> *const u8 {
        self.state_c.0.as_ptr() as *const u8
    }

    #[inline]
    fn state_mut_ptr(&mut self) -> *mut u8 {
        self.state_c.0.as_mut_ptr() as *mut u8
    }

    fn prepare_c_call(&mut self) -> (usize, usize, usize, usize) {
        if self.params.param_hash != self.params_c.param_hash
            || u8::from(self.params.allow_speculative_tap) != self.params_c.allow_speculative_tap
        {
            *self.params_c = CHrmParams::from_rust(&self.params);
        }
        let e0 = self.emits.len().min(MAX_EMIT_EVENTS);
        let d0 = self.decisions.len().min(MAX_PENDING);
        let r0 = self.repairs.len().min(MAX_REPAIR_EVENTS);
        let x0 = self.raw_edges.len().min(4);
        unsafe {
            hrm_ffi_set_output_lens(self.state_mut_ptr(), e0 as u8, d0 as u8, r0 as u8, x0 as u8);
        }
        (e0, d0, r0, x0)
    }

    fn finish_c_call(&mut self, (e0, d0, r0, x0): (usize, usize, usize, usize)) {
        let mut e1 = 0u8;
        let mut d1 = 0u8;
        let mut r1 = 0u8;
        let mut x1 = 0u8;
        unsafe {
            let st = self.state_ptr();
            hrm_ffi_read_status(
                st,
                &mut self.active_holds_mask,
                &mut self.ewma_iki_ms,
                &mut self.overflow_drops,
                &mut e1,
                &mut d1,
                &mut r1,
                &mut x1,
            );
            let e1 = e1 as usize;
            if e1 > e0 {
                let slice = std::slice::from_raw_parts(hrm_ffi_emits(st), e1);
                for c in &slice[e0..e1] {
                    self.emits.push(EmitEvent {
                        kind: EmitKind::from_u8(c.kind),
                        pos_id: c.pos_id,
                        hrm_slot: c.hrm_slot,
                        action: hold_action_from_u8(c.action),
                        press_id: c.press_id,
                        time_ms: c.time_ms,
                    });
                }
            }
            let d1 = d1 as usize;
            if d1 > d0 {
                let slice = std::slice::from_raw_parts(hrm_ffi_decisions(st), d1);
                for c in &slice[d0..d1] {
                    self.decisions.push(TelemetryDecision {
                        press_id: c.press_id,
                        boot_epoch: c.boot_epoch,
                        arm_id: c.arm_id,
                        hrm_slot: c.hrm_slot,
                        partner_pos: c.partner_pos,
                        prev_pos: c.prev_pos,
                        flags: c.flags,
                        host_ctx: c.host_ctx,
                        decision_latency_ms: c.decision_latency_ms,
                        dwell_ms: c.dwell_ms,
                        pre_gap_ms: c.pre_gap_ms,
                        lag_ms: c.lag_ms,
                        overlap_ms: c.overlap_ms,
                        rel_skew_ms: c.rel_skew_ms,
                        ewma_iki_ms: c.ewma_iki_ms,
                        final_log_odds_q8: c.final_log_odds_q8,
                        outcome: Outcome::from_u8(c.outcome),
                    });
                }
            }
            let r1 = r1 as usize;
            if r1 > r0 {
                let slice = std::slice::from_raw_parts(hrm_ffi_repairs(st), r1);
                for c in &slice[r0..r1] {
                    self.repairs.push(TelemetryRepair {
                        press_id: c.press_id,
                        boot_epoch: c.boot_epoch,
                        outcome: Outcome::from_u8(c.outcome),
                        repair_delay_ms: c.repair_delay_ms,
                        partner_pos: None,
                    });
                }
            }
            let x1 = x1 as usize;
            if x1 > x0 {
                let slice = std::slice::from_raw_parts(hrm_ffi_raw_edges(st), x1);
                for c in &slice[x0..x1] {
                    self.raw_edges.push(RawSwitchEdge {
                        boot_epoch: c.boot_epoch,
                        seq_id: c.seq_id,
                        timestamp_ms: c.timestamp_ms,
                        press_id: c.press_id,
                        pos_id: c.pos_id,
                        edge_flags: c.edge_flags,
                        host_ctx: c.host_ctx,
                        arm_id: c.arm_id,
                    });
                }
            }
        }
    }

    pub fn clear_outputs(&mut self) {
        unsafe {
            hrm_clear_outputs(self.state_mut_ptr());
        }
        self.emits.clear();
        self.decisions.clear();
        self.repairs.clear();
        self.raw_edges.clear();
    }

    pub fn set_host_context(&mut self, ctx_byte: u8, now_ms: u32) {
        unsafe {
            hrm_set_host_context(self.state_mut_ptr(), ctx_byte, now_ms);
        }
    }

    #[inline]
    pub fn has_pending(&self) -> bool {
        unsafe { hrm_has_pending(self.state_ptr()) }
    }

    #[inline]
    pub fn set_external_nonshift_mod(&mut self, active: bool) {
        unsafe {
            hrm_set_external_nonshift_mod(self.state_mut_ptr(), active);
        }
    }

    pub fn record_external_raw_edge(&mut self, pos_id: u8, pressed: bool, now_ms: u32, pid: u32) {
        let lens = self.prepare_c_call();
        unsafe {
            hrm_record_external_raw_edge(self.state_mut_ptr(), pos_id, pressed, now_ms, pid);
        }
        self.finish_c_call(lens);
    }

    pub fn next_housekeeping_ms(&self, now_ms: u32) -> Option<u32> {
        self.next_housekeeping_ms_bounded(now_ms, u32::MAX)
    }

    pub fn next_housekeeping_ms_bounded(&self, now_ms: u32, max_lookahead: u32) -> Option<u32> {
        let mut out_ms = 0u32;
        let ok = unsafe {
            hrm_next_housekeeping_ms_bounded(self.state_ptr(), now_ms, max_lookahead, &mut out_ms)
        };
        ok.then_some(out_ms)
    }

    pub fn mark_annoyance(&mut self, now_ms: u32) {
        let lens = self.prepare_c_call();
        unsafe {
            hrm_mark_annoyance(self.state_mut_ptr(), now_ms);
        }
        self.finish_c_call(lens);
    }

    pub fn on_key_event(&mut self, pos_id: u8, pressed: bool, now_ms: u32) {
        self.on_key_event_with_pid(pos_id, pressed, now_ms, 0);
    }

    pub fn on_key_event_with_pid(
        &mut self,
        pos_id: u8,
        pressed: bool,
        now_ms: u32,
        caller_press_id: u32,
    ) {
        let lens = self.prepare_c_call();
        unsafe {
            hrm_on_key_event_with_pid(
                self.state_mut_ptr(),
                pos_id,
                pressed,
                now_ms,
                caller_press_id,
            );
        }
        self.finish_c_call(lens);
    }

    pub fn on_ext_mod_event_with_pid(
        &mut self,
        pos_id: u8,
        ext_action: HoldAction,
        pressed: bool,
        now_ms: u32,
        caller_press_id: u32,
    ) {
        let lens = self.prepare_c_call();
        unsafe {
            hrm_on_ext_mod_event_with_pid(
                self.state_mut_ptr(),
                pos_id,
                ext_action as u8,
                pressed,
                now_ms,
                caller_press_id,
            );
        }
        self.finish_c_call(lens);
    }

    #[inline]
    pub fn history_target_pid(&self, press_id: u32) -> u32 {
        unsafe { hrm_history_target_pid(self.state_ptr(), press_id) }
    }

    pub fn on_tick(&mut self, now_ms: u32) {
        let lens = self.prepare_c_call();
        unsafe {
            hrm_on_tick(self.state_mut_ptr(), now_ms);
        }
        self.finish_c_call(lens);
    }

    pub fn on_usb_suspend_resume(&mut self) {
        unsafe {
            hrm_on_usb_suspend_resume(self.state_mut_ptr());
        }
    }

    pub fn reset_transient_state(&mut self) {
        unsafe {
            hrm_reset_transient_state(self.state_mut_ptr());
        }
        self.active_holds_mask = 0;
        self.emits.clear();
    }

    pub fn update_params(&mut self, mut params: HrmParams) {
        params.param_hash = params.compute_hash();
        *self.params_c = CHrmParams::from_rust(&params);
        self.params = params;
    }

    pub fn eval_marginals_q8(&self, now_ms: u32) -> Vec<i16> {
        let mut marg = [0i16; MAX_PENDING];
        let mut nvars = 0u8;
        unsafe {
            hrm_eval_marginals_q8(self.state_ptr(), now_ms, marg.as_mut_ptr(), &mut nvars);
        }
        marg[..nvars as usize].to_vec()
    }

    pub fn eval_conditional_on_head_q8(&self, now_ms: u32, assume_hold: bool) -> Vec<i16> {
        let mut cond = [0i16; MAX_PENDING];
        let len = unsafe {
            hrm_eval_conditional_on_head_q8(
                self.state_ptr(),
                now_ms,
                assume_hold,
                cond.as_mut_ptr(),
            )
        };
        cond[..len as usize].to_vec()
    }
}
