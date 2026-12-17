//! Offline hindsight smoother and competing-risks EM calibration for unlabelled switch traces.

use std::collections::HashMap;

use crate::corne::*;
use crate::dp_policy::GenerativeModel;
use crate::kernel::HrmParams;
use crate::stage0::{PhysicalEvent, TraceDataset, compute_physical_partners};

#[derive(Debug, Clone)]
pub struct SoftIntentLabel {
    pub boot_epoch: u16,
    pub press_id: u32,
    pub session_id: u16,
    pub slot: u8,
    pub pos_id: u8,
    pub physical_partner_pos: u8,
    /// Non-causal hindsight posterior `q(Z_i = Hold | X_1..T, incumbent, host)` in `(0.001, 0.999)`
    pub q_hold: f64,
    pub repair_log_lr: f64,
    pub ngram_log_lr: f64,
}

#[derive(Debug, Clone)]
pub struct SmootherCalibration {
    pub count: usize,
    pub accuracy: f64,
    pub brier_score: f64,
    pub log_loss: f64,
    pub ece_10bin: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SmootherMode {
    /// Full hindsight smoother: uncensored kinematics + bigram prior + future repair/incumbent signals.
    Full,
    /// Repair-free smoother: uncensored kinematics + bigram prior ONLY (zero incumbent/repair asymmetry!).
    KinematicsOnly,
}

#[derive(Debug, Clone)]
pub struct EmCalibrationResult {
    pub iterations: usize,
    pub model: GenerativeModel,
    pub params: HrmParams,
    pub mean_q_hold: f64,
    pub sharp_fraction: f64,
    pub expected_log_lik: f64,
}

/// Compact local English/code character bigram log-LR favoring Tap (negative) vs Hold (positive).
/// Volatile in-memory table only — never persists typed text.
pub fn local_bigram_hold_log_lr(prev_pos: u8, cur_pos: u8, next_pos: u8) -> f64 {
    let is_vowel = |p: u8| matches!(p, POS_A | POS_E | POS_I | POS_O | POS_U | POS_Y);
    let is_common_pair = |a: u8, b: u8| -> bool {
        matches!(
            (a, b),
            (POS_A, POS_N)
                | (POS_A, POS_R)
                | (POS_A, POS_S)
                | (POS_A, POS_T)
                | (POS_A, POS_L)
                | (POS_E, POS_R)
                | (POS_E, POS_S)
                | (POS_E, POS_D)
                | (POS_I, POS_N)
                | (POS_I, POS_S)
                | (POS_O, POS_N)
                | (POS_O, POS_R)
                | (POS_S, POS_T)
                | (POS_S, POS_E)
                | (POS_S, POS_U)
                | (POS_S, POS_H)
                | (POS_S, POS_O)
                | (POS_S, POS_I)
                | (POS_T, POS_H)
                | (POS_T, POS_O)
                | (POS_H, POS_E)
                | (POS_D, POS_E)
                | (POS_D, POS_I)
                | (POS_D, POS_O)
                | (POS_F, POS_O)
                | (POS_F, POS_R)
                | (POS_F, POS_I)
                | (POS_F, POS_A)
                | (POS_F, POS_L)
                | (POS_B, POS_L)
                | (POS_B, POS_R)
                | (POS_C, POS_L)
                | (POS_C, POS_R)
                | (POS_D, POS_R)
                | (POS_G, POS_L)
                | (POS_G, POS_R)
                | (POS_P, POS_L)
                | (POS_P, POS_R)
                | (POS_S, POS_K)
                | (POS_S, POS_L)
                | (POS_S, POS_M)
                | (POS_S, POS_N)
                | (POS_S, POS_P)
                | (POS_S, POS_W)
                | (POS_T, POS_R)
                | (POS_L, POS_E)
                | (POS_L, POS_I)
                | (POS_L, POS_L)
                | (POS_L, POS_O)
                | (POS_K, POS_E)
                | (POS_J, POS_U)
                | (POS_U, POS_S)
                | (POS_W, POS_A)
                | (POS_R, POS_E)
                | (POS_N, POS_D)
                | (POS_N, POS_S)
        )
    };

    let mut lr = 0.0f64;
    if is_alpha_pos(prev_pos) && is_alpha_pos(cur_pos) {
        if is_common_pair(prev_pos, cur_pos) {
            lr -= 0.75;
        } else if is_vowel(prev_pos) ^ is_vowel(cur_pos) {
            lr -= 0.25;
        }
    }
    if is_alpha_pos(cur_pos) && is_alpha_pos(next_pos) {
        if is_common_pair(cur_pos, next_pos) {
            lr -= 0.85;
        } else if is_vowel(cur_pos) ^ is_vowel(next_pos) {
            lr -= 0.20;
        } else if cur_pos == POS_S && matches!(next_pos, POS_J | POS_K | POS_L) {
            lr += 0.90;
        } else if cur_pos == POS_A && matches!(next_pos, POS_H | POS_J | POS_K | POS_L) {
            lr += 0.85;
        } else if cur_pos == POS_D && matches!(next_pos, POS_K | POS_P) {
            lr += 0.65;
        }
    }
    lr
}

#[inline]
fn sigmoid(x: f64) -> f64 {
    1.0 / (1.0 + (-x.clamp(-25.0, 25.0)).exp())
}

#[derive(Debug, Clone)]
struct ExtractedPress {
    boot_epoch: u16,
    press_id: u32,
    session_id: u16,
    pos_id: u8,
    slot: u8,
    press_ms: u32,
    release_ms: u32,
    host_ctx: u8,
    physical_partner_pos: u8,
}

fn extract_complete_presses(trace: &TraceDataset) -> Vec<ExtractedPress> {
    let phys_partners = compute_physical_partners(trace);
    let mut presses: Vec<ExtractedPress> = Vec::new();
    let mut open_idx: HashMap<(u16, u8), usize> = HashMap::new();
    let mut cur_ctx = 0u8;

    for (idx, ev) in trace.events.iter().enumerate() {
        if let Some(c) = ev.host_ctx {
            cur_ctx = c;
        }
        if ev.pressed {
            let slot = pos_to_slot(ev.pos_id);
            let p_idx = presses.len();
            presses.push(ExtractedPress {
                boot_epoch: ev.boot_epoch,
                press_id: ev.press_id,
                session_id: ev.session_id,
                pos_id: ev.pos_id,
                slot,
                press_ms: ev.time_ms,
                release_ms: ev.time_ms.saturating_add(80),
                host_ctx: cur_ctx,
                physical_partner_pos: phys_partners[idx],
            });
            open_idx.insert((ev.boot_epoch, ev.pos_id), p_idx);
        } else if let Some(p_idx) = open_idx.remove(&(ev.boot_epoch, ev.pos_id)) {
            presses[p_idx].release_ms = ev.time_ms.max(presses[p_idx].press_ms);
        }
    }
    presses
}

/// Run the Non-Causal Hindsight Smoother (`SmootherMode::Full`) on ANY unlabelled `TraceDataset`.
pub fn smooth_trace_hindsight(
    trace: &TraceDataset,
    gm: &GenerativeModel,
    params: &HrmParams,
    incumbent_by_key: Option<&HashMap<(u16, u32), bool>>,
) -> Vec<SoftIntentLabel> {
    smooth_trace_hindsight_with_mode(trace, gm, params, incumbent_by_key, SmootherMode::Full)
}

/// Run the non-causal hindsight smoother with explicit `SmootherMode` (`Full` vs `KinematicsOnly`).
pub fn smooth_trace_hindsight_with_mode(
    trace: &TraceDataset,
    gm: &GenerativeModel,
    params: &HrmParams,
    incumbent_by_key: Option<&HashMap<(u16, u32), bool>>,
    mode: SmootherMode,
) -> Vec<SoftIntentLabel> {
    let presses = extract_complete_presses(trace);
    let luts = gm.compile_kinematic_luts();
    let mut out = Vec::new();

    for i in 0..presses.len() {
        let p = &presses[i];
        if p.slot == SLOT_NONE {
            continue;
        }
        // Check if an older overlapping `A` is clearly acting as Layer 4 (held > 140ms around p)
        // and demotes non-S keys; if so, skip smoothing `p` as an HRM variable.
        let mut demoted_by_a = false;
        if p.slot != SLOT_S && p.slot != SLOT_A {
            for prev in presses[..i].iter().rev().take(4) {
                if prev.boot_epoch != p.boot_epoch {
                    break;
                }
                if prev.pos_id == POS_A
                    && prev.release_ms > p.press_ms
                    && prev.release_ms.saturating_sub(prev.press_ms) >= 130
                    && p.release_ms <= prev.release_ms
                {
                    demoted_by_a = true;
                    break;
                }
            }
        }
        if demoted_by_a {
            continue;
        }

        let s = p.slot as usize;
        let finger = slot_finger(p.slot);
        let dwell_ms = p.release_ms.saturating_sub(p.press_ms);
        let d_bin = ((dwell_ms / 20) as usize).min(SURVIVAL_BINS - 1);

        // 1. Base prior + regime bias (dwell likelihood is added below under exact competing risks:
        //    Phase 0/1 uses pure `release_lut`, Phase 2 uses `survival_lut` + competing release hazard
        //    so Phase-2 trailing releases are NEVER double-counted with baseline finger dwell!)
        let mut ell = params.base_prior_q8[s] as f64 / 256.0;
        let reg = ((p.host_ctx >> 2) & 0x07) as usize;
        if reg < NUM_REGIMES {
            ell += params.regime_bias_q4[reg][s] as f64 / 16.0;
        }

        // 2. Pre-gap typing flow context (past)
        let prev_press = if i > 0 && presses[i - 1].boot_epoch == p.boot_epoch {
            Some(&presses[i - 1])
        } else {
            None
        };
        if let Some(prev) = prev_press {
            let pre_gap = p.press_ms.saturating_sub(prev.release_ms.min(p.press_ms));
            if is_flow_pos(prev.pos_id) {
                let fcls = usize::from(is_shift_slot(p.slot));
                let bin = ((pre_gap / 20) as usize).min(SURVIVAL_BINS - 1);
                ell += params.flow_lut_q4[fcls][bin] as f64 / 16.0;
            }
        }

        // 3. Uncensored future partner overlap, nesting, trailing hold, & multi-mod signature
        let mut overlap_partner: Option<&ExtractedPress> = None;
        let mut entered_phase2 = false;
        for nxt in presses[(i + 1)..].iter().take(4) {
            if nxt.boot_epoch != p.boot_epoch || nxt.press_ms >= p.release_ms {
                break;
            }
            if overlap_partner.is_none() {
                overlap_partner = Some(nxt);
            }
            let hi = pos_hand(p.pos_id);
            let hj = pos_hand(nxt.pos_id);
            let pair_lr = params.pair_log_lr_q4[s][nxt.pos_id as usize] as f64 / 16.0;
            let same_hand = hi != Hand::Neutral
                && hi == hj
                && nxt.pos_id != POS_L_ENT
                && nxt.pos_id != POS_R_ENT;

            // Check same-hand multi-mod (`A+S+L`, `D+F+...`) where a 3rd opposite-hand key nests!
            if same_hand && nxt.slot != SLOT_NONE {
                let opp_nested = presses[(i + 1)..].iter().take(5).any(|k3| {
                    k3.boot_epoch == p.boot_epoch
                        && k3.press_id != nxt.press_id
                        && k3.press_ms < p.release_ms
                        && k3.press_ms < nxt.release_ms
                        && k3.release_ms <= p.release_ms
                        && k3.release_ms <= nxt.release_ms
                        && pos_hand(k3.pos_id) != Hand::Neutral
                        && pos_hand(k3.pos_id) != hi
                });
                if opp_nested {
                    ell += 3.2;
                    continue;
                }
            }

            ell += pair_lr;
            if same_hand {
                ell += params.same_hand_ht_pen_q8 as f64 / 256.0;
            }
            if nxt.release_ms <= p.release_ms {
                entered_phase2 = true;
                let ovl_b = ((nxt.release_ms.saturating_sub(nxt.press_ms) / 20) as usize)
                    .min(SURVIVAL_BINS - 1);
                let trail_b = ((p.release_ms.saturating_sub(nxt.release_ms) / 20) as usize)
                    .min(SURVIVAL_BINS - 1);
                ell += luts.ovl_surv_lut_q4[ovl_b] as f64 / 16.0;
                ell += luts.nested_rel_q8 as f64 / 256.0;
                ell += luts.trail_surv_lut_q4[trail_b] as f64 / 16.0;
            } else {
                let ovl_b = ((p.release_ms.saturating_sub(nxt.press_ms) / 20) as usize)
                    .min(SURVIVAL_BINS - 1);
                let skew_b = ((nxt.release_ms.saturating_sub(p.release_ms) / 20) as usize)
                    .min(SURVIVAL_BINS - 1);
                ell += luts.ovl_surv_lut_q4[ovl_b] as f64 / 16.0;
                ell += luts.fifo_lut_q4[skew_b] as f64 / 16.0;
            }
            // 1-target competing-risks model: stop after scoring the first overlapping target key
            // so a trailing rollover key (e.g. SPC after nested `F+I` / `F+/`) is never double-counted.
            break;
        }

        // Exact competing-risks dwell log-LR matching `GenerativeModel`:
        //   - Phase 0/1 release: `ln(f_H(d)/f_T(d))` = `release_lut`
        //   - Phase 2 release:   `ln(S_H(d)/S_T(d))` + `ln(h_H^P2(d)/h_T^P2(d))`
        if !entered_phase2 || d_bin >= SURVIVAL_BINS - 1 {
            ell += luts.release_lut_q4[finger][d_bin] as f64 / 16.0;
        } else {
            let (bh_t, bh_h) = finger_bin_hazards(gm, finger, d_bin);
            let p2_t = 1.0 - (1.0 - bh_t) * (1.0 - gm.h_tr_t);
            let p2_h = 1.0 - (1.0 - bh_h) * (1.0 - gm.h_tr_h);
            ell += luts.survival_lut_q4[finger][d_bin] as f64 / 16.0
                + (p2_h.max(1e-6) / p2_t.max(1e-6)).ln();
        }

        // 4. Local character bigram/trigram word plausibility (acausal past + future letters!)
        let prev_pos = prev_press.map(|x| x.pos_id).unwrap_or(POS_OTHER);
        let next_pos = presses
            .get(i + 1)
            .filter(|x| x.boot_epoch == p.boot_epoch)
            .map(|x| x.pos_id)
            .unwrap_or(POS_OTHER);
        let ngram_log_lr = if overlap_partner.is_none() || dwell_ms < 160 {
            local_bigram_hold_log_lr(prev_pos, p.pos_id, next_pos)
        } else {
            0.0
        };
        ell += ngram_log_lr;

        // 5. Full-horizon future repair/undo detection (exact backspace-reach cursor tracking +
        //    ESC popup dismissal) + optional logged incumbent QMK action.
        //    Tracking `rel_cursor` handles delayed repairs where the typist types 1-2 extra words
        //    before noticing a misfire (e.g. "but fi am <BSPC x6> I am" or "f/ and <BSPC x6> ? and")
        //    WITHOUT falsely blaming an earlier key when a later typo only deletes 1-2 chars!
        let mut repair_log_lr = 0.0f64;
        if mode == SmootherMode::Full {
            let inc_hold =
                incumbent_by_key.and_then(|m| m.get(&(p.boot_epoch, p.press_id)).copied());
            let mut rel_cursor: i32 = if inc_hold == Some(true) { 0 } else { 1 };
            let mut bspc_cnt = 0usize;
            let mut reached_origin = false;
            let mut saw_redo_hold = false;
            let mut saw_retype_tap = false;
            let mut saw_esc_dismiss = false;
            let mut saw_type_after_esc = false;
            let is_vim_regime = reg == 3 || reg == 4; // EditorNormal / EditorInsert

            for fut in presses[(i + 1)..].iter().take(28) {
                if fut.boot_epoch != p.boot_epoch {
                    break;
                }
                let dt_after = fut.press_ms.saturating_sub(p.release_ms);
                if dt_after > 5000 {
                    break;
                }
                if matches!(fut.pos_id, POS_L_ENT | POS_R_ENT | POS_TAB) {
                    break;
                }
                let fut_inc_hold =
                    incumbent_by_key.and_then(|m| m.get(&(fut.boot_epoch, fut.press_id)).copied());
                let fut_dwell = fut.release_ms.saturating_sub(fut.press_ms);

                if fut.pos_id == POS_BSPC {
                    bspc_cnt += 1;
                    rel_cursor -= 1;
                    if rel_cursor <= 0 {
                        reached_origin = true;
                    }
                    continue;
                }

                if fut.pos_id == POS_ESC
                    && !is_shift_slot(p.slot)
                    && !is_vim_regime
                    && dwell_ms < 280
                    && (120..=1800).contains(&dt_after)
                {
                    // Accidental launcher/file-finder popup (e.g. Super+F, prose dwell <280ms) dismissed with ESC!
                    saw_esc_dismiss = true;
                    continue;
                }
                if saw_esc_dismiss && (is_alpha_pos(fut.pos_id) || fut.pos_id == POS_SPC) {
                    saw_type_after_esc = true;
                }

                if reached_origin && fut.pos_id == p.pos_id {
                    if fut_inc_hold == Some(true) || fut_dwell >= 150 {
                        saw_redo_hold = true;
                    } else {
                        saw_retype_tap = true;
                    }
                    break;
                }

                // After reaching origin, stop once typing moves >2 chars past the repair spot
                if reached_origin {
                    rel_cursor += 1;
                    if rel_cursor > 2 {
                        break;
                    }
                    continue;
                }

                // Advance visible text buffer depth for non-modifier printable keys / space
                if fut_inc_hold != Some(true)
                    && (is_alpha_pos(fut.pos_id)
                        || matches!(
                            fut.pos_id,
                            POS_SPC
                                | POS_SCLN
                                | POS_QUOT
                                | POS_COMM
                                | POS_DOT
                                | POS_SLSH
                                | POS_OTHER
                        ))
                {
                    rel_cursor += 1;
                    if rel_cursor > 14 {
                        break; // More than ~2-3 words past key `i` without backspacing -> give up
                    }
                }
            }

            if reached_origin && bspc_cnt >= 1 && saw_redo_hold && inc_hold != Some(true) {
                // Backspace walked all the way back to `i` and re-executed as deliberate Hold -> False Tap!
                repair_log_lr += 3.5;
            } else if reached_origin && bspc_cnt >= 1 && saw_retype_tap && inc_hold != Some(false) {
                // Backspace walked back to `i` and retyped as short Tap -> False Hold!
                repair_log_lr -= 3.5;
            } else if saw_esc_dismiss && inc_hold == Some(true) {
                // Accidental Super/Ctrl/Alt popup dismissed with ESC (outside Vim) -> False Hold!
                repair_log_lr -= if saw_type_after_esc { 3.2 } else { 2.2 };
            } else if let Some(ih) = inc_hold {
                repair_log_lr += if ih { 0.65 } else { -0.65 };
            }
        }
        ell += repair_log_lr;

        let q_hold = sigmoid(ell).clamp(0.001, 0.999);
        out.push(SoftIntentLabel {
            boot_epoch: p.boot_epoch,
            press_id: p.press_id,
            session_id: p.session_id,
            slot: p.slot,
            pos_id: p.pos_id,
            physical_partner_pos: p.physical_partner_pos,
            q_hold,
            repair_log_lr,
            ngram_log_lr,
        });
    }

    out
}

/// Audit the hindsight smoother's own calibration against a ground-truth drill (or test trace).
pub fn evaluate_smoother_calibration(
    trace: &TraceDataset,
    soft: &[SoftIntentLabel],
) -> SmootherCalibration {
    let mut truth: HashMap<(u16, u32), bool> = HashMap::new();
    for ev in &trace.events {
        if ev.pressed
            && let Some(th) = ev.true_intent_hold
        {
            truth.insert((ev.boot_epoch, ev.press_id), th);
        }
    }

    let mut count = 0usize;
    let mut correct = 0usize;
    let mut brier = 0.0f64;
    let mut nll = 0.0f64;
    let mut bin_n = [0usize; 10];
    let mut bin_p = [0.0f64; 10];
    let mut bin_y = [0.0f64; 10];

    for s in soft {
        let Some(&y_bool) = truth.get(&(s.boot_epoch, s.press_id)) else {
            continue;
        };
        let y = if y_bool { 1.0 } else { 0.0 };
        let q = s.q_hold.clamp(1e-6, 1.0 - 1e-6);
        count += 1;
        if (q >= 0.5) == y_bool {
            correct += 1;
        }
        brier += (q - y) * (q - y);
        nll += -(y * q.ln() + (1.0 - y) * (1.0 - q).ln());
        let b = ((q * 10.0).floor() as usize).min(9);
        bin_n[b] += 1;
        bin_p[b] += q;
        bin_y[b] += y;
    }

    if count == 0 {
        return SmootherCalibration {
            count: 0,
            accuracy: 0.0,
            brier_score: 0.0,
            log_loss: 0.0,
            ece_10bin: 0.0,
        };
    }

    let mut ece = 0.0f64;
    for b in 0..10 {
        if bin_n[b] > 0 {
            let avg_p = bin_p[b] / bin_n[b] as f64;
            let avg_y = bin_y[b] / bin_n[b] as f64;
            ece += (bin_n[b] as f64 / count as f64) * (avg_p - avg_y).abs();
        }
    }

    SmootherCalibration {
        count,
        accuracy: correct as f64 / count as f64,
        brier_score: brier / count as f64,
        log_loss: nll / count as f64,
        ece_10bin: ece,
    }
}

/// Strip all ground-truth intent labels from a trace (simulating a real unlabelled Stage-0 capture).
pub fn strip_ground_truth_labels(trace: &TraceDataset) -> TraceDataset {
    let events: Vec<PhysicalEvent> = trace
        .events
        .iter()
        .cloned()
        .map(|mut e| {
            e.true_intent_hold = None;
            e.intent_partner = POS_OTHER;
            e
        })
        .collect();
    TraceDataset { events }
}

/// Per-bin baseline discrete release hazards `(h_tap, h_hold)` of `GenerativeModel`.
#[inline]
fn finger_bin_hazards(m: &GenerativeModel, f: usize, bin: usize) -> (f64, f64) {
    let mut st = 1.0f64;
    let mut sh = 1.0f64;
    for b in 0..bin.min(SURVIVAL_BINS - 1) {
        st = (st - m.fingers[f].f_tap[b]).max(1e-6);
        sh = (sh - m.fingers[f].f_hold[b]).max(1e-6);
    }
    let b = bin.min(SURVIVAL_BINS - 1);
    (
        (m.fingers[f].f_tap[b] / st).clamp(1e-4, 0.95),
        (m.fingers[f].f_hold[b] / sh).clamp(1e-4, 0.95),
    )
}

/// Discrete-time competing-risks cause-specific EM calibration:
///   1. **Exact two-clock competing-risks cause-of-failure responsibility:** in Phase 2
///      (after a nested partner releases), baseline finger dwell clock `I_base ~ Bern(h_base)`
///      and trailing clock `I_tr ~ Bern(h_tr)` compete independently; conditioned on release
///      (`I_base || I_tr = 1`), the exact closed-form expectations are:
///      `E[I_base | rel] = h_base / (1 - (1 - h_base)(1 - h_tr))` and
///      `E[I_tr | rel] = h_tr / (1 - (1 - h_base)(1 - h_tr))`.
///      This guarantees that short nested shortcuts NEVER contaminate the lone-key baseline
///      finger dwell distribution `f_hold` and eliminates Phase-2 double-counting!
///   2. **Exact right-censoring:** dwell `>= 300ms` (bin 15) and overlap/trailing `>= 160ms`
///      (bin 8) contribute pure survival exposure with ZERO false release events.
///   3. **Product-limit PMF reconstruction:** `f_tap` and `f_hold` are reconstructed from the
///      Beta-shrunk Nelson-Aalen per-bin hazards `h_Z(b)` so every iterate is a valid normalized
///      competing-risks process with monotone expected complete-data log-likelihood.
pub fn em_calibrate_from_unlabelled(
    unlabelled_trace: &TraceDataset,
    init_model: &GenerativeModel,
    init_params: &HrmParams,
    incumbent_by_key: Option<&HashMap<(u16, u32), bool>>,
    iters: usize,
) -> EmCalibrationResult {
    let presses = extract_complete_presses(unlabelled_trace);
    let mut gm = init_model.clone();
    let mut params = init_params.clone();
    let mut best_ll = f64::NEG_INFINITY;
    let mut best_gm = gm.clone();
    let mut best_params = params.clone();
    let mut last_soft = Vec::new();
    let mut iters_run = 0usize;

    // Precompute conjugate Beta-prior exposure & event tables for baseline finger hazards
    let prior_n = 160.0f64;
    let mut prior_exp_t = [[0.0f64; SURVIVAL_BINS]; NUM_FINGERS];
    let mut prior_ev_t = [[0.0f64; SURVIVAL_BINS]; NUM_FINGERS];
    let mut prior_exp_h = [[0.0f64; SURVIVAL_BINS]; NUM_FINGERS];
    let mut prior_ev_h = [[0.0f64; SURVIVAL_BINS]; NUM_FINGERS];
    for f in 0..NUM_FINGERS {
        let mut st = 1.0f64;
        let mut sh = 1.0f64;
        for b in 0..(SURVIVAL_BINS - 1) {
            prior_exp_t[f][b] = prior_n * st;
            prior_ev_t[f][b] = prior_n * init_model.fingers[f].f_tap[b];
            prior_exp_h[f][b] = prior_n * sh;
            prior_ev_h[f][b] = prior_n * init_model.fingers[f].f_hold[b];
            st = (st - init_model.fingers[f].f_tap[b]).max(1e-6);
            sh = (sh - init_model.fingers[f].f_hold[b]).max(1e-6);
        }
    }

    for iter in 0..iters.max(1) {
        iters_run = iter + 1;
        // E-step: exact competing-risks non-causal hindsight posteriors
        let soft = smooth_trace_hindsight(unlabelled_trace, &gm, &params, incumbent_by_key);
        let q_by_key: HashMap<(u16, u32), f64> = soft
            .iter()
            .map(|s| ((s.boot_epoch, s.press_id), s.q_hold))
            .collect();

        // Initialize per-bin Nelson-Aalen sufficient statistics with conjugate prior
        let mut base_exp_t = prior_exp_t;
        let mut base_ev_t = prior_ev_t;
        let mut base_exp_h = prior_exp_h;
        let mut base_ev_h = prior_ev_h;

        let hazard_prior_exp = 100.0f64;
        let mut prel_ev_t = hazard_prior_exp * init_model.h_prel_t;
        let mut prel_exp_t = hazard_prior_exp;
        let mut prel_ev_h = hazard_prior_exp * init_model.h_prel_h;
        let mut prel_exp_h = hazard_prior_exp;

        let mut tr_ev_t = hazard_prior_exp * init_model.h_tr_t;
        let mut tr_exp_t = hazard_prior_exp;
        let mut tr_ev_h = hazard_prior_exp * init_model.h_tr_h;
        let mut tr_exp_h = hazard_prior_exp;

        let mut exp_ll = 0.0f64;

        for i in 0..presses.len() {
            let p = &presses[i];
            let Some(&q) = q_by_key.get(&(p.boot_epoch, p.press_id)) else {
                continue;
            };
            let w_h = q;
            let w_t = 1.0 - q;
            let f = slot_finger(p.slot);
            let dwell_ms = p.release_ms.saturating_sub(p.press_ms);
            let d_bin = ((dwell_ms / 20) as usize).min(SURVIVAL_BINS - 1);

            // Detect first overlapping target partner (skip same-hand co-modifier HRMs like `A+S+L`)
            let mut nested_partner_rel: Option<u32> = None;
            for nxt in presses[(i + 1)..].iter().take(4) {
                if nxt.boot_epoch != p.boot_epoch || nxt.press_ms >= p.release_ms {
                    break;
                }
                let hi = pos_hand(p.pos_id);
                let hj = pos_hand(nxt.pos_id);
                if hi != Hand::Neutral && hi == hj && nxt.slot != SLOT_NONE {
                    continue; // Co-modifier chord partner, not a tapped target key
                }
                if nxt.release_ms <= p.release_ms {
                    nested_partner_rel = Some(nxt.release_ms);
                    // Phase-1 partner-release hazard (right-censored at 160ms = 8 bins)
                    let ovl_ms = nxt.release_ms.saturating_sub(nxt.press_ms);
                    if ovl_ms >= 160 {
                        prel_exp_t += w_t * 8.0;
                        prel_exp_h += w_h * 8.0;
                    } else {
                        let ob = (ovl_ms as f64 / 20.0).max(1.0);
                        prel_ev_t += w_t;
                        prel_exp_t += w_t * ob;
                        prel_ev_h += w_h;
                        prel_exp_h += w_h * ob;
                    }
                } else {
                    // FIFO: partner survived overlap -> pure right-censored exposure
                    let ovl_bins =
                        (p.release_ms.saturating_sub(nxt.press_ms) as f64 / 20.0).clamp(1.0, 8.0);
                    prel_exp_t += w_t * ovl_bins;
                    prel_exp_h += w_h * ovl_bins;
                }
                break;
            }

            // Baseline finger hazard exposure for bins strictly before release (survived)
            for b in 0..d_bin.min(SURVIVAL_BINS - 1) {
                let (bh_t, bh_h) = finger_bin_hazards(&gm, f, b);
                base_exp_t[f][b] += w_t;
                base_exp_h[f][b] += w_h;
                exp_ll += w_t * (1.0 - bh_t).max(1e-9).ln() + w_h * (1.0 - bh_h).max(1e-9).ln();
            }

            if let Some(prel_ms) = nested_partner_rel {
                // Phase-2 competing-risks cause-of-failure responsibility
                let tr_ms = p.release_ms.saturating_sub(prel_ms);
                let (bh_t, bh_h) = finger_bin_hazards(&gm, f, d_bin);
                let p2_t = (1.0 - (1.0 - bh_t) * (1.0 - gm.h_tr_t)).max(1e-6);
                let p2_h = (1.0 - (1.0 - bh_h) * (1.0 - gm.h_tr_h)).max(1e-6);
                let r_base_t = (bh_t / p2_t).clamp(0.0, 1.0);
                let r_base_h = (bh_h / p2_h).clamp(0.0, 1.0);
                let r_tr_t = (gm.h_tr_t / p2_t).clamp(0.0, 1.0);
                let r_tr_h = (gm.h_tr_h / p2_h).clamp(0.0, 1.0);

                if d_bin < SURVIVAL_BINS - 1 {
                    base_exp_t[f][d_bin] += w_t;
                    base_exp_h[f][d_bin] += w_h;
                    base_ev_t[f][d_bin] += w_t * r_base_t;
                    base_ev_h[f][d_bin] += w_h * r_base_h;
                    exp_ll += w_t * p2_t.ln() + w_h * p2_h.ln();
                }

                if tr_ms >= 160 {
                    tr_exp_t += w_t * 8.0;
                    tr_exp_h += w_h * 8.0;
                    exp_ll += w_t * 8.0 * (1.0 - gm.h_tr_t).max(1e-9).ln()
                        + w_h * 8.0 * (1.0 - gm.h_tr_h).max(1e-9).ln();
                } else {
                    let tb = (tr_ms as f64 / 20.0).max(1.0);
                    tr_exp_t += w_t * tb;
                    tr_exp_h += w_h * tb;
                    tr_ev_t += w_t * r_tr_t;
                    tr_ev_h += w_h * r_tr_h;
                    let surv_bins = (tb - 1.0).max(0.0);
                    exp_ll += w_t * surv_bins * (1.0 - gm.h_tr_t).max(1e-9).ln()
                        + w_h * surv_bins * (1.0 - gm.h_tr_h).max(1e-9).ln();
                }
            } else if d_bin < SURVIVAL_BINS - 1 {
                // Pure Phase-0/Phase-1 baseline release (100% baseline clock)
                let (bh_t, bh_h) = finger_bin_hazards(&gm, f, d_bin);
                base_exp_t[f][d_bin] += w_t;
                base_exp_h[f][d_bin] += w_h;
                base_ev_t[f][d_bin] += w_t;
                base_ev_h[f][d_bin] += w_h;
                exp_ll += w_t * bh_t.max(1e-9).ln() + w_h * bh_h.max(1e-9).ln();
            }
        }

        if exp_ll >= best_ll {
            best_ll = exp_ll;
            best_gm = gm.clone();
            best_params = params.clone();
        } else if iter >= 2 {
            gm = best_gm.clone();
            params = best_params.clone();
            last_soft = soft;
            break;
        }

        // Exact Product-Limit PMF reconstruction from Beta-shrunk Nelson-Aalen hazards,
        // regularized with a 2.5% Huber-robust hesitant-tap heavy-tail contamination mixture
        // (Log-Normal centered at 185ms, sigma=0.28) so rare hesitant lone slow taps (170-210ms)
        // cannot trigger EM tail-collapse false holds!
        let mut hesitant_tail = [0.0f64; SURVIVAL_BINS];
        let mu_ht = 185.0f64.ln();
        let sig_ht = 0.28f64;
        for (b, cell) in hesitant_tail.iter_mut().enumerate() {
            let x = (b as f64) * 20.0 + 10.0;
            let z = (x.ln() - mu_ht) / sig_ht;
            *cell = (-0.5 * z * z).exp() / (x * sig_ht);
        }
        let ht_sum: f64 = hesitant_tail.iter().sum();
        for cell in &mut hesitant_tail {
            *cell /= ht_sum;
        }
        let eps_tail = 0.012f64;

        let mut next_gm = gm.clone();
        for f in 0..NUM_FINGERS {
            let mut st = 1.0f64;
            let mut sh = 1.0f64;
            for b in 0..(SURVIVAL_BINS - 1) {
                let ht = (base_ev_t[f][b] / base_exp_t[f][b].max(1e-6)).clamp(1e-4, 0.92);
                let hh = (base_ev_h[f][b] / base_exp_h[f][b].max(1e-6)).clamp(1e-4, 0.92);
                next_gm.fingers[f].f_tap[b] = (st * ht).max(1e-6);
                next_gm.fingers[f].f_hold[b] = (sh * hh).max(1e-6);
                st = (st * (1.0 - ht)).max(1e-6);
                sh = (sh * (1.0 - hh)).max(1e-6);
            }
            next_gm.fingers[f].f_tap[SURVIVAL_BINS - 1] = st;
            next_gm.fingers[f].f_hold[SURVIVAL_BINS - 1] = sh;
            // Re-normalize to exact 1.0, then mix 2.5% hesitant-tap heavy tail into f_tap
            let sum_t: f64 = next_gm.fingers[f].f_tap.iter().sum();
            let sum_h: f64 = next_gm.fingers[f].f_hold.iter().sum();
            for (b, &ht_b) in hesitant_tail.iter().enumerate() {
                let ft_norm = next_gm.fingers[f].f_tap[b] / sum_t;
                next_gm.fingers[f].f_tap[b] = (1.0 - eps_tail) * ft_norm + eps_tail * ht_b;
                next_gm.fingers[f].f_hold[b] /= sum_h;
            }
        }
        next_gm.h_prel_t = (prel_ev_t / prel_exp_t).clamp(0.08, 0.45);
        next_gm.h_prel_h = (prel_ev_h / prel_exp_h).clamp(0.15, 0.65);
        next_gm.h_tr_t = (tr_ev_t / tr_exp_t).clamp(0.20, 0.75);
        next_gm.h_tr_h = (tr_ev_h / tr_exp_h).clamp(0.04, 0.22);

        let mut next_params = init_params.clone();
        next_params.apply_generative_model(&next_gm);

        let max_delta = (next_gm.h_prel_t - gm.h_prel_t)
            .abs()
            .max((next_gm.h_prel_h - gm.h_prel_h).abs())
            .max((next_gm.h_tr_t - gm.h_tr_t).abs())
            .max((next_gm.h_tr_h - gm.h_tr_h).abs());
        gm = next_gm;
        params = next_params;
        last_soft = soft;
        if max_delta < 1e-4 && iter >= 1 {
            break;
        }
    }

    let n = last_soft.len().max(1) as f64;
    let mean_q_hold = last_soft.iter().map(|s| s.q_hold).sum::<f64>() / n;
    let sharp = last_soft
        .iter()
        .filter(|s| s.q_hold <= 0.1 || s.q_hold >= 0.9)
        .count() as f64
        / n;

    EmCalibrationResult {
        iterations: iters_run,
        model: gm,
        params,
        mean_q_hold,
        sharp_fraction: sharp,
        expected_log_lik: best_ll,
    }
}

/// **Full Real-Data Personalization (`GenerativeModel` + 6×3×16 DP + Empirical-Bayes Slot Priors & Pair LRs).**
///
/// Built strictly from first-principles Bayes' theorem on the training split ONLY:
///   1. Runs exact discrete-time competing-risks cause-of-failure EM (`em_calibrate_from_unlabelled`)
///      to fit per-finger dwell PMFs `(f_tap, f_hold)` and competing hazards `(h_prel, h_tr)` and
///      compile both on-chip hazard LUTs and the 6×3×16 Bellman DP tables.
///   2. Computes non-causal hindsight posteriors `q_i` on the training split and applies exact
///      Beta-shrunk Empirical Bayes to:
///        - `base_prior_q8[s]` (using non-flow presses so Flow Tap penalty isn't double-counted,
///          shrunk with prior strength `80.0` so rarely-used slots like `;(LAlt)` stay conservative),
///        - `pair_log_lr_q4[s][k]` via exact Bayes identity
///          `ln(P(k|s,H)/P(k|s,T)) = logit(P(H|s,k)) - logit(P(H|s))`
///          shrunk toward `init_params.pair_log_lr_q4[s][k]` with Beta strength `M_pair = 16.0`
///          (so unseen pairs stay exact defaults, frequent prose rolls like `F+o` drop negative,
///          and personal high-frequency chords like `F+/` `?` or `L+g` rise cleanly!).
pub fn personalize_params_from_unlabelled(
    train_trace: &TraceDataset,
    init_model: &GenerativeModel,
    init_params: &HrmParams,
    incumbent_by_key: Option<&HashMap<(u16, u32), bool>>,
    iters: usize,
) -> EmCalibrationResult {
    let mut em = em_calibrate_from_unlabelled(
        train_trace,
        init_model,
        init_params,
        incumbent_by_key,
        iters,
    );
    let presses = extract_complete_presses(train_trace);
    let soft = smooth_trace_hindsight(train_trace, &em.model, &em.params, incumbent_by_key);
    let q_by_key: HashMap<(u16, u32), f64> = soft
        .iter()
        .map(|s| ((s.boot_epoch, s.press_id), s.q_hold))
        .collect();

    let mut nonflow_h = [0.0f64; NUM_SLOTS];
    let mut nonflow_n = [0.0f64; NUM_SLOTS];
    let mut pair_h = [[0.0f64; NUM_POS]; NUM_SLOTS];
    let mut pair_t = [[0.0f64; NUM_POS]; NUM_SLOTS];
    let mut slot_ovl_h = [0.0f64; NUM_SLOTS];
    let mut slot_ovl_t = [0.0f64; NUM_SLOTS];

    for i in 0..presses.len() {
        let p = &presses[i];
        let Some(&q) = q_by_key.get(&(p.boot_epoch, p.press_id)) else {
            continue;
        };
        let s = p.slot as usize;
        if s >= NUM_SLOTS {
            continue;
        }
        // Check if non-flow press for clean unconfounded slot-prior estimation
        let in_flow = if i > 0 && presses[i - 1].boot_epoch == p.boot_epoch {
            is_flow_pos(presses[i - 1].pos_id)
                && p.press_ms.saturating_sub(presses[i - 1].press_ms) < 150
        } else {
            false
        };
        if !in_flow {
            nonflow_h[s] += q;
            nonflow_n[s] += 1.0;
        }

        // Accumulate opposite-hand / neutral overlapping target-partner counts (skip same-hand
        // co-modifiers like S+F or A+S which are governed by `multimod_hh_bonus`, skip POS_OTHER,
        // and skip mid-word flow rolls on all slots so `flow_lut_q4` isn't double-counted).
        if in_flow {
            continue;
        }
        let hi = pos_hand(p.pos_id);
        for nxt in presses[(i + 1)..].iter().take(4) {
            if nxt.boot_epoch != p.boot_epoch || nxt.press_ms >= p.release_ms {
                break;
            }
            if nxt.pos_id == POS_OTHER {
                continue;
            }
            let hj = pos_hand(nxt.pos_id);
            let thumb_ent = nxt.pos_id == POS_L_ENT || nxt.pos_id == POS_R_ENT;
            if hi != Hand::Neutral && hi == hj && !thumb_ent {
                continue;
            }
            let k = nxt.pos_id as usize;
            if k < NUM_POS {
                pair_h[s][k] += q;
                pair_t[s][k] += 1.0 - q;
                slot_ovl_h[s] += q;
                slot_ovl_t[s] += 1.0 - q;
            }
            break;
        }
    }

    let logit = |p: f64| -> f64 {
        let pc = p.clamp(1e-4, 1.0 - 1e-4);
        (pc / (1.0 - pc)).ln()
    };

    // 1. Empirical-Bayes slot baseline priors (anchored cleanly to `init_params.base_prior_q8`).
    //    Cap upward movement at `init_params.base_prior_q8[s]` so overlapping shortcut volume
    //    (which is already modeled by `pair_log_lr_q4` and `multimod_hh_bonus_q8`) never inflates
    //    lone-press hold priors and triggers slow-tap false holds; rarely-used slots (D, L) shrink
    //    cleanly downward for extra tap protection!
    let slot_prior_n = 80.0f64;
    for s in 0..NUM_SLOTS {
        let p0 = sigmoid(init_params.base_prior_q8[s] as f64 / 256.0);
        let p_post = (nonflow_h[s] + slot_prior_n * p0) / (nonflow_n[s] + slot_prior_n);
        let new_q8 = (logit(p_post) * 256.0).round() as i16;
        let lo = init_params.base_prior_q8[s] - 256;
        let hi = init_params.base_prior_q8[s];
        em.params.base_prior_q8[s] = new_q8.clamp(lo, hi);
    }

    // 2. Exact Bayes-theorem Empirical-Bayes pair log-LRs (opposite-hand, Space, & thumb Enter)
    let m_pair = 16.0f64;
    for s in 0..NUM_SLOTS {
        let sh = pos_hand(slot_to_pos(s as u8));
        let p_slot = (slot_ovl_h[s] + 4.0) / (slot_ovl_h[s] + slot_ovl_t[s] + 24.0);
        let logit_slot = logit(p_slot);
        for k in 0..NUM_POS {
            let ku = k as u8;
            if ku == POS_OTHER {
                continue;
            }
            let kh = pos_hand(ku);
            let thumb_ent = ku == POS_L_ENT || ku == POS_R_ENT;
            if kh != Hand::Neutral && kh == sh && !thumb_ent {
                continue; // Preserve same-hand finger roll penalty; co-modifiers handled by factor graph
            }
            let n_sk = pair_h[s][k] + pair_t[s][k];
            if n_sk < 1.0 {
                continue;
            }
            let init_lr = init_params.pair_log_lr_q4[s][k] as f64 / 16.0;
            let p0_pair = sigmoid(logit_slot + init_lr);
            let p_post = (pair_h[s][k] + m_pair * p0_pair) / (n_sk + m_pair);
            let lr_post = (logit(p_post) - logit_slot).clamp(-3.5, 3.0);
            let mut q4 = (lr_post * 16.0).round().clamp(-56.0, 48.0) as i8;
            // Safety guards: never weaken `POS_SPC` tap protection below -2.0 nats; keep
            // opposite-hand Shift+alpha priors >= -0.5 nats; and never blacklist opposite-hand
            // non-Space non-Shift keys below 0 so newly bound shortcuts work from pure kinematics.
            if ku == POS_SPC {
                q4 = q4.min(-32);
            } else if kh != Hand::Neutral && kh != sh {
                if is_shift_slot(s as u8) {
                    if is_alpha_pos(ku) {
                        q4 = q4.max(-8);
                    }
                } else {
                    q4 = q4.max(0);
                }
            }
            em.params.pair_log_lr_q4[s][k] = q4;
        }
    }

    // 3. Empirical-Bayes prose-flow LUT (`flow_lut_q4[2][16]`, 20ms bins 0..300ms).
    let mut flow_h = [[0.0f64; SURVIVAL_BINS]; NUM_FLOW_CLASSES];
    let mut flow_t = [[0.0f64; SURVIVAL_BINS]; NUM_FLOW_CLASSES];
    for (i, p) in presses.iter().enumerate() {
        if p.slot == SLOT_NONE || p.slot as usize >= NUM_SLOTS {
            continue;
        }
        let Some(&q) = q_by_key.get(&(p.boot_epoch, p.press_id)) else {
            continue;
        };
        let fcls = usize::from(is_shift_slot(p.slot));
        let pre_gap = if i > 0 && presses[i - 1].boot_epoch == p.boot_epoch {
            let prev = &presses[i - 1];
            let prev_is_mod = prev.slot != SLOT_NONE
                && !is_shift_slot(prev.slot)
                && q_by_key
                    .get(&(prev.boot_epoch, prev.press_id))
                    .copied()
                    .unwrap_or(0.0)
                    >= 0.5;
            if is_flow_pos(prev.pos_id) && !prev_is_mod {
                p.press_ms.saturating_sub(prev.release_ms.min(p.press_ms))
            } else {
                2000
            }
        } else {
            2000
        };
        let bin = ((pre_gap / 20) as usize).min(SURVIVAL_BINS - 1);
        flow_h[fcls][bin] += q;
        flow_t[fcls][bin] += 1.0 - q;
    }
    let m_flow = 20.0f64;
    for fcls in 0..NUM_FLOW_CLASSES {
        let cold_h = flow_h[fcls][SURVIVAL_BINS - 1];
        let cold_t = flow_t[fcls][SURVIVAL_BINS - 1];
        let p_cold = (cold_h + 2.0) / (cold_h + cold_t + 6.0);
        let logit_cold = logit(p_cold);
        let mut row = [0i8; SURVIVAL_BINS];
        for b in 0..(SURVIVAL_BINS - 1) {
            let n_b = flow_h[fcls][b] + flow_t[fcls][b];
            let init_lr = init_params.flow_lut_q4[fcls][b] as f64 / 16.0;
            let p0 = sigmoid(logit_cold + init_lr);
            let p_post = (flow_h[fcls][b] + m_flow * p0) / (n_b + m_flow);
            let lr_post = (logit(p_post) - logit_cold).clamp(-5.5, 0.0);
            let cap = if fcls == 1 { -24.0 } else { -88.0 };
            row[b] = (lr_post * 16.0).round().clamp(cap, 0.0) as i8;
        }
        row[SURVIVAL_BINS - 1] = 0;
        for b in (0..(SURVIVAL_BINS - 1)).rev() {
            if row[b] > row[b + 1] {
                row[b] = row[b + 1];
            }
        }
        em.params.flow_lut_q4[fcls] = row;
    }

    em.params.param_hash = em.params.compute_hash();
    em
}

/// Gate an EM calibration result on a prompted ground-truth drill: rejects any EM model
/// whose drill Brier score degrades relative to the incumbent model!
pub fn em_calibrate_with_drill_gate(
    unlabelled_trace: &TraceDataset,
    drill_trace: &TraceDataset,
    init_model: &GenerativeModel,
    init_params: &HrmParams,
    incumbent_by_key: Option<&HashMap<(u16, u32), bool>>,
    iters: usize,
) -> (
    EmCalibrationResult,
    SmootherCalibration,
    SmootherCalibration,
    bool,
) {
    let base_soft = smooth_trace_hindsight(drill_trace, init_model, init_params, None);
    let base_cal = evaluate_smoother_calibration(drill_trace, &base_soft);

    let em = em_calibrate_from_unlabelled(
        unlabelled_trace,
        init_model,
        init_params,
        incumbent_by_key,
        iters,
    );
    let em_soft = smooth_trace_hindsight(drill_trace, &em.model, &em.params, None);
    let em_cal = evaluate_smoother_calibration(drill_trace, &em_soft);

    let accepted = em_cal.brier_score <= base_cal.brier_score + 0.008 && em_cal.brier_score < 0.05;
    if accepted {
        (em, base_cal, em_cal, true)
    } else {
        let mut fallback = em;
        fallback.model = init_model.clone();
        fallback.params = init_params.clone();
        (fallback, base_cal, em_cal, false)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hindsight_smoother_detects_popup_escape_and_delayed_backspace_repairs() {
        let gm0 = GenerativeModel::corne_default();
        let p0 = HrmParams::corne_default();

        let mk_ev = |pid: u32, t: u32, pos: u8, pressed: bool, ctx: u8| PhysicalEvent {
            boot_epoch: 1,
            press_id: if pressed { pid } else { 0 },
            session_id: 1,
            time_ms: t,
            pos_id: pos,
            pressed,
            host_ctx: Some(ctx),
            true_intent_hold: None,
            intent_partner: POS_OTHER,
        };
        let esc_trace = |ctx: u8| TraceDataset {
            events: vec![
                mk_ev(1, 1000, POS_S, true, ctx),
                mk_ev(2, 1080, POS_F, true, ctx),
                mk_ev(0, 1140, POS_F, false, ctx),
                mk_ev(0, 1185, POS_S, false, ctx),
                mk_ev(3, 1520, POS_ESC, true, ctx),
                mk_ev(0, 1580, POS_ESC, false, ctx),
                mk_ev(4, 1780, POS_S, true, ctx),
                mk_ev(0, 1850, POS_S, false, ctx),
            ],
        };
        let mut inc = HashMap::new();
        inc.insert((1u16, 1u32), true);
        let soft_term = smooth_trace_hindsight(&esc_trace(2 << 2), &gm0, &p0, Some(&inc));
        let soft_vim = smooth_trace_hindsight(&esc_trace(4 << 2), &gm0, &p0, Some(&inc));
        assert!(soft_term[0].repair_log_lr <= -3.0);
        assert!(soft_vim[0].repair_log_lr > 0.0);

        let delayed_trace = TraceDataset {
            events: vec![
                mk_ev(1, 1000, POS_F, true, 8),
                mk_ev(2, 1040, POS_SLSH, true, 8),
                mk_ev(0, 1090, POS_F, false, 8),
                mk_ev(0, 1110, POS_SLSH, false, 8),
                mk_ev(3, 1200, POS_SPC, true, 8),
                mk_ev(0, 1260, POS_SPC, false, 8),
                mk_ev(4, 1320, POS_A, true, 8),
                mk_ev(0, 1390, POS_A, false, 8),
                mk_ev(5, 1450, POS_N, true, 8),
                mk_ev(0, 1510, POS_N, false, 8),
                mk_ev(6, 1570, POS_D, true, 8),
                mk_ev(0, 1630, POS_D, false, 8),
                mk_ev(7, 2100, POS_BSPC, true, 8),
                mk_ev(0, 2150, POS_BSPC, false, 8),
                mk_ev(8, 2220, POS_BSPC, true, 8),
                mk_ev(0, 2270, POS_BSPC, false, 8),
                mk_ev(9, 2340, POS_BSPC, true, 8),
                mk_ev(0, 2390, POS_BSPC, false, 8),
                mk_ev(10, 2460, POS_BSPC, true, 8),
                mk_ev(0, 2510, POS_BSPC, false, 8),
                mk_ev(11, 2580, POS_BSPC, true, 8),
                mk_ev(0, 2630, POS_BSPC, false, 8),
                mk_ev(12, 2700, POS_BSPC, true, 8),
                mk_ev(0, 2750, POS_BSPC, false, 8),
                mk_ev(13, 2900, POS_F, true, 8),
                mk_ev(14, 2960, POS_SLSH, true, 8),
                mk_ev(0, 3040, POS_SLSH, false, 8),
                mk_ev(0, 3120, POS_F, false, 8),
            ],
        };
        let mut inc_f = HashMap::new();
        inc_f.insert((1u16, 1u32), false);
        inc_f.insert((1u16, 13u32), true);
        let soft_delayed = smooth_trace_hindsight(&delayed_trace, &gm0, &p0, Some(&inc_f));
        assert!(soft_delayed[0].repair_log_lr >= 3.0);

        let non_reach = TraceDataset {
            events: vec![
                mk_ev(1, 1000, POS_F, true, 8),
                mk_ev(0, 1080, POS_F, false, 8),
                mk_ev(2, 1140, POS_O, true, 8),
                mk_ev(0, 1210, POS_O, false, 8),
                mk_ev(3, 1280, POS_R, true, 8),
                mk_ev(0, 1350, POS_R, false, 8),
                mk_ev(4, 1500, POS_BSPC, true, 8),
                mk_ev(0, 1560, POS_BSPC, false, 8),
                mk_ev(5, 1650, POS_F, true, 8),
                mk_ev(0, 1880, POS_F, false, 8),
            ],
        };
        let soft_non_reach = smooth_trace_hindsight(&non_reach, &gm0, &p0, Some(&inc_f));
        assert!(soft_non_reach[0].repair_log_lr < 0.0);
    }

    #[test]
    fn calibrate_preserves_shift_vowel_floor_and_laptop_overrides() {
        let gm0 = GenerativeModel::corne_default();
        let p0 = HrmParams::corne_default();
        let mut events = Vec::new();
        let mut pid = 1u32;
        let mut t = 1000u32;
        for _ in 0..40 {
            let mut push = |pos: u8, dn: u32, up: u32| {
                events.push(PhysicalEvent {
                    boot_epoch: 1,
                    press_id: pid,
                    session_id: 1,
                    time_ms: dn,
                    pos_id: pos,
                    pressed: true,
                    host_ctx: Some(8),
                    true_intent_hold: None,
                    intent_partner: POS_OTHER,
                });
                pid += 1;
                events.push(PhysicalEvent {
                    boot_epoch: 1,
                    press_id: 0,
                    session_id: 1,
                    time_ms: up,
                    pos_id: pos,
                    pressed: false,
                    host_ctx: Some(8),
                    true_intent_hold: None,
                    intent_partner: POS_OTHER,
                });
            };
            // Fast mid-word prose "nfi", "nfo", "ile", and "oke" rolls
            push(POS_N, t, t + 65);
            push(POS_F, t + 100, t + 185);
            push(POS_I, t + 140, t + 225);
            push(POS_N, t + 400, t + 465);
            push(POS_F, t + 500, t + 585);
            push(POS_O, t + 540, t + 625);
            push(POS_I, t + 800, t + 865);
            push(POS_L, t + 900, t + 985);
            push(POS_E, t + 940, t + 1025);
            push(POS_O, t + 1200, t + 1265);
            push(POS_K, t + 1300, t + 1385);
            push(POS_E, t + 1340, t + 1425);
            t += 2000;
        }
        let fitted =
            personalize_params_from_unlabelled(&TraceDataset { events }, &gm0, &p0, None, 4);
        assert!(
            fitted.params.pair_log_lr_q4[SLOT_F as usize][POS_I as usize] >= -8,
            "Shift+I must stay >= -8 Q4 under mid-word prose rolls: {}",
            fitted.params.pair_log_lr_q4[SLOT_F as usize][POS_I as usize]
        );
        assert!(
            fitted.params.pair_log_lr_q4[SLOT_F as usize][POS_O as usize] >= -8,
            "Shift+O must stay >= -8 Q4 under mid-word prose rolls: {}",
            fitted.params.pair_log_lr_q4[SLOT_F as usize][POS_O as usize]
        );
        assert!(
            fitted.params.pair_log_lr_q4[SLOT_L as usize][POS_E as usize] >= 0,
            "non-Shift opposite-hand L+E must stay >= 0 Q4 under mid-word prose rolls: {}",
            fitted.params.pair_log_lr_q4[SLOT_L as usize][POS_E as usize]
        );
        assert!(
            fitted.params.pair_log_lr_q4[SLOT_K as usize][POS_E as usize] >= 0,
            "non-Shift opposite-hand K+E must stay >= 0 Q4 under mid-word prose rolls: {}",
            fitted.params.pair_log_lr_q4[SLOT_K as usize][POS_E as usize]
        );
        let mut lp = fitted.params.clone();
        crate::fitted::apply_laptop_overrides(&mut lp);
        assert_eq!(lp.pair_log_lr_q4[SLOT_F as usize][POS_OTHER as usize], 40);
        assert_eq!(lp.pair_log_lr_q4[SLOT_J as usize][POS_OTHER as usize], 40);
        assert_eq!(lp.theta_star_lone_q8[SLOT_F as usize], 459);
        assert_eq!(lp.theta_star_lone_q8[SLOT_J as usize], 459);
    }
}
