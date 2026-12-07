//! Competing-risks dwell/overlap generative model and logit-grid Bellman DP solver.
//!
//! Compiles a `GenerativeModel` into both the fixed-point hazard LUTs (`survival_lut_q4`,
//! `release_lut_q4`, `ovl_surv_lut_q4`, `trail_surv_lut_q4`, `fifo_lut_q4`, `nested_rel_q8`)
//! and the 6x3x16 two-sided stopping margin tables (`dp_hold_margin_lut_q4`, `dp_tap_margin_lut_q4`).

use crate::corne::{NUM_DP_CLASSES, NUM_DP_PHASES, NUM_FINGERS, SURVIVAL_BINS};

#[derive(Debug, Clone)]
pub struct Rng {
    state: u64,
}

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self {
            state: seed ^ 0x9E37_79B9_7F4A_7C15,
        }
    }

    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    pub fn next_f64(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 * (1.0 / ((1u64 << 53) as f64))
    }

    pub fn range_u32(&mut self, lo: u32, hi_inclusive: u32) -> u32 {
        if hi_inclusive <= lo {
            return lo;
        }
        let span = (hi_inclusive - lo + 1) as u64;
        lo + (self.next_u64() % span) as u32
    }
}

/// Dimensionally grounded 20ms visual buffering cost in human-disruption-second units:
/// `1.0` loss unit ~= `1.0s` of error-recovery disruption (`L_TH=1.2..2.0`, `L_HT=1.5..35.0`).
/// Waiting `20ms` (`0.02s`) at `0.30` disruption-equivalent weight gives `0.006` per 20ms bin.
pub const DEFAULT_DP_LATENCY_COST: f64 = 0.006;

pub const DP_PHASE_LONE: usize = 0;
pub const DP_PHASE_PARTNER_DOWN: usize = 1;
pub const DP_PHASE_PARTNER_REL: usize = 2;

/// Exact 6 kernel loss-ratio classes: `(name, finger_idx, L_HT, L_TH)`.
pub const DP_CLASS_SPECS: [(&str, usize, f64, f64); NUM_DP_CLASSES] = [
    ("Shift      (1.5/1.2)", 3, 1.5, 1.2),
    ("Nav4/Alt   (8.0/2.0)", 0, 8.0, 2.0),
    ("Super-Std  (12.0/2.0)", 1, 12.0, 2.0),
    ("Ctrl-Std   (14.0/2.0)", 2, 14.0, 2.0),
    ("Super-High (25.0/2.0)", 1, 25.0, 2.0),
    ("Ctrl-High  (35.0/2.0)", 2, 35.0, 2.0),
];

#[derive(Debug, Clone)]
pub struct FingerDwellModel {
    pub f_tap: [f64; SURVIVAL_BINS],
    pub f_hold: [f64; SURVIVAL_BINS],
}

/// Unified Competing-Risks Generative Model governing BOTH kernel LUTs AND Bellman DP.
#[derive(Debug, Clone)]
pub struct GenerativeModel {
    pub fingers: [FingerDwellModel; NUM_FINGERS],
    /// Phase-0 (`Lone`) per-20ms partner arrival probability (equal under Tap & Hold so
    /// waiting without partner arrival contributes 0 extra drift beyond `survival_lut`).
    pub p_arr: f64,
    /// Partner-identity positive-split probability under Hold vs Tap on partner arrival.
    pub q_pos_h: f64,
    pub q_pos_t: f64,
    /// Phase-1 (`PartnerDown`) per-20ms partner release hazard under Tap vs Hold.
    pub h_prel_t: f64,
    pub h_prel_h: f64,
    /// Phase-2 (`PartnerReleased`) per-20ms competing post-partner release hazard under Tap vs Hold.
    pub h_tr_t: f64,
    pub h_tr_h: f64,
    /// FIFO release-order probability & per-20ms skew survival hazards under Tap vs Hold.
    pub p_fifo_t: f64,
    pub p_fifo_h: f64,
    pub h_fifo_t: f64,
    pub h_fifo_h: f64,
}

/// Complete set of kernel kinematic LUTs compiled verbatim from one `GenerativeModel`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CompiledKinematicLuts {
    pub survival_lut_q4: [[i8; SURVIVAL_BINS]; NUM_FINGERS],
    pub release_lut_q4: [[i8; SURVIVAL_BINS]; NUM_FINGERS],
    /// Exact Phase-1 `PartnerDown` overlap survival log-LR: `o * ln((1 - h_prel_h) / (1 - h_prel_t))`
    pub ovl_surv_lut_q4: [i8; SURVIVAL_BINS],
    /// Exact Phase-1 -> Phase-2 nested partner-release jump: `ln(h_prel_h / h_prel_t)` in Q8.8
    pub nested_rel_q8: i16,
    /// Exact Phase-2 `PartnerReleased` trailing survival log-LR: `tau * ln((1 - h_tr_h) / (1 - h_tr_t))`
    pub trail_surv_lut_q4: [i8; SURVIVAL_BINS],
    /// Exact FIFO release-order + skew log-LR: `ln(p_fifo_h/p_fifo_t) + s * ln((1-h_fifo_h)/(1-h_fifo_t))`
    pub fifo_lut_q4: [i8; SURVIVAL_BINS],
}

impl GenerativeModel {
    pub fn corne_default() -> Self {
        Self {
            fingers: default_finger_dwell_models(),
            p_arr: 0.24,
            q_pos_h: 0.86,
            q_pos_t: 0.14,
            h_prel_t: 0.15,
            h_prel_h: 0.40,
            h_tr_t: 0.48,
            h_tr_h: 0.08,
            p_fifo_t: 0.85,
            p_fifo_h: 0.05,
            h_fifo_t: 0.16,
            h_fifo_h: 0.54,
        }
    }

    /// Exact per-20ms log-LR step increments for all 3 phases (shared by kernel & Bellman DP).
    #[inline]
    pub fn ovl_surv_step_nats(&self) -> f64 {
        ((1.0 - self.h_prel_h) / (1.0 - self.h_prel_t)).ln()
    }

    #[inline]
    pub fn nested_rel_jump_nats(&self) -> f64 {
        (self.h_prel_h / self.h_prel_t).ln()
    }

    #[inline]
    pub fn trail_surv_step_nats(&self) -> f64 {
        ((1.0 - self.h_tr_h) / (1.0 - self.h_tr_t)).ln()
    }

    #[inline]
    pub fn fifo_base_nats(&self) -> f64 {
        (self.p_fifo_h / self.p_fifo_t).ln()
    }

    #[inline]
    pub fn fifo_skew_step_nats(&self) -> f64 {
        ((1.0 - self.h_fifo_h) / (1.0 - self.h_fifo_t)).ln()
    }

    /// Compile EVERY kinematic LUT used by the C99/Rust kernel directly from this `GenerativeModel`.
    pub fn compile_kinematic_luts(&self) -> CompiledKinematicLuts {
        let (survival_lut_q4, release_lut_q4) = derive_consistent_luts_q4(&self.fingers);

        let ovl_step = self.ovl_surv_step_nats();
        let nested_rel_q8 = (self.nested_rel_jump_nats() * 256.0)
            .round()
            .clamp(-1024.0, 1024.0) as i16;
        let trail_step = self.trail_surv_step_nats();
        let fifo_base = self.fifo_base_nats();
        let fifo_step = self.fifo_skew_step_nats();

        let mut ovl_surv_lut_q4 = [0i8; SURVIVAL_BINS];
        let mut trail_surv_lut_q4 = [0i8; SURVIVAL_BINS];
        let mut fifo_lut_q4 = [0i8; SURVIVAL_BINS];

        for b in 0..SURVIVAL_BINS {
            let bf = b as f64;
            // Cap overlap/trailing accumulation at bin 8 (160ms) to keep Q4.4 exact without wrap
            let bf_cap = bf.min(8.0);
            ovl_surv_lut_q4[b] = (bf_cap * ovl_step * 16.0).round().clamp(-127.0, 127.0) as i8;
            trail_surv_lut_q4[b] = (bf_cap * trail_step * 16.0).round().clamp(-127.0, 127.0) as i8;
            fifo_lut_q4[b] = ((fifo_base + bf_cap * fifo_step) * 16.0)
                .round()
                .clamp(-127.0, 127.0) as i8;
        }

        CompiledKinematicLuts {
            survival_lut_q4,
            release_lut_q4,
            ovl_surv_lut_q4,
            nested_rel_q8,
            trail_surv_lut_q4,
            fifo_lut_q4,
        }
    }
}

/// Normalized two-component Log-Normal human keystroke dwell PMFs across 16 bins of 20ms
/// (`[0..20)..[300..inf)`): 82% ballistic taps + 18% hesitant slow taps vs deliberate holds.
pub fn default_finger_dwell_models() -> [FingerDwellModel; NUM_FINGERS] {
    let specs: [(f64, f64, f64); NUM_FINGERS] = [
        (88.0, 128.0, 240.0), // Pinky
        (80.0, 118.0, 230.0), // Ring
        (74.0, 112.0, 220.0), // Middle
        (68.0, 104.0, 210.0), // Index
    ];
    let sigma_t = 0.34f64;
    let sigma_ts = 0.32f64;
    let sigma_h = 0.36f64;

    let mut models: Vec<FingerDwellModel> = Vec::with_capacity(NUM_FINGERS);
    for (tm, tsm, hm) in specs {
        let mu_t = tm.ln();
        let mu_ts = tsm.ln();
        let mu_h = hm.ln();
        let mut f_t = [0.0f64; SURVIVAL_BINS];
        let mut f_h = [0.0f64; SURVIVAL_BINS];
        for b in 0..SURVIVAL_BINS {
            let x = (b as f64) * 20.0 + 10.0;
            let lx = x.ln();
            let zt = (lx - mu_t) / sigma_t;
            let zts = (lx - mu_ts) / sigma_ts;
            let zh = (lx - mu_h) / sigma_h;
            let tap_floor = if b <= 1 { 2e-3 } else { 1e-6 };
            let pdf_t = 0.82 * ((-0.5 * zt * zt).exp() / (x * sigma_t))
                + 0.18 * ((-0.5 * zts * zts).exp() / (x * sigma_ts));
            f_t[b] = pdf_t + tap_floor;
            let hold_tail = if b >= 13 { 0.004 } else { 1e-6 };
            f_h[b] = ((-0.5 * zh * zh).exp() / (x * sigma_h)) + hold_tail;
        }
        let sum_t: f64 = f_t.iter().sum();
        let sum_h: f64 = f_h.iter().sum();
        for b in 0..SURVIVAL_BINS {
            f_t[b] /= sum_t;
            f_h[b] /= sum_h;
        }
        models.push(FingerDwellModel {
            f_tap: f_t,
            f_hold: f_h,
        });
    }
    models.try_into().expect("4 finger models")
}

pub fn derive_consistent_luts_q4(
    models: &[FingerDwellModel; NUM_FINGERS],
) -> (
    [[i8; SURVIVAL_BINS]; NUM_FINGERS],
    [[i8; SURVIVAL_BINS]; NUM_FINGERS],
) {
    let mut surv = [[0i8; SURVIVAL_BINS]; NUM_FINGERS];
    let mut rel = [[0i8; SURVIVAL_BINS]; NUM_FINGERS];
    for (f, m) in models.iter().enumerate() {
        let mut s_t = 1.0f64;
        let mut s_h = 1.0f64;
        for b in 0..SURVIVAL_BINS {
            let s_lr = (s_h.max(1e-12) / s_t.max(1e-12)).ln();
            let r_lr = (m.f_hold[b].max(1e-12) / m.f_tap[b].max(1e-12)).ln();
            surv[f][b] = (s_lr * 16.0).round().clamp(-127.0, 127.0) as i8;
            rel[f][b] = (r_lr * 16.0).round().clamp(-127.0, 127.0) as i8;
            s_t = (s_t - m.f_tap[b]).max(1e-12);
            s_h = (s_h - m.f_hold[b]).max(1e-12);
        }
    }
    (surv, rel)
}

const LOGIT_MIN: f64 = -8.0;
const LOGIT_MAX: f64 = 10.0;
const LOGIT_GRID: usize = 361; // 0.05 nat exact resolution across [-8.0, +10.0]

#[inline]
fn sigmoid(ell: f64) -> f64 {
    1.0 / (1.0 + (-ell.clamp(-30.0, 30.0)).exp())
}

#[inline]
fn grid_ell(i: usize) -> f64 {
    LOGIT_MIN + (i as f64) * (LOGIT_MAX - LOGIT_MIN) / (LOGIT_GRID - 1) as f64
}

#[inline]
fn interp_logit(v: &[f64; LOGIT_GRID], ell: f64) -> f64 {
    let u = ((ell - LOGIT_MIN) / (LOGIT_MAX - LOGIT_MIN)).clamp(0.0, 1.0) * (LOGIT_GRID - 1) as f64;
    let i = (u.floor() as usize).min(LOGIT_GRID - 2);
    let frac = u - i as f64;
    v[i] * (1.0 - frac) + v[i + 1] * frac
}

#[derive(Debug, Clone)]
pub struct MultiPhaseBellmanPolicy {
    pub theta_star_nats: f64,
    pub b_tap_nats: [[f64; SURVIVAL_BINS]; NUM_DP_PHASES],
    pub b_hold_nats: [[f64; SURVIVAL_BINS]; NUM_DP_PHASES],
    pub hold_margin_lut_q4: [[u8; SURVIVAL_BINS]; NUM_DP_PHASES],
    pub tap_margin_lut_q4: [[u8; SURVIVAL_BINS]; NUM_DP_PHASES],
    pub forward_policy_regret: f64,
}

struct PhaseDynamics {
    h_t: [f64; SURVIVAL_BINS],
    h_h: [f64; SURVIVAL_BINS],
    p_arr: f64,
    q_pos_h: f64,
    q_pos_t: f64,
    h_prel_t: f64,
    h_prel_h: f64,
    h_tr_t: f64,
    h_tr_h: f64,
}

impl PhaseDynamics {
    fn from_model(gm: &GenerativeModel, finger_idx: usize) -> Self {
        let model = &gm.fingers[finger_idx];
        let mut h_t = [0.0f64; SURVIVAL_BINS];
        let mut h_h = [0.0f64; SURVIVAL_BINS];
        let mut s_t = 1.0f64;
        let mut s_h = 1.0f64;
        for b in 0..SURVIVAL_BINS {
            h_t[b] = (model.f_tap[b] / s_t.max(1e-12)).clamp(1e-6, 1.0 - 1e-6);
            h_h[b] = (model.f_hold[b] / s_h.max(1e-12)).clamp(1e-6, 1.0 - 1e-6);
            s_t = (s_t - model.f_tap[b]).max(1e-12);
            s_h = (s_h - model.f_hold[b]).max(1e-12);
        }
        Self {
            h_t,
            h_h,
            p_arr: gm.p_arr,
            q_pos_h: gm.q_pos_h,
            q_pos_t: gm.q_pos_t,
            h_prel_t: gm.h_prel_t,
            h_prel_h: gm.h_prel_h,
            h_tr_t: gm.h_tr_t,
            h_tr_h: gm.h_tr_h,
        }
    }

    /// Exact normalized competing-risks Markov transitions `(p_tap, p_hold, next_phase_opt)`.
    /// Every single branch log-LR `ln(p_hold / p_tap)` is algebraically identical to the
    /// compiled kernel LUT increment for that phase!
    fn transitions(&self, phase: usize, t: usize) -> Vec<(f64, f64, Option<usize>)> {
        let ht = self.h_t[t];
        let hh = self.h_h[t];
        let st = 1.0 - ht;
        let sh = 1.0 - hh;
        match phase {
            DP_PHASE_LONE => {
                // Symmetric partner arrival rate `p_arr`: no-event branch has exact drift
                // `ln((sh*(1-p_arr)) / (st*(1-p_arr))) == ln(sh/st) == Delta survival_lut[t]`!
                let arr_t = st * self.p_arr;
                let arr_h = sh * self.p_arr;
                vec![
                    (ht, hh, None),
                    (
                        arr_t * self.q_pos_t,
                        arr_h * self.q_pos_h,
                        Some(DP_PHASE_PARTNER_DOWN),
                    ),
                    (
                        arr_t * (1.0 - self.q_pos_t),
                        arr_h * (1.0 - self.q_pos_h),
                        Some(DP_PHASE_PARTNER_DOWN),
                    ),
                    (
                        st * (1.0 - self.p_arr),
                        sh * (1.0 - self.p_arr),
                        Some(DP_PHASE_LONE),
                    ),
                ]
            }
            DP_PHASE_PARTNER_DOWN => {
                // Exact competing-risks step:
                //   - Partner releases: `Delta surv + ln(h_prel_h / h_prel_t)` == `Delta surv + nested_rel`
                //   - Both stay down:   `Delta surv + ln((1-h_prel_h)/(1-h_prel_t))` == `Delta surv + Delta ovl_surv`
                vec![
                    (ht, hh, None),
                    (
                        st * self.h_prel_t,
                        sh * self.h_prel_h,
                        Some(DP_PHASE_PARTNER_REL),
                    ),
                    (
                        st * (1.0 - self.h_prel_t),
                        sh * (1.0 - self.h_prel_h),
                        Some(DP_PHASE_PARTNER_DOWN),
                    ),
                ]
            }
            _ => {
                // Phase 2 (`PartnerReleased`): competing finger-dwell clock + post-partner trailing clock:
                //   - Survive both: `st*(1-h_tr_t)` vs `sh*(1-h_tr_h)` -> exact `Delta surv + Delta trail_surv`!
                let surv_p2_t = st * (1.0 - self.h_tr_t);
                let surv_p2_h = sh * (1.0 - self.h_tr_h);
                vec![
                    (1.0 - surv_p2_t, 1.0 - surv_p2_h, None),
                    (surv_p2_t, surv_p2_h, Some(DP_PHASE_PARTNER_REL)),
                ]
            }
        }
    }
}

/// Solve the exact 3-phase finite-horizon Bellman DP for a given `GenerativeModel` & loss class.
pub fn solve_multiphase_bellman_from_model(
    gm: &GenerativeModel,
    finger_idx: usize,
    l_ht: f64,
    l_th: f64,
    c_lat_per_20ms: f64,
) -> MultiPhaseBellmanPolicy {
    let dynm = PhaseDynamics::from_model(gm, finger_idx);
    let theta_star = (l_ht / l_th).ln();

    let mut v_next = [[0.0f64; LOGIT_GRID]; NUM_DP_PHASES];
    for phase_v in &mut v_next {
        for (i, val) in phase_v.iter_mut().enumerate() {
            let p = sigmoid(grid_ell(i));
            *val = ((1.0 - p) * l_ht).min(p * l_th);
        }
    }

    let mut b_tap = [[theta_star; SURVIVAL_BINS]; NUM_DP_PHASES];
    let mut b_hold = [[theta_star; SURVIVAL_BINS]; NUM_DP_PHASES];

    for t in (0..SURVIVAL_BINS).rev() {
        let mut v_cur = [[0.0f64; LOGIT_GRID]; NUM_DP_PHASES];

        for phase in 0..NUM_DP_PHASES {
            let branches = dynm.transitions(phase, t);
            let mut lo_wait: Option<f64> = None;
            let mut hi_wait: Option<f64> = None;

            for (i, val) in v_cur[phase].iter_mut().enumerate() {
                let ell = grid_ell(i);
                let p = sigmoid(ell);
                let stop_hold = (1.0 - p) * l_ht;
                let stop_tap = p * l_th;
                let stop_best = stop_hold.min(stop_tap);

                let mut exp_next = 0.0f64;
                for &(pt, ph, next_ph) in &branches {
                    let p_ev = p * ph + (1.0 - p) * pt;
                    if p_ev <= 1e-15 {
                        continue;
                    }
                    let ell_post = ell + (ph.max(1e-15) / pt.max(1e-15)).ln();
                    let v_branch = match next_ph {
                        None => {
                            let pp = sigmoid(ell_post);
                            ((1.0 - pp) * l_ht).min(pp * l_th)
                        }
                        Some(np) => interp_logit(&v_next[np], ell_post),
                    };
                    exp_next += p_ev * v_branch;
                }

                let cont = c_lat_per_20ms + exp_next;
                *val = stop_best.min(cont);

                if cont + 1e-9 < stop_best {
                    if lo_wait.is_none() {
                        lo_wait = Some(ell);
                    }
                    hi_wait = Some(ell);
                }
            }

            if let (Some(lo), Some(hi)) = (lo_wait, hi_wait) {
                b_tap[phase][t] = lo;
                b_hold[phase][t] = hi;
            }
        }
        v_next = v_cur;
    }

    let mut hold_margin_lut_q4 = [[0u8; SURVIVAL_BINS]; NUM_DP_PHASES];
    let mut tap_margin_lut_q4 = [[0u8; SURVIVAL_BINS]; NUM_DP_PHASES];
    for phase in 0..NUM_DP_PHASES {
        for t in 0..SURVIVAL_BINS {
            let hm = (b_hold[phase][t] - theta_star).clamp(0.0, 10.0);
            let tm = (theta_star - b_tap[phase][t]).clamp(0.0, 10.0);
            hold_margin_lut_q4[phase][t] = (hm * 16.0).round().clamp(0.0, 160.0) as u8;
            tap_margin_lut_q4[phase][t] = (tm * 16.0).round().clamp(0.0, 160.0) as u8;
        }
        hold_margin_lut_q4[phase][SURVIVAL_BINS - 1] = 0;
        tap_margin_lut_q4[phase][SURVIVAL_BINS - 1] = 0;
    }

    let forward_policy_regret = simulate_forward_policy_regret(
        &dynm,
        theta_star,
        l_ht,
        l_th,
        c_lat_per_20ms,
        &b_tap,
        &b_hold,
        &tap_margin_lut_q4,
        &hold_margin_lut_q4,
    );

    MultiPhaseBellmanPolicy {
        theta_star_nats: theta_star,
        b_tap_nats: b_tap,
        b_hold_nats: b_hold,
        hold_margin_lut_q4,
        tap_margin_lut_q4,
        forward_policy_regret,
    }
}

#[allow(clippy::too_many_arguments)]
fn simulate_forward_policy_regret(
    dynm: &PhaseDynamics,
    theta_star: f64,
    l_ht: f64,
    l_th: f64,
    c_lat: f64,
    b_tap_exact: &[[f64; SURVIVAL_BINS]; NUM_DP_PHASES],
    b_hold_exact: &[[f64; SURVIVAL_BINS]; NUM_DP_PHASES],
    tap_q4: &[[u8; SURVIVAL_BINS]; NUM_DP_PHASES],
    hold_q4: &[[u8; SURVIVAL_BINS]; NUM_DP_PHASES],
) -> f64 {
    let mut rng = Rng::new(0xD9_2026 ^ l_ht.to_bits());
    let trials = 10_000usize;
    let prior_hold = 0.22f64;
    let prior_ell = (prior_hold / (1.0 - prior_hold)).ln();

    let mut loss_exact = 0.0f64;
    let mut loss_quant = 0.0f64;

    for _ in 0..trials {
        let true_hold = rng.next_f64() < prior_hold;
        let mut traj: Vec<(usize, usize, f64, bool)> = Vec::with_capacity(SURVIVAL_BINS + 1);
        let mut phase = DP_PHASE_LONE;
        let mut ell = prior_ell;
        for t in 0..SURVIVAL_BINS {
            traj.push((t, phase, ell, false));
            let branches = dynm.transitions(phase, t);
            let u = rng.next_f64();
            let mut acc = 0.0f64;
            let mut chosen = branches.len() - 1;
            for (bi, &(pt, ph, _)) in branches.iter().enumerate() {
                acc += if true_hold { ph } else { pt };
                if u <= acc {
                    chosen = bi;
                    break;
                }
            }
            let (pt, ph, next_ph) = branches[chosen];
            ell += (ph.max(1e-15) / pt.max(1e-15)).ln();
            match next_ph {
                None => {
                    traj.push((t + 1, phase, ell, true));
                    break;
                }
                Some(np) => phase = np,
            }
        }

        let eval_policy = |use_quant: bool| -> f64 {
            for &(t, ph, e, released) in &traj {
                if released || t >= SURVIVAL_BINS - 1 {
                    let dec_hold = e >= theta_star;
                    let term = if dec_hold && !true_hold {
                        l_ht
                    } else if !dec_hold && true_hold {
                        l_th
                    } else {
                        0.0
                    };
                    return (t as f64) * c_lat + term;
                }
                let (bt, bh) = if use_quant {
                    (
                        theta_star - (tap_q4[ph][t] as f64) / 16.0,
                        theta_star + (hold_q4[ph][t] as f64) / 16.0,
                    )
                } else {
                    (b_tap_exact[ph][t], b_hold_exact[ph][t])
                };
                if e >= bh {
                    return (t as f64) * c_lat + if true_hold { 0.0 } else { l_ht };
                }
                if e <= bt {
                    return (t as f64) * c_lat + if true_hold { l_th } else { 0.0 };
                }
            }
            0.0
        };

        loss_exact += eval_policy(false);
        loss_quant += eval_policy(true);
    }

    ((loss_quant - loss_exact) / trials as f64).max(0.0)
}

pub type DpMarginTableQ4 = [[[u8; SURVIVAL_BINS]; NUM_DP_PHASES]; NUM_DP_CLASSES];

/// Compile BOTH 6×3×16 two-sided Bellman DP stopping margin tables (576 bytes) from one `GenerativeModel`.
pub fn derive_multiphase_dp_luts_from_model(
    gm: &GenerativeModel,
) -> (DpMarginTableQ4, DpMarginTableQ4) {
    let mut hold_out = [[[0u8; SURVIVAL_BINS]; NUM_DP_PHASES]; NUM_DP_CLASSES];
    let mut tap_out = [[[0u8; SURVIVAL_BINS]; NUM_DP_PHASES]; NUM_DP_CLASSES];
    for (c, &(_, finger, l_ht, l_th)) in DP_CLASS_SPECS.iter().enumerate() {
        let pol =
            solve_multiphase_bellman_from_model(gm, finger, l_ht, l_th, DEFAULT_DP_LATENCY_COST);
        hold_out[c] = pol.hold_margin_lut_q4;
        tap_out[c] = pol.tap_margin_lut_q4;
    }
    (hold_out, tap_out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unified_model_proves_exact_step_for_step_drift_identity_between_kernel_and_dp() {
        let gm = GenerativeModel::corne_default();
        let luts = gm.compile_kinematic_luts();

        // Verify exact probability normalization AND 0.00-nat (<= Q4.4 rounding) step-by-step
        // drift identity between the kernel LUT increments and the Bellman DP transitions!
        for f in 0..NUM_FINGERS {
            let dynm = PhaseDynamics::from_model(&gm, f);
            for phase in 0..NUM_DP_PHASES {
                for t in 0..(SURVIVAL_BINS - 1) {
                    let branches = dynm.transitions(phase, t);
                    let sum_t: f64 = branches.iter().map(|b| b.0).sum();
                    let sum_h: f64 = branches.iter().map(|b| b.1).sum();
                    assert!((sum_t - 1.0).abs() < 1e-12);
                    assert!((sum_h - 1.0).abs() < 1e-12);

                    // Check the no-event continuation branch against the kernel LUT increment!
                    let (pt_stay, ph_stay, _) = branches.last().copied().unwrap();
                    let dp_step_nats = (ph_stay / pt_stay).ln();
                    let surv_delta_nats =
                        (luts.survival_lut_q4[f][t + 1] - luts.survival_lut_q4[f][t]) as f64 / 16.0;
                    let kern_step_nats = match phase {
                        DP_PHASE_LONE => surv_delta_nats,
                        DP_PHASE_PARTNER_DOWN => {
                            surv_delta_nats
                                + (luts.ovl_surv_lut_q4[1] - luts.ovl_surv_lut_q4[0]) as f64 / 16.0
                        }
                        _ => {
                            surv_delta_nats
                                + (luts.trail_surv_lut_q4[1] - luts.trail_surv_lut_q4[0]) as f64
                                    / 16.0
                        }
                    };
                    assert!(
                        (dp_step_nats - kern_step_nats).abs() <= 0.13,
                        "f={f} phase={phase} t={t}: DP step {dp_step_nats:.4} != kernel step {kern_step_nats:.4}"
                    );
                }
            }
        }

        // Verify DP policies across all 6 loss classes have negligible quantization regret
        for &(name, f, l_ht, l_th) in &DP_CLASS_SPECS {
            let pol =
                solve_multiphase_bellman_from_model(&gm, f, l_ht, l_th, DEFAULT_DP_LATENCY_COST);
            for ph in 0..NUM_DP_PHASES {
                assert_eq!(pol.hold_margin_lut_q4[ph][SURVIVAL_BINS - 1], 0);
                assert_eq!(pol.tap_margin_lut_q4[ph][SURVIVAL_BINS - 1], 0);
            }
            assert!(
                pol.forward_policy_regret < 0.01,
                "{name}: forward regret too high: {:.5}",
                pol.forward_policy_regret
            );
        }
    }
}
