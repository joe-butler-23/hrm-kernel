//! Formal verification, exhaustive interleaving model checking, schedule-invariance proofs,
//! physical-order proofs, and regression suite for `hrm_kernel::laptop` + `HrmKernel`.

use hrm_kernel::corne::{SLOT_F, SLOT_J};
use hrm_kernel::fitted::{
    CORNE_FITTED_HASH, LAPTOP_DEFAULT_HASH, corne_fitted_profile, laptop_default_profile,
};
use hrm_kernel::kernel::{HrmParams, SLSH_INVERT_MS};
use hrm_kernel::laptop::{
    CAPS_WORD_IDLE_MS, KEY_MAX_COUNT, KeyBits, LaptopMapper, SLASH_DANCE_MS, WireOp, WireOut, evkey,
};
use hrm_kernel::stats::{MisfireStats, evdev_key_name};
use hrm_kernel::wire::{HID_PACKET_SIZE, HidMessage, Outcome, decode_packet};

/// Independent wire-protocol oracle verifying every emitted `WireOp` obeys Linux `uinput` laws:
///   1. Zero double-presses, zero orphan-releases.
///   2. Zero `KEY_DELETE` while `LSft`/`RSft` asserted on the wire.
///   3. Zero unneutralized chorded `KEY_LEFTMETA` releases (even across all-keys-up `SYN_DROPPED`!).
///   4. Exact bit-equality with `LaptopMapper::wire_bits()` after every single operation.
#[derive(Clone)]
struct WireOracle {
    down: [bool; KEY_MAX_COUNT],
    events: Vec<(u16, bool)>,
    saw_del_while_shift_wire: bool,
    saw_unneutralized_chorded_meta_up: bool,
}

impl WireOracle {
    fn new() -> Self {
        Self {
            down: [false; KEY_MAX_COUNT],
            events: Vec::new(),
            saw_del_while_shift_wire: false,
            saw_unneutralized_chorded_meta_up: false,
        }
    }

    fn ingest(&mut self, out: &WireOut, chord_guarded: bool) {
        assert_eq!(out.overflow_drops, 0, "WireOut overflowed!");
        for &op in out.as_slice() {
            if let WireOp::Key { code, pressed } = op {
                let idx = code as usize;
                assert!(idx < KEY_MAX_COUNT, "out-of-range keycode {code}");
                assert_ne!(
                    self.down[idx], pressed,
                    "wire protocol violation on code {code}: already pressed={pressed}!"
                );
                if code == evkey::KEY_DELETE
                    && pressed
                    && (self.down[evkey::KEY_LEFTSHIFT as usize]
                        || self.down[evkey::KEY_RIGHTSHIFT as usize])
                {
                    self.saw_del_while_shift_wire = true;
                }
                if code == evkey::KEY_LEFTMETA
                    && !pressed
                    && chord_guarded
                    && !self.down[evkey::KEY_LEFTCTRL as usize]
                {
                    self.saw_unneutralized_chorded_meta_up = true;
                }
                self.down[idx] = pressed;
                self.events.push((code, pressed));
            }
        }
    }

    fn matches_bits(&self, bits: KeyBits) -> bool {
        for c in 0..KEY_MAX_COUNT {
            if self.down[c] != bits.get(c as u16) {
                return false;
            }
        }
        true
    }

    fn any_down(&self) -> bool {
        self.down.iter().any(|&d| d)
    }

    fn pressed_codes(&self) -> Vec<u16> {
        self.events
            .iter()
            .filter_map(|&(c, p)| if p { Some(c) } else { None })
            .collect()
    }

    /// True iff `target` was pressed at a moment when `modifier` was already asserted on the wire.
    fn saw_concurrent_chord(&self, modifier: u16, target: u16) -> bool {
        let mut mod_down = false;
        for &(c, p) in &self.events {
            if c == modifier {
                mod_down = p;
            } else if c == target && p && mod_down {
                return true;
            }
        }
        false
    }
}

fn step_key(m: &mut LaptopMapper, oracle: &mut WireOracle, code: u16, pressed: bool, t: u32) {
    let guarded = m.is_gui_chord_guarded();
    let mut out = WireOut::new();
    m.on_evdev_key(code, pressed, t, &mut out);
    assert!(
        m.check_invariant(),
        "Projection invariant wire_down == Φ(state) violated after key={code} pressed={pressed} t={t}"
    );
    oracle.ingest(&out, guarded || m.is_gui_chord_guarded());
    assert!(oracle.matches_bits(m.wire_bits()));
    assert_eq!(m.kernel.overflow_drops, 0, "HrmKernel overflow_drops != 0!");
}

fn advance_ticks(
    m: &mut LaptopMapper,
    oracle: &mut WireOracle,
    from_ms: u32,
    to_ms: u32,
    step_ms: u32,
) {
    let mut t = from_ms;
    while t < to_ms {
        t = (t + step_ms).min(to_ms);
        let guarded = m.is_gui_chord_guarded();
        let mut out = WireOut::new();
        m.on_tick(t, &mut out);
        assert!(
            m.check_invariant(),
            "Projection invariant violated at t={t}"
        );
        oracle.ingest(&out, guarded || m.is_gui_chord_guarded());
        assert!(oracle.matches_bits(m.wire_bits()));
        assert_eq!(m.kernel.overflow_drops, 0);
    }
}

fn assert_clean_idle(m: &LaptopMapper, oracle: &WireOracle, ctx: &str) {
    assert!(
        !oracle.any_down(),
        "{ctx}: wire oracle still has stuck keys down!"
    );
    assert!(
        m.wire_bits().is_empty(),
        "{ctx}: wire_bits non-empty at idle!"
    );
    assert!(
        m.check_invariant(),
        "{ctx}: projection invariant broken at idle!"
    );
    assert_eq!(
        m.active_binding_count(),
        0,
        "{ctx}: leaked active bindings at idle!"
    );
    assert!(
        !m.kernel.has_pending(),
        "{ctx}: HrmKernel still has pending keys at idle!"
    );
    assert_eq!(
        m.kernel.overflow_drops, 0,
        "{ctx}: kernel overflow_drops != 0!"
    );
}

#[test]
fn fitted_corne_hash_and_binary_roundtrip_and_bounds() {
    let p = corne_fitted_profile();
    assert_eq!(p.param_hash, CORNE_FITTED_HASH);
    let seed = laptop_default_profile();
    assert_eq!(seed.param_hash, LAPTOP_DEFAULT_HASH);
    assert_eq!(seed.theta_star_lone_q8[SLOT_F as usize], 459);
    let blob = seed.to_bytes();
    let parsed = HrmParams::from_bytes(&blob).expect("valid HRMP roundtrip");
    assert_eq!(parsed, seed);

    // Bit-flip rejection:
    let mut bad = blob.clone();
    bad[10] ^= 0x01;
    assert!(HrmParams::from_bytes(&bad).is_err());

    // Semantic bounds rejection (negative trailing_cap_ms & non-zero terminal DP margin):
    let mut absurd = seed.clone();
    absurd.trailing_cap_ms = -1;
    absurd.param_hash = absurd.compute_hash();
    assert!(HrmParams::from_bytes(&absurd.to_bytes()).is_err());

    let mut bad_dp = seed;
    bad_dp.dp_hold_margin_lut_q4[0][0][15] = 1;
    bad_dp.param_hash = bad_dp.compute_hash();
    assert!(HrmParams::from_bytes(&bad_dp.to_bytes()).is_err());
}

/// Fast nested chords released within `trailing_cap_ms` before hitting `b_hold0`
/// MUST keep the modifier held across the overlapping partner key (never `HoldDown -> HoldUp -> TapDown`).
#[test]
fn fast_nested_hold_released_before_b_hold_covers_partner() {
    // 1. S + 1 (Super+1 workspace switch: 1000 / 1080 / 1140 / 1180)
    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut oracle = WireOracle::new();
        step_key(&mut m, &mut oracle, evkey::KEY_S, true, 1000);
        step_key(&mut m, &mut oracle, evkey::KEY_1, true, 1080);
        step_key(&mut m, &mut oracle, evkey::KEY_1, false, 1140);
        step_key(&mut m, &mut oracle, evkey::KEY_S, false, 1180);
        advance_ticks(&mut m, &mut oracle, 1180, 1400, 10);
        assert!(
            oracle.saw_concurrent_chord(evkey::KEY_LEFTMETA, evkey::KEY_1),
            "Fast nested S+1 must assert KEY_LEFTMETA concurrently with KEY_1! wire={:?}",
            oracle.events
        );
        assert_clean_idle(&m, &oracle, "fast nested S+1");
    }

    // 2. K + C (Ctrl+C: 1000 / 1080 / 1140 / 1180)
    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut oracle = WireOracle::new();
        step_key(&mut m, &mut oracle, evkey::KEY_K, true, 1000);
        step_key(&mut m, &mut oracle, evkey::KEY_C, true, 1080);
        step_key(&mut m, &mut oracle, evkey::KEY_C, false, 1140);
        step_key(&mut m, &mut oracle, evkey::KEY_K, false, 1180);
        advance_ticks(&mut m, &mut oracle, 1180, 1400, 10);
        assert!(
            oracle.saw_concurrent_chord(evkey::KEY_RIGHTCTRL, evkey::KEY_C),
            "Fast nested K+C must assert KEY_RIGHTCTRL concurrently with KEY_C! wire={:?}",
            oracle.events
        );
        assert_clean_idle(&m, &oracle, "fast nested K+C");
    }

    // 3. A + H (Nav Left: 1000 / 1080 / 1140 / 1160)
    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut oracle = WireOracle::new();
        step_key(&mut m, &mut oracle, evkey::KEY_A, true, 1000);
        step_key(&mut m, &mut oracle, evkey::KEY_H, true, 1080);
        step_key(&mut m, &mut oracle, evkey::KEY_H, false, 1140);
        step_key(&mut m, &mut oracle, evkey::KEY_A, false, 1160);
        advance_ticks(&mut m, &mut oracle, 1160, 1400, 10);
        assert!(
            oracle.pressed_codes().contains(&evkey::KEY_LEFT),
            "Fast nested A+H must emit KEY_LEFT, not plain 'h'! wire={:?}",
            oracle.events
        );
        assert!(!oracle.pressed_codes().contains(&evkey::KEY_H));
        assert_clean_idle(&m, &oracle, "fast nested A+H");
    }
}

/// Unmapped re-presses AND multi-unmapped + mapped rolls
/// MUST preserve strict physical press order and NEVER prematurely release a held key!
#[test]
fn unmapped_repress_and_strict_physical_order() {
    // 1. Unmapped re-press: +KEY_1, +KEY_S, -KEY_1, +KEY_1 -> KEY_1 MUST stay down when S settles!
    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut oracle = WireOracle::new();
        step_key(&mut m, &mut oracle, evkey::KEY_1, true, 1000);
        step_key(&mut m, &mut oracle, evkey::KEY_S, true, 1050);
        step_key(&mut m, &mut oracle, evkey::KEY_1, false, 1060);
        step_key(&mut m, &mut oracle, evkey::KEY_1, true, 1070);
        advance_ticks(&mut m, &mut oracle, 1070, 1400, 10);
        assert!(
            oracle.down[evkey::KEY_1 as usize],
            "Physically held re-pressed KEY_1 must stay down on the wire!"
        );
        step_key(&mut m, &mut oracle, evkey::KEY_1, false, 1450);
        step_key(&mut m, &mut oracle, evkey::KEY_S, false, 1460);
        advance_ticks(&mut m, &mut oracle, 1460, 1600, 10);
        assert_clean_idle(&m, &oracle, "unmapped re-press");
    }

    // 2. Multi-unmapped modifier chord: +f@0 +LCtrl@30 +LAlt@45 +t@70 -f@80 -> Ctrl+Alt+T (NOT Ctrl+T!)
    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut oracle = WireOracle::new();
        step_key(&mut m, &mut oracle, evkey::KEY_F, true, 1000);
        step_key(&mut m, &mut oracle, evkey::KEY_LEFTCTRL, true, 1030);
        step_key(&mut m, &mut oracle, evkey::KEY_LEFTALT, true, 1045);
        step_key(&mut m, &mut oracle, evkey::KEY_T, true, 1070);
        step_key(&mut m, &mut oracle, evkey::KEY_F, false, 1080);
        step_key(&mut m, &mut oracle, evkey::KEY_T, false, 1120);
        step_key(&mut m, &mut oracle, evkey::KEY_LEFTALT, false, 1130);
        step_key(&mut m, &mut oracle, evkey::KEY_LEFTCTRL, false, 1140);
        advance_ticks(&mut m, &mut oracle, 1140, 1400, 10);
        let presses = oracle.pressed_codes();
        let pos_c = presses
            .iter()
            .position(|&c| c == evkey::KEY_LEFTCTRL)
            .unwrap();
        let pos_a = presses
            .iter()
            .position(|&c| c == evkey::KEY_LEFTALT)
            .unwrap();
        let pos_t = presses.iter().position(|&c| c == evkey::KEY_T).unwrap();
        assert!(
            pos_c < pos_a && pos_a < pos_t,
            "Physical order LCtrl < LAlt < T violated! got {:?}",
            presses
        );
        assert_clean_idle(&m, &oracle, "Ctrl+Alt+T order");
    }

    // 3. Shifted symbol + alpha roll: +k@0 +RShift@30 +1@50 +e@75 -k@85 -> k, +RShift, +1, +e
    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut oracle = WireOracle::new();
        step_key(&mut m, &mut oracle, evkey::KEY_K, true, 1000);
        step_key(&mut m, &mut oracle, evkey::KEY_RIGHTSHIFT, true, 1030);
        step_key(&mut m, &mut oracle, evkey::KEY_1, true, 1050);
        step_key(&mut m, &mut oracle, evkey::KEY_E, true, 1075);
        step_key(&mut m, &mut oracle, evkey::KEY_K, false, 1085);
        step_key(&mut m, &mut oracle, evkey::KEY_1, false, 1100);
        step_key(&mut m, &mut oracle, evkey::KEY_RIGHTSHIFT, false, 1110);
        step_key(&mut m, &mut oracle, evkey::KEY_E, false, 1120);
        advance_ticks(&mut m, &mut oracle, 1120, 1400, 10);
        let presses = oracle.pressed_codes();
        let pos_s = presses
            .iter()
            .position(|&c| c == evkey::KEY_RIGHTSHIFT)
            .unwrap();
        let pos_1 = presses.iter().position(|&c| c == evkey::KEY_1).unwrap();
        let pos_e = presses.iter().position(|&c| c == evkey::KEY_E).unwrap();
        assert!(
            pos_s < pos_1 && pos_1 < pos_e,
            "Physical order RShift < 1 < E violated! got {:?}",
            presses
        );
        assert_clean_idle(&m, &oracle, "k!e order");
    }
}

/// 6,000-trace ordering fuzzer: one pending HRM + 2..4 mixed mapped/unmapped plain keys
/// MUST produce 0 / 6,000 physical-to-wire reorderings!
#[test]
fn ordering_fuzzer_6000_traces_zero_reorderings() {
    let hrms = [
        evkey::KEY_F,
        evkey::KEY_K,
        evkey::KEY_L,
        evkey::KEY_D,
        evkey::KEY_S,
    ];
    let plains = [
        evkey::KEY_LEFTCTRL,
        evkey::KEY_LEFTALT,
        evkey::KEY_RIGHTSHIFT,
        evkey::KEY_1,
        evkey::KEY_2,
        evkey::KEY_3,
        evkey::KEY_MINUS,
        evkey::KEY_E,
        evkey::KEY_T,
        evkey::KEY_W,
    ];
    let seed = laptop_default_profile();
    let mut rng: u64 = 0xD1B5_4A32_D192_ED03;
    let mut next = || {
        rng ^= rng << 13;
        rng ^= rng >> 7;
        rng ^= rng << 17;
        rng
    };

    for trial in 0..6000usize {
        let mut m = LaptopMapper::new(seed.clone(), 1, 1);
        let mut oracle = WireOracle::new();
        let hrm = hrms[(next() as usize) % hrms.len()];
        let n_plain = 2 + ((next() as usize) % 3); // 2..=4 distinct plain keys
        let mut chosen = Vec::with_capacity(n_plain);
        while chosen.len() < n_plain {
            let k = plains[(next() as usize) % plains.len()];
            if !chosen.contains(&k) {
                chosen.push(k);
            }
        }
        let mut t = 1000u32;
        step_key(&mut m, &mut oracle, hrm, true, t);
        for &pk in &chosen {
            t += 10 + (next() as u32 % 25);
            step_key(&mut m, &mut oracle, pk, true, t);
        }
        t += 15;
        step_key(&mut m, &mut oracle, hrm, false, t);
        for &pk in &chosen {
            t += 10;
            step_key(&mut m, &mut oracle, pk, false, t);
        }
        advance_ticks(&mut m, &mut oracle, t, t + 500, 10);

        let presses = oracle.pressed_codes();
        let mut prev_pos = None;
        for &pk in &chosen {
            let cur_pos = presses
                .iter()
                .position(|&c| c == pk)
                .unwrap_or_else(|| panic!("trial {trial}: missing key {pk} in {presses:?}"));
            if let Some(pp) = prev_pos {
                assert!(
                    pp < cur_pos,
                    "trial {trial}: REORDERED! expected {chosen:?} in order, wire={presses:?}"
                );
            }
            prev_pos = Some(cur_pos);
        }
        assert_clean_idle(&m, &oracle, "ordering fuzzer");
    }
}

/// Timer-schedule invariance:
/// For 1,000 random traces, delivering ticks on-time (1 ms grid) vs random 0..25 ms late ticks
/// MUST produce BIT-FOR-BIT IDENTICAL wire output!
#[test]
fn schedule_invariance_1000_traces_zero_timer_lateness_drift() {
    let keys = [
        evkey::KEY_A,
        evkey::KEY_S,
        evkey::KEY_D,
        evkey::KEY_F,
        evkey::KEY_J,
        evkey::KEY_K,
        evkey::KEY_H,
        evkey::KEY_U,
        evkey::KEY_1,
        evkey::KEY_SLASH,
        evkey::KEY_BACKSPACE,
    ];
    let seed = laptop_default_profile();
    let mut rng: u64 = 0x1234_5678_9ABC_DEF0;
    let mut next = || {
        rng ^= rng << 13;
        rng ^= rng >> 7;
        rng ^= rng << 17;
        rng
    };

    for trial in 0..1000usize {
        let mut trace: Vec<(u16, bool, u32)> = Vec::new();
        let mut down = [false; 11];
        let mut t = 1000u32;
        for _ in 0..14 {
            t += 15 + (next() as u32 % 140);
            let idx = (next() as usize) % keys.len();
            down[idx] = !down[idx];
            trace.push((keys[idx], down[idx], t));
        }
        for (idx, d) in down.iter().enumerate() {
            if *d {
                t += 20;
                trace.push((keys[idx], false, t));
            }
        }
        let end_t = t + 600;

        // Inject randomized Hyprland HostContext + pointer-active transitions into the trace
        // (closes P3-2: set_host_context must advance causal deadlines first!).
        let mut ctx_events: Vec<(usize, u8)> = Vec::new();
        for i in 0..trace.len() {
            if (next() % 5) == 0 {
                let regime = ((next() % 6) as u8) << 2;
                let ptr = if (next() % 3) == 0 { 1u8 } else { 0u8 };
                ctx_events.push((i, regime | ptr));
            }
        }

        // Run A: exact 1 ms ticks
        let mut ma = LaptopMapper::new(seed.clone(), 1, 1);
        let mut oa = WireOracle::new();
        let mut cur = 1000u32;
        for (idx, &(c, p, ts)) in trace.iter().enumerate() {
            advance_ticks(&mut ma, &mut oa, cur, ts, 1);
            cur = ts;
            if let Some(&(_, ctx)) = ctx_events.iter().find(|&&(i, _)| i == idx) {
                let guarded = ma.is_gui_chord_guarded();
                let mut out = WireOut::new();
                ma.set_host_context(ctx, ts, &mut out);
                oa.ingest(&out, guarded || ma.is_gui_chord_guarded());
            }
            step_key(&mut ma, &mut oa, c, p, ts);
        }
        advance_ticks(&mut ma, &mut oa, cur, end_t, 1);

        // Run B: NO intermediate ticks at all (maximum possible timer lateness!) + coarse 25 ms late ticks
        let mut mb = LaptopMapper::new(seed.clone(), 1, 1);
        let mut ob = WireOracle::new();
        for (idx, &(c, p, ts)) in trace.iter().enumerate() {
            if let Some(&(_, ctx)) = ctx_events.iter().find(|&&(i, _)| i == idx) {
                let guarded = mb.is_gui_chord_guarded();
                let mut out = WireOut::new();
                mb.set_host_context(ctx, ts, &mut out);
                ob.ingest(&out, guarded || mb.is_gui_chord_guarded());
            }
            step_key(&mut mb, &mut ob, c, p, ts);
        }
        advance_ticks(&mut mb, &mut ob, t, end_t, 25);

        assert_eq!(
            oa.events, ob.events,
            "trial {trial}: timer lateness changed wire output!\ntrace={trace:?}"
        );
    }
}

/// Non-Shift HRM holds (`D`=Ctrl, `K`=RCtrl, `S`/`L`=Super, `;`=Alt) MUST
/// deactivate `Caps Word` so `D+W` never becomes `Ctrl+Shift+W` (both lone hold & fast nested chord).
#[test]
fn nonshift_hrm_holds_deactivate_caps_word() {
    // Case A: lone D hold past 300ms Bellman DP horizon cancels Caps Word before W is pressed.
    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut oracle = WireOracle::new();

        step_key(&mut m, &mut oracle, evkey::KEY_LEFTSHIFT, true, 1000);
        step_key(&mut m, &mut oracle, evkey::KEY_RIGHTSHIFT, true, 1010);
        assert!(m.is_caps_word_active());
        step_key(&mut m, &mut oracle, evkey::KEY_LEFTSHIFT, false, 1040);
        step_key(&mut m, &mut oracle, evkey::KEY_RIGHTSHIFT, false, 1050);

        step_key(&mut m, &mut oracle, evkey::KEY_D, true, 1100);
        advance_ticks(&mut m, &mut oracle, 1100, 1410, 5);
        assert!(
            !m.is_caps_word_active(),
            "Holding D (LCtrl) must cancel Caps Word!"
        );
        step_key(&mut m, &mut oracle, evkey::KEY_W, true, 1420);
        assert!(oracle.down[evkey::KEY_LEFTCTRL as usize]);
        assert!(oracle.down[evkey::KEY_W as usize]);
        assert!(
            !oracle.down[evkey::KEY_LEFTSHIFT as usize],
            "D+W after Caps Word must NOT leak Shift into Ctrl+Shift+W!"
        );
        step_key(&mut m, &mut oracle, evkey::KEY_W, false, 1460);
        step_key(&mut m, &mut oracle, evkey::KEY_D, false, 1480);
        advance_ticks(&mut m, &mut oracle, 1480, 1650, 10);
        assert_clean_idle(&m, &oracle, "CW + lone D+W");
    }

    // Case B: fast nested opposite-hand D+P chord (Ctrl+P) right after Caps Word MUST cancel
    // Caps Word without leaking Shift into Ctrl+Shift+P!
    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut oracle = WireOracle::new();

        step_key(&mut m, &mut oracle, evkey::KEY_LEFTSHIFT, true, 1000);
        step_key(&mut m, &mut oracle, evkey::KEY_RIGHTSHIFT, true, 1010);
        assert!(m.is_caps_word_active());
        step_key(&mut m, &mut oracle, evkey::KEY_LEFTSHIFT, false, 1040);
        step_key(&mut m, &mut oracle, evkey::KEY_RIGHTSHIFT, false, 1050);

        let before_dp = oracle.events.len();
        step_key(&mut m, &mut oracle, evkey::KEY_D, true, 1500);
        step_key(&mut m, &mut oracle, evkey::KEY_P, true, 1560);
        step_key(&mut m, &mut oracle, evkey::KEY_P, false, 1620);
        step_key(&mut m, &mut oracle, evkey::KEY_D, false, 1680);
        advance_ticks(&mut m, &mut oracle, 1680, 1850, 10);

        assert!(!m.is_caps_word_active());
        assert!(oracle.saw_concurrent_chord(evkey::KEY_LEFTCTRL, evkey::KEY_P));
        assert!(
            !oracle.events[before_dp..]
                .iter()
                .any(|&(c, p)| c == evkey::KEY_LEFTSHIFT && p),
            "Fast nested D+P during Caps Word leaked LShift: {:?}",
            &oracle.events[before_dp..]
        );
        assert_clean_idle(&m, &oracle, "CW + fast nested D+P");
    }
}

#[test]
fn lone_slow_f_j_taps_do_not_phantom_shift_hold() {
    let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
    let mut oracle = WireOracle::new();

    step_key(&mut m, &mut oracle, evkey::KEY_J, true, 1000);
    step_key(&mut m, &mut oracle, evkey::KEY_J, false, 1170);
    advance_ticks(&mut m, &mut oracle, 1170, 1300, 10);

    assert_eq!(oracle.pressed_codes(), vec![evkey::KEY_J]);
    assert_clean_idle(&m, &oracle, "lone slow J tap");
}

#[test]
fn hrm_f_plus_j_distinguishes_capital_j_from_dual_shift_caps_word() {
    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut oracle = WireOracle::new();
        step_key(&mut m, &mut oracle, evkey::KEY_F, true, 1000);
        step_key(&mut m, &mut oracle, evkey::KEY_J, true, 1060);
        step_key(&mut m, &mut oracle, evkey::KEY_J, false, 1120);
        step_key(&mut m, &mut oracle, evkey::KEY_F, false, 1180);
        advance_ticks(&mut m, &mut oracle, 1180, 1350, 10);
        assert!(!m.is_caps_word_active());
        assert!(oracle.saw_concurrent_chord(evkey::KEY_LEFTSHIFT, evkey::KEY_J));
        assert_clean_idle(&m, &oracle, "fast F+J capital J");
    }

    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut oracle = WireOracle::new();
        step_key(&mut m, &mut oracle, evkey::KEY_F, true, 1000);
        step_key(&mut m, &mut oracle, evkey::KEY_J, true, 1015);
        advance_ticks(&mut m, &mut oracle, 1015, 1360, 5);
        assert!(m.is_caps_word_active());
        step_key(&mut m, &mut oracle, evkey::KEY_J, false, 1370);
        step_key(&mut m, &mut oracle, evkey::KEY_F, false, 1380);
        advance_ticks(&mut m, &mut oracle, 1380, 1500, 10);
        assert_clean_idle(&m, &oracle, "held F+J Caps Word");
    }
}

#[test]
fn nav_layer_and_as_chords_in_all_orders_with_gui_neutralization() {
    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut oracle = WireOracle::new();
        step_key(&mut m, &mut oracle, evkey::KEY_A, true, 1000);
        advance_ticks(&mut m, &mut oracle, 1000, 1260, 5);
        assert!(m.is_nav_active());

        step_key(&mut m, &mut oracle, evkey::KEY_S, true, 1270);
        assert!(m.is_nav_chorded());
        assert!(!m.is_wire_down(evkey::KEY_LEFTMETA));

        step_key(&mut m, &mut oracle, evkey::KEY_H, true, 1275);
        step_key(&mut m, &mut oracle, evkey::KEY_H, false, 1310);

        step_key(&mut m, &mut oracle, evkey::KEY_A, false, 1350);
        assert!(m.is_wire_down(evkey::KEY_LEFTMETA));

        let before_s_up = oracle.events.len();
        step_key(&mut m, &mut oracle, evkey::KEY_S, false, 1400);
        assert_eq!(
            &oracle.events[before_s_up..],
            &[
                (evkey::KEY_LEFTCTRL, true),
                (evkey::KEY_LEFTMETA, false),
                (evkey::KEY_LEFTCTRL, false),
            ]
        );
        advance_ticks(&mut m, &mut oracle, 1400, 1500, 10);
        assert!(!oracle.saw_unneutralized_chorded_meta_up);
        assert_clean_idle(&m, &oracle, "nav A->S->H->~A->~S");

        // Verify 1-to-1 RawEdge telemetry count (8 physical edges = 8 RawEdge packets!):
        let mut pkts: Vec<[u8; HID_PACKET_SIZE]> = Vec::new();
        m.drain_telemetry_packets(&mut pkts);
        let raw_count = pkts
            .iter()
            .filter(|p| matches!(decode_packet(p), Ok(HidMessage::RawEdge(_))))
            .count();
        assert_eq!(
            raw_count, 6,
            "Every physical edge (including nav+S!) must emit RawEdge!"
        );
    }

    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut oracle = WireOracle::new();
        step_key(&mut m, &mut oracle, evkey::KEY_S, true, 1000);
        advance_ticks(&mut m, &mut oracle, 1000, 1260, 5);
        assert!(m.is_wire_down(evkey::KEY_LEFTMETA));

        step_key(&mut m, &mut oracle, evkey::KEY_A, true, 1280);
        advance_ticks(&mut m, &mut oracle, 1280, 1550, 5);
        assert!(m.is_nav_chorded());
        assert!(!m.is_wire_down(evkey::KEY_LEFTMETA));

        let before_k = oracle.events.len();
        step_key(&mut m, &mut oracle, evkey::KEY_K, true, 1560);
        step_key(&mut m, &mut oracle, evkey::KEY_K, false, 1600);
        let k_evs = &oracle.events[before_k..];
        assert!(k_evs.contains(&(evkey::KEY_LEFTCTRL, true)));
        assert!(k_evs.contains(&(evkey::KEY_UP, true)));

        step_key(&mut m, &mut oracle, evkey::KEY_S, false, 1620);
        step_key(&mut m, &mut oracle, evkey::KEY_A, false, 1650);
        advance_ticks(&mut m, &mut oracle, 1650, 1800, 10);
        assert!(!oracle.saw_unneutralized_chorded_meta_up);
        assert_clean_idle(&m, &oracle, "nav S->A->K");
    }

    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut oracle = WireOracle::new();
        step_key(&mut m, &mut oracle, evkey::KEY_A, true, 1000);
        advance_ticks(&mut m, &mut oracle, 1000, 1260, 5);
        step_key(&mut m, &mut oracle, evkey::KEY_H, true, 1270);
        assert!(oracle.down[evkey::KEY_LEFT as usize]);
        step_key(&mut m, &mut oracle, evkey::KEY_A, false, 1300);
        assert!(oracle.down[evkey::KEY_LEFT as usize]);
        step_key(&mut m, &mut oracle, evkey::KEY_H, false, 1350);
        assert_clean_idle(&m, &oracle, "A released before H");
    }

    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut oracle = WireOracle::new();
        step_key(&mut m, &mut oracle, evkey::KEY_A, true, 1000);
        advance_ticks(&mut m, &mut oracle, 1000, 1260, 5);
        step_key(&mut m, &mut oracle, evkey::KEY_F, true, 1270);
        assert!(oracle.down[evkey::KEY_LEFTSHIFT as usize]);
        step_key(&mut m, &mut oracle, evkey::KEY_H, true, 1275);
        assert!(oracle.down[evkey::KEY_LEFT as usize]);
        step_key(&mut m, &mut oracle, evkey::KEY_H, false, 1310);
        step_key(&mut m, &mut oracle, evkey::KEY_F, false, 1320);
        step_key(&mut m, &mut oracle, evkey::KEY_A, false, 1330);
        assert_clean_idle(&m, &oracle, "nav A+F+H");
    }
}

#[test]
fn shift_backspace_delete_override_never_leaks_shift_or_sticks() {
    for release_shift_first in [false, true] {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut oracle = WireOracle::new();

        step_key(&mut m, &mut oracle, evkey::KEY_F, true, 1000);
        advance_ticks(&mut m, &mut oracle, 1000, 1310, 5);
        assert!(oracle.down[evkey::KEY_LEFTSHIFT as usize]);

        step_key(&mut m, &mut oracle, evkey::KEY_BACKSPACE, true, 1320);
        assert!(oracle.down[evkey::KEY_DELETE as usize]);
        assert!(!oracle.down[evkey::KEY_LEFTSHIFT as usize]);
        assert!(!oracle.saw_del_while_shift_wire);

        if release_shift_first {
            step_key(&mut m, &mut oracle, evkey::KEY_F, false, 1350);
            assert!(oracle.down[evkey::KEY_DELETE as usize]);
            step_key(&mut m, &mut oracle, evkey::KEY_BACKSPACE, false, 1380);
        } else {
            step_key(&mut m, &mut oracle, evkey::KEY_BACKSPACE, false, 1350);
            assert!(oracle.down[evkey::KEY_LEFTSHIFT as usize]);
            step_key(&mut m, &mut oracle, evkey::KEY_F, false, 1380);
        }
        assert_clean_idle(&m, &oracle, "pre-held shift+bspc->del");
    }

    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut oracle = WireOracle::new();
        step_key(&mut m, &mut oracle, evkey::KEY_F, true, 1000);
        step_key(&mut m, &mut oracle, evkey::KEY_BACKSPACE, true, 1070);
        step_key(&mut m, &mut oracle, evkey::KEY_BACKSPACE, false, 1130);
        step_key(&mut m, &mut oracle, evkey::KEY_F, false, 1190);
        advance_ticks(&mut m, &mut oracle, 1190, 1350, 10);
        assert!(oracle.pressed_codes().contains(&evkey::KEY_DELETE));
        assert!(!oracle.saw_del_while_shift_wire);
        assert_clean_idle(&m, &oracle, "fast chord F+Bspc->Del");
    }
}

#[test]
fn dual_shift_caps_word_rollover_and_timeout() {
    let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
    let mut oracle = WireOracle::new();

    step_key(&mut m, &mut oracle, evkey::KEY_LEFTSHIFT, true, 1000);
    step_key(&mut m, &mut oracle, evkey::KEY_RIGHTSHIFT, true, 1010);
    assert!(m.is_caps_word_active());
    step_key(&mut m, &mut oracle, evkey::KEY_LEFTSHIFT, false, 1050);
    step_key(&mut m, &mut oracle, evkey::KEY_RIGHTSHIFT, false, 1060);

    step_key(&mut m, &mut oracle, evkey::KEY_Q, true, 1100);
    assert!(oracle.down[evkey::KEY_LEFTSHIFT as usize]);
    assert!(oracle.down[evkey::KEY_Q as usize]);
    step_key(&mut m, &mut oracle, evkey::KEY_1, true, 1120);
    assert!(!oracle.down[evkey::KEY_LEFTSHIFT as usize]);
    assert!(oracle.down[evkey::KEY_1 as usize]);
    assert!(m.is_caps_word_active());
    step_key(&mut m, &mut oracle, evkey::KEY_Q, false, 1140);
    step_key(&mut m, &mut oracle, evkey::KEY_1, false, 1150);

    step_key(&mut m, &mut oracle, evkey::KEY_MINUS, true, 1200);
    assert!(oracle.down[evkey::KEY_LEFTSHIFT as usize]);
    assert!(oracle.down[evkey::KEY_MINUS as usize]);
    step_key(&mut m, &mut oracle, evkey::KEY_MINUS, false, 1240);
    assert!(m.is_caps_word_active());

    advance_ticks(&mut m, &mut oracle, 1240, 1240 + CAPS_WORD_IDLE_MS + 10, 50);
    assert!(!m.is_caps_word_active());
    assert_clean_idle(&m, &oracle, "caps word rollover & idle timeout");
}

#[test]
fn slash_dance_all_modes_and_exact_200ms_press_anchor() {
    // 1. Double-tap `/` within 200ms of first PRESS -> unshifted UK backslash (all mods stripped!)
    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut oracle = WireOracle::new();
        step_key(&mut m, &mut oracle, evkey::KEY_LEFTCTRL, true, 990);
        step_key(&mut m, &mut oracle, evkey::KEY_SLASH, true, 1000);
        step_key(&mut m, &mut oracle, evkey::KEY_SLASH, false, 1050);
        step_key(&mut m, &mut oracle, evkey::KEY_SLASH, true, 1120);
        assert!(
            !oracle.down[evkey::KEY_LEFTCTRL as usize],
            "(unmod lsgt) must strip ALL mods including LCtrl!"
        );
        assert!(oracle.down[evkey::KEY_102ND as usize]);
        step_key(&mut m, &mut oracle, evkey::KEY_SLASH, false, 1170);
        step_key(&mut m, &mut oracle, evkey::KEY_LEFTCTRL, false, 1200);
        advance_ticks(&mut m, &mut oracle, 1200, 1500, 10);
        assert_clean_idle(&m, &oracle, "slash double-tap unmod all");
    }

    // 2. Shift + `/` (`?`) fires at 0ms with Shift active:
    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut oracle = WireOracle::new();
        step_key(&mut m, &mut oracle, evkey::KEY_LEFTSHIFT, true, 1000);
        step_key(&mut m, &mut oracle, evkey::KEY_SLASH, true, 1010);
        assert!(oracle.down[evkey::KEY_SLASH as usize]);
        assert!(oracle.down[evkey::KEY_LEFTSHIFT as usize]);
        step_key(&mut m, &mut oracle, evkey::KEY_SLASH, false, 1040);
        step_key(&mut m, &mut oracle, evkey::KEY_LEFTSHIFT, false, 1050);
        assert_clean_idle(&m, &oracle, "shift+slash 0ms");
    }

    // 3. Fast `/h` rollover flushes `/` immediately BEFORE `h`:
    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut oracle = WireOracle::new();
        step_key(&mut m, &mut oracle, evkey::KEY_SLASH, true, 1000);
        step_key(&mut m, &mut oracle, evkey::KEY_H, true, 1030);
        step_key(&mut m, &mut oracle, evkey::KEY_SLASH, false, 1060);
        step_key(&mut m, &mut oracle, evkey::KEY_H, false, 1080);
        assert_eq!(oracle.pressed_codes(), vec![evkey::KEY_SLASH, evkey::KEY_H]);
        assert_clean_idle(&m, &oracle, "slash+h rollover");
    }

    // 4. Press-anchored 200ms deadline after `/`->`F` inversion buffer:
    //    pressed at 1000, released at 1120 -> fires at 1025 + 200 = 1225 (NOT release-anchored 1320!).
    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut oracle = WireOracle::new();
        step_key(&mut m, &mut oracle, evkey::KEY_SLASH, true, 1000);
        step_key(&mut m, &mut oracle, evkey::KEY_SLASH, false, 1120);
        assert!(oracle.pressed_codes().is_empty());
        advance_ticks(
            &mut m,
            &mut oracle,
            1120,
            1000 + SLSH_INVERT_MS + SLASH_DANCE_MS,
            5,
        );
        assert_eq!(oracle.pressed_codes(), vec![evkey::KEY_SLASH]);
        assert_clean_idle(&m, &oracle, "lone slash exact press anchor");
    }

    // 5. Real Corne/laptop `/ -> F` pinky-stretch inversion traces (+2..+33 ms):
    //    ALL 7 MUST emit Shift + `/` (`?`) instead of `/f`, while `/foo` (+60ms) stays `/f`!
    for &(f_lag, slsh_rel, f_rel) in &[
        (2u32, 103u32, 130u32),
        (5, 108, 141),
        (11, 109, 175),
        (16, 102, 177),
        (26, 132, 193),
        (29, 102, 157),
        (33, 111, 187),
    ] {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut oracle = WireOracle::new();
        step_key(&mut m, &mut oracle, evkey::KEY_SLASH, true, 1000);
        step_key(&mut m, &mut oracle, evkey::KEY_F, true, 1000 + f_lag);
        step_key(
            &mut m,
            &mut oracle,
            evkey::KEY_SLASH,
            false,
            1000 + slsh_rel,
        );
        step_key(&mut m, &mut oracle, evkey::KEY_F, false, 1000 + f_rel);
        advance_ticks(&mut m, &mut oracle, 1000 + f_rel, 1500, 5);
        assert!(
            oracle.saw_concurrent_chord(evkey::KEY_LEFTSHIFT, evkey::KEY_SLASH),
            "Inverted +SLSH@0 +F@+{f_lag}ms MUST emit Shift+/ (`?`), got {:?}",
            oracle.events
        );
        assert!(
            !oracle.pressed_codes().contains(&evkey::KEY_F),
            "Inverted +SLSH@0 +F@+{f_lag}ms leaked literal `f`: {:?}",
            oracle.events
        );
        assert_clean_idle(&m, &oracle, &format!("inverted /->F +{f_lag}ms"));
    }

    // 6. Normal `/f` path typing (e.g. `/foo`, lag = 60ms >= 25ms) MUST still emit `/`, `f`!
    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut oracle = WireOracle::new();
        step_key(&mut m, &mut oracle, evkey::KEY_SLASH, true, 1000);
        step_key(&mut m, &mut oracle, evkey::KEY_F, true, 1060);
        step_key(&mut m, &mut oracle, evkey::KEY_SLASH, false, 1080);
        step_key(&mut m, &mut oracle, evkey::KEY_F, false, 1130);
        advance_ticks(&mut m, &mut oracle, 1130, 1500, 5);
        assert_eq!(oracle.pressed_codes(), vec![evkey::KEY_SLASH, evkey::KEY_F]);
        assert_clean_idle(&m, &oracle, "normal /foo path");
    }
}

#[test]
fn partial_and_full_syn_dropped_resync_and_panic_chord_recovery() {
    let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
    let mut oracle = WireOracle::new();

    step_key(&mut m, &mut oracle, evkey::KEY_A, true, 1000);
    advance_ticks(&mut m, &mut oracle, 1000, 1260, 5);
    step_key(&mut m, &mut oracle, evkey::KEY_H, true, 1270);
    assert!(oracle.down[evkey::KEY_LEFT as usize]);

    // Partial SYN_DROPPED: H released, A stays held, AND LCtrl press was dropped -> must sync LCtrl into phys_down!
    let mut bits = [0u8; 96];
    for c in [evkey::KEY_A as usize, evkey::KEY_LEFTCTRL as usize] {
        bits[c >> 3] |= 1u8 << (c & 7);
    }
    let mut out = WireOut::new();
    m.on_resync_bitmap(&bits, 1290, &mut out);
    oracle.ingest(&out, m.is_gui_chord_guarded());
    assert!(!oracle.down[evkey::KEY_LEFT as usize]);
    assert!(m.is_nav_active());
    // Panic chord works even though LCtrl press was dropped during SYN_DROPPED:
    step_key(&mut m, &mut oracle, evkey::KEY_LEFTALT, true, 1295);
    step_key(&mut m, &mut oracle, evkey::KEY_BACKSPACE, true, 1296);
    assert!(m.is_panic_chord_held());

    // Full all-keys-up SYN_DROPPED resync:
    let empty_bitmap = [0u8; 96];
    out.clear();
    m.on_resync_bitmap(&empty_bitmap, 1300, &mut out);
    oracle.ingest(&out, m.is_gui_chord_guarded());
    assert_clean_idle(&m, &oracle, "full SYN_DROPPED resync");

    advance_ticks(&mut m, &mut oracle, 1300, 7000, 100);
    assert_eq!(m.next_deadline_ms(7000), None);
}

#[test]
fn exhaustive_all_valid_interleavings_zero_stuck_keys() {
    let triples: [(&str, [u16; 3]); 6] = [
        ("A+S+H", [evkey::KEY_A, evkey::KEY_S, evkey::KEY_H]),
        (
            "F+BSPC+A",
            [evkey::KEY_F, evkey::KEY_BACKSPACE, evkey::KEY_A],
        ),
        ("A+S+J", [evkey::KEY_A, evkey::KEY_S, evkey::KEY_J]),
        (
            "LSFT+RSFT+Q",
            [evkey::KEY_LEFTSHIFT, evkey::KEY_RIGHTSHIFT, evkey::KEY_Q],
        ),
        ("SLSH+F+H", [evkey::KEY_SLASH, evkey::KEY_F, evkey::KEY_H]),
        ("S+1+2", [evkey::KEY_S, evkey::KEY_1, evkey::KEY_2]),
    ];

    fn gen_valid_orders(
        state: &mut [u8; 3],
        seq: &mut Vec<(usize, bool)>,
        out: &mut Vec<Vec<(usize, bool)>>,
    ) {
        if seq.len() == 6 {
            out.push(seq.clone());
            return;
        }
        for i in 0..3 {
            if state[i] == 0 {
                state[i] = 1;
                seq.push((i, true));
                gen_valid_orders(state, seq, out);
                seq.pop();
                state[i] = 0;
            } else if state[i] == 1 {
                state[i] = 2;
                seq.push((i, false));
                gen_valid_orders(state, seq, out);
                seq.pop();
                state[i] = 1;
            }
        }
    }

    let mut orders = Vec::new();
    gen_valid_orders(&mut [0; 3], &mut Vec::new(), &mut orders);
    assert_eq!(orders.len(), 90);

    let seed = laptop_default_profile();
    for (name, keys) in triples {
        for &dt in &[25u32, 60u32, 95u32, 230u32] {
            for order in &orders {
                let mut m = LaptopMapper::new(seed.clone(), 1, 1);
                let mut oracle = WireOracle::new();
                let mut t = 1000u32;
                for &(kidx, pressed) in order {
                    t += dt;
                    step_key(&mut m, &mut oracle, keys[kidx], pressed, t);
                }
                advance_ticks(&mut m, &mut oracle, t, t + 600, 10);
                assert!(
                    !oracle.saw_del_while_shift_wire,
                    "{name} dt={dt}: Shift leaked with Del"
                );
                assert!(
                    !oracle.saw_unneutralized_chorded_meta_up,
                    "{name} dt={dt}: Unneutralized chorded KEY_LEFTMETA release!"
                );
                assert_clean_idle(&m, &oracle, &format!("{name} dt={dt} order={order:?}"));
            }
        }
    }
}

#[test]
fn random_50k_fuzz_zero_stuck_keys_zero_overflows_and_all_invariants() {
    let pool: [u16; 21] = [
        evkey::KEY_A,
        evkey::KEY_S,
        evkey::KEY_D,
        evkey::KEY_F,
        evkey::KEY_J,
        evkey::KEY_K,
        evkey::KEY_L,
        evkey::KEY_SEMICOLON,
        evkey::KEY_H,
        evkey::KEY_U,
        evkey::KEY_I,
        evkey::KEY_BACKSPACE,
        evkey::KEY_SLASH,
        evkey::KEY_SPACE,
        evkey::KEY_LEFTSHIFT,
        evkey::KEY_RIGHTSHIFT,
        evkey::KEY_1,
        evkey::KEY_2,
        evkey::KEY_MINUS,
        evkey::KEY_LEFTCTRL,
        evkey::KEY_LEFTALT,
    ];

    let mut rng: u64 = 0x9E37_79B9_7F4A_7C15;
    let mut next_u64 = || -> u64 {
        rng ^= rng << 13;
        rng ^= rng >> 7;
        rng ^= rng << 17;
        rng
    };

    let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
    let mut oracle = WireOracle::new();
    let mut down = [false; 21];
    let mut t = 1000u32;

    for step in 0..50_000usize {
        let dt = (next_u64() % 110) as u32 + 1;
        t += dt;
        if (next_u64() & 1) == 0 {
            advance_ticks(&mut m, &mut oracle, t - dt, t, 15);
        }

        if step % 400 == 399 {
            for (idx, d) in down.iter_mut().enumerate() {
                if *d {
                    *d = false;
                    step_key(&mut m, &mut oracle, pool[idx], false, t);
                }
            }
            advance_ticks(&mut m, &mut oracle, t, t + 600, 15);
            t += 600;
            m.clear_telemetry_packets();
            assert_clean_idle(&m, &oracle, &format!("fuzz checkpoint step={step}"));
            continue;
        }

        let roll = next_u64() % 200;
        if roll == 0 {
            let mut bits = [0u8; 96];
            for (idx, d) in down.iter_mut().enumerate() {
                if *d {
                    if (next_u64() & 1) == 0 {
                        *d = false;
                    } else {
                        let c = pool[idx] as usize;
                        bits[c >> 3] |= 1u8 << (c & 7);
                    }
                }
            }
            let guarded = m.is_gui_chord_guarded();
            let mut out = WireOut::new();
            m.on_resync_bitmap(&bits, t, &mut out);
            assert!(m.check_invariant());
            // ZERO carve-outs: even all-keys-up SYN_DROPPED must neutralize chorded KEY_LEFTMETA!
            oracle.ingest(&out, guarded || m.is_gui_chord_guarded());
            assert!(oracle.matches_bits(m.wire_bits()));
            assert_eq!(m.kernel.overflow_drops, 0);
            continue;
        } else if roll == 1 {
            let guarded = m.is_gui_chord_guarded();
            let mut out = WireOut::new();
            m.on_suspend_resume(None, t, &mut out);
            assert!(m.check_invariant());
            oracle.ingest(&out, guarded || m.is_gui_chord_guarded());
            assert!(oracle.matches_bits(m.wire_bits()));
            assert_eq!(m.kernel.overflow_drops, 0);
            continue;
        }

        let pick = (next_u64() as usize) % pool.len();
        let new_state = !down[pick];
        down[pick] = new_state;
        step_key(&mut m, &mut oracle, pool[pick], new_state, t);
    }

    for (idx, d) in down.iter_mut().enumerate() {
        if *d {
            *d = false;
            step_key(&mut m, &mut oracle, pool[idx], false, t);
        }
    }
    advance_ticks(&mut m, &mut oracle, t, t + 6000, 25);
    assert!(!oracle.saw_del_while_shift_wire);
    assert!(!oracle.saw_unneutralized_chorded_meta_up);
    assert_clean_idle(&m, &oracle, "fuzz final");
    assert_eq!(m.next_deadline_ms(t + 6000), None);
}

/// Proves our analytic `next_deadline_ms` is 100% bit-for-bit identical to 1 ms polling across
/// 2,000 randomized multi-key traces (wire ops AND kernel Decision telemetry) while slashing
/// active-typing timer wakeups by >50x (eliminating the 1 kHz pending polling loop).
#[test]
fn analytic_deadline_bit_exact_vs_1ms_and_eliminates_1khz_polling() {
    let keys = [
        evkey::KEY_A,
        evkey::KEY_S,
        evkey::KEY_D,
        evkey::KEY_F,
        evkey::KEY_J,
        evkey::KEY_K,
        evkey::KEY_L,
        evkey::KEY_SEMICOLON,
        evkey::KEY_H,
        evkey::KEY_U,
        evkey::KEY_1,
        evkey::KEY_SLASH,
        evkey::KEY_BACKSPACE,
    ];
    let seed = laptop_default_profile();
    let mut rng: u64 = 0xCAFE_BABE_1234_5678;
    let mut next = || {
        rng ^= rng << 13;
        rng ^= rng >> 7;
        rng ^= rng << 17;
        rng
    };

    let mut total_1ms_wakeups = 0u64;
    let mut total_analytic_wakeups = 0u64;
    let mut total_decisions = 0u64;

    for trial in 0..2000usize {
        let mut trace: Vec<(u16, bool, u32)> = Vec::new();
        let mut down = [false; 13];
        let mut t = 1000u32;
        for _ in 0..12 {
            t += 20 + (next() as u32 % 180);
            let idx = (next() as usize) % keys.len();
            down[idx] = !down[idx];
            trace.push((keys[idx], down[idx], t));
        }
        for (idx, d) in down.iter().enumerate() {
            if *d {
                t += 25;
                trace.push((keys[idx], false, t));
            }
        }
        let end_t = t + 600;

        // Run A: brute-force 1 ms polling while active
        let mut ma = LaptopMapper::new(seed.clone(), 1, 1);
        let mut oa = WireOracle::new();
        let mut cur = 1000u32;
        for &(c, p, ts) in &trace {
            while cur < ts {
                cur += 1;
                if ma.kernel.has_pending() {
                    total_1ms_wakeups += 1;
                }
                let guarded = ma.is_gui_chord_guarded();
                let mut out = WireOut::new();
                ma.on_tick(cur, &mut out);
                oa.ingest(&out, guarded || ma.is_gui_chord_guarded());
            }
            step_key(&mut ma, &mut oa, c, p, ts);
        }
        while cur < end_t {
            cur += 1;
            if ma.kernel.has_pending() {
                total_1ms_wakeups += 1;
            }
            let guarded = ma.is_gui_chord_guarded();
            let mut out = WireOut::new();
            ma.on_tick(cur, &mut out);
            oa.ingest(&out, guarded || ma.is_gui_chord_guarded());
        }

        // Run B: exact event-driven epoll_wait(timeout_ms = next_deadline_ms) jumps!
        let mut mb = LaptopMapper::new(seed.clone(), 1, 1);
        let mut ob = WireOracle::new();
        let mut curb = 1000u32;
        let run_deadlines_until = |m: &mut LaptopMapper,
                                   o: &mut WireOracle,
                                   now: &mut u32,
                                   limit: u32,
                                   wakeups: &mut u64| {
            loop {
                let Some(rel) = m.next_deadline_ms(*now) else {
                    *now = limit;
                    break;
                };
                let fire_at = now.wrapping_add(rel);
                if fire_at > limit {
                    *now = limit;
                    break;
                }
                *now = fire_at;
                *wakeups += 1;
                let guarded = m.is_gui_chord_guarded();
                let mut out = WireOut::new();
                m.on_tick(*now, &mut out);
                assert!(m.check_invariant());
                o.ingest(&out, guarded || m.is_gui_chord_guarded());
                assert!(o.matches_bits(m.wire_bits()));
                if rel == 0 {
                    // Guard against zero-progress spin if an overdue timer stays overdue
                    break;
                }
            }
        };

        for &(c, p, ts) in &trace {
            run_deadlines_until(&mut mb, &mut ob, &mut curb, ts, &mut total_analytic_wakeups);
            step_key(&mut mb, &mut ob, c, p, ts);
        }
        run_deadlines_until(
            &mut mb,
            &mut ob,
            &mut curb,
            end_t,
            &mut total_analytic_wakeups,
        );

        assert_eq!(
            oa.events, ob.events,
            "trial {trial}: analytic next_deadline_ms diverged from 1 ms polling!\ntrace={trace:?}"
        );

        let mut pa = Vec::new();
        let mut pb = Vec::new();
        ma.drain_telemetry_packets(&mut pa);
        mb.drain_telemetry_packets(&mut pb);
        let decs_a: Vec<_> = pa
            .iter()
            .filter_map(|p| match decode_packet(p).ok()? {
                HidMessage::Decision(d) => Some(d),
                _ => None,
            })
            .collect();
        let decs_b: Vec<_> = pb
            .iter()
            .filter_map(|p| match decode_packet(p).ok()? {
                HidMessage::Decision(d) => Some(d),
                _ => None,
            })
            .collect();
        assert_eq!(
            decs_a.len(),
            decs_b.len(),
            "trial {trial}: decision count mismatch"
        );
        for (da, db) in decs_a.iter().zip(decs_b.iter()) {
            assert_eq!(
                (
                    da.press_id,
                    da.hrm_slot,
                    da.flags,
                    da.dwell_ms,
                    da.decision_latency_ms,
                    da.final_log_odds_q8
                ),
                (
                    db.press_id,
                    db.hrm_slot,
                    db.flags,
                    db.dwell_ms,
                    db.decision_latency_ms,
                    db.final_log_odds_q8
                ),
                "trial {trial}: kernel Decision telemetry diverged between 1ms polling and analytic jumps!"
            );
        }
        total_decisions += decs_b.len() as u64;
    }

    assert!(total_decisions > 5000);
    // Single-shot analytic deadlines MUST slash wakeups dramatically (>50x fewer than 1 kHz pending polling!)
    assert!(
        total_1ms_wakeups > total_analytic_wakeups * 50,
        "Expected >50x wakeup reduction: 1ms_pending_wakeups={total_1ms_wakeups} vs analytic_total_wakeups={total_analytic_wakeups}"
    );
    // Also verify a single lone held modifier wakes up EXACTLY ONCE to settle!
    {
        let mut m = LaptopMapper::new(seed, 1, 1);
        let mut o = WireOracle::new();
        step_key(&mut m, &mut o, evkey::KEY_D, true, 1000);
        let rel = m
            .next_deadline_ms(1000)
            .expect("held D must have an exact settle deadline");
        assert!(
            (250..=300).contains(&rel),
            "lone D should jump straight to ~300ms settle, not 1ms (got {rel}ms)"
        );
        let mut out = WireOut::new();
        m.on_tick(1000 + rel, &mut out);
        o.ingest(&out, false);
        assert!(
            o.down[evkey::KEY_LEFTCTRL as usize],
            "D must settle as LCtrl on that single wakeup at +{rel}ms!"
        );
        assert!(!m.kernel.has_pending());
    }
}

/// Bounded undecided-time invariant: EVERY physically held HRM key — alone OR with any
/// same-hand or opposite-hand co-mod held down — MUST settle as HOLD within <= 300 ms with zero
/// further input, and `next_deadline_ms` MUST NEVER return `None` while any key is pending.
#[test]
fn bounded_undecided_time_every_held_hrm_and_comod_settles_within_300ms() {
    let hrms = [
        (evkey::KEY_A, None), // nav layer (no direct wire key)
        (evkey::KEY_S, Some(evkey::KEY_LEFTMETA)),
        (evkey::KEY_D, Some(evkey::KEY_LEFTCTRL)),
        (evkey::KEY_F, Some(evkey::KEY_LEFTSHIFT)),
        (evkey::KEY_J, Some(evkey::KEY_RIGHTSHIFT)),
        (evkey::KEY_K, Some(evkey::KEY_RIGHTCTRL)),
        (evkey::KEY_L, Some(evkey::KEY_RIGHTMETA)),
        (evkey::KEY_SEMICOLON, Some(evkey::KEY_LEFTALT)),
    ];
    let seed = laptop_default_profile();

    // 1. Every single HRM held alone settles as hold within <= 300 ms
    for &(code, expected_mod) in &hrms {
        let mut m = LaptopMapper::new(seed.clone(), 1, 1);
        let mut o = WireOracle::new();
        step_key(&mut m, &mut o, code, true, 1000);
        let rel = m
            .next_deadline_ms(1000)
            .expect("held HRM must always have bounded deadline");
        assert!(rel <= 300, "key {code} deadline {rel}ms exceeded 300ms!");
        advance_ticks(&mut m, &mut o, 1000, 1300, 5);
        assert!(
            !m.kernel.has_pending(),
            "key {code} remained undecided after 300ms!"
        );
        if let Some(mod_key) = expected_mod {
            assert!(
                o.down[mod_key as usize],
                "held key {code} did not assert mod {mod_key} by 300ms!"
            );
        } else {
            assert!(m.is_nav_active(), "held A did not activate nav by 300ms!");
        }
        step_key(&mut m, &mut o, code, false, 1400);
        advance_ticks(&mut m, &mut o, 1400, 1600, 10);
        assert_clean_idle(&m, &o, &format!("lone held {code}"));
    }

    // 2. Every ordered pair of distinct HRM keys held together (including ALL same-hand co-mods:
    //    D+F, S+D, S+F, A+S, K+L, J+K, L+;, etc.) MUST settle within <= 300ms of each press!
    for &(c1, _) in &hrms {
        for &(c2, _) in &hrms {
            if c1 == c2 {
                continue;
            }
            let mut m = LaptopMapper::new(seed.clone(), 1, 1);
            let mut o = WireOracle::new();
            step_key(&mut m, &mut o, c1, true, 1000);
            step_key(&mut m, &mut o, c2, true, 1040);
            let rel = m.next_deadline_ms(1040).unwrap_or_else(|| {
                panic!("held co-mod pair ({c1}, {c2}) had None deadline (stuck undecided!)")
            });
            assert!(
                rel <= 300,
                "pair ({c1}, {c2}) deadline {rel}ms exceeded 300ms!"
            );
            advance_ticks(&mut m, &mut o, 1040, 1340, 5);
            assert!(
                !m.kernel.has_pending(),
                "co-mod pair ({c1}, {c2}) still pending after 300ms!"
            );
            step_key(&mut m, &mut o, c2, false, 1500);
            step_key(&mut m, &mut o, c1, false, 1520);
            advance_ticks(&mut m, &mut o, 1520, 1700, 10);
            assert_clean_idle(&m, &o, &format!("comod pair ({c1},{c2})"));
        }
    }
}

/// Golden spec scenarios matching the laptop layout contract:
/// verifies 20+ concrete human scenarios including same-hand co-mods (`Ctrl+Shift+C/V/T`,
/// `Super+Ctrl+T`, `RCtrl+RSuper+O`, held `D+F` for mouse click), fast same-hand rolls (`df`, `sd`,
/// `kl`, `as`, `sa`), opposite-hand chords, `A`/`A+S` nav, `SlashDance`, `Shift+Bspc`, and `Caps Word`.
#[test]
fn golden_spec_table_matches_laptop_kbd_and_same_hand_comods() {
    let seed = laptop_default_profile();

    let run = |seq: &[(u16, bool, u32)]| -> WireOracle {
        let mut m = LaptopMapper::new(seed.clone(), 1, 1);
        let mut o = WireOracle::new();
        let mut cur = 1000u32;
        for &(c, p, ts) in seq {
            advance_ticks(&mut m, &mut o, cur, ts, 5);
            cur = ts;
            step_key(&mut m, &mut o, c, p, ts);
        }
        advance_ticks(&mut m, &mut o, cur, cur + 600, 5);
        assert_clean_idle(&m, &o, "golden spec trace");
        o
    };

    // 1. Held same-hand co-mod: +d@0 +f@40 -f@3000 -d@3020 -> holds LCtrl+LShift, NEVER types `df`!
    {
        let o = run(&[
            (evkey::KEY_D, true, 1000),
            (evkey::KEY_F, true, 1040),
            (evkey::KEY_F, false, 4000),
            (evkey::KEY_D, false, 4020),
        ]);
        assert!(o.saw_concurrent_chord(evkey::KEY_LEFTCTRL, evkey::KEY_LEFTSHIFT));
        assert!(!o.pressed_codes().contains(&evkey::KEY_D));
        assert!(!o.pressed_codes().contains(&evkey::KEY_F));
    }

    // 2. Terminal Ctrl+Shift+C / Ctrl+Shift+V / Ctrl+Shift+T (all left-hand!)
    for &target in &[evkey::KEY_C, evkey::KEY_V, evkey::KEY_T] {
        let o = run(&[
            (evkey::KEY_D, true, 1000),
            (evkey::KEY_F, true, 1040),
            (target, true, 1400),
            (target, false, 1460),
            (evkey::KEY_F, false, 1520),
            (evkey::KEY_D, false, 1540),
        ]);
        assert!(
            o.saw_concurrent_chord(evkey::KEY_LEFTCTRL, target)
                && o.saw_concurrent_chord(evkey::KEY_LEFTSHIFT, target),
            "D+F+{target} must fire Ctrl+Shift+{target}, got {:?}",
            o.events
        );
        assert!(!o.pressed_codes().contains(&evkey::KEY_D));
        assert!(!o.pressed_codes().contains(&evkey::KEY_F));
    }

    // 3. Same-hand S+D+T -> Super+Ctrl+T; right-hand K+L+O -> RCtrl+RSuper+O
    {
        let o = run(&[
            (evkey::KEY_S, true, 1000),
            (evkey::KEY_D, true, 1040),
            (evkey::KEY_T, true, 1400),
            (evkey::KEY_T, false, 1460),
            (evkey::KEY_D, false, 1520),
            (evkey::KEY_S, false, 1540),
        ]);
        assert!(o.saw_concurrent_chord(evkey::KEY_LEFTMETA, evkey::KEY_T));
        assert!(o.saw_concurrent_chord(evkey::KEY_LEFTCTRL, evkey::KEY_T));
    }
    {
        let o = run(&[
            (evkey::KEY_K, true, 1000),
            (evkey::KEY_L, true, 1040),
            (evkey::KEY_O, true, 1400),
            (evkey::KEY_O, false, 1460),
            (evkey::KEY_L, false, 1520),
            (evkey::KEY_K, false, 1540),
        ]);
        assert!(o.saw_concurrent_chord(evkey::KEY_RIGHTCTRL, evkey::KEY_O));
        assert!(o.saw_concurrent_chord(evkey::KEY_RIGHTMETA, evkey::KEY_O));
    }

    // 4. Cross-hand fast D+F+U -> fast Ctrl+Shift+U without waiting 300ms
    {
        let o = run(&[
            (evkey::KEY_D, true, 1000),
            (evkey::KEY_F, true, 1040),
            (evkey::KEY_U, true, 1110),
            (evkey::KEY_U, false, 1170),
            (evkey::KEY_F, false, 1230),
            (evkey::KEY_D, false, 1260),
        ]);
        assert!(o.saw_concurrent_chord(evkey::KEY_LEFTCTRL, evkey::KEY_U));
        assert!(o.saw_concurrent_chord(evkey::KEY_LEFTSHIFT, evkey::KEY_U));
    }

    // 5. Fast same-hand rolls MUST still type clean letters (df, sd, kl, as, sa, ed, re)
    let rolls = [
        (evkey::KEY_D, evkey::KEY_F),
        (evkey::KEY_S, evkey::KEY_D),
        (evkey::KEY_K, evkey::KEY_L),
        (evkey::KEY_A, evkey::KEY_S),
        (evkey::KEY_S, evkey::KEY_A),
        (evkey::KEY_F, evkey::KEY_A),
    ];
    for &(k1, k2) in &rolls {
        let o = run(&[
            (k1, true, 1000),
            (k2, true, 1045),
            (k1, false, 1090),
            (k2, false, 1130),
        ]);
        assert_eq!(
            o.pressed_codes(),
            vec![k1, k2],
            "fast same-hand roll ({k1},{k2}) misfired: {:?}",
            o.events
        );
    }

    // 6. Fast opposite-hand single-mod chords (F+H=Shift+H, J+T=RShift+T, D+P=Ctrl+P, ;+E=Alt+E)
    let chords = [
        (evkey::KEY_F, evkey::KEY_LEFTSHIFT, evkey::KEY_H),
        (evkey::KEY_J, evkey::KEY_RIGHTSHIFT, evkey::KEY_T),
        (evkey::KEY_D, evkey::KEY_LEFTCTRL, evkey::KEY_P),
        (evkey::KEY_SEMICOLON, evkey::KEY_LEFTALT, evkey::KEY_E),
    ];
    for &(hrm, expected_mod, target) in &chords {
        let o = run(&[
            (hrm, true, 1000),
            (target, true, 1065),
            (target, false, 1125),
            (hrm, false, 1190),
        ]);
        assert!(
            o.saw_concurrent_chord(expected_mod, target),
            "opposite-hand chord ({hrm}+{target}) missed mod {expected_mod}: {:?}",
            o.events
        );
    }

    // 7. S+Enter quick roll stays typing (`s` + `Enter`), NOT Super+Enter!
    {
        let o = run(&[
            (evkey::KEY_S, true, 1000),
            (evkey::KEY_ENTER, true, 1055),
            (evkey::KEY_S, false, 1095),
            (evkey::KEY_ENTER, false, 1135),
        ]);
        assert_eq!(o.pressed_codes(), vec![evkey::KEY_S, evkey::KEY_ENTER]);
    }

    // 8. Nav layer A+H/J/K/L/U/I -> Left/Down/Up/Right/PgUp/PgDn
    for &(key, arrow) in &[
        (evkey::KEY_H, evkey::KEY_LEFT),
        (evkey::KEY_J, evkey::KEY_DOWN),
        (evkey::KEY_K, evkey::KEY_UP),
        (evkey::KEY_L, evkey::KEY_RIGHT),
        (evkey::KEY_U, evkey::KEY_PAGEUP),
        (evkey::KEY_I, evkey::KEY_PAGEDOWN),
    ] {
        let o = run(&[
            (evkey::KEY_A, true, 1000),
            (key, true, 1320),
            (key, false, 1380),
            (evkey::KEY_A, false, 1440),
        ]);
        assert_eq!(o.pressed_codes(), vec![arrow]);
    }
}

#[test]
fn hrm_f_plus_9_emits_paren_pair_left_without_breaking_shift_or_shortcuts() {
    let emitted_chords = |o: &WireOracle| -> Vec<(u16, Vec<u16>)> {
        let mut down = KeyBits::ZERO;
        let mut out = Vec::new();
        for &(c, p) in &o.events {
            if p {
                down.set(c);
                if !KeyBits::STANDARD_MODS.get(c) {
                    let mut mods = Vec::new();
                    down.and(&KeyBits::STANDARD_MODS)
                        .for_each_bit(|m| mods.push(m));
                    out.push((c, mods));
                }
            } else {
                down.clear(c);
            }
        }
        out
    };

    let run = |seq: &[(u16, bool, u32)]| -> WireOracle {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut o = WireOracle::new();
        for &(code, pressed, t) in seq {
            step_key(&mut m, &mut o, code, pressed, t);
        }
        let end = seq.last().map(|x| x.2).unwrap_or(0);
        advance_ticks(&mut m, &mut o, end, end + 600, 10);
        assert_clean_idle(&m, &o, "f+9 paren pair");
        o
    };

    let paren_left = [
        (evkey::KEY_9, vec![evkey::KEY_LEFTSHIFT]),
        (evkey::KEY_0, vec![evkey::KEY_LEFTSHIFT]),
        (evkey::KEY_LEFT, vec![]),
    ];

    // 1. Held HRM F + 9 -> exact `()←` with unshifted Left
    let held = run(&[
        (evkey::KEY_F, true, 1000),
        (evkey::KEY_9, true, 1350),
        (evkey::KEY_9, false, 1410),
        (evkey::KEY_F, false, 1470),
    ]);
    assert_eq!(emitted_chords(&held), paren_left);

    // 2. Fast nested HRM F + 9 -> exact `()←`
    let fast = run(&[
        (evkey::KEY_F, true, 1000),
        (evkey::KEY_9, true, 1045),
        (evkey::KEY_9, false, 1105),
        (evkey::KEY_F, false, 1145),
    ]);
    assert_eq!(emitted_chords(&fast), paren_left);

    // 3. Double tap 9 while holding F -> nested `((|))`
    let nested = run(&[
        (evkey::KEY_F, true, 1000),
        (evkey::KEY_9, true, 1350),
        (evkey::KEY_9, false, 1400),
        (evkey::KEY_9, true, 1460),
        (evkey::KEY_9, false, 1510),
        (evkey::KEY_F, false, 1570),
    ]);
    assert_eq!(
        emitted_chords(&nested),
        [paren_left.clone(), paren_left.clone()].concat()
    );

    // 4. Physical LShift + 9 MUST remain a single plain `(` (escape hatch!)
    let phys_lshift = run(&[
        (evkey::KEY_LEFTSHIFT, true, 1000),
        (evkey::KEY_9, true, 1050),
        (evkey::KEY_9, false, 1110),
        (evkey::KEY_LEFTSHIFT, false, 1170),
    ]);
    assert_eq!(
        emitted_chords(&phys_lshift),
        vec![(evkey::KEY_9, vec![evkey::KEY_LEFTSHIFT])]
    );

    // 5. Physical RShift + 9 MUST remain a single plain `(`
    let phys_rshift = run(&[
        (evkey::KEY_RIGHTSHIFT, true, 1000),
        (evkey::KEY_9, true, 1050),
        (evkey::KEY_9, false, 1110),
        (evkey::KEY_RIGHTSHIFT, false, 1170),
    ]);
    assert_eq!(
        emitted_chords(&phys_rshift),
        vec![(evkey::KEY_9, vec![evkey::KEY_RIGHTSHIFT])]
    );

    // 6. S + F + 9 (Hyprland Super+Shift+9 workspace move) MUST NOT expand to `()←`!
    let super_shift_9 = run(&[
        (evkey::KEY_S, true, 1000),
        (evkey::KEY_F, true, 1040),
        (evkey::KEY_9, true, 1420),
        (evkey::KEY_9, false, 1480),
        (evkey::KEY_F, false, 1540),
        (evkey::KEY_S, false, 1580),
    ]);
    assert_eq!(
        emitted_chords(&super_shift_9),
        vec![(
            evkey::KEY_9,
            vec![evkey::KEY_LEFTSHIFT, evkey::KEY_LEFTMETA]
        )]
    );

    // 7. D + F + 9 (Ctrl+Shift+9) MUST NOT expand to `()←`!
    let ctrl_shift_9 = run(&[
        (evkey::KEY_D, true, 1000),
        (evkey::KEY_F, true, 1040),
        (evkey::KEY_9, true, 1420),
        (evkey::KEY_9, false, 1480),
        (evkey::KEY_F, false, 1540),
        (evkey::KEY_D, false, 1580),
    ]);
    assert_eq!(
        emitted_chords(&ctrl_shift_9),
        vec![(
            evkey::KEY_9,
            vec![evkey::KEY_LEFTCTRL, evkey::KEY_LEFTSHIFT]
        )]
    );

    // 8. Caps Word + HRM F + 9 deactivates Caps Word and emits exact `()←`
    let mut mc = LaptopMapper::new(laptop_default_profile(), 1, 1);
    let mut oc = WireOracle::new();
    step_key(&mut mc, &mut oc, evkey::KEY_LEFTSHIFT, true, 1000);
    step_key(&mut mc, &mut oc, evkey::KEY_RIGHTSHIFT, true, 1040);
    step_key(&mut mc, &mut oc, evkey::KEY_RIGHTSHIFT, false, 1090);
    step_key(&mut mc, &mut oc, evkey::KEY_LEFTSHIFT, false, 1120);
    assert!(mc.is_caps_word_active());
    step_key(&mut mc, &mut oc, evkey::KEY_F, true, 1200);
    step_key(&mut mc, &mut oc, evkey::KEY_9, true, 1550);
    step_key(&mut mc, &mut oc, evkey::KEY_9, false, 1600);
    step_key(&mut mc, &mut oc, evkey::KEY_F, false, 1660);
    advance_ticks(&mut mc, &mut oc, 1660, 2100, 10);
    assert!(!mc.is_caps_word_active());
    assert_eq!(emitted_chords(&oc), paren_left);
    assert_clean_idle(&mc, &oc, "caps_word + f+9");
}

#[test]
fn post_prose_f9_matrix_40_of_40_and_chiclet_prose_rolls_clean() {
    let emitted_chords = |o: &WireOracle| -> Vec<(u16, Vec<u16>)> {
        let mut down = KeyBits::ZERO;
        let mut out = Vec::new();
        for &(c, p) in &o.events {
            if p {
                down.set(c);
                if !KeyBits::STANDARD_MODS.get(c) {
                    let mut mods = Vec::new();
                    down.and(&KeyBits::STANDARD_MODS)
                        .for_each_bit(|m| mods.push(m));
                    out.push((c, mods));
                }
            } else {
                down.clear(c);
            }
        }
        out
    };

    let paren_left = [
        (evkey::KEY_9, vec![evkey::KEY_LEFTSHIFT]),
        (evkey::KEY_0, vec![evkey::KEY_LEFTSHIFT]),
        (evkey::KEY_LEFT, vec![]),
    ];

    // 1. All 40 realistic post-prose O -> F + 9 timing cells (5 IKIs x 4 (lag, dwell) x nested/FIFO)
    let ikis = [70u32, 100, 125, 150, 300];
    let pairs = [(35u32, 105u32), (55, 115), (80, 135), (110, 160)];
    for fifo in [false, true] {
        for &iki in &ikis {
            for &(lag, dwell) in &pairs {
                let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
                let mut o = WireOracle::new();
                step_key(&mut m, &mut o, evkey::KEY_O, true, 1000);
                step_key(&mut m, &mut o, evkey::KEY_O, false, 1060);
                let tf = (1000 + iki).max(1070);
                step_key(&mut m, &mut o, evkey::KEY_F, true, tf);
                step_key(&mut m, &mut o, evkey::KEY_9, true, tf + lag);
                let end = if !fifo {
                    let t9_up = (tf + dwell - 15).max(tf + lag + 25);
                    step_key(&mut m, &mut o, evkey::KEY_9, false, t9_up);
                    step_key(&mut m, &mut o, evkey::KEY_F, false, tf + dwell);
                    tf + dwell
                } else {
                    step_key(&mut m, &mut o, evkey::KEY_F, false, tf + dwell);
                    step_key(&mut m, &mut o, evkey::KEY_9, false, tf + dwell + 25);
                    tf + dwell + 25
                };
                advance_ticks(&mut m, &mut o, end, end + 400, 10);
                let chords = emitted_chords(&o);
                let expected = [&[(evkey::KEY_O, vec![])][..], &paren_left[..]].concat();
                assert_eq!(
                    chords, expected,
                    "post-prose F+9 failed for fifo={fifo} iki={iki} lag={lag} dwell={dwell}: {chords:?}"
                );
                assert_clean_idle(&m, &o, "post-prose F+9");
            }
        }
    }

    // 2. Chiclet prose rolls ("fl" after Space, "je" in "jessica") and F -> physical LCtrl+T at 110ms dwell stay clean taps
    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut o = WireOracle::new();
        step_key(&mut m, &mut o, evkey::KEY_SPACE, true, 1000);
        step_key(&mut m, &mut o, evkey::KEY_SPACE, false, 1145);
        step_key(&mut m, &mut o, evkey::KEY_F, true, 1239);
        step_key(&mut m, &mut o, evkey::KEY_L, true, 1286);
        step_key(&mut m, &mut o, evkey::KEY_F, false, 1369);
        step_key(&mut m, &mut o, evkey::KEY_L, false, 1390);
        advance_ticks(&mut m, &mut o, 1390, 1700, 10);
        assert_eq!(
            o.pressed_codes(),
            vec![evkey::KEY_SPACE, evkey::KEY_F, evkey::KEY_L]
        );
        assert_clean_idle(&m, &o, "chiclet ' fl' roll");
    }
    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut o = WireOracle::new();
        step_key(&mut m, &mut o, evkey::KEY_SPACE, true, 1000);
        step_key(&mut m, &mut o, evkey::KEY_SPACE, false, 1121);
        step_key(&mut m, &mut o, evkey::KEY_J, true, 1378);
        step_key(&mut m, &mut o, evkey::KEY_E, true, 1473);
        step_key(&mut m, &mut o, evkey::KEY_J, false, 1532);
        step_key(&mut m, &mut o, evkey::KEY_E, false, 1628);
        advance_ticks(&mut m, &mut o, 1628, 1950, 10);
        assert_eq!(
            o.pressed_codes(),
            vec![evkey::KEY_SPACE, evkey::KEY_J, evkey::KEY_E]
        );
        assert_clean_idle(&m, &o, "chiclet ' je' roll");
    }
    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut o = WireOracle::new();
        step_key(&mut m, &mut o, evkey::KEY_F, true, 1000);
        step_key(&mut m, &mut o, evkey::KEY_LEFTCTRL, true, 1040);
        step_key(&mut m, &mut o, evkey::KEY_T, true, 1085);
        step_key(&mut m, &mut o, evkey::KEY_F, false, 1110);
        step_key(&mut m, &mut o, evkey::KEY_T, false, 1140);
        step_key(&mut m, &mut o, evkey::KEY_LEFTCTRL, false, 1160);
        advance_ticks(&mut m, &mut o, 1160, 1500, 10);
        assert_eq!(
            o.pressed_codes(),
            vec![evkey::KEY_F, evkey::KEY_LEFTCTRL, evkey::KEY_T],
            "110ms F rolling into physical LCtrl+T must not phantom-hold Shift!"
        );
        assert_clean_idle(&m, &o, "f -> LCtrl+T at 110ms dwell");
    }
}

#[test]
fn misfire_reporting_attributes_key9_across_physical_shift_escape_hatches_with_zero_prose_leak() {
    let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
    let mut o = WireOracle::new();

    // 1. Forced ultra-short tap F + 9 -> literal `f9` -> Bspc x2 -> retry via physical LShift + 9
    step_key(&mut m, &mut o, evkey::KEY_F, true, 1000);
    step_key(&mut m, &mut o, evkey::KEY_F, false, 1045);
    step_key(&mut m, &mut o, evkey::KEY_9, true, 1055);
    step_key(&mut m, &mut o, evkey::KEY_9, false, 1105);
    step_key(&mut m, &mut o, evkey::KEY_BACKSPACE, true, 1300);
    step_key(&mut m, &mut o, evkey::KEY_BACKSPACE, false, 1340);
    step_key(&mut m, &mut o, evkey::KEY_BACKSPACE, true, 1420);
    step_key(&mut m, &mut o, evkey::KEY_BACKSPACE, false, 1460);
    step_key(&mut m, &mut o, evkey::KEY_LEFTSHIFT, true, 1600);
    step_key(&mut m, &mut o, evkey::KEY_9, true, 1650);
    step_key(&mut m, &mut o, evkey::KEY_9, false, 1710);
    step_key(&mut m, &mut o, evkey::KEY_LEFTSHIFT, false, 1760);
    advance_ticks(&mut m, &mut o, 1760, 2200, 20);

    assert_eq!(m.stats().slots[SLOT_F as usize].false_tap, 1);
    let p9 = m
        .stats()
        .pair_anomalies
        .iter()
        .find(|p| p.slot == SLOT_F && p.partner_code == evkey::KEY_9)
        .expect("F + KEY_9 misfire must be attributed to exact KEY_9");
    assert_eq!(p9.false_tap, 1);
    assert_eq!(m.stats().recent_misfires.len(), 1);
    assert_eq!(m.stats().recent_misfires[0].partner_code, evkey::KEY_9);
    assert_eq!(m.stats().recent_misfires[0].outcome, Outcome::FalseTap);

    // 2. Repeat with retry via physical Right Shift + 9
    step_key(&mut m, &mut o, evkey::KEY_F, true, 3000);
    step_key(&mut m, &mut o, evkey::KEY_F, false, 3045);
    step_key(&mut m, &mut o, evkey::KEY_9, true, 3055);
    step_key(&mut m, &mut o, evkey::KEY_9, false, 3105);
    step_key(&mut m, &mut o, evkey::KEY_BACKSPACE, true, 3300);
    step_key(&mut m, &mut o, evkey::KEY_BACKSPACE, false, 3340);
    step_key(&mut m, &mut o, evkey::KEY_BACKSPACE, true, 3420);
    step_key(&mut m, &mut o, evkey::KEY_BACKSPACE, false, 3460);
    step_key(&mut m, &mut o, evkey::KEY_RIGHTSHIFT, true, 3600);
    step_key(&mut m, &mut o, evkey::KEY_9, true, 3650);
    step_key(&mut m, &mut o, evkey::KEY_9, false, 3710);
    step_key(&mut m, &mut o, evkey::KEY_RIGHTSHIFT, false, 3760);
    advance_ticks(&mut m, &mut o, 3760, 4200, 20);

    assert_eq!(m.stats().slots[SLOT_F as usize].false_tap, 2);
    let p9_after = m
        .stats()
        .pair_anomalies
        .iter()
        .find(|p| p.slot == SLOT_F && p.partner_code == evkey::KEY_9)
        .unwrap();
    assert_eq!(p9_after.false_tap, 2);
    assert_eq!(evdev_key_name(p9_after.partner_code), "KEY_9");

    // 3. Clean prose typing ("for flat test") MUST NOT leak prose bigrams into pair_anomalies
    let prose = [
        evkey::KEY_F,
        evkey::KEY_O,
        evkey::KEY_R,
        evkey::KEY_SPACE,
        evkey::KEY_F,
        evkey::KEY_L,
        evkey::KEY_A,
        evkey::KEY_T,
        evkey::KEY_SPACE,
        evkey::KEY_T,
        evkey::KEY_E,
        evkey::KEY_S,
        evkey::KEY_T,
    ];
    let mut t = 5000u32;
    for &k in &prose {
        step_key(&mut m, &mut o, k, true, t);
        step_key(&mut m, &mut o, k, false, t + 50);
        t += 90;
    }
    advance_ticks(&mut m, &mut o, t, t + 600, 20);
    assert!(
        m.stats()
            .pair_anomalies
            .iter()
            .all(|p| p.partner_code != evkey::KEY_O && p.partner_code != evkey::KEY_L),
        "clean prose taps must not leak (slot, partner) bigrams: {:?}",
        m.stats().pair_anomalies
    );

    // 4. JSON roundtrip + param_hash upgrade rollover into previous_profile
    let json = m.stats().to_json_pretty();
    let parsed = MisfireStats::from_json(&json).expect("stats JSON roundtrip must succeed");
    assert_eq!(parsed, *m.stats());
    assert!(parsed.format_report().contains("KEY_9"));

    let rolled = MisfireStats::roll_or_resume(Some(parsed), 0xDEAD_BEEF);
    assert_eq!(rolled.param_hash, 0xDEAD_BEEF);
    assert_eq!(rolled.total_decisions(), 0);
    let prev = rolled
        .previous_profile
        .expect("profile change must archive previous headline summary");
    assert_eq!(prev.param_hash, LAPTOP_DEFAULT_HASH);
    assert_eq!(prev.total_misfires, 2);
    assert_clean_idle(&m, &o, "misfire reporting & privacy");
}

#[test]
fn multi_backspace_false_hold_shift_and_non_reaching_typo_guards() {
    // 1. 2-char FalseHoldShift: F(Hold)+L ("L") + 'a' ("La") -> Bspc x2 -> "fl"
    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut o = WireOracle::new();
        step_key(&mut m, &mut o, evkey::KEY_F, true, 1000);
        step_key(&mut m, &mut o, evkey::KEY_L, true, 1040);
        step_key(&mut m, &mut o, evkey::KEY_L, false, 1115);
        step_key(&mut m, &mut o, evkey::KEY_F, false, 1165);
        step_key(&mut m, &mut o, evkey::KEY_A, true, 1220);
        step_key(&mut m, &mut o, evkey::KEY_A, false, 1265);
        step_key(&mut m, &mut o, evkey::KEY_BACKSPACE, true, 1400);
        step_key(&mut m, &mut o, evkey::KEY_BACKSPACE, false, 1440);
        step_key(&mut m, &mut o, evkey::KEY_BACKSPACE, true, 1500);
        step_key(&mut m, &mut o, evkey::KEY_BACKSPACE, false, 1540);
        step_key(&mut m, &mut o, evkey::KEY_F, true, 1650);
        step_key(&mut m, &mut o, evkey::KEY_F, false, 1700);
        step_key(&mut m, &mut o, evkey::KEY_L, true, 1760);
        step_key(&mut m, &mut o, evkey::KEY_L, false, 1810);
        advance_ticks(&mut m, &mut o, 1810, 2200, 20);
        assert_eq!(m.stats().slots[SLOT_F as usize].false_hold_shift, 1);
        assert!(
            m.stats().pair_anomalies.iter().any(|p| p.slot == SLOT_F
                && p.partner_code == evkey::KEY_L
                && p.false_hold_shift == 1),
            "2-char FalseHoldShift must attribute to (SLOT_F, KEY_L): {:?}",
            m.stats().pair_anomalies
        );
        assert_clean_idle(&m, &o, "2-char FalseHoldShift");
    }

    // 2. Non-reaching 1-backspace typo ("Lake" -> Bspc x1 -> "fl") MUST NOT report FalseHoldShift
    {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut o = WireOracle::new();
        step_key(&mut m, &mut o, evkey::KEY_F, true, 1000);
        step_key(&mut m, &mut o, evkey::KEY_L, true, 1040);
        step_key(&mut m, &mut o, evkey::KEY_L, false, 1115);
        step_key(&mut m, &mut o, evkey::KEY_F, false, 1165);
        for &(k, t) in &[
            (evkey::KEY_A, 1220u32),
            (evkey::KEY_K, 1300),
            (evkey::KEY_E, 1380),
        ] {
            step_key(&mut m, &mut o, k, true, t);
            step_key(&mut m, &mut o, k, false, t + 45);
        }
        step_key(&mut m, &mut o, evkey::KEY_BACKSPACE, true, 1520);
        step_key(&mut m, &mut o, evkey::KEY_BACKSPACE, false, 1560);
        step_key(&mut m, &mut o, evkey::KEY_F, true, 1660);
        step_key(&mut m, &mut o, evkey::KEY_F, false, 1710);
        step_key(&mut m, &mut o, evkey::KEY_L, true, 1770);
        step_key(&mut m, &mut o, evkey::KEY_L, false, 1820);
        advance_ticks(&mut m, &mut o, 1820, 2200, 20);
        assert_eq!(m.stats().slots[SLOT_F as usize].false_hold_shift, 0);
        assert_eq!(m.stats().slots[SLOT_J as usize].false_hold_shift, 0);
        assert_clean_idle(&m, &o, "non-reaching FalseHoldShift guard");
    }
}

#[test]
fn laptop_f_plus_i_capital_chords_vs_prose_fi_rolls() {
    let run_laptop = |events: &[(u32, u16, bool)]| -> (LaptopMapper, WireOracle) {
        let mut m = LaptopMapper::new(laptop_default_profile(), 1, 1);
        let mut o = WireOracle::new();
        let mut cur = events[0].0;
        for &(ts, code, pressed) in events {
            if ts > cur {
                advance_ticks(&mut m, &mut o, cur, ts, 10);
                cur = ts;
            }
            step_key(&mut m, &mut o, code, pressed, ts);
        }
        advance_ticks(&mut m, &mut o, cur, cur + 350, 10);
        (m, o)
    };

    type LaptopCase<'a> = (&'a str, u16, &'a [(u32, u16, bool)]);

    let hold_cases: &[LaptopCase<'_>] = &[
        (
            "post-Enter nested F(110)+I(38..102)",
            evkey::KEY_I,
            &[
                (500, evkey::KEY_ENTER, true),
                (570, evkey::KEY_ENTER, false),
                (1000, evkey::KEY_F, true),
                (1038, evkey::KEY_I, true),
                (1102, evkey::KEY_I, false),
                (1110, evkey::KEY_F, false),
            ],
        ),
        (
            "post-Space(200) nested F(125)+I(40..110)",
            evkey::KEY_I,
            &[
                (720, evkey::KEY_SPACE, true),
                (800, evkey::KEY_SPACE, false),
                (1000, evkey::KEY_F, true),
                (1040, evkey::KEY_I, true),
                (1110, evkey::KEY_I, false),
                (1125, evkey::KEY_F, false),
            ],
        ),
        (
            "post-Space(140) nested F(130)+I(45..115)",
            evkey::KEY_I,
            &[
                (790, evkey::KEY_SPACE, true),
                (860, evkey::KEY_SPACE, false),
                (1000, evkey::KEY_F, true),
                (1045, evkey::KEY_I, true),
                (1115, evkey::KEY_I, false),
                (1130, evkey::KEY_F, false),
            ],
        ),
        (
            "post-Enter simultaneous FIFO F(120)+I(35..135)",
            evkey::KEY_I,
            &[
                (500, evkey::KEY_ENTER, true),
                (570, evkey::KEY_ENTER, false),
                (1000, evkey::KEY_F, true),
                (1035, evkey::KEY_I, true),
                (1120, evkey::KEY_F, false),
                (1135, evkey::KEY_I, false),
            ],
        ),
        (
            "post-Space(220) simultaneous FIFO F(125)+I(35..140)",
            evkey::KEY_I,
            &[
                (700, evkey::KEY_SPACE, true),
                (780, evkey::KEY_SPACE, false),
                (1000, evkey::KEY_F, true),
                (1035, evkey::KEY_I, true),
                (1125, evkey::KEY_F, false),
                (1140, evkey::KEY_I, false),
            ],
        ),
        (
            "post-Space(200) nested F(120)+O(40..108)",
            evkey::KEY_O,
            &[
                (720, evkey::KEY_SPACE, true),
                (800, evkey::KEY_SPACE, false),
                (1000, evkey::KEY_F, true),
                (1040, evkey::KEY_O, true),
                (1108, evkey::KEY_O, false),
                (1120, evkey::KEY_F, false),
            ],
        ),
    ];
    for &(name, target, evs) in hold_cases {
        let (m, o) = run_laptop(evs);
        assert!(
            o.saw_concurrent_chord(evkey::KEY_LEFTSHIFT, target),
            "Laptop {name} must hold KEY_LEFTSHIFT around target {target}: {:?}",
            o.events
        );
        assert!(
            !o.pressed_codes().contains(&evkey::KEY_F),
            "Laptop {name} must not emit KEY_F tap: {:?}",
            o.events
        );
        assert_clean_idle(&m, &o, name);
    }

    let tap_cases: &[LaptopCase<'_>] = &[
        (
            "prose 'file'",
            evkey::KEY_I,
            &[
                (820, evkey::KEY_SPACE, true),
                (890, evkey::KEY_SPACE, false),
                (1000, evkey::KEY_F, true),
                (1048, evkey::KEY_I, true),
                (1085, evkey::KEY_F, false),
                (1105, evkey::KEY_L, true),
                (1128, evkey::KEY_I, false),
                (1165, evkey::KEY_E, true),
                (1185, evkey::KEY_L, false),
                (1245, evkey::KEY_E, false),
            ],
        ),
        (
            "prose 'fix'",
            evkey::KEY_I,
            &[
                (835, evkey::KEY_SPACE, true),
                (905, evkey::KEY_SPACE, false),
                (1000, evkey::KEY_F, true),
                (1042, evkey::KEY_I, true),
                (1092, evkey::KEY_F, false),
                (1115, evkey::KEY_X, true),
                (1127, evkey::KEY_I, false),
                (1195, evkey::KEY_X, false),
            ],
        ),
        (
            "prose 'config'",
            evkey::KEY_I,
            &[
                (890, evkey::KEY_N, true),
                (955, evkey::KEY_N, false),
                (1000, evkey::KEY_F, true),
                (1040, evkey::KEY_I, true),
                (1090, evkey::KEY_F, false),
                (1125, evkey::KEY_I, false),
            ],
        ),
        (
            "prose 'for'",
            evkey::KEY_O,
            &[
                (830, evkey::KEY_SPACE, true),
                (900, evkey::KEY_SPACE, false),
                (1000, evkey::KEY_F, true),
                (1045, evkey::KEY_O, true),
                (1088, evkey::KEY_F, false),
                (1127, evkey::KEY_O, false),
            ],
        ),
    ];
    for &(name, second, evs) in tap_cases {
        let (m, o) = run_laptop(evs);
        let pressed = o.pressed_codes();
        assert!(
            !pressed.contains(&evkey::KEY_LEFTSHIFT),
            "Laptop {name} must not hold Shift: {:?}",
            o.events
        );
        let f_idx = pressed
            .iter()
            .position(|&c| c == evkey::KEY_F)
            .expect("must emit KEY_F");
        let s_idx = pressed
            .iter()
            .position(|&c| c == second)
            .expect("must emit second key");
        assert!(
            f_idx < s_idx,
            "Laptop {name} must preserve physical order F before {second}: {:?}",
            pressed
        );
        assert_clean_idle(&m, &o, name);
    }

    // All 26 opposite-hand capital letters A..Z must hold on a 125ms post-Space nested chord
    // and stay TAP on an 85ms mid-word prose roll.
    let alpha_evdev: &[(u16, bool)] = &[
        (evkey::KEY_A, false),
        (evkey::KEY_B, false),
        (evkey::KEY_C, false),
        (evkey::KEY_D, false),
        (evkey::KEY_E, false),
        (evkey::KEY_F, false),
        (evkey::KEY_G, false),
        (evkey::KEY_H, true),
        (evkey::KEY_I, true),
        (evkey::KEY_J, true),
        (evkey::KEY_K, true),
        (evkey::KEY_L, true),
        (evkey::KEY_M, true),
        (evkey::KEY_N, true),
        (evkey::KEY_O, true),
        (evkey::KEY_P, true),
        (evkey::KEY_Q, false),
        (evkey::KEY_R, false),
        (evkey::KEY_S, false),
        (evkey::KEY_T, false),
        (evkey::KEY_U, true),
        (evkey::KEY_V, false),
        (evkey::KEY_W, false),
        (evkey::KEY_X, false),
        (evkey::KEY_Y, true),
        (evkey::KEY_Z, false),
    ];
    for &(tg_code, is_right) in alpha_evdev {
        let (s_key, s_wire, lead) = if is_right {
            (evkey::KEY_F, evkey::KEY_LEFTSHIFT, evkey::KEY_N)
        } else {
            (evkey::KEY_J, evkey::KEY_RIGHTSHIFT, evkey::KEY_E)
        };
        let (mh, oh) = run_laptop(&[
            (730, evkey::KEY_SPACE, true),
            (800, evkey::KEY_SPACE, false),
            (1000, s_key, true),
            (1040, tg_code, true),
            (1110, tg_code, false),
            (1125, s_key, false),
        ]);
        assert!(
            oh.saw_concurrent_chord(s_wire, tg_code),
            "Laptop opposite-hand capital key={tg_code} must hold shift: {:?}",
            oh.events
        );
        assert_clean_idle(&mh, &oh, "26-cap hold");

        let (mt, ot) = run_laptop(&[
            (890, lead, true),
            (955, lead, false),
            (1000, s_key, true),
            (1042, tg_code, true),
            (1085, s_key, false),
            (1125, tg_code, false),
        ]);
        assert!(
            !ot.pressed_codes().contains(&s_wire),
            "Laptop mid-word roll key={tg_code} must not hold shift: {:?}",
            ot.events
        );
        assert_clean_idle(&mt, &ot, "26-cap tap");
    }

    // Intentional Super+G scratchpad toggle open/close and Ctrl+R -> Ctrl+Z must log 0
    // FalseHoldUndo, while Super+G toggle-back followed by retyping "lg" must log 1.
    {
        let (m, o) = run_laptop(&[
            (1000, evkey::KEY_L, true),
            (1140, evkey::KEY_G, true),
            (1210, evkey::KEY_G, false),
            (1250, evkey::KEY_L, false),
            (2100, evkey::KEY_L, true),
            (2240, evkey::KEY_G, true),
            (2310, evkey::KEY_G, false),
            (2350, evkey::KEY_L, false),
            (2500, evkey::KEY_O, true),
            (2555, evkey::KEY_O, false),
            (2620, evkey::KEY_K, true),
            (2675, evkey::KEY_K, false),
        ]);
        assert_eq!(m.stats().total_misfires(), 0);
        assert_clean_idle(&m, &o, "intentional Super+G toggle");

        let (m2, o2) = run_laptop(&[
            (1000, evkey::KEY_K, true),
            (1180, evkey::KEY_R, true),
            (1240, evkey::KEY_R, false),
            (1280, evkey::KEY_K, false),
            (2200, evkey::KEY_LEFTCTRL, true),
            (2240, evkey::KEY_Z, true),
            (2290, evkey::KEY_Z, false),
            (2330, evkey::KEY_LEFTCTRL, false),
            (2500, evkey::KEY_H, true),
            (2555, evkey::KEY_H, false),
        ]);
        assert_eq!(m2.stats().total_misfires(), 0);
        assert_clean_idle(&m2, &o2, "intentional Ctrl+R then Ctrl+Z");

        let (m3, o3) = run_laptop(&[
            (1000, evkey::KEY_L, true),
            (1140, evkey::KEY_G, true),
            (1210, evkey::KEY_G, false),
            (1250, evkey::KEY_L, false),
            (1700, evkey::KEY_L, true),
            (1840, evkey::KEY_G, true),
            (1910, evkey::KEY_G, false),
            (1950, evkey::KEY_L, false),
            (2100, evkey::KEY_L, true),
            (2155, evkey::KEY_L, false),
            (2210, evkey::KEY_G, true),
            (2265, evkey::KEY_G, false),
        ]);
        assert_eq!(m3.stats().slots[6].false_hold_undo, 1);
        assert_clean_idle(&m3, &o3, "accidental Super+G toggle + retype lg");
    }

    // 4. Laptop post-prose Ctrl+A (matching real 277-286ms / gap=156-166ms holds) and Super+E
    //    fire Hold cleanly, while prose "ka" and "file" stay Tap.
    {
        // Real laptop Ctrl+A timing: prose tap at t=800..844 -> gap=156ms -> K↓1000 A↓1211 A↑1260 K↑1277
        let (m, o) = run_laptop(&[
            (800, evkey::KEY_O, true),
            (844, evkey::KEY_O, false),
            (1000, evkey::KEY_K, true),
            (1211, evkey::KEY_A, true),
            (1260, evkey::KEY_A, false),
            (1277, evkey::KEY_K, false),
        ]);
        assert_eq!(m.stats().slots[5].holds, 1, "post-prose Ctrl+A must HOLD");
        assert_clean_idle(&m, &o, "laptop post-prose Ctrl+A");

        // Prose "okay" roll stays Tap
        let (mp, op) = run_laptop(&[
            (800, evkey::KEY_O, true),
            (850, evkey::KEY_O, false),
            (910, evkey::KEY_K, true),
            (955, evkey::KEY_A, true),
            (995, evkey::KEY_K, false),
            (1040, evkey::KEY_A, false),
        ]);
        assert_eq!(mp.stats().slots[5].holds, 0, "prose 'oka' must stay TAP");
        assert_clean_idle(&mp, &op, "laptop prose oka");

        // Laptop Super+E fires Hold, and Backspace-free L(tap)+E -> L(hold)+E records FalseTap
        let (me, oe) = run_laptop(&[
            (1000, evkey::KEY_L, true),
            (1035, evkey::KEY_E, true),
            (1070, evkey::KEY_L, false),
            (1100, evkey::KEY_E, false),
            (1500, evkey::KEY_L, true),
            (1560, evkey::KEY_E, true),
            (1630, evkey::KEY_E, false),
            (1710, evkey::KEY_L, false),
        ]);
        assert_eq!(me.stats().slots[6].holds, 1, "retry Super+E must HOLD");
        assert_eq!(
            me.stats().slots[6].false_tap,
            1,
            "Backspace-free Super+E retry must record FalseTap"
        );
        assert_eq!(
            me.stats().recent_misfires[0].partner_code,
            evkey::KEY_E,
            "FalseTap must attribute KEY_E"
        );
        assert_clean_idle(&me, &oe, "laptop Super+E backspace-free retry");
    }
}
