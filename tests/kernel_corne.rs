use std::io::Write;
use std::path::PathBuf;
use std::process::{Command, Stdio};
use std::sync::OnceLock;

use hrm_kernel::corne::*;
use hrm_kernel::dp_policy::*;
use hrm_kernel::fitted::{CORNE_FITTED_HASH, corne_fitted_profile};
use hrm_kernel::kernel::*;
use hrm_kernel::report::*;
use hrm_kernel::wire::*;

struct XorShift64 {
    state: u64,
}

impl XorShift64 {
    fn new(seed: u64) -> Self {
        Self { state: seed | 1 }
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.state = x;
        x
    }

    fn next_f64(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64) * (1.0 / ((1u64 << 53) as f64))
    }

    fn range_u32(&mut self, lo: u32, hi_inclusive: u32) -> u32 {
        let span = (hi_inclusive - lo + 1) as u64;
        lo + (self.next_u64() % span) as u32
    }
}

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
}

fn compile_c_driver_ubsan() -> PathBuf {
    static UBSAN_BIN: OnceLock<PathBuf> = OnceLock::new();
    UBSAN_BIN
        .get_or_init(|| {
            let root = repo_root();
            let out_dir = root.join("target/c_driver");
            std::fs::create_dir_all(&out_dir).expect("create target/c_driver");
            let bin = out_dir.join("hrm_cli_driver_ubsan");
            if bin.exists() {
                return bin;
            }
            let cc = std::env::var("CC").unwrap_or_else(|_| "cc".to_string());
            let status = Command::new(&cc)
                .args([
                    "-std=c99",
                    "-O2",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-pedantic",
                    "-Wconversion",
                    "-fsanitize=undefined",
                    "-fno-sanitize-recover=all",
                ])
                .arg("-I")
                .arg(root.join("firmware"))
                .arg(root.join("firmware/hrm_kernel.c"))
                .arg(root.join("firmware/hrm_cli_driver.c"))
                .arg("-o")
                .arg(&bin)
                .status()
                .expect("invoke gcc for UBSan C99 harness");
            assert!(status.success(), "strict C99 UBSan compilation failed");
            bin
        })
        .clone()
}

fn run_c_script(bin: &PathBuf, lines: &[String]) -> String {
    let payload = lines.join("\n") + "\n";
    let mut child = Command::new(bin)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .expect("spawn hrm_cli_driver");
    child
        .stdin
        .as_mut()
        .unwrap()
        .write_all(payload.as_bytes())
        .expect("write script");
    let output = child.wait_with_output().expect("wait C driver");
    assert!(
        output.status.success(),
        "C driver exited non-zero: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    String::from_utf8(output.stdout).expect("utf8 C output")
}

fn run_rust_script(lines: &[String]) -> String {
    let mut st = HrmKernel::new(HrmParams::corne_default(), 1, 1);
    let mut out = String::new();
    for line in lines {
        let parts: Vec<&str> = line.split_whitespace().collect();
        if parts.is_empty() {
            continue;
        }
        match parts[0] {
            "K" => {
                let t: u32 = parts[1].parse().unwrap();
                let pos: u8 = parts[2].parse().unwrap();
                let pressed = parts[3] != "0";
                st.on_key_event(pos, pressed, t);
            }
            "T" => {
                let t: u32 = parts[1].parse().unwrap();
                st.on_tick(t);
            }
            "C" => {
                let t: u32 = parts[1].parse().unwrap();
                let ctx: u8 = parts[2].parse().unwrap();
                st.set_host_context(ctx, t);
                continue;
            }
            "M" => {
                let t: u32 = parts[1].parse().unwrap();
                st.mark_annoyance(t);
            }
            "P" => {
                st.params.allow_speculative_tap = parts[1] != "0";
                continue;
            }
            "Q" => {
                let t: u32 = parts[1].parse().unwrap();
                let m = st.eval_marginals_q8(t);
                out.push_str(&format!("Q {}", m.len()));
                for v in m {
                    out.push_str(&format!(" {v}"));
                }
                out.push('\n');
                continue;
            }
            _ => continue,
        }
        for e in &st.emits {
            out.push_str(&format!(
                "E {} {} {} {} {} {}\n",
                e.time_ms, e.kind as u8, e.pos_id, e.hrm_slot, e.action as u8, e.press_id
            ));
        }
        for d in &st.decisions {
            out.push_str(&format!(
                "D {} {} {} {} {} {} {}\n",
                d.press_id,
                d.hrm_slot,
                d.partner_pos,
                d.flags,
                d.decision_latency_ms,
                d.dwell_ms,
                d.final_log_odds_q8
            ));
        }
        for r in &st.repairs {
            out.push_str(&format!(
                "R {} {} {}\n",
                r.press_id, r.outcome as u8, r.repair_delay_ms
            ));
        }
        st.clear_outputs();
    }
    out.push_str("END\n");
    out
}

fn step_ticks(k: &mut HrmKernel, from_ms: u32, to_ms: u32) {
    let mut t = from_ms;
    while elapsed_u32(to_ms, t) > 0 {
        let step = elapsed_u32(to_ms, t).min(5);
        t = t.wrapping_add(step);
        k.on_tick(t);
    }
}

#[test]
fn c99_ubsan_driver_matches_rust_wrapper_including_clock_wrap_and_burst_overflow() {
    let bin = compile_c_driver_ubsan();
    let mut rng = XorShift64::new(0xC0DE_2026);
    let mut script = Vec::with_capacity(20_000);
    let mut t = 0xFFFF_FE00u32;
    let mut down = [false; NUM_POS];
    let hot_pos = [
        POS_A, POS_S, POS_D, POS_F, POS_J, POS_K, POS_L, POS_SCLN, POS_U, POS_R, POS_H, POS_I,
        POS_O, POS_W, POS_C, POS_Z, POS_SPC, POS_L_ENT, POS_R_ENT, POS_BSPC, POS_Q, POS_L_MO1,
        POS_R_MO1, POS_L_MO2,
    ];

    for step in 0..2500usize {
        if step == 1250 {
            t = 0x7FFF_FF00u32;
        }
        if step % 250 == 0 {
            let spec = (step / 250) % 2;
            script.push(format!("P {spec}"));
        }
        if step % 37 == 0 {
            let ctx = (rng.next_u64() & 0x1F) as u8;
            script.push(format!("C {t} {ctx}"));
        }
        if step % 91 == 0 {
            script.push(format!("M {t}"));
        }

        let dt = rng.range_u32(1, 75);
        t = t.wrapping_add(dt);
        if rng.next_f64() < 0.35 {
            script.push(format!("T {t}"));
        }

        let k = hot_pos[(rng.next_u64() as usize) % hot_pos.len()];
        let pressed = if down[k as usize] {
            false
        } else {
            let active_cnt = down.iter().filter(|&&b| b).count();
            if active_cnt >= 5 {
                let rk = down.iter().position(|&b| b).unwrap() as u8;
                down[rk as usize] = false;
                script.push(format!("K {t} {rk} 0"));
                continue;
            }
            true
        };
        down[k as usize] = pressed;
        script.push(format!("K {t} {k} {}", u8::from(pressed)));
    }
    for (k, d) in down.iter_mut().enumerate() {
        if *d {
            t = t.wrapping_add(15);
            *d = false;
            script.push(format!("K {t} {k} 0"));
        }
    }
    for _ in 0..20 {
        t = t.wrapping_add(15);
        script.push(format!("T {t}"));
    }

    assert_eq!(run_c_script(&bin, &script), run_rust_script(&script));

    let burst: Vec<String> = [
        "K 3057 0 1",
        "K 3101 0 1",
        "K 3101 5 1",
        "K 3135 42 1",
        "K 3411 11 1",
        "K 3411 10 1",
        "K 3548 5 1",
        "K 4953 18 1",
        "K 5008 3 1",
        "K 5008 9 1",
        "K 5050 45 1",
        "K 5060 45 1",
        "K 5070 37 1",
        "K 5150 24 1",
    ]
    .into_iter()
    .map(String::from)
    .collect();
    assert_eq!(run_c_script(&bin, &burst), run_rust_script(&burst));
}

#[test]
fn layer_aware_factor_graph_layer4_j_mo1_k_and_distinct_mo_switches() {
    let mut k = HrmKernel::new(HrmParams::corne_default(), 1, 1);
    let mut r = CorneReportRenderer::new();
    k.on_key_event(POS_A, true, 1000);
    step_ticks(&mut k, 1000, 1400);
    k.on_key_event(POS_J, true, 1400);
    step_ticks(&mut k, 1400, 2000);
    k.on_key_event(POS_J, false, 2000);
    k.on_key_event(POS_A, false, 2100);
    for e in &k.emits {
        r.apply(e);
    }
    assert!(
        k.emits
            .iter()
            .all(|e| !(e.pos_id == POS_J && e.kind == EmitKind::HoldDown))
    );
    assert_eq!(r.strokes.len(), 1);
    assert_eq!(r.strokes[0].key, HidKey::Down);
    assert_eq!(r.strokes[0].mods, 0);
    assert_eq!(r.mods, 0);

    let mut k2 = HrmKernel::new(HrmParams::corne_default(), 1, 1);
    let mut r2 = CorneReportRenderer::new();
    k2.on_key_event(POS_L_MO1, true, 5000);
    step_ticks(&mut k2, 5000, 5300);
    k2.on_key_event(POS_K, true, 5300);
    step_ticks(&mut k2, 5300, 5800);
    k2.on_key_event(POS_K, false, 5800);
    k2.on_key_event(POS_L_MO1, false, 5900);
    for e in &k2.emits {
        r2.apply(e);
    }
    assert!(
        k2.emits
            .iter()
            .all(|e| !(e.pos_id == POS_K && e.kind == EmitKind::HoldDown))
    );
    assert_eq!(r2.strokes.len(), 1);
    assert_eq!(r2.strokes[0].key, HidKey::Num5);
    assert_eq!(r2.strokes[0].mods, 0);

    let mut k3 = HrmKernel::new(HrmParams::corne_default(), 1, 1);
    k3.on_key_event(POS_L_MO1, true, 1000);
    k3.on_key_event(POS_R_MO1, true, 1050);
    k3.on_key_event(POS_L_MO1, false, 1100);
    k3.on_key_event(POS_R_MO1, false, 1150);
    let ups: Vec<u32> = k3
        .emits
        .iter()
        .filter(|e| e.kind == EmitKind::TapUp)
        .map(|e| e.press_id)
        .collect();
    assert_eq!(ups, vec![1, 2]);
}

#[test]
fn press_to_press_iki_continuous_tempo_blend_and_tick_expiry() {
    let mut ewmas = Vec::new();
    for dwell in [60u32, 80, 110] {
        let mut k = HrmKernel::new(HrmParams::corne_default(), 1, 1);
        let mut evs: Vec<(u32, u8, bool)> = Vec::new();
        for i in 0..30u32 {
            let pos = [POS_E, POS_R, POS_T, POS_W][(i % 4) as usize];
            evs.push((1000 + i * 100, pos, true));
            evs.push((1000 + i * 100 + dwell, pos, false));
        }
        evs.sort_by_key(|&(t, _, d)| (t, u8::from(d)));
        for (t, p, d) in evs {
            k.on_key_event(p, d, t);
            k.clear_outputs();
        }
        ewmas.push(k.ewma_iki_ms);
    }
    assert_eq!(ewmas[0], ewmas[1]);
    assert_eq!(ewmas[1], ewmas[2]);
    assert!((98..=102).contains(&ewmas[0]));

    let mut ells = Vec::new();
    for pause in [399u32, 400] {
        let mut k = HrmKernel::new(HrmParams::corne_default(), 1, 1);
        let mut evs: Vec<(u32, u8, bool)> = Vec::new();
        for i in 0..20u32 {
            let pos = [POS_E, POS_R, POS_T, POS_W][(i % 4) as usize];
            evs.push((1000 + i * 58, pos, true));
            evs.push((1000 + i * 58 + 70, pos, false));
        }
        evs.sort_by_key(|&(t, _, d)| (t, u8::from(d)));
        for (t, p, d) in &evs {
            k.on_key_event(*p, *d, *t);
            k.clear_outputs();
        }
        let tp = evs.last().unwrap().0 + pause;
        k.on_key_event(POS_D, true, tp);
        step_ticks(&mut k, tp, tp + 150);
        k.on_key_event(POS_D, false, tp + 150);
        ells.push(k.decisions.last().unwrap().final_log_odds_q8);
    }
    assert!((ells[0] - ells[1]).abs() <= 16);

    let mut k_fast = HrmKernel::new(HrmParams::corne_default(), 1, 1);
    for i in 0..15u32 {
        let p = [POS_E, POS_R, POS_T, POS_W][(i % 4) as usize];
        k_fast.on_key_event(p, true, 1000 + i * 58);
        k_fast.on_key_event(p, false, 1000 + i * 58 + 50);
        k_fast.clear_outputs();
    }
    assert!(k_fast.ewma_iki_ms <= 65);
    k_fast.on_key_event(POS_D, true, 2600);
    let fast_m0 = k_fast.eval_marginals_q8(2600)[0];
    let fast_m80 = k_fast.eval_marginals_q8(2680)[0];
    let mut k_cold = HrmKernel::new(HrmParams::corne_default(), 1, 1);
    k_cold.on_key_event(POS_D, true, 2600);
    let cold_m0 = k_cold.eval_marginals_q8(2600)[0];
    let cold_m80 = k_cold.eval_marginals_q8(2680)[0];
    assert_eq!(fast_m80 - fast_m0, cold_m80 - cold_m0);

    let mut k = HrmKernel::new(HrmParams::corne_default(), 1, 1);
    k.on_key_event(POS_E, true, 1000);
    k.on_key_event(POS_E, false, 1060);
    k.on_tick(4060);
    let t_future = 1000u32.wrapping_add(0x8000_0100);
    k.on_key_event(POS_S, true, t_future);
    step_ticks(&mut k, t_future, t_future.wrapping_add(260));
    k.on_key_event(POS_S, false, t_future.wrapping_add(260));
    let dec = k.decisions.last().expect("S decision");
    assert_eq!(dec.pre_gap_ms, 2000);
    assert_ne!(dec.flags & DEC_FLAG_HOLD, 0);
}

#[test]
fn lost_capital_s_preserves_shift_scope_until_buffered_target_flushes() {
    let mut k = HrmKernel::new(HrmParams::corne_default(), 1, 1);
    let mut renderer = CorneReportRenderer::new();

    k.on_key_event(POS_F, true, 500);
    step_ticks(&mut k, 500, 700);
    k.on_key_event(POS_S, true, 750);
    k.on_key_event(POS_F, false, 760);
    k.on_key_event(POS_S, false, 770);

    for e in &k.emits {
        renderer.apply(e);
    }
    assert_eq!(renderer.strokes.len(), 1);
    assert_eq!(renderer.strokes[0].key, HidKey::Letter(POS_S));
    assert_eq!(renderer.strokes[0].mods, MOD_LSFT);
    assert_eq!(renderer.mods, 0);
}

#[test]
fn asl_full_corne_hid_report_contract_and_dual_enter_refcount() {
    let mut k = HrmKernel::new(HrmParams::corne_default(), 1, 1);
    let mut r = CorneReportRenderer::new();

    k.on_key_event(POS_A, true, 500);
    k.on_key_event(POS_S, true, 520);
    k.on_key_event(POS_L, true, 540);
    k.on_key_event(POS_L, false, 545);
    k.on_key_event(POS_H, true, 560);
    k.on_key_event(POS_H, false, 565);
    k.on_key_event(POS_S, false, 580);
    k.on_key_event(POS_H, true, 600);
    k.on_key_event(POS_H, false, 605);
    k.on_key_event(POS_A, false, 620);

    for e in &k.emits {
        r.apply(e);
    }
    let simplified: Vec<(HidKey, u8)> = r.strokes.iter().map(|s| (s.key, s.mods)).collect();
    assert_eq!(
        simplified,
        vec![
            (HidKey::Tab, MOD_LCTL),
            (HidKey::Tab, MOD_LCTL | MOD_LSFT),
            (HidKey::Left, 0)
        ]
    );
    assert!(!r.ever_emitted_lgui());
    assert_eq!(r.mods, 0);

    assert_eq!(pos_hand(POS_L_ENT), Hand::Left);
    assert_eq!(pos_hand(POS_R_ENT), Hand::Right);
    let mut k2 = HrmKernel::new(HrmParams::corne_default(), 1, 1);
    let mut r2 = CorneReportRenderer::new();
    k2.on_key_event(POS_L_ENT, true, 500);
    k2.on_key_event(POS_R_ENT, true, 510);
    k2.on_key_event(POS_L_ENT, false, 520);
    for e in &k2.emits {
        r2.apply(e);
    }
    k2.clear_outputs();
    assert_eq!(r2.enter_refcount(), 1);
    k2.on_key_event(POS_R_ENT, false, 530);
    for e in &k2.emits {
        r2.apply(e);
    }
    assert_eq!(r2.enter_refcount(), 0);
}

#[test]
fn clock_wrap_invariance_and_zero_jump_conditioning() {
    let shifts = [0u32, 0xFFFF_FD00u32, 0x7FFF_FD00u32];
    let mut results = Vec::new();
    for offset in shifts {
        let mut k = HrmKernel::new(HrmParams::corne_default(), 1, 1);
        let t0 = 500u32.wrapping_add(offset);
        k.on_key_event(POS_S, true, t0);
        step_ticks(&mut k, t0, t0.wrapping_add(230));
        k.on_key_event(POS_S, false, t0.wrapping_add(260));
        assert_eq!(k.decisions.len(), 1);
        let d = k.decisions[0];
        results.push((
            d.flags,
            d.decision_latency_ms,
            d.dwell_ms,
            d.final_log_odds_q8,
        ));
    }
    assert_eq!(results[0], results[1]);
    assert_eq!(results[0], results[2]);
    assert_ne!(results[0].0 & DEC_FLAG_HOLD, 0);

    let mut k = HrmKernel::new(HrmParams::corne_default(), 1, 1);
    k.on_key_event(POS_D, true, 500);
    k.on_key_event(POS_K, true, 520);
    k.on_key_event(POS_A, true, 600);
    k.on_key_event(POS_A, false, 610);
    k.on_key_event(POS_K, false, 630);
    step_ticks(&mut k, 630, 670);
    k.on_key_event(POS_D, false, 670);
    let k_dec = k
        .decisions
        .iter()
        .find(|d| d.hrm_slot == SLOT_K)
        .expect("K decision");
    assert_eq!(k_dec.flags & DEC_FLAG_HOLD, 0);
}

#[test]
fn repair_detector_zero_self_undo_and_exact_5s_mark_expiry() {
    let mut k = HrmKernel::new(HrmParams::corne_default(), 1, 1);
    k.on_key_event(POS_L, true, 500);
    k.on_key_event(POS_R, true, 520);
    k.on_key_event(POS_R, false, 530);
    k.on_key_event(POS_L, false, 535);
    assert!(
        k.repairs
            .iter()
            .all(|r| r.outcome != Outcome::FalseHoldUndo)
    );

    k.clear_outputs();
    k.mark_annoyance(10_600);
    assert!(k.repairs.is_empty());

    let mut k2 = HrmKernel::new(HrmParams::corne_default(), 7, 1);
    k2.on_key_event(POS_S, true, 500);
    k2.on_key_event(POS_S, false, 550);
    assert_eq!(k2.decisions.len(), 1);
    k2.mark_annoyance(2500);
    assert_eq!(k2.repairs.len(), 1);
    assert_eq!(k2.repairs[0].press_id, k2.decisions[0].press_id);
    assert_eq!(k2.repairs[0].outcome, Outcome::ManualMark);
    assert_eq!(k2.repairs[0].repair_delay_ms, 1950);

    // Intentional Super+G scratchpad toggle open + close 1s later followed by normal prose
    // must NOT emit FalseHoldUndo, whereas Super+G dismissed with Esc + retyping "lg" MUST.
    {
        let mut k3 = HrmKernel::new(corne_fitted_profile(), 1, 1);
        k3.on_key_event(POS_L, true, 1000);
        step_ticks(&mut k3, 1000, 1140);
        k3.on_key_event(POS_G, true, 1140);
        step_ticks(&mut k3, 1140, 1210);
        k3.on_key_event(POS_G, false, 1210);
        k3.on_key_event(POS_L, false, 1250);
        step_ticks(&mut k3, 1250, 2000);
        // Toggle closed ~900ms later, then type "ok"
        k3.on_key_event(POS_L, true, 2000);
        step_ticks(&mut k3, 2000, 2140);
        k3.on_key_event(POS_G, true, 2140);
        step_ticks(&mut k3, 2140, 2210);
        k3.on_key_event(POS_G, false, 2210);
        k3.on_key_event(POS_L, false, 2250);
        k3.on_key_event(POS_O, true, 2400);
        k3.on_key_event(POS_O, false, 2460);
        k3.on_key_event(POS_K, true, 2520);
        k3.on_key_event(POS_K, false, 2575);
        step_ticks(&mut k3, 2575, 2900);
        assert!(
            k3.repairs
                .iter()
                .all(|r| r.outcome != Outcome::FalseHoldUndo),
            "Intentional Super+G toggle open/close must not emit FalseHoldUndo: {:?}",
            k3.repairs
        );

        let mut k4 = HrmKernel::new(corne_fitted_profile(), 1, 1);
        k4.on_key_event(POS_L, true, 1000);
        step_ticks(&mut k4, 1000, 1140);
        k4.on_key_event(POS_G, true, 1140);
        step_ticks(&mut k4, 1140, 1210);
        k4.on_key_event(POS_G, false, 1210);
        k4.on_key_event(POS_L, false, 1250);
        step_ticks(&mut k4, 1250, 1700);
        k4.on_key_event(POS_ESC, true, 1700);
        k4.on_key_event(POS_ESC, false, 1750);
        k4.on_key_event(POS_L, true, 1900);
        k4.on_key_event(POS_L, false, 1955);
        k4.on_key_event(POS_G, true, 2010);
        k4.on_key_event(POS_G, false, 2065);
        step_ticks(&mut k4, 2065, 2400);
        assert!(
            k4.repairs
                .iter()
                .any(|r| r.outcome == Outcome::FalseHoldUndo),
            "Esc-dismissed Super+G followed by retyping 'lg' must emit FalseHoldUndo: {:?}",
            k4.repairs
        );
    }
}

#[test]
fn layer4_demotion_invariance_physical_layer4_and_mo_under_layer4() {
    let cases: &[(u8, u32)] = &[
        (POS_J, 1020),
        (POS_K, 1020),
        (POS_L, 1020),
        (POS_J, 1150),
        (POS_K, 1150),
        (POS_L, 1150),
    ];
    for &(mid, s_press) in cases {
        let mut k = HrmKernel::new(HrmParams::corne_default(), 1, 1);
        k.on_key_event(POS_A, true, 1000);
        k.on_key_event(mid, true, 1010);
        let mut t = 1010u32;
        let mut s_sent = false;
        let mut verified = false;
        while t < 1500 {
            let nt = t + 1;
            if !s_sent && nt == s_press {
                k.on_key_event(POS_S, true, nt);
                s_sent = true;
            }
            let snap = k.clone();
            k.on_tick(nt);
            t = nt;
            if let Some(dec) = k.decisions.iter().find(|d| d.hrm_slot == SLOT_A).copied() {
                assert_ne!(dec.flags & DEC_FLAG_HOLD, 0);
                assert!(s_sent);
                let expected = snap.eval_conditional_on_head_q8(t, true);
                assert_eq!(expected.len(), 1);
                let actual = k.eval_marginals_q8(t);
                if !actual.is_empty() {
                    assert_eq!(actual, expected);
                } else {
                    let s_dec = k
                        .decisions
                        .iter()
                        .find(|d| d.hrm_slot == SLOT_S)
                        .expect("S decision");
                    assert_eq!(s_dec.final_log_odds_q8, expected[0]);
                }
                verified = true;
                break;
            }
        }
        assert!(verified);
    }

    let mut k2 = HrmKernel::new(HrmParams::corne_default(), 1, 1);
    k2.on_key_event(POS_A, true, 1000);
    step_ticks(&mut k2, 1000, 1400);
    assert_ne!(k2.active_holds_mask & (1 << SLOT_A), 0);
    k2.on_key_event(POS_S, true, 1500);
    k2.on_key_event(POS_A, false, 1540);
    k2.on_key_event(POS_J, true, 1570);
    step_ticks(&mut k2, 1570, 2100);
    k2.on_key_event(POS_J, false, 2100);
    k2.on_key_event(POS_S, false, 2120);
    assert!(
        k2.emits
            .iter()
            .any(|e| e.pos_id == POS_J && e.kind == EmitKind::HoldDown && e.hrm_slot == SLOT_J)
    );

    let mut k3 = HrmKernel::new(HrmParams::corne_default(), 1, 1);
    k3.on_key_event(POS_A, true, 1000);
    step_ticks(&mut k3, 1000, 1400);
    k3.on_key_event(POS_L_MO1, true, 1450);
    k3.on_key_event(POS_S, true, 1500);
    step_ticks(&mut k3, 1500, 2000);
    assert!(
        k3.emits
            .iter()
            .any(|e| e.pos_id == POS_S && e.kind == EmitKind::HoldDown && e.hrm_slot == SLOT_S)
    );

    let edges = vec![
        RawSwitchEdge {
            boot_epoch: 1,
            seq_id: 50,
            timestamp_ms: 100_000,
            press_id: 1,
            pos_id: POS_F,
            edge_flags: EDGE_FLAG_PRESSED,
            host_ctx: 0,
            arm_id: 0,
        },
        RawSwitchEdge {
            boot_epoch: 1,
            seq_id: 51,
            timestamp_ms: 100_060,
            press_id: 0,
            pos_id: POS_F,
            edge_flags: 0,
            host_ctx: 0,
            arm_id: 0,
        },
        RawSwitchEdge {
            boot_epoch: 1,
            seq_id: 1,
            timestamp_ms: 500,
            press_id: 1,
            pos_id: POS_J,
            edge_flags: EDGE_FLAG_PRESSED,
            host_ctx: 0,
            arm_id: 0,
        },
        RawSwitchEdge {
            boot_epoch: 1,
            seq_id: 2,
            timestamp_ms: 560,
            press_id: 0,
            pos_id: POS_J,
            edge_flags: 0,
            host_ctx: 0,
            arm_id: 0,
        },
    ];
    let (trace, audit) = hrm_kernel::stage0::edges_to_trace(&edges);
    assert_eq!(audit.same_epoch_reboots, 1);
    assert!(trace.events.last().unwrap().time_ms < 20_000);
}

#[test]
fn generative_luts_match_default_params_and_exported_header_compiles() {
    let p = HrmParams::corne_default();
    let gm = GenerativeModel::corne_default();
    let luts = gm.compile_kinematic_luts();
    let (dp_h, dp_t) = derive_multiphase_dp_luts_from_model(&gm);
    assert_eq!(p.survival_lut_q4, luts.survival_lut_q4);
    assert_eq!(p.release_lut_q4, luts.release_lut_q4);
    assert_eq!(p.ovl_surv_lut_q4, luts.ovl_surv_lut_q4);
    assert_eq!(p.trail_surv_lut_q4, luts.trail_surv_lut_q4);
    assert_eq!(p.fifo_lut_q4, luts.fifo_lut_q4);
    assert_eq!(p.nested_rel_q8, luts.nested_rel_q8);
    assert_eq!(p.dp_hold_margin_lut_q4, dp_h);
    assert_eq!(p.dp_tap_margin_lut_q4, dp_t);

    let fitted = corne_fitted_profile();
    assert_eq!(fitted.param_hash, CORNE_FITTED_HASH);
    let hdr = fitted.to_c_header();
    assert!(hdr.contains(&format!("0x{:08X}u", CORNE_FITTED_HASH)));
    assert!(hdr.contains("dp_tap_margin_lut_q4"));

    let root = repo_root();
    let out_dir = root.join("target/c_driver");
    std::fs::create_dir_all(&out_dir).unwrap();
    let hdr_check_c = out_dir.join("fitted_hdr_check.c");
    let hdr_check_bin = out_dir.join("fitted_hdr_check");
    std::fs::write(
        &hdr_check_c,
        "#define HRM_STAGE1_RAW_HID\n#include \"hrm_corne_calibrated.h\"\n#include \"hrm_qmk_stage1_shim.h\"\nint main(void) {\n    hrm_params_t p;\n    hrm_state_t st;\n    hrm_hid_ring_t ring;\n    uint8_t ping[HRM_HID_PACKET_SIZE] = {0};\n    uint8_t out_pkt[HRM_HID_PACKET_SIZE] = {0};\n    hrm_init_fitted_params(&p);\n    if (hrm_fnv1a_params(&p) != HRM_FITTED_PARAM_HASH) return 1;\n    hrm_init(&st, &p, 7u, 1u);\n    hrm_hid_ring_init(&ring);\n    /* 1. Disarmed at boot: keystrokes must NEVER enqueue telemetry */\n    hrm_on_key_event(&st, HRM_POS_F, true, 100u);\n    hrm_on_key_event(&st, HRM_POS_F, false, 160u);\n    hrm_hid_ring_enqueue_outputs(&ring, &st, 160u);\n    hrm_clear_outputs(&st);\n    if (ring.count != 0u || hrm_hid_ring_capture_rem_s(&ring, 160u) != 0u) return 2;\n    /* 2. Ping still replies with Pong reporting capture_rem_s == 0 */\n    ping[0] = HRM_HID_MAGIC; ping[1] = HRM_HID_VERSION; ping[2] = (uint8_t)HRM_MSG_PING;\n    ping[4] = 0x34u; ping[5] = 0x12u; ping[31] = hrm_crc8(ping, 31u);\n    hrm_stage1_handle_rx(&st, &ring, ping, HRM_HID_PACKET_SIZE, 200u);\n    if (ring.count != 1u) return 3;\n    if (ring.pkts[ring.tail][12] != 0u || ring.pkts[ring.tail][13] != 0u) return 4;\n    ring.tail = (uint8_t)((ring.tail + 1u) % HRM_STAGE1_PKT_RING_SIZE); ring.count--;\n    /* 3. Physical toggle arms 15m lease, emits telemetry, and auto-expires */\n    if (!hrm_hid_ring_toggle_capture(&ring, 1000u, HRM_RAW_CAPTURE_LEASE_MS)) return 5;\n    if (hrm_hid_ring_capture_rem_s(&ring, 1000u) != 900u) return 6;\n    hrm_on_key_event(&st, HRM_POS_F, true, 1100u);\n    hrm_on_key_event(&st, HRM_POS_F, false, 1160u);\n    hrm_hid_ring_enqueue_outputs(&ring, &st, 1160u);\n    hrm_clear_outputs(&st);\n    if (ring.count == 0u) return 7;\n    /* 4. Lease auto-expires at +15m */\n    if (hrm_hid_ring_capture_rem_s(&ring, 1000u + HRM_RAW_CAPTURE_LEASE_MS) != 0u) return 8;\n    (void)out_pkt;\n    return 0;\n}\n",
    )
    .unwrap();
    let cc = std::env::var("CC").unwrap_or_else(|_| "cc".to_string());
    let status = Command::new(&cc)
        .args([
            "-std=c99",
            "-O2",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-pedantic",
            "-Wconversion",
        ])
        .arg("-I")
        .arg(root.join("firmware"))
        .arg(root.join("firmware/hrm_kernel.c"))
        .arg(&hdr_check_c)
        .arg("-o")
        .arg(&hdr_check_bin)
        .status()
        .expect("compile fitted_hdr_check");
    assert!(
        status.success(),
        "hrm_corne_calibrated.h failed strict C99 build"
    );
    let run_ok = Command::new(&hdr_check_bin).status().unwrap();
    assert!(run_ok.success(), "hrm_fnv1a_params mismatch in C99");
}

#[test]
fn active_parent_graph_zero_jump_dynamic_update_and_layer4_demotion() {
    let mut k = HrmKernel::new(HrmParams::corne_default(), 1, 1);
    k.on_key_event(POS_D, true, 500);
    step_ticks(&mut k, 500, 620);
    k.on_key_event(POS_L, true, 620);

    let mut t = 620u32;
    let mut pre_cond_l = None;
    while t < 900 {
        let next_t = t + 1;
        let snapshot_before = k.clone();
        k.on_tick(next_t);
        t = next_t;
        if let Some(d_dec) = k.decisions.iter().find(|d| d.hrm_slot == SLOT_D).copied() {
            let d_hold = (d_dec.flags & DEC_FLAG_HOLD) != 0;
            assert!(d_hold);
            let cond = snapshot_before.eval_conditional_on_head_q8(t, d_hold);
            pre_cond_l = Some((t, cond));
            break;
        }
    }
    let (commit_t, expected_after_commit) = pre_cond_l.expect("D must commit before 900ms");
    let actual_after_commit = k.eval_marginals_q8(commit_t);
    assert_eq!(actual_after_commit, expected_after_commit);

    let t_rel = commit_t + 5;
    let marg_before_parent_rel = k.eval_marginals_q8(t_rel);
    assert!(!marg_before_parent_rel.is_empty());
    let decs_before = k.decisions.len();
    k.on_key_event(POS_D, false, t_rel);
    let marg_after_parent_rel = k.eval_marginals_q8(t_rel);
    let dynamically_changed = if !marg_after_parent_rel.is_empty() {
        marg_after_parent_rel[0] != marg_before_parent_rel[0]
    } else {
        k.decisions.len() > decs_before
    };
    assert!(dynamically_changed);

    let script: Vec<String> = vec![
        "K 500 3 1".into(),
        "K 620 11 1".into(),
        format!("Q {}", commit_t - 1),
        format!("T {}", commit_t),
        format!("Q {}", commit_t),
        format!("Q {}", t_rel),
        format!("K {} 3 0", t_rel),
        format!("Q {}", t_rel),
        format!("K {} 11 0", t_rel + 15),
    ];
    let bin = compile_c_driver_ubsan();
    assert_eq!(run_c_script(&bin, &script), run_rust_script(&script));

    let mut k3 = HrmKernel::new(HrmParams::corne_default(), 1, 1);
    k3.on_key_event(POS_A, true, 500);
    k3.on_key_event(POS_S, true, 520);
    k3.on_key_event(POS_J, true, 540);
    let mut t3 = 540u32;
    while t3 < 900 {
        let nt = t3 + 1;
        let snap = k3.clone();
        k3.on_tick(nt);
        t3 = nt;
        if let Some(a_dec) = k3.decisions.iter().find(|d| d.hrm_slot == SLOT_A).copied() {
            let a_hold = (a_dec.flags & DEC_FLAG_HOLD) != 0;
            let exp = snap.eval_conditional_on_head_q8(t3, a_hold);
            let act = k3.eval_marginals_q8(t3);
            if !act.is_empty() {
                assert_eq!(act, exp);
            }
            break;
        }
    }
}

#[test]
fn real_hardware_ctrl_enter_but_i_am_super_shift_mo1_and_slsh_f_inversion() {
    let mut k1 = HrmKernel::new(HrmParams::corne_default(), 1, 1);
    let mut r1 = CorneReportRenderer::new();
    k1.on_key_event(POS_D, true, 1000);
    step_ticks(&mut k1, 1000, 1167);
    k1.on_key_event(POS_L_ENT, true, 1167);
    step_ticks(&mut k1, 1167, 1249);
    k1.on_key_event(POS_L_ENT, false, 1249);
    step_ticks(&mut k1, 1249, 1466);
    k1.on_key_event(POS_D, false, 1466);
    for e in &k1.emits {
        r1.apply(e);
    }
    assert_eq!(r1.strokes.len(), 1);
    assert_eq!(r1.strokes[0].key, HidKey::Ent);
    assert_eq!(r1.strokes[0].mods, MOD_LCTL);
    assert_eq!(r1.mods, 0);

    let mut k2 = HrmKernel::new(HrmParams::corne_default(), 1, 1);
    let mut r2 = CorneReportRenderer::new();
    k2.on_key_event(POS_F, true, 1000);
    step_ticks(&mut k2, 1000, 1041);
    k2.on_key_event(POS_I, true, 1041);
    step_ticks(&mut k2, 1041, 1132);
    k2.on_key_event(POS_SPC, true, 1132);
    step_ticks(&mut k2, 1132, 1140);
    k2.on_key_event(POS_I, false, 1140);
    step_ticks(&mut k2, 1140, 1177);
    k2.on_key_event(POS_F, false, 1177);
    step_ticks(&mut k2, 1177, 1217);
    k2.on_key_event(POS_SPC, false, 1217);
    for e in &k2.emits {
        r2.apply(e);
    }
    let f_dec = k2
        .decisions
        .iter()
        .find(|d| d.hrm_slot == SLOT_F)
        .expect("F decision");
    assert_ne!(f_dec.flags & DEC_FLAG_HOLD, 0);
    assert_eq!(r2.strokes[0].key, HidKey::Letter(POS_I));
    assert_eq!(r2.strokes[0].mods, MOD_LSFT);

    let mut k3 = HrmKernel::new(HrmParams::corne_default(), 1, 1);
    k3.on_key_event(POS_S, true, 1000);
    step_ticks(&mut k3, 1000, 1055);
    k3.on_key_event(POS_F, true, 1055);
    step_ticks(&mut k3, 1055, 1120);
    k3.on_key_event(POS_L_MO1, true, 1120);
    step_ticks(&mut k3, 1120, 1230);
    k3.on_key_event(POS_K, true, 1230);
    step_ticks(&mut k3, 1230, 1317);
    k3.on_key_event(POS_K, false, 1317);
    step_ticks(&mut k3, 1317, 1417);
    k3.on_key_event(POS_F, false, 1417);
    k3.on_key_event(POS_L_MO1, false, 1419);
    k3.on_key_event(POS_S, false, 1425);
    let s3 = k3
        .decisions
        .iter()
        .find(|d| d.hrm_slot == SLOT_S)
        .expect("S decision");
    let f3 = k3
        .decisions
        .iter()
        .find(|d| d.hrm_slot == SLOT_F)
        .expect("F decision");
    assert_ne!(s3.flags & DEC_FLAG_HOLD, 0);
    assert_ne!(f3.flags & DEC_FLAG_HOLD, 0);

    let mut k4 = HrmKernel::new(HrmParams::corne_default(), 1, 1);
    k4.on_key_event(POS_L, true, 1000);
    step_ticks(&mut k4, 1000, 1089);
    k4.on_key_event(POS_J, true, 1089);
    step_ticks(&mut k4, 1089, 1209);
    k4.on_key_event(POS_J, false, 1209);
    step_ticks(&mut k4, 1209, 1505);
    k4.on_key_event(POS_L, false, 1505);
    let j4 = k4
        .decisions
        .iter()
        .find(|d| d.hrm_slot == SLOT_J)
        .expect("J decision");
    assert_eq!(j4.flags & DEC_FLAG_HOLD, 0);

    for &(f_lag, slsh_rel, f_rel) in &[
        (2u32, 103u32, 130u32),
        (5, 108, 141),
        (11, 109, 175),
        (16, 102, 177),
        (26, 132, 193),
        (29, 102, 157),
        (33, 111, 187),
    ] {
        let mut kf = HrmKernel::new(corne_fitted_profile(), 1, 1);
        kf.on_key_event(POS_SLSH, true, 1000);
        step_ticks(&mut kf, 1000, 1000 + f_lag);
        kf.on_key_event(POS_F, true, 1000 + f_lag);
        step_ticks(&mut kf, 1000 + f_lag, 1000 + slsh_rel);
        kf.on_key_event(POS_SLSH, false, 1000 + slsh_rel);
        step_ticks(&mut kf, 1000 + slsh_rel, 1000 + f_rel);
        kf.on_key_event(POS_F, false, 1000 + f_rel);
        let kinds: Vec<(EmitKind, u8)> = kf.emits.iter().map(|e| (e.kind, e.pos_id)).collect();
        assert_eq!(
            kinds,
            vec![
                (EmitKind::HoldDown, POS_F),
                (EmitKind::TapDown, POS_SLSH),
                (EmitKind::TapUp, POS_SLSH),
                (EmitKind::HoldUp, POS_F),
            ]
        );
    }

    let mut kp = HrmKernel::new(corne_fitted_profile(), 1, 1);
    kp.on_key_event(POS_SLSH, true, 1000);
    step_ticks(&mut kp, 1000, 1045);
    kp.on_key_event(POS_SLSH, false, 1045);
    step_ticks(&mut kp, 1045, 1060);
    kp.on_key_event(POS_F, true, 1060);
    step_ticks(&mut kp, 1060, 1130);
    kp.on_key_event(POS_F, false, 1130);
    let pkinds: Vec<(EmitKind, u8)> = kp.emits.iter().map(|e| (e.kind, e.pos_id)).collect();
    assert_eq!(
        pkinds,
        vec![
            (EmitKind::TapDown, POS_SLSH),
            (EmitKind::TapUp, POS_SLSH),
            (EmitKind::TapDown, POS_F),
            (EmitKind::TapUp, POS_F),
        ]
    );

    let mut ko = HrmKernel::new(corne_fitted_profile(), 1, 1);
    ko.on_key_event(POS_SLSH, true, 1000);
    step_ticks(&mut ko, 1000, 1060);
    ko.on_key_event(POS_F, true, 1060);
    step_ticks(&mut ko, 1060, 1080);
    ko.on_key_event(POS_SLSH, false, 1080);
    step_ticks(&mut ko, 1080, 1130);
    ko.on_key_event(POS_F, false, 1130);
    let okinds: Vec<(EmitKind, u8)> = ko.emits.iter().map(|e| (e.kind, e.pos_id)).collect();
    assert_eq!(
        okinds,
        vec![
            (EmitKind::TapDown, POS_SLSH),
            (EmitKind::TapDown, POS_F),
            (EmitKind::TapUp, POS_F),
            (EmitKind::TapUp, POS_SLSH),
        ]
    );
}

#[test]
fn flow_lut_protects_fast_prose_while_preventing_post_pause_and_chained_shortcut_kills() {
    // 1. Corne: H -> (+178ms) A(211ms) + L(77ms @ +92ms) must hold A (Nav4 Right), never `al`.
    {
        let mut k = HrmKernel::new(corne_fitted_profile(), 1, 1);
        k.on_key_event(POS_H, true, 1000);
        k.on_key_event(POS_H, false, 1102);
        step_ticks(&mut k, 1102, 1280);
        k.on_key_event(POS_A, true, 1280);
        step_ticks(&mut k, 1280, 1372);
        k.on_key_event(POS_L, true, 1372);
        step_ticks(&mut k, 1372, 1449);
        k.on_key_event(POS_L, false, 1449);
        step_ticks(&mut k, 1449, 1491);
        k.on_key_event(POS_A, false, 1491);
        let a_dec = k
            .decisions
            .iter()
            .find(|d| d.hrm_slot == SLOT_A)
            .expect("A decision");
        assert_ne!(a_dec.flags & DEC_FLAG_HOLD, 0);
    }

    // 2. Corne: SPC -> (+170ms) K(362ms) + V(98ms @ +132ms) must hold K (Ctrl+V), never `kv`.
    {
        let mut k = HrmKernel::new(corne_fitted_profile(), 1, 1);
        k.on_key_event(POS_SPC, true, 1000);
        k.on_key_event(POS_SPC, false, 1065);
        step_ticks(&mut k, 1065, 1235);
        k.on_key_event(POS_K, true, 1235);
        step_ticks(&mut k, 1235, 1367);
        k.on_key_event(POS_V, true, 1367);
        step_ticks(&mut k, 1367, 1465);
        k.on_key_event(POS_V, false, 1465);
        step_ticks(&mut k, 1465, 1597);
        k.on_key_event(POS_K, false, 1597);
        let k_dec = k
            .decisions
            .iter()
            .find(|d| d.hrm_slot == SLOT_K)
            .expect("K decision");
        assert_ne!(k_dec.flags & DEC_FLAG_HOLD, 0);
    }

    // 3. Chained shortcuts: Ctrl+V (even with K released before V!) -> (+45ms) A+L must hold A.
    {
        let mut k = HrmKernel::new(corne_fitted_profile(), 1, 1);
        k.on_key_event(POS_K, true, 1000);
        step_ticks(&mut k, 1000, 1200);
        k.on_key_event(POS_V, true, 1200);
        step_ticks(&mut k, 1200, 1270);
        k.on_key_event(POS_K, false, 1270);
        k.on_key_event(POS_V, false, 1295);
        k.clear_outputs();

        step_ticks(&mut k, 1295, 1340);
        k.on_key_event(POS_A, true, 1340);
        step_ticks(&mut k, 1340, 1414);
        k.on_key_event(POS_L, true, 1414);
        step_ticks(&mut k, 1414, 1509);
        k.on_key_event(POS_L, false, 1509);
        step_ticks(&mut k, 1509, 1622);
        k.on_key_event(POS_A, false, 1622);
        let a_dec = k
            .decisions
            .iter()
            .find(|d| d.hrm_slot == SLOT_A)
            .expect("A decision");
        assert_ne!(a_dec.flags & DEC_FLAG_HOLD, 0);
    }

    // 4. Fast prose roll: E -> (+55ms) A(95ms) + L(75ms @ +25ms) still bails at 0ms as `al`.
    {
        let mut k = HrmKernel::new(corne_fitted_profile(), 1, 1);
        k.on_key_event(POS_E, true, 1000);
        k.on_key_event(POS_E, false, 1080);
        k.on_key_event(POS_A, true, 1135);
        k.on_key_event(POS_L, true, 1160);
        k.on_key_event(POS_A, false, 1230);
        k.on_key_event(POS_L, false, 1235);
        let a_dec = k
            .decisions
            .iter()
            .find(|d| d.hrm_slot == SLOT_A)
            .expect("A decision");
        assert_eq!(a_dec.flags & DEC_FLAG_HOLD, 0);
        assert_eq!(a_dec.decision_latency_ms, 0);
    }

    // 5. Repeated A+S+L tab switches must not raise false FALSE_HOLD_UNDO repairs.
    {
        let mut k = HrmKernel::new(corne_fitted_profile(), 1, 1);
        k.on_key_event(POS_A, true, 1000);
        k.on_key_event(POS_S, true, 1040);
        step_ticks(&mut k, 1040, 1140);
        k.on_key_event(POS_L, true, 1140);
        k.on_key_event(POS_L, false, 1210);
        step_ticks(&mut k, 1210, 1340);
        k.on_key_event(POS_L, true, 1340);
        k.on_key_event(POS_L, false, 1410);
        k.on_key_event(POS_S, false, 1450);
        k.on_key_event(POS_A, false, 1480);
        assert!(
            k.repairs
                .iter()
                .all(|r| r.outcome != Outcome::FalseHoldUndo)
        );
    }
}

#[test]
fn unified_phase2_dwell_simultaneous_fifo_tail_graze_and_cursor_repairs() {
    // 1. Phase-2 nested short-dwell chords (`?` pid=7244, `:` pid=5458, `I` pid=15398) hold cleanly.
    for &(prev_pos, gap_ms, partner, lag_ms, p_rel, f_rel) in &[
        (POS_S, 214u32, POS_SLSH, 5u32, 91u32, 93u32),
        (POS_D, 189, POS_SCLN, 12, 91, 101),
        (POS_L_ENT, 600, POS_I, 72, 146, 150),
    ] {
        let mut k = HrmKernel::new(corne_fitted_profile(), 1, 1);
        k.on_key_event(prev_pos, true, 1000);
        k.on_key_event(prev_pos, false, 1080);
        let t0 = 1080 + gap_ms;
        step_ticks(&mut k, 1080, t0);
        k.on_key_event(POS_F, true, t0);
        step_ticks(&mut k, t0, t0 + lag_ms);
        k.on_key_event(partner, true, t0 + lag_ms);
        step_ticks(&mut k, t0 + lag_ms, t0 + p_rel);
        k.on_key_event(partner, false, t0 + p_rel);
        step_ticks(&mut k, t0 + p_rel, t0 + f_rel);
        k.on_key_event(POS_F, false, t0 + f_rel);
        let f_dec = k
            .decisions
            .iter()
            .find(|d| d.hrm_slot == SLOT_F)
            .expect("F decision");
        assert_ne!(
            f_dec.flags & DEC_FLAG_HOLD,
            0,
            "Nested Shift+{partner} ({f_rel}ms) must resolve Hold"
        );
    }

    // 2. Simultaneous opposite-hand chords releasing modifier slightly before target (`?`, `J+B`).
    for &(prev_pos, gap_ms, mod_pos, slot, partner, lag_ms, m_rel, p_rel) in &[
        (
            POS_G, 202u32, POS_F, SLOT_F, POS_SLSH, 55u32, 110u32, 134u32,
        ),
        (POS_S, 232, POS_F, SLOT_F, POS_SLSH, 25, 115, 131),
        (POS_T, 216, POS_F, SLOT_F, POS_SLSH, 38, 113, 135),
        (POS_G, 202, POS_F, SLOT_F, POS_SLSH, 56, 112, 136),
        (POS_SPC, 192, POS_J, SLOT_J, POS_B, 48, 131, 155),
    ] {
        let mut k = HrmKernel::new(corne_fitted_profile(), 1, 1);
        k.on_key_event(prev_pos, true, 1000);
        k.on_key_event(prev_pos, false, 1080);
        let t0 = 1080 + gap_ms;
        step_ticks(&mut k, 1080, t0);
        k.on_key_event(mod_pos, true, t0);
        step_ticks(&mut k, t0, t0 + lag_ms);
        k.on_key_event(partner, true, t0 + lag_ms);
        step_ticks(&mut k, t0 + lag_ms, t0 + m_rel);
        k.on_key_event(mod_pos, false, t0 + m_rel);
        step_ticks(&mut k, t0 + m_rel, t0 + p_rel);
        k.on_key_event(partner, false, t0 + p_rel);
        let dec = k
            .decisions
            .iter()
            .find(|d| d.hrm_slot == slot)
            .expect("mod decision");
        assert_ne!(
            dec.flags & DEC_FLAG_HOLD,
            0,
            "Simultaneous chord slot={slot}+partner={partner} (lag={lag_ms}, dwell={m_rel}) must Hold"
        );
    }

    // 3. Inverted `/ -> F` (`<40ms`) with FIFO modifier release (`pid=3670`, 107ms) still emits `?`.
    {
        let mut k = HrmKernel::new(corne_fitted_profile(), 1, 1);
        k.on_key_event(POS_S, true, 1000);
        k.on_key_event(POS_S, false, 1080);
        step_ticks(&mut k, 1080, 1286);
        k.on_key_event(POS_SLSH, true, 1286);
        step_ticks(&mut k, 1286, 1296);
        k.on_key_event(POS_F, true, 1296);
        step_ticks(&mut k, 1296, 1403);
        k.on_key_event(POS_F, false, 1403);
        step_ticks(&mut k, 1403, 1420);
        k.on_key_event(POS_SLSH, false, 1420);
        let f_dec = k
            .decisions
            .iter()
            .find(|d| d.hrm_slot == SLOT_F)
            .expect("F decision");
        assert_ne!(f_dec.flags & DEC_FLAG_HOLD, 0);
    }

    // 4. Sequential prose rolls (`"fl"` pid=2782/2344, `"kt"` 7ms tail-graze pid=37) stay clean Tap,
    //    while deliberate `Shift+L` still holds cleanly.
    for &(mod_pos, slot, partner, lag_ms, m_rel, p_rel) in &[
        (POS_F, SLOT_F, POS_L, 68u32, 115u32, 180u32),
        (POS_F, SLOT_F, POS_L, 94, 117, 185),
        (POS_K, SLOT_K, POS_T, 169, 176, 245),
    ] {
        let mut k = HrmKernel::new(corne_fitted_profile(), 1, 1);
        k.on_key_event(mod_pos, true, 1000);
        step_ticks(&mut k, 1000, 1000 + lag_ms);
        k.on_key_event(partner, true, 1000 + lag_ms);
        step_ticks(&mut k, 1000 + lag_ms, 1000 + m_rel);
        k.on_key_event(mod_pos, false, 1000 + m_rel);
        step_ticks(&mut k, 1000 + m_rel, 1000 + p_rel);
        k.on_key_event(partner, false, 1000 + p_rel);
        let dec = k
            .decisions
            .iter()
            .find(|d| d.hrm_slot == slot)
            .expect("roll decision");
        assert_eq!(
            dec.flags & DEC_FLAG_HOLD,
            0,
            "Sequential roll slot={slot}+partner={partner} (lag={lag_ms}, m_rel={m_rel}) must stay Tap"
        );
    }
    {
        let mut k = HrmKernel::new(corne_fitted_profile(), 1, 1);
        k.on_key_event(POS_F, true, 1000);
        step_ticks(&mut k, 1000, 1040);
        k.on_key_event(POS_L, true, 1040);
        step_ticks(&mut k, 1040, 1115);
        k.on_key_event(POS_L, false, 1115);
        step_ticks(&mut k, 1115, 1155);
        k.on_key_event(POS_F, false, 1155);
        let f_dec = k
            .decisions
            .iter()
            .find(|d| d.hrm_slot == SLOT_F)
            .expect("Shift+L decision");
        assert_ne!(f_dec.flags & DEC_FLAG_HOLD, 0);
    }

    // 5. Cursor-tracking `rel_cursor` detects `f + / + SPC` + `BSPC x3` + `Shift(F)` as FalseTap,
    //    while `f + o + r` + `BSPC x1` + `Shift(F)` (non-reach) does NOT falsely blame `f`.
    {
        let mut k = HrmKernel::new(corne_fitted_profile(), 1, 1);
        k.on_key_event(POS_F, true, 1000);
        k.on_key_event(POS_F, false, 1060);
        k.on_key_event(POS_SLSH, true, 1120);
        k.on_key_event(POS_SLSH, false, 1170);
        k.on_key_event(POS_SPC, true, 1210);
        k.on_key_event(POS_SPC, false, 1260);
        for n in 0..3u32 {
            let tb = 1400 + n * 100;
            k.on_key_event(POS_BSPC, true, tb);
            k.on_key_event(POS_BSPC, false, tb + 40);
        }
        k.on_key_event(POS_F, true, 1800);
        step_ticks(&mut k, 1800, 1950);
        k.on_key_event(POS_SLSH, true, 1950);
        step_ticks(&mut k, 1950, 2020);
        k.on_key_event(POS_SLSH, false, 2020);
        k.on_key_event(POS_F, false, 2040);
        assert!(
            k.repairs
                .iter()
                .any(|r| r.press_id == 1 && r.outcome == Outcome::FalseTap),
            "3-backspace repair reaching initial tap must emit FalseTap: {:?}",
            k.repairs
        );

        let mut kn = HrmKernel::new(corne_fitted_profile(), 1, 1);
        kn.on_key_event(POS_F, true, 1000);
        kn.on_key_event(POS_F, false, 1060);
        kn.on_key_event(POS_O, true, 1120);
        kn.on_key_event(POS_O, false, 1170);
        kn.on_key_event(POS_R, true, 1220);
        kn.on_key_event(POS_R, false, 1270);
        kn.on_key_event(POS_BSPC, true, 1400);
        kn.on_key_event(POS_BSPC, false, 1440);
        kn.on_key_event(POS_F, true, 1600);
        step_ticks(&mut kn, 1600, 1750);
        kn.on_key_event(POS_O, true, 1750);
        step_ticks(&mut kn, 1750, 1820);
        kn.on_key_event(POS_O, false, 1820);
        kn.on_key_event(POS_F, false, 1840);
        assert!(
            kn.repairs.iter().all(|r| r.outcome != Outcome::FalseTap),
            "Non-reaching 1-backspace typo repair must not blame earlier F tap: {:?}",
            kn.repairs
        );
    }
}

#[test]
fn corne_f_plus_i_capital_chords_vs_prose_fi_rolls() {
    let run_case = |events: &[(u32, u8, bool)]| -> Vec<(u8, u8, i16)> {
        let mut k = HrmKernel::new(corne_fitted_profile(), 1, 1);
        let mut cur = events[0].0;
        for &(ts, pos, pressed) in events {
            step_ticks(&mut k, cur, ts);
            cur = ts;
            k.on_key_event(pos, pressed, ts);
        }
        step_ticks(&mut k, cur, cur + 350);
        k.decisions
            .iter()
            .filter(|d| d.hrm_slot == SLOT_F)
            .map(|d| (d.partner_pos, d.flags, d.final_log_odds_q8))
            .collect()
    };

    type CorneCase<'a> = (&'a str, &'a [(u32, u8, bool)]);

    // Deliberate Capital I and O chords (nested and simultaneous cross-hand FIFO) must HOLD.
    let hold_cases: &[CorneCase<'_>] = &[
        (
            "post-Enter nested F(110)+I(38..102)",
            &[
                (500, POS_R_ENT, true),
                (570, POS_R_ENT, false),
                (1000, POS_F, true),
                (1038, POS_I, true),
                (1102, POS_I, false),
                (1110, POS_F, false),
            ],
        ),
        (
            "post-Space(200) nested F(125)+I(40..110)",
            &[
                (720, POS_SPC, true),
                (800, POS_SPC, false),
                (1000, POS_F, true),
                (1040, POS_I, true),
                (1110, POS_I, false),
                (1125, POS_F, false),
            ],
        ),
        (
            "post-Space(140) nested F(130)+I(45..115)",
            &[
                (790, POS_SPC, true),
                (860, POS_SPC, false),
                (1000, POS_F, true),
                (1045, POS_I, true),
                (1115, POS_I, false),
                (1130, POS_F, false),
            ],
        ),
        (
            "post-Enter simultaneous FIFO F(120)+I(35..135)",
            &[
                (500, POS_R_ENT, true),
                (570, POS_R_ENT, false),
                (1000, POS_F, true),
                (1035, POS_I, true),
                (1120, POS_F, false),
                (1135, POS_I, false),
            ],
        ),
        (
            "post-Space(220) simultaneous FIFO F(125)+I(35..140)",
            &[
                (700, POS_SPC, true),
                (780, POS_SPC, false),
                (1000, POS_F, true),
                (1035, POS_I, true),
                (1125, POS_F, false),
                (1140, POS_I, false),
            ],
        ),
        (
            "post-Space(200) nested F(120)+O(40..108)",
            &[
                (720, POS_SPC, true),
                (800, POS_SPC, false),
                (1000, POS_F, true),
                (1040, POS_O, true),
                (1108, POS_O, false),
                (1120, POS_F, false),
            ],
        ),
    ];
    for &(name, evs) in hold_cases {
        let decs = run_case(evs);
        assert!(
            decs.len() == 1 && (decs[0].1 & DEC_FLAG_HOLD) != 0,
            "Corne {name} must resolve to HOLD: {decs:?}"
        );
    }

    // Fast prose "fi" and "fo" rolls must stay TAP.
    let tap_cases: &[CorneCase<'_>] = &[
        (
            "prose 'file'",
            &[
                (820, POS_SPC, true),
                (890, POS_SPC, false),
                (1000, POS_F, true),
                (1048, POS_I, true),
                (1085, POS_F, false),
                (1105, POS_L, true),
                (1128, POS_I, false),
                (1165, POS_E, true),
                (1185, POS_L, false),
                (1245, POS_E, false),
            ],
        ),
        (
            "prose 'fix'",
            &[
                (835, POS_SPC, true),
                (905, POS_SPC, false),
                (1000, POS_F, true),
                (1042, POS_I, true),
                (1092, POS_F, false),
                (1115, POS_X, true),
                (1127, POS_I, false),
                (1195, POS_X, false),
            ],
        ),
        (
            "prose 'config'",
            &[
                (890, POS_N, true),
                (955, POS_N, false),
                (1000, POS_F, true),
                (1040, POS_I, true),
                (1090, POS_F, false),
                (1125, POS_I, false),
            ],
        ),
        (
            "prose 'for'",
            &[
                (830, POS_SPC, true),
                (900, POS_SPC, false),
                (1000, POS_F, true),
                (1045, POS_O, true),
                (1088, POS_F, false),
                (1127, POS_O, false),
            ],
        ),
    ];
    for &(name, evs) in tap_cases {
        let decs = run_case(evs);
        assert!(
            decs.len() == 1 && (decs[0].1 & DEC_FLAG_HOLD) == 0,
            "Corne {name} must resolve to TAP: {decs:?}"
        );
    }

    // All 26 opposite-hand capital letters A..Z must hold on a 125ms post-Space nested chord
    // and stay TAP on an 85ms mid-word prose roll.
    for tg in 0..26u8 {
        let is_right = pos_hand(tg) == Hand::Right;
        let s_pos = if is_right { POS_F } else { POS_J };
        let s_slot = if is_right { SLOT_F } else { SLOT_J };
        let lead = if is_right { POS_N } else { POS_E };

        let mut kh = HrmKernel::new(corne_fitted_profile(), 1, 1);
        let hold_evs = [
            (730u32, POS_SPC, true),
            (800, POS_SPC, false),
            (1000, s_pos, true),
            (1040, tg, true),
            (1110, tg, false),
            (1125, s_pos, false),
        ];
        let mut cur = hold_evs[0].0;
        for &(ts, pos, pr) in &hold_evs {
            step_ticks(&mut kh, cur, ts);
            cur = ts;
            kh.on_key_event(pos, pr, ts);
        }
        step_ticks(&mut kh, cur, cur + 350);
        let hd = kh
            .decisions
            .iter()
            .find(|d| d.hrm_slot == s_slot)
            .expect("Shift hold decision");
        assert_ne!(
            hd.flags & DEC_FLAG_HOLD,
            0,
            "Corne opposite-hand capital pos={tg} must HOLD: {hd:?}"
        );

        let mut kt = HrmKernel::new(corne_fitted_profile(), 1, 1);
        let tap_evs = [
            (890u32, lead, true),
            (955, lead, false),
            (1000, s_pos, true),
            (1042, tg, true),
            (1085, s_pos, false),
            (1125, tg, false),
        ];
        let mut cur2 = tap_evs[0].0;
        for &(ts, pos, pr) in &tap_evs {
            step_ticks(&mut kt, cur2, ts);
            cur2 = ts;
            kt.on_key_event(pos, pr, ts);
        }
        step_ticks(&mut kt, cur2, cur2 + 350);
        let td = kt
            .decisions
            .iter()
            .find(|d| d.hrm_slot == s_slot)
            .expect("Shift tap decision");
        assert_eq!(
            td.flags & DEC_FLAG_HOLD,
            0,
            "Corne mid-word roll pos={tg} must stay TAP: {td:?}"
        );
    }
}

#[test]
fn corne_opposite_hand_nonshift_binds_and_backspace_free_retry_detection() {
    let p = corne_fitted_profile();

    // 1. Universal invariant: no opposite-hand non-Space non-Shift pair is blacklisted below 0.
    for slot in [SLOT_A, SLOT_S, SLOT_D, SLOT_K, SLOT_L, SLOT_SCLN] {
        let sh = pos_hand(slot_to_pos(slot));
        for pos in 0..NUM_POS as u8 {
            let ph = pos_hand(pos);
            if pos != POS_SPC && ph != Hand::Neutral && ph != sh {
                assert!(
                    p.pair_log_lr_q4[slot as usize][pos as usize] >= 0,
                    "slot={slot} opp-hand pos={pos} must not be blacklisted: {}",
                    p.pair_log_lr_q4[slot as usize][pos as usize]
                );
            }
        }
    }

    // 2. Deliberate Super+E (L+E) and unbound Ctrl+E (K+E) fire Hold; prose "file"/"let"/"ke" stay Tap.
    let run_one = |evs: &[(u32, u8, bool)], slot: u8| -> bool {
        let mut k = HrmKernel::new(corne_fitted_profile(), 1, 1);
        let mut cur = evs[0].0;
        for &(ts, pos, pr) in evs {
            step_ticks(&mut k, cur, ts);
            cur = ts;
            k.on_key_event(pos, pr, ts);
        }
        step_ticks(&mut k, cur, cur + 350);
        let d = k
            .decisions
            .iter()
            .find(|d| d.hrm_slot == slot)
            .expect("decision");
        (d.flags & DEC_FLAG_HOLD) != 0
    };

    assert!(
        run_one(
            &[
                (1000, POS_L, true),
                (1055, POS_E, true),
                (1120, POS_E, false),
                (1175, POS_L, false),
            ],
            SLOT_L
        ),
        "deliberate Super+E (175ms nested) must HOLD"
    );
    assert!(
        run_one(
            &[
                (1000, POS_K, true),
                (1070, POS_E, true),
                (1140, POS_E, false),
                (1210, POS_K, false),
            ],
            SLOT_K
        ),
        "unbound opposite-hand Ctrl+E (210ms nested) must HOLD without per-pair tuning"
    );
    assert!(
        !run_one(
            &[
                (890, POS_I, true),
                (955, POS_I, false),
                (1000, POS_L, true),
                (1045, POS_E, true),
                (1090, POS_L, false),
                (1135, POS_E, false),
            ],
            SLOT_L
        ),
        "mid-word prose 'ile' roll must stay TAP"
    );
    assert!(
        !run_one(
            &[
                (1000, POS_L, true),
                (1050, POS_E, true),
                (1105, POS_E, false),
                (1130, POS_L, false),
            ],
            SLOT_L
        ),
        "cold-start slow nested prose 'let' (130ms) must stay TAP"
    );

    // 3. Backspace-free non-Shift retry detector:
    //    `L(tap)+E` followed immediately by `L(hold)+E` (no Backspace!) -> Outcome::FalseTap.
    {
        let mut k = HrmKernel::new(corne_fitted_profile(), 1, 1);
        let evs = [
            // Fast accidental tap L+E
            (1000u32, POS_L, true),
            (1035, POS_E, true),
            (1070, POS_L, false),
            (1100, POS_E, false),
            // Immediate Super+E retry without Backspace
            (1500, POS_L, true),
            (1560, POS_E, true),
            (1630, POS_E, false),
            (1710, POS_L, false),
        ];
        let mut cur = evs[0].0;
        for &(ts, pos, pr) in &evs {
            step_ticks(&mut k, cur, ts);
            cur = ts;
            k.on_key_event(pos, pr, ts);
        }
        step_ticks(&mut k, cur, cur + 350);
        assert!(
            k.repairs.iter().any(|r| r.outcome == Outcome::FalseTap),
            "Backspace-free retry L(tap)+E -> L(hold)+E must record FalseTap: {:?}",
            k.repairs
        );
    }

    // 4. Guards against false positives: intervening Space OR different partner key must NOT fire FalseTap.
    for guard_evs in [
        vec![
            (1000u32, POS_L, true),
            (1035, POS_E, true),
            (1070, POS_L, false),
            (1100, POS_E, false),
            (1200, POS_SPC, true),
            (1245, POS_SPC, false),
            (1500, POS_L, true),
            (1560, POS_E, true),
            (1630, POS_E, false),
            (1710, POS_L, false),
        ],
        vec![
            (1000u32, POS_L, true),
            (1035, POS_E, true),
            (1070, POS_L, false),
            (1100, POS_E, false),
            (1500, POS_L, true),
            (1560, POS_G, true),
            (1630, POS_G, false),
            (1710, POS_L, false),
        ],
    ] {
        let mut k = HrmKernel::new(corne_fitted_profile(), 1, 1);
        let mut cur = guard_evs[0].0;
        for &(ts, pos, pr) in &guard_evs {
            step_ticks(&mut k, cur, ts);
            cur = ts;
            k.on_key_event(pos, pr, ts);
        }
        step_ticks(&mut k, cur, cur + 350);
        assert!(
            k.repairs.iter().all(|r| r.outcome != Outcome::FalseTap),
            "intervening key or different partner must NOT false-fire FalseTap: {:?}",
            k.repairs
        );
    }
}
