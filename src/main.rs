//! Offline CLI utility for inspecting DP tables, calibrating parameter profiles from JSONL
//! switch-edge captures, and exporting C99 headers or binary `.params` files.

use std::env;
use std::fs;
use std::path::PathBuf;
use std::process;

use hrm_kernel::dp_policy::{
    DEFAULT_DP_LATENCY_COST, DP_CLASS_SPECS, GenerativeModel, solve_multiphase_bellman_from_model,
};
use hrm_kernel::fitted::{apply_laptop_overrides, corne_fitted_profile, laptop_default_profile};
use hrm_kernel::kernel::HrmParams;
use hrm_kernel::smoother::personalize_params_from_unlabelled;
use hrm_kernel::stage0::{
    edges_to_trace, extract_incumbent_decisions, parse_raw_edges_jsonl, restore_hardware_seq_order,
};
use hrm_kernel::stats::MisfireStats;

fn cmd_dp_check() {
    let gm = GenerativeModel::corne_default();
    println!(
        "Bellman DP stopping tables (dt=20ms, c_lat={:.3})",
        DEFAULT_DP_LATENCY_COST
    );
    for &(name, finger, l_ht, l_th) in &DP_CLASS_SPECS {
        let sol =
            solve_multiphase_bellman_from_model(&gm, finger, l_ht, l_th, DEFAULT_DP_LATENCY_COST);
        println!(
            "  {name} | theta*={:+.2} | regret={:.5} | lone_hold={:?}",
            sol.theta_star_nats,
            sol.forward_policy_regret,
            &sol.hold_margin_lut_q4[0][..8],
        );
    }
}

fn cmd_calibrate(edges_path: &PathBuf, out_header: Option<&PathBuf>, out_params: Option<&PathBuf>) {
    let raw = fs::read_to_string(edges_path).unwrap_or_else(|e| {
        eprintln!("failed to read {}: {e}", edges_path.display());
        process::exit(1);
    });
    let (parsed, _) = parse_raw_edges_jsonl(&raw);
    let ordered = restore_hardware_seq_order(parsed);
    let inc = extract_incumbent_decisions(&ordered);
    let (trace, audit) = edges_to_trace(&ordered);
    if trace.events.is_empty() {
        eprintln!("no valid switch edges found in {}", edges_path.display());
        process::exit(1);
    }
    let gm0 = GenerativeModel::corne_default();
    let p0 = HrmParams::corne_default();
    let inc_ref = if inc.is_empty() { None } else { Some(&inc) };
    let fitted = personalize_params_from_unlabelled(&trace, &gm0, &p0, inc_ref, 10);
    println!(
        "calibrated {} edges across {} boots ({} sessions) -> param_hash=0x{:08X} (iters={}, sharp={:.1}%)",
        audit.total_edges,
        audit.boot_epochs,
        audit.sessions_detected,
        fitted.params.param_hash,
        fitted.iterations,
        fitted.sharp_fraction * 100.0,
    );
    if let Some(hdr_path) = out_header {
        fs::write(hdr_path, fitted.params.to_c_header()).unwrap_or_else(|e| {
            eprintln!("failed to write {}: {e}", hdr_path.display());
            process::exit(1);
        });
        println!("wrote C header to {}", hdr_path.display());
    }
    if let Some(bin_path) = out_params {
        let mut lp = fitted.params.clone();
        apply_laptop_overrides(&mut lp);
        fs::write(bin_path, lp.to_bytes()).unwrap_or_else(|e| {
            eprintln!("failed to write {}: {e}", bin_path.display());
            process::exit(1);
        });
        println!(
            "wrote binary laptop params (param_hash=0x{:08X}) to {}",
            lp.param_hash,
            bin_path.display()
        );
    }
}

fn select_profile(name: &str) -> HrmParams {
    match name {
        "default" => HrmParams::corne_default(),
        "corne" => corne_fitted_profile(),
        "laptop" => laptop_default_profile(),
        other => {
            eprintln!("unknown profile '{other}' (expected default, corne, or laptop)");
            process::exit(1);
        }
    }
}

fn arg_val(args: &[String], flag: &str) -> Option<String> {
    args.iter()
        .position(|a| a == flag)
        .and_then(|i| args.get(i + 1))
        .cloned()
}

fn main() {
    let args: Vec<String> = env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        Some("dp-check") => cmd_dp_check(),
        Some("calibrate") => {
            let Some(inp) = args.get(1) else {
                eprintln!(
                    "usage: hrm-kernel calibrate <edges.jsonl> [--out-header <file.h>] [--out-params <file.params>]"
                );
                process::exit(1);
            };
            let out_h = arg_val(&args, "--out-header").map(PathBuf::from);
            let out_p = arg_val(&args, "--out-params").map(PathBuf::from);
            cmd_calibrate(&PathBuf::from(inp), out_h.as_ref(), out_p.as_ref());
        }
        Some("export-header") => {
            let prof = arg_val(&args, "--profile").unwrap_or_else(|| "corne".to_string());
            let hdr = select_profile(&prof).to_c_header();
            if let Some(out) = arg_val(&args, "--out") {
                fs::write(&out, hdr).expect("failed to write C header");
            } else {
                print!("{hdr}");
            }
        }
        Some("export-params") => {
            let prof = arg_val(&args, "--profile").unwrap_or_else(|| "laptop".to_string());
            let Some(out) = arg_val(&args, "--out") else {
                eprintln!(
                    "usage: hrm-kernel export-params [--profile default|corne|laptop] --out <file.params>"
                );
                process::exit(1);
            };
            let bytes = select_profile(&prof).to_bytes();
            fs::write(&out, bytes).expect("failed to write binary params");
        }
        Some("stats") => {
            let Some(inp) = args.get(1) else {
                eprintln!("usage: hrm-kernel stats <stats.json>");
                process::exit(1);
            };
            let raw = fs::read_to_string(inp).unwrap_or_else(|e| {
                eprintln!("failed to read {inp}: {e}");
                process::exit(1);
            });
            let stats = MisfireStats::from_json(&raw).unwrap_or_else(|e| {
                eprintln!("invalid stats JSON {inp}: {e}");
                process::exit(1);
            });
            print!("{}", stats.format_report());
        }
        _ => {
            eprintln!(
                "usage: hrm-kernel <dp-check | calibrate <edges.jsonl> [...] | export-header [...] | export-params [...] | stats <stats.json>>"
            );
            process::exit(1);
        }
    }
}
