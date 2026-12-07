//! Raw switch-edge JSONL loader and gap-safe trace reconstruction for offline calibration.

use std::collections::HashMap;

use crate::corne::*;
use crate::wire::{
    EDGE_FLAG_INCUMBENT_DEC, EDGE_FLAG_INCUMBENT_HOLD, EDGE_FLAG_OVERFLOW, EDGE_FLAG_PRESSED,
    RawSwitchEdge,
};

#[derive(Debug, Clone, Copy)]
pub struct PhysicalEvent {
    pub boot_epoch: u16,
    pub press_id: u32,
    pub session_id: u16,
    pub time_ms: u32,
    pub pos_id: u8,
    pub pressed: bool,
    pub host_ctx: Option<u8>,
    pub true_intent_hold: Option<bool>,
    pub intent_partner: u8,
}

#[derive(Debug, Clone)]
pub struct TraceDataset {
    pub events: Vec<PhysicalEvent>,
}

/// Physical next-press partner for each event index within the same boot epoch.
pub fn compute_physical_partners(trace: &TraceDataset) -> Vec<u8> {
    let n = trace.events.len();
    let mut out = vec![POS_OTHER; n];
    let mut next_press_pos = POS_OTHER;
    let mut next_press_boot: Option<u16> = None;
    for i in (0..n).rev() {
        let ev = &trace.events[i];
        if ev.pressed {
            if next_press_boot == Some(ev.boot_epoch) {
                out[i] = next_press_pos;
            }
            next_press_pos = ev.pos_id;
            next_press_boot = Some(ev.boot_epoch);
        }
    }
    out
}

#[derive(Debug, Clone, Default)]
pub struct EdgeAudit {
    pub total_edges: usize,
    pub boot_epochs: usize,
    pub same_epoch_reboots: usize,
    pub sequence_gaps: usize,
    pub overflow_flags: usize,
    pub synthesized_releases: usize,
    pub guarded_post_gap_edges: usize,
    pub incumbent_decisions: usize,
    pub sessions_detected: usize,
}

pub fn extract_incumbent_decisions(edges: &[RawSwitchEdge]) -> HashMap<(u16, u32), bool> {
    let mut out = HashMap::new();
    let mut latest_press_id_by_pos: HashMap<(u16, u8), u32> = HashMap::new();
    for e in edges {
        if (e.edge_flags & EDGE_FLAG_INCUMBENT_DEC) != 0 {
            let pid = if e.press_id != 0 {
                e.press_id
            } else {
                latest_press_id_by_pos
                    .get(&(e.boot_epoch, e.pos_id))
                    .copied()
                    .unwrap_or(0)
            };
            if pid != 0 {
                out.insert(
                    (e.boot_epoch, pid),
                    (e.edge_flags & EDGE_FLAG_INCUMBENT_HOLD) != 0,
                );
            }
        } else if (e.edge_flags & EDGE_FLAG_PRESSED) != 0 && e.press_id != 0 {
            latest_press_id_by_pos.insert((e.boot_epoch, e.pos_id), e.press_id);
        }
    }
    out
}

fn extract_u64_field(line: &str, key: &str) -> Option<u64> {
    let needle = format!("\"{key}\":");
    let start = line.find(&needle)? + needle.len();
    let rest = &line[start..];
    let end = rest
        .find(|c: char| !c.is_ascii_digit())
        .unwrap_or(rest.len());
    rest[..end].parse().ok()
}

pub fn parse_raw_edges_jsonl(content: &str) -> (Vec<RawSwitchEdge>, EdgeAudit) {
    let mut edges = Vec::new();
    let mut audit = EdgeAudit::default();
    let mut last_boot: Option<u16> = None;
    let mut last_seq: Option<u16> = None;

    for line in content.lines() {
        if !line.contains("\"kind\":\"edge\"") {
            continue;
        }
        let (
            Some(boot),
            Some(seq),
            Some(ts),
            Some(pid),
            Some(pos),
            Some(flags),
            Some(ctx),
            Some(arm),
        ) = (
            extract_u64_field(line, "boot"),
            extract_u64_field(line, "seq"),
            extract_u64_field(line, "ts"),
            extract_u64_field(line, "pid"),
            extract_u64_field(line, "pos"),
            extract_u64_field(line, "flags"),
            extract_u64_field(line, "ctx"),
            extract_u64_field(line, "arm"),
        )
        else {
            continue;
        };
        let boot16 = boot as u16;
        let seq16 = seq as u16;
        let flags8 = flags as u8;

        if last_boot != Some(boot16) {
            audit.boot_epochs += 1;
            last_boot = Some(boot16);
        } else if let Some(prev_seq) = last_seq
            && seq16 != prev_seq.wrapping_add(1)
        {
            audit.sequence_gaps += 1;
        }
        last_seq = Some(seq16);

        if (flags8 & EDGE_FLAG_OVERFLOW) != 0 {
            audit.overflow_flags += 1;
        }
        audit.total_edges += 1;
        edges.push(RawSwitchEdge {
            boot_epoch: boot16,
            seq_id: seq16,
            timestamp_ms: ts as u32,
            press_id: pid as u32,
            pos_id: pos as u8,
            edge_flags: flags8,
            host_ctx: ctx as u8,
            arm_id: arm as u8,
        });
    }
    (edges, audit)
}

pub fn restore_hardware_seq_order(edges: Vec<RawSwitchEdge>) -> Vec<RawSwitchEdge> {
    if edges.is_empty() {
        return edges;
    }
    let mut out = Vec::with_capacity(edges.len());
    let mut run_start = 0usize;
    while run_start < edges.len() {
        let boot = edges[run_start].boot_epoch;
        let mut run_end = run_start + 1;
        while run_end < edges.len() && edges[run_end].boot_epoch == boot {
            run_end += 1;
        }
        let slice = &edges[run_start..run_end];
        let already_ordered = slice
            .windows(2)
            .all(|w| w[1].seq_id == w[0].seq_id.wrapping_add(1));
        if already_ordered {
            out.extend_from_slice(slice);
        } else {
            let mut unwrapped: Vec<(u64, usize, RawSwitchEdge)> = Vec::with_capacity(slice.len());
            let mut wrap: u64 = 0;
            let mut prev_hi: u16 = 0;
            for (idx, &e) in slice.iter().enumerate() {
                let s = e.seq_id;
                if prev_hi > 50_000 && s < 15_000 {
                    wrap += 65_536;
                } else if prev_hi < 15_000 && s > 50_000 && wrap >= 65_536 {
                    unwrapped.push((wrap - 65_536 + s as u64, idx, e));
                    continue;
                }
                if s > prev_hi || (prev_hi > 50_000 && s < 15_000) {
                    prev_hi = s;
                }
                unwrapped.push((wrap + s as u64, idx, e));
            }
            unwrapped.sort_by_key(|&(seq, idx, _)| (seq, idx));
            for (_, _, e) in unwrapped {
                out.push(e);
            }
        }
        run_start = run_end;
    }
    out
}

/// Convert raw physical switch edges into a replayable trace, synthesizing release edges on
/// sequence gaps, overflow flags, or boot transitions so held modifiers cannot stick across drops.
pub fn edges_to_trace(edges: &[RawSwitchEdge]) -> (TraceDataset, EdgeAudit) {
    let mut events = Vec::with_capacity(edges.len() + 16);
    let mut audit = EdgeAudit::default();
    let mut down = [false; NUM_POS];
    let mut pre_gap_guard = [false; NUM_POS];
    let mut last_boot: Option<u16> = None;
    let mut synthetic_boot_bump = 0u16;
    let mut last_seq: Option<u16> = None;
    let mut last_raw_ts: Option<u32> = None;
    let mut epoch_base_raw = 0u32;
    let mut epoch_offset_ms = 0u32;
    let mut last_mapped_ms = 0u32;
    let mut session_id = 0u16;

    let synth_release_all = |down: &mut [bool; NUM_POS],
                             pre_gap_guard: &mut [bool; NUM_POS],
                             mark_guard: bool,
                             events: &mut Vec<PhysicalEvent>,
                             boot_epoch: u16,
                             session_id: u16,
                             rel_ms: u32,
                             audit: &mut EdgeAudit| {
        for (pos, is_down) in down.iter_mut().enumerate() {
            if *is_down {
                *is_down = false;
                if mark_guard {
                    pre_gap_guard[pos] = true;
                }
                audit.synthesized_releases += 1;
                events.push(PhysicalEvent {
                    boot_epoch,
                    press_id: 0,
                    session_id,
                    time_ms: rel_ms,
                    pos_id: pos as u8,
                    pressed: false,
                    host_ctx: None,
                    true_intent_hold: None,
                    intent_partner: POS_OTHER,
                });
            }
        }
    };

    for e in edges {
        audit.total_edges += 1;
        if (e.edge_flags & EDGE_FLAG_INCUMBENT_DEC) != 0 {
            audit.incumbent_decisions += 1;
            last_seq = Some(e.seq_id);
            continue;
        }
        let same_epoch_reboot = last_boot == Some(e.boot_epoch)
            && last_seq.is_some_and(|ps| e.seq_id < ps && ps.wrapping_sub(e.seq_id) < 32768)
            && last_raw_ts.is_some_and(|pt| e.timestamp_ms < pt && pt - e.timestamp_ms > 500);
        if same_epoch_reboot {
            audit.same_epoch_reboots += 1;
            synthetic_boot_bump = synthetic_boot_bump.wrapping_add(1);
        }
        let eff_boot = e.boot_epoch.wrapping_add(synthetic_boot_bump);
        let is_boot_change = last_boot != Some(e.boot_epoch) || same_epoch_reboot;
        let is_seq_gap =
            !is_boot_change && last_seq.is_some_and(|prev| e.seq_id != prev.wrapping_add(1));
        let is_overflow = (e.edge_flags & EDGE_FLAG_OVERFLOW) != 0;

        if is_boot_change {
            if let Some(prev_boot) = last_boot {
                let prev_eff = prev_boot.wrapping_add(if same_epoch_reboot {
                    synthetic_boot_bump.wrapping_sub(1)
                } else {
                    synthetic_boot_bump
                });
                synth_release_all(
                    &mut down,
                    &mut pre_gap_guard,
                    false,
                    &mut events,
                    prev_eff,
                    session_id,
                    last_mapped_ms.saturating_add(5),
                    &mut audit,
                );
                pre_gap_guard = [false; NUM_POS];
                epoch_offset_ms = last_mapped_ms.saturating_add(2500);
                session_id = session_id.saturating_add(1);
            }
            audit.boot_epochs += 1;
            epoch_base_raw = e.timestamp_ms;
            last_boot = Some(e.boot_epoch);
        } else if is_seq_gap || is_overflow {
            if is_seq_gap {
                audit.sequence_gaps += 1;
            }
            if is_overflow {
                audit.overflow_flags += 1;
            }
            synth_release_all(
                &mut down,
                &mut pre_gap_guard,
                true,
                &mut events,
                eff_boot,
                session_id,
                last_mapped_ms.saturating_add(5),
                &mut audit,
            );
            session_id = session_id.saturating_add(1);
        }
        last_seq = Some(e.seq_id);
        last_raw_ts = Some(e.timestamp_ms);

        let rel = e.timestamp_ms.wrapping_sub(epoch_base_raw);
        let mapped_ms = epoch_offset_ms.saturating_add(rel).max(last_mapped_ms);
        if !events.is_empty() && mapped_ms.saturating_sub(last_mapped_ms) >= 5000 {
            session_id = session_id.saturating_add(1);
            pre_gap_guard = [false; NUM_POS];
        }
        last_mapped_ms = mapped_ms;

        let pos = (e.pos_id as usize).min(NUM_POS - 1);
        let pressed = (e.edge_flags & EDGE_FLAG_PRESSED) != 0;
        if pre_gap_guard[pos] {
            if !pressed {
                pre_gap_guard[pos] = false;
                continue;
            }
            pre_gap_guard[pos] = false;
        }
        if pre_gap_guard.iter().any(|&g| g) {
            audit.guarded_post_gap_edges += 1;
        }
        if pressed {
            down[pos] = true;
        } else {
            if !down[pos] {
                continue;
            }
            down[pos] = false;
        }

        events.push(PhysicalEvent {
            boot_epoch: eff_boot,
            press_id: e.press_id,
            session_id,
            time_ms: mapped_ms,
            pos_id: e.pos_id,
            pressed,
            host_ctx: Some(e.host_ctx),
            true_intent_hold: None,
            intent_partner: POS_OTHER,
        });
    }
    audit.sessions_detected = if events.is_empty() {
        0
    } else {
        session_id as usize + 1
    };
    (TraceDataset { events }, audit)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kernel::{HrmKernel, HrmParams};
    use crate::report::{CorneReportRenderer, HidKey};

    #[test]
    fn gap_recovery_prevents_stuck_modifiers_after_dropped_release() {
        let log = "\
{\"kind\":\"edge\",\"boot\":1,\"seq\":1,\"ts\":1000,\"pid\":1,\"pos\":18,\"flags\":1,\"ctx\":0,\"arm\":0}
{\"kind\":\"edge\",\"boot\":1,\"seq\":3,\"ts\":9000,\"pid\":2,\"pos\":4,\"flags\":1,\"ctx\":0,\"arm\":0}
{\"kind\":\"edge\",\"boot\":1,\"seq\":4,\"ts\":9070,\"pid\":0,\"pos\":4,\"flags\":0,\"ctx\":0,\"arm\":0}
{\"kind\":\"edge\",\"boot\":1,\"seq\":5,\"ts\":9200,\"pid\":3,\"pos\":19,\"flags\":1,\"ctx\":0,\"arm\":0}
{\"kind\":\"edge\",\"boot\":1,\"seq\":6,\"ts\":9260,\"pid\":0,\"pos\":19,\"flags\":0,\"ctx\":0,\"arm\":0}
{\"kind\":\"edge\",\"boot\":2,\"seq\":1,\"ts\":50,\"pid\":1,\"pos\":5,\"flags\":1,\"ctx\":0,\"arm\":0}
{\"kind\":\"edge\",\"boot\":2,\"seq\":2,\"ts\":100,\"pid\":0,\"pos\":5,\"flags\":0,\"ctx\":0,\"arm\":0}
";
        let (edges, parse_audit) = parse_raw_edges_jsonl(log);
        assert_eq!(edges.len(), 7);
        assert_eq!(parse_audit.boot_epochs, 2);
        assert_eq!(parse_audit.sequence_gaps, 1);

        let (trace, replay_audit) = edges_to_trace(&edges);
        assert_eq!(replay_audit.synthesized_releases, 1);
        assert!(replay_audit.sessions_detected >= 3);

        let mut kern = HrmKernel::new(HrmParams::corne_default(), 1, 0);
        let mut renderer = CorneReportRenderer::new();
        for ev in &trace.events {
            if let Some(ctx) = ev.host_ctx {
                kern.set_host_context(ctx, ev.time_ms);
            }
            kern.on_key_event_with_pid(ev.pos_id, ev.pressed, ev.time_ms, ev.press_id);
            for emit in &kern.emits {
                renderer.apply(emit);
            }
            kern.clear_outputs();
        }
        for stroke in &renderer.strokes {
            if matches!(stroke.key, HidKey::Letter(POS_E) | HidKey::Letter(POS_T)) {
                assert_eq!(stroke.mods, 0);
            }
        }
    }
}
