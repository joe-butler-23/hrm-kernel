//! Schedule-independent Linux laptop keyboard mapper (`evdev` keycodes -> `HrmKernel` -> `WireOp`).
//!
//! Core CS & Formal Invariants:
//!   1. **Single Unified Pipeline:** EVERY physical key (mapped AND unmapped) carries a unique
//!      monotonic `press_id` through `HrmKernel` (`evdev_to_pos(code).unwrap_or(POS_OTHER)`).
//!      Physical press order is strictly preserved on the wire (`Ctrl+Alt+T`, `k!e`, `Ctrl+E`
//!      can never reorder) and every physical edge produces exact 1-to-1 `RawEdge` telemetry.
//!   2. **Pure Event-Time Determinism (`advance_clock`):** before applying any hardware event at
//!      timestamp `T`, every scheduled deadline `<= T` is executed at its exact causal timestamp.
//!      Decisions and wire output are provably invariant to OS timer jitter.
//!   3. **Pure Bitset Projection `Φ(bindings, nav_gui) -> KeyBits([u64; 12])`:**
//!      Zero mutable reference/suppression/source counters! Every wire transition is a 12-word
//!      XOR diff emitted in strict safe order: Phase 1 releases + `SYN`, Phase 2 modifier presses
//!      + `SYN`, Phase 3 key presses + `SYN`.
//!   4. **Zero-Stuck-Key Press-Time Ownership:** every active physical press owns one entry in
//!      `bindings: [Option<ActiveBinding>; 32]` keyed by `press_id`; release always tears down
//!      that exact entry and re-projects `Φ`.
//!   5. **Intentional `nav` layer note:** matches `laptop-keyboard.kbd` 1-for-1 PLUS Corne
//!      Layer-4 instant `0 ms` `D`/`F`/`;` (`LCtrl`/`LSft`/`LAlt`) modifiers while `A` is held
//!      (enabling instant `A+F+H` Shift+Left selection and `A+D+H` Ctrl+Left word jumps).

use crate::corne::*;
use crate::kernel::{EmitEvent, EmitKind, HrmKernel, HrmParams, MAX_EMIT_EVENTS, elapsed_u32};
use crate::stats::{MisfireStats, NEAR_BOUNDARY_MARGIN_Q8};
use crate::wire::{HID_PACKET_SIZE, HidMessage, TelemetryDecision, encode_packet};

pub const KEY_MAX_COUNT: usize = 768; // Linux KEY_MAX = 767 (0x2ff)
pub const MAX_ACTIVE_BINDINGS: usize = 32;
pub const MAX_WIRE_OPS: usize = 256;
pub const SLASH_DANCE_MS: u32 = 200;
pub const CAPS_WORD_IDLE_MS: u32 = 5000;

/// Exact Linux `<linux/input-event-codes.h>` keycodes (verified against kernel headers in `verify.sh`).
pub mod evkey {
    pub const KEY_ESC: u16 = 1;
    pub const KEY_1: u16 = 2;
    pub const KEY_2: u16 = 3;
    pub const KEY_3: u16 = 4;
    pub const KEY_4: u16 = 5;
    pub const KEY_5: u16 = 6;
    pub const KEY_6: u16 = 7;
    pub const KEY_7: u16 = 8;
    pub const KEY_8: u16 = 9;
    pub const KEY_9: u16 = 10;
    pub const KEY_0: u16 = 11;
    pub const KEY_MINUS: u16 = 12;
    pub const KEY_EQUAL: u16 = 13;
    pub const KEY_BACKSPACE: u16 = 14;
    pub const KEY_TAB: u16 = 15;
    pub const KEY_Q: u16 = 16;
    pub const KEY_W: u16 = 17;
    pub const KEY_E: u16 = 18;
    pub const KEY_R: u16 = 19;
    pub const KEY_T: u16 = 20;
    pub const KEY_Y: u16 = 21;
    pub const KEY_U: u16 = 22;
    pub const KEY_I: u16 = 23;
    pub const KEY_O: u16 = 24;
    pub const KEY_P: u16 = 25;
    pub const KEY_LEFTBRACE: u16 = 26;
    pub const KEY_RIGHTBRACE: u16 = 27;
    pub const KEY_ENTER: u16 = 28;
    pub const KEY_LEFTCTRL: u16 = 29;
    pub const KEY_A: u16 = 30;
    pub const KEY_S: u16 = 31;
    pub const KEY_D: u16 = 32;
    pub const KEY_F: u16 = 33;
    pub const KEY_G: u16 = 34;
    pub const KEY_H: u16 = 35;
    pub const KEY_J: u16 = 36;
    pub const KEY_K: u16 = 37;
    pub const KEY_L: u16 = 38;
    pub const KEY_SEMICOLON: u16 = 39;
    pub const KEY_APOSTROPHE: u16 = 40;
    pub const KEY_GRAVE: u16 = 41;
    pub const KEY_LEFTSHIFT: u16 = 42;
    pub const KEY_BACKSLASH: u16 = 43;
    pub const KEY_Z: u16 = 44;
    pub const KEY_X: u16 = 45;
    pub const KEY_C: u16 = 46;
    pub const KEY_V: u16 = 47;
    pub const KEY_B: u16 = 48;
    pub const KEY_N: u16 = 49;
    pub const KEY_M: u16 = 50;
    pub const KEY_COMMA: u16 = 51;
    pub const KEY_DOT: u16 = 52;
    pub const KEY_SLASH: u16 = 53;
    pub const KEY_RIGHTSHIFT: u16 = 54;
    pub const KEY_LEFTALT: u16 = 56;
    pub const KEY_SPACE: u16 = 57;
    pub const KEY_102ND: u16 = 86;
    pub const KEY_RIGHTCTRL: u16 = 97;
    pub const KEY_RIGHTALT: u16 = 100;
    pub const KEY_UP: u16 = 103;
    pub const KEY_PAGEUP: u16 = 104;
    pub const KEY_LEFT: u16 = 105;
    pub const KEY_RIGHT: u16 = 106;
    pub const KEY_DOWN: u16 = 108;
    pub const KEY_PAGEDOWN: u16 = 109;
    pub const KEY_DELETE: u16 = 111;
    pub const KEY_LEFTMETA: u16 = 125;
    pub const KEY_RIGHTMETA: u16 = 126;

    pub const ALL_STANDARD_MODS: [u16; 8] = [
        KEY_LEFTSHIFT,
        KEY_RIGHTSHIFT,
        KEY_LEFTCTRL,
        KEY_RIGHTCTRL,
        KEY_LEFTALT,
        KEY_RIGHTALT,
        KEY_LEFTMETA,
        KEY_RIGHTMETA,
    ];

    /// Extra synthesized output keys that `uinput` MUST advertise beyond the physical i8042 bitmap.
    pub const REQUIRED_SYNTH_KEYS: [u16; 18] = [
        KEY_9,
        KEY_0,
        KEY_LEFTCTRL,
        KEY_RIGHTCTRL,
        KEY_LEFTSHIFT,
        KEY_RIGHTSHIFT,
        KEY_LEFTALT,
        KEY_LEFTMETA,
        KEY_RIGHTMETA,
        KEY_TAB,
        KEY_DELETE,
        KEY_LEFT,
        KEY_RIGHT,
        KEY_UP,
        KEY_DOWN,
        KEY_PAGEUP,
        KEY_PAGEDOWN,
        KEY_102ND,
    ];

    #[inline]
    pub const fn is_digit(code: u16) -> bool {
        code >= KEY_1 && code <= KEY_0
    }

    #[inline]
    pub const fn is_alpha(code: u16) -> bool {
        matches!(code, KEY_Q..=KEY_P | KEY_A..=KEY_L | KEY_Z..=KEY_M)
    }

    #[inline]
    pub const fn is_caps_word_shifted(code: u16) -> bool {
        is_alpha(code) || code == KEY_MINUS
    }

    #[inline]
    pub const fn is_caps_word_continue(code: u16) -> bool {
        is_digit(code)
            || matches!(
                code,
                KEY_BACKSPACE | KEY_DELETE | KEY_LEFTSHIFT | KEY_RIGHTSHIFT
            )
    }

    #[inline]
    pub const fn is_nonshift_mod(code: u16) -> bool {
        matches!(
            code,
            KEY_LEFTCTRL | KEY_RIGHTCTRL | KEY_LEFTALT | KEY_LEFTMETA | KEY_RIGHTMETA
        )
    }
}

/// 96-byte (768-bit) L1-cache-resident keycode bitset covering Linux `0..=KEY_MAX (767)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct KeyBits([u64; 12]);

impl KeyBits {
    pub const ZERO: Self = Self([0; 12]);

    pub const STANDARD_MODS: Self = Self::from_slice(&evkey::ALL_STANDARD_MODS);

    pub const fn from_slice(codes: &[u16]) -> Self {
        let mut words = [0u64; 12];
        let mut i = 0;
        while i < codes.len() {
            let c = codes[i] as usize;
            if c < KEY_MAX_COUNT {
                words[c >> 6] |= 1u64 << (c & 63);
            }
            i += 1;
        }
        Self(words)
    }

    #[inline]
    pub fn from_evdev_bitmap(bits: &[u8; 96]) -> Self {
        let mut words = [0u64; 12];
        for (i, w) in words.iter_mut().enumerate() {
            let off = i * 8;
            *w = u64::from_le_bytes([
                bits[off],
                bits[off + 1],
                bits[off + 2],
                bits[off + 3],
                bits[off + 4],
                bits[off + 5],
                bits[off + 6],
                bits[off + 7],
            ]);
        }
        Self(words)
    }

    #[inline]
    pub fn set(&mut self, code: u16) {
        let idx = code as usize;
        if idx < KEY_MAX_COUNT {
            self.0[idx >> 6] |= 1u64 << (idx & 63);
        }
    }

    #[inline]
    pub fn clear(&mut self, code: u16) {
        let idx = code as usize;
        if idx < KEY_MAX_COUNT {
            self.0[idx >> 6] &= !(1u64 << (idx & 63));
        }
    }

    #[inline]
    pub fn with(mut self, code: u16) -> Self {
        self.set(code);
        self
    }

    #[inline]
    pub fn without(mut self, code: u16) -> Self {
        self.clear(code);
        self
    }

    #[inline]
    pub const fn get(&self, code: u16) -> bool {
        let idx = code as usize;
        idx < KEY_MAX_COUNT && ((self.0[idx >> 6] >> (idx & 63)) & 1) != 0
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.0.iter().all(|&w| w == 0)
    }

    #[inline]
    pub fn and(&self, other: &Self) -> Self {
        Self(std::array::from_fn(|i| self.0[i] & other.0[i]))
    }

    #[inline]
    pub fn and_not(&self, other: &Self) -> Self {
        Self(std::array::from_fn(|i| self.0[i] & !other.0[i]))
    }

    #[inline]
    pub fn for_each_bit(&self, mut f: impl FnMut(u16)) {
        for (wi, &word) in self.0.iter().enumerate() {
            let mut w = word;
            let base = (wi * 64) as u16;
            while w != 0 {
                let tz = w.trailing_zeros() as u16;
                f(base + tz);
                w &= w - 1;
            }
        }
    }
}

/// Map a UK ISO laptop Linux `evdev` keycode onto `HrmKernel`'s `pos_id` (or `None` if unmapped).
#[inline]
pub const fn evdev_to_pos(code: u16) -> Option<u8> {
    use evkey::*;
    match code {
        KEY_A => Some(POS_A),
        KEY_B => Some(POS_B),
        KEY_C => Some(POS_C),
        KEY_D => Some(POS_D),
        KEY_E => Some(POS_E),
        KEY_F => Some(POS_F),
        KEY_G => Some(POS_G),
        KEY_H => Some(POS_H),
        KEY_I => Some(POS_I),
        KEY_J => Some(POS_J),
        KEY_K => Some(POS_K),
        KEY_L => Some(POS_L),
        KEY_M => Some(POS_M),
        KEY_N => Some(POS_N),
        KEY_O => Some(POS_O),
        KEY_P => Some(POS_P),
        KEY_Q => Some(POS_Q),
        KEY_R => Some(POS_R),
        KEY_S => Some(POS_S),
        KEY_T => Some(POS_T),
        KEY_U => Some(POS_U),
        KEY_V => Some(POS_V),
        KEY_W => Some(POS_W),
        KEY_X => Some(POS_X),
        KEY_Y => Some(POS_Y),
        KEY_Z => Some(POS_Z),
        KEY_SPACE => Some(POS_SPC),
        KEY_ENTER => Some(POS_R_ENT),
        KEY_BACKSPACE => Some(POS_BSPC),
        KEY_TAB => Some(POS_TAB),
        KEY_ESC => Some(POS_ESC),
        KEY_SEMICOLON => Some(POS_SCLN),
        KEY_APOSTROPHE => Some(POS_QUOT),
        KEY_COMMA => Some(POS_COMM),
        KEY_DOT => Some(POS_DOT),
        KEY_SLASH => Some(POS_SLSH),
        KEY_LEFTSHIFT => Some(POS_LSFT),
        _ => None,
    }
}

/// Inverse mapping from `HrmKernel` `pos_id` back to Linux `evdev` keycode.
#[inline]
pub const fn pos_to_evdev(pos_id: u8) -> Option<u16> {
    use evkey::*;
    match pos_id {
        POS_A => Some(KEY_A),
        POS_B => Some(KEY_B),
        POS_C => Some(KEY_C),
        POS_D => Some(KEY_D),
        POS_E => Some(KEY_E),
        POS_F => Some(KEY_F),
        POS_G => Some(KEY_G),
        POS_H => Some(KEY_H),
        POS_I => Some(KEY_I),
        POS_J => Some(KEY_J),
        POS_K => Some(KEY_K),
        POS_L => Some(KEY_L),
        POS_M => Some(KEY_M),
        POS_N => Some(KEY_N),
        POS_O => Some(KEY_O),
        POS_P => Some(KEY_P),
        POS_Q => Some(KEY_Q),
        POS_R => Some(KEY_R),
        POS_S => Some(KEY_S),
        POS_T => Some(KEY_T),
        POS_U => Some(KEY_U),
        POS_V => Some(KEY_V),
        POS_W => Some(KEY_W),
        POS_X => Some(KEY_X),
        POS_Y => Some(KEY_Y),
        POS_Z => Some(KEY_Z),
        POS_SPC => Some(KEY_SPACE),
        POS_L_ENT | POS_R_ENT => Some(KEY_ENTER),
        POS_BSPC => Some(KEY_BACKSPACE),
        POS_TAB => Some(KEY_TAB),
        POS_ESC => Some(KEY_ESC),
        POS_SCLN => Some(KEY_SEMICOLON),
        POS_QUOT => Some(KEY_APOSTROPHE),
        POS_COMM => Some(KEY_COMMA),
        POS_DOT => Some(KEY_DOT),
        POS_SLSH => Some(KEY_SLASH),
        POS_LSFT => Some(KEY_LEFTSHIFT),
        _ => None,
    }
}

/// Map an external physical modifier `evdev` keycode to its canonical `HoldAction`.
#[inline]
pub const fn evdev_ext_mod_action(code: u16) -> HoldAction {
    use evkey::*;
    match code {
        KEY_LEFTSHIFT => HoldAction::LSft,
        KEY_RIGHTSHIFT => HoldAction::RSft,
        KEY_LEFTCTRL => HoldAction::LCtl,
        KEY_RIGHTCTRL => HoldAction::RCtl,
        KEY_LEFTALT | KEY_RIGHTALT => HoldAction::LAlt,
        KEY_LEFTMETA | KEY_RIGHTMETA => HoldAction::RGui,
        _ => HoldAction::None,
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WireOp {
    Key { code: u16, pressed: bool },
    Syn,
}

/// Fixed-capacity stack buffer for wire operations (zero heap allocation on hot path).
#[derive(Debug, Clone)]
pub struct WireOut {
    ops: [WireOp; MAX_WIRE_OPS],
    len: usize,
    pub overflow_drops: u32,
}

impl Default for WireOut {
    fn default() -> Self {
        Self::new()
    }
}

impl WireOut {
    pub const fn new() -> Self {
        Self {
            ops: [WireOp::Syn; MAX_WIRE_OPS],
            len: 0,
            overflow_drops: 0,
        }
    }

    #[inline]
    pub fn clear(&mut self) {
        self.len = 0;
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.len
    }

    #[inline]
    pub fn as_slice(&self) -> &[WireOp] {
        &self.ops[..self.len]
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline]
    pub fn push_key(&mut self, code: u16, pressed: bool) {
        if self.len < MAX_WIRE_OPS {
            self.ops[self.len] = WireOp::Key { code, pressed };
            self.len += 1;
        } else {
            self.overflow_drops = self.overflow_drops.wrapping_add(1);
        }
    }

    #[inline]
    pub fn push_syn(&mut self) {
        if self.len == 0 || matches!(self.ops[self.len - 1], WireOp::Syn) {
            return;
        }
        if self.len < MAX_WIRE_OPS {
            self.ops[self.len] = WireOp::Syn;
            self.len += 1;
        } else {
            self.overflow_drops = self.overflow_drops.wrapping_add(1);
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BindingEffect {
    Key(u16),
    LeftShift { from_hrm: bool },
    RightShift,
    ShiftOverrideDel,
    UnmodKey(u16),
    CapsWordShifted { code: u16, shift_held: bool },
    NavA,
    NavS,
}

#[derive(Debug, Clone, Copy)]
struct ActiveBinding {
    press_id: u32,
    effect: BindingEffect,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SlashDanceState {
    Idle,
    FirstDown { press_id: u32, deadline_ms: u32 },
    WaitingSecond { deadline_ms: u32 },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LastShiftKind {
    None,
    Left,
    Right,
}

#[derive(Debug, Clone, Copy, Default)]
struct NavGuiFlags {
    chorded: bool,
    gui_active: bool,
}

/// Complete deterministic, schedule-independent laptop keyboard mapper wrapping `HrmKernel`.
///
/// Single-source-of-truth invariant:
///   `wire_down == compute_desired_bits()` holds at the boundary of EVERY public method.
#[derive(Debug, Clone)]
pub struct LaptopMapper {
    pub kernel: HrmKernel,
    phys_down: KeyBits,
    phys_pid: [u32; KEY_MAX_COUNT],
    next_pid: u32,
    wire_down: KeyBits,
    bindings: [Option<ActiveBinding>; MAX_ACTIVE_BINDINGS],
    unmapped_pids: [Option<(u32, u16)>; MAX_ACTIVE_BINDINGS],
    nav_s_intercept_pid: u32,
    nav: NavGuiFlags,
    last_shift: LastShiftKind,
    caps_word_active: bool,
    caps_word_deadline_ms: u32,
    slash_dance: SlashDanceState,
    has_clock: bool,
    last_clock_ms: u32,
    recent_pid_codes: [(u32, u16); 64],
    recent_pid_head: usize,
    recent_decisions: [Option<(TelemetryDecision, u16)>; 16],
    recent_dec_head: usize,
    stats: MisfireStats,
    stats_dirty: bool,
    telem_buf: Vec<[u8; HID_PACKET_SIZE]>,
    pub boot_epoch: u16,
}

impl LaptopMapper {
    pub fn new(params: HrmParams, boot_epoch: u16, arm_id: u8) -> Self {
        let param_hash = params.param_hash;
        Self {
            kernel: HrmKernel::new(params, boot_epoch, arm_id),
            phys_down: KeyBits::ZERO,
            phys_pid: [0; KEY_MAX_COUNT],
            next_pid: 1,
            wire_down: KeyBits::ZERO,
            bindings: [None; MAX_ACTIVE_BINDINGS],
            unmapped_pids: [None; MAX_ACTIVE_BINDINGS],
            nav_s_intercept_pid: 0,
            nav: NavGuiFlags::default(),
            last_shift: LastShiftKind::None,
            caps_word_active: false,
            caps_word_deadline_ms: 0,
            slash_dance: SlashDanceState::Idle,
            has_clock: false,
            last_clock_ms: 0,
            recent_pid_codes: [(0, 0); 64],
            recent_pid_head: 0,
            recent_decisions: [None; 16],
            recent_dec_head: 0,
            stats: MisfireStats::new(param_hash),
            stats_dirty: false,
            telem_buf: Vec::with_capacity(128),
            boot_epoch,
        }
    }

    #[inline]
    fn alloc_pid(&mut self) -> u32 {
        let p = self.next_pid;
        self.next_pid = self.next_pid.wrapping_add(1);
        if self.next_pid == 0 {
            self.next_pid = 1;
        }
        p
    }

    #[inline]
    pub fn param_hash(&self) -> u32 {
        self.kernel.params.param_hash
    }

    #[inline]
    pub fn update_params(&mut self, params: HrmParams) {
        self.kernel.update_params(params);
        let new_hash = self.kernel.params.param_hash;
        if self.stats.param_hash != new_hash {
            self.stats.roll_for_new_params(new_hash);
            self.stats_dirty = true;
        }
    }

    #[inline]
    pub fn stats(&self) -> &MisfireStats {
        &self.stats
    }

    #[inline]
    pub fn stats_dirty(&self) -> bool {
        self.stats_dirty
    }

    #[inline]
    pub fn clear_stats_dirty(&mut self) {
        self.stats_dirty = false;
    }

    pub fn load_persisted_stats(&mut self, loaded: Option<MisfireStats>) {
        self.stats = MisfireStats::roll_or_resume(loaded, self.kernel.params.param_hash);
        self.stats_dirty = true;
    }

    #[inline]
    pub fn set_host_context(&mut self, ctx_byte: u8, now_ms: u32, out: &mut WireOut) {
        self.advance_clock(now_ms, out);
        self.kernel.set_host_context(ctx_byte, now_ms);
    }

    #[inline]
    pub fn is_wire_down(&self, code: u16) -> bool {
        self.wire_down.get(code)
    }

    #[inline]
    pub fn wire_bits(&self) -> KeyBits {
        self.wire_down
    }

    #[inline]
    pub fn is_caps_word_active(&self) -> bool {
        self.caps_word_active
    }

    #[inline]
    pub fn is_nav_active(&self) -> bool {
        self.has_binding_effect(|e| matches!(e, BindingEffect::NavA))
    }

    #[inline]
    pub fn is_nav_chorded(&self) -> bool {
        self.is_nav_active() && self.has_binding_effect(|e| matches!(e, BindingEffect::NavS))
    }

    #[inline]
    pub fn is_gui_chord_guarded(&self) -> bool {
        self.nav.chorded
    }

    #[inline]
    pub fn active_binding_count(&self) -> usize {
        self.bindings.iter().filter(|b| b.is_some()).count()
    }

    /// Formal self-check verifying the projection invariant `wire_down == Φ(state)`.
    pub fn check_invariant(&self) -> bool {
        self.wire_down == self.compute_desired_bits()
    }

    /// Physical panic-exit chord check (`LCtrl + LAlt + Backspace`) on raw `phys_down`.
    #[inline]
    pub fn is_panic_chord_held(&self) -> bool {
        self.phys_down.get(evkey::KEY_LEFTCTRL)
            && self.phys_down.get(evkey::KEY_LEFTALT)
            && self.phys_down.get(evkey::KEY_BACKSPACE)
    }

    /// Minimum remaining milliseconds until the next timed transition (`None` = idle, `Some(0)` = overdue).
    pub fn next_deadline_ms(&self, now_ms: u32) -> Option<u32> {
        self.next_deadline_ms_bounded(now_ms, u32::MAX)
    }

    fn next_deadline_ms_bounded(&self, now_ms: u32, max_lookahead: u32) -> Option<u32> {
        let mut best = self
            .kernel
            .next_housekeeping_ms_bounded(now_ms, max_lookahead);
        let mut consider = |deadline_ms: u32| {
            let rem = if elapsed_u32(now_ms, deadline_ms) > 0 || now_ms == deadline_ms {
                0
            } else {
                elapsed_u32(deadline_ms, now_ms)
            };
            best = Some(match best {
                Some(cur) => cur.min(rem),
                None => rem,
            });
        };
        match self.slash_dance {
            SlashDanceState::FirstDown { deadline_ms, .. }
            | SlashDanceState::WaitingSecond { deadline_ms } => consider(deadline_ms),
            SlashDanceState::Idle => {}
        }
        if self.caps_word_active {
            consider(self.caps_word_deadline_ms);
        }
        best
    }

    /// Pure event-time catch-up: execute every deadline `<= target_ms` at its exact causal timestamp.
    fn advance_clock(&mut self, target_ms: u32, out: &mut WireOut) {
        if !self.has_clock {
            self.last_clock_ms = target_ms;
            self.has_clock = true;
            return;
        }
        // Bounded to 2000 iterations (>>300ms DP horizon) so even huge jumps remain O(1).
        for _ in 0..2000 {
            let gap = elapsed_u32(target_ms, self.last_clock_ms);
            let Some(rem) = self.next_deadline_ms_bounded(self.last_clock_ms, gap) else {
                break;
            };
            let step = rem.max(1);
            let can_fire = rem == 0 || step <= gap;
            if !can_fire {
                break;
            }
            let tick_t = if rem == 0 {
                self.last_clock_ms
            } else {
                self.last_clock_ms.wrapping_add(step)
            };
            self.last_clock_ms = tick_t;
            self.step_tick_internal(tick_t, out);
            if rem == 0 && gap == 0 {
                break;
            }
        }
        if elapsed_u32(target_ms, self.last_clock_ms) > 0 {
            self.last_clock_ms = target_ms;
        }
    }

    // --- Pure state queries derived from `bindings` ---

    #[inline]
    fn has_binding_effect(&self, pred: impl Fn(BindingEffect) -> bool) -> bool {
        self.bindings
            .iter()
            .any(|slot| slot.is_some_and(|b| pred(b.effect)))
    }

    #[inline]
    fn has_lshift(&self) -> bool {
        self.has_binding_effect(|e| matches!(e, BindingEffect::LeftShift { .. }))
    }

    #[inline]
    fn is_sole_hrm_f_shift(&self) -> bool {
        !self.is_nav_active()
            && self.has_binding_effect(|e| matches!(e, BindingEffect::LeftShift { from_hrm: true }))
            && !self
                .has_binding_effect(|e| matches!(e, BindingEffect::LeftShift { from_hrm: false }))
            && self.compute_desired_bits().and(&KeyBits::STANDARD_MODS)
                == KeyBits::ZERO.with(evkey::KEY_LEFTSHIFT)
    }

    #[inline]
    fn has_rshift(&self) -> bool {
        self.has_binding_effect(|e| matches!(e, BindingEffect::RightShift))
    }

    fn has_external_nonshift_mod(&self) -> bool {
        self.nav.gui_active
            || self
                .bindings
                .iter()
                .flatten()
                .any(|b| matches!(b.effect, BindingEffect::Key(c) if evkey::is_nonshift_mod(c)))
    }

    /// Pure projection `Φ(bindings, nav_gui) -> KeyBits`.
    fn compute_desired_bits(&self) -> KeyBits {
        let mut want = KeyBits::ZERO;
        let mut suppress_shifts = false;
        let mut suppress_all_mods = false;
        for b in self.bindings.iter().flatten() {
            match b.effect {
                BindingEffect::Key(c) => want.set(c),
                BindingEffect::LeftShift { .. } => want.set(evkey::KEY_LEFTSHIFT),
                BindingEffect::RightShift => want.set(evkey::KEY_RIGHTSHIFT),
                BindingEffect::CapsWordShifted { code, shift_held } => {
                    want.set(code);
                    if shift_held {
                        want.set(evkey::KEY_LEFTSHIFT);
                    }
                }
                BindingEffect::ShiftOverrideDel => {
                    want.set(evkey::KEY_DELETE);
                    suppress_shifts = true;
                }
                BindingEffect::UnmodKey(c) => {
                    want.set(c);
                    suppress_all_mods = true;
                }
                BindingEffect::NavA | BindingEffect::NavS => {}
            }
        }
        if self.nav.gui_active {
            want.set(evkey::KEY_LEFTMETA);
        }
        if suppress_all_mods {
            want = want.and_not(&KeyBits::STANDARD_MODS);
        } else if suppress_shifts {
            want.clear(evkey::KEY_LEFTSHIFT);
            want.clear(evkey::KEY_RIGHTSHIFT);
        }
        want
    }

    /// Transition `wire_down` to `target` in strict safe order:
    /// Phase 1 releases + `SYN`, Phase 2 modifier presses + `SYN`, Phase 3 key presses + `SYN`.
    fn apply_wire(&mut self, target: KeyBits, out: &mut WireOut) {
        let releases = self.wire_down.and_not(&target);
        if !releases.is_empty() {
            releases.for_each_bit(|c| out.push_key(c, false));
            out.push_syn();
        }
        let presses = target.and_not(&self.wire_down);
        if !presses.is_empty() {
            let mod_presses = presses.and(&KeyBits::STANDARD_MODS);
            let key_presses = presses.and_not(&KeyBits::STANDARD_MODS);
            if !mod_presses.is_empty() {
                mod_presses.for_each_bit(|c| out.push_key(c, true));
                out.push_syn();
            }
            if !key_presses.is_empty() {
                key_presses.for_each_bit(|c| out.push_key(c, true));
                out.push_syn();
            }
        }
        self.wire_down = target;
    }

    #[inline]
    fn sync_wire(&mut self, out: &mut WireOut) {
        let target = self.compute_desired_bits();
        self.apply_wire(target, out);
    }

    /// Emit an isolated literal chord cleanly via pure `apply_wire` steps, then re-project `Φ`.
    /// Guards physical `KEY_LEFTMETA` release with `LCtrl` if present, and forces a fresh edge if `key`
    /// is already held in `base`.
    fn emit_literal_chord(&mut self, mods: &[u16], key: u16, out: &mut WireOut) {
        let base = self.compute_desired_bits();
        if base.get(evkey::KEY_LEFTMETA) {
            self.apply_wire(base.with(evkey::KEY_LEFTCTRL), out);
        }
        let stripped = base.and_not(&KeyBits::STANDARD_MODS).without(key);
        let mut with_mods = stripped;
        for &m in mods {
            with_mods.set(m);
        }
        let with_key = with_mods.with(key);

        self.apply_wire(stripped, out);
        self.apply_wire(with_mods, out);
        self.apply_wire(with_key, out);
        self.apply_wire(with_mods, out);
        self.apply_wire(stripped, out);
        self.apply_wire(base, out);
    }

    /// Release `S`'s `KEY_LEFTMETA` guarded by `KEY_LEFTCTRL` so Hyprland never sees a lone Super tap.
    fn release_gui_neutralized(&mut self, out: &mut WireOut) {
        if !self.nav.gui_active {
            return;
        }
        self.nav.gui_active = false;
        let meta_still_wanted = self.compute_desired_bits().get(evkey::KEY_LEFTMETA);
        if meta_still_wanted {
            self.sync_wire(out);
            return;
        }
        let guarded = self.wire_down.with(evkey::KEY_LEFTCTRL);
        self.apply_wire(guarded, out);
        let released = self.wire_down.without(evkey::KEY_LEFTMETA);
        self.apply_wire(released, out);
        self.sync_wire(out);
    }

    /// Reconcile `A+S` `NavGuiFlags` and external Flow-Tap disable state directly from `bindings`.
    fn reconcile_nav_gui(&mut self, out: &mut WireOut) {
        let a_held = self.has_binding_effect(|e| matches!(e, BindingEffect::NavA));
        let s_held = self.has_binding_effect(|e| matches!(e, BindingEffect::NavS));

        if a_held && s_held {
            self.nav.chorded = true;
            if self.nav.gui_active {
                self.release_gui_neutralized(out);
            } else {
                self.sync_wire(out);
            }
        } else if s_held {
            self.nav.gui_active = true;
            self.sync_wire(out);
        } else {
            if self.nav.gui_active {
                if self.nav.chorded {
                    self.release_gui_neutralized(out);
                } else {
                    self.nav.gui_active = false;
                    self.sync_wire(out);
                }
            } else {
                self.sync_wire(out);
            }
            if !a_held {
                self.nav.chorded = false;
            }
        }
        self.kernel
            .set_external_nonshift_mod(self.has_external_nonshift_mod());
    }

    fn insert_binding(&mut self, press_id: u32, effect: BindingEffect, out: &mut WireOut) {
        for slot in &mut self.bindings {
            if let Some(b) = *slot
                && b.press_id == press_id
            {
                *slot = Some(ActiveBinding { press_id, effect });
                self.reconcile_nav_gui(out);
                return;
            }
        }
        for slot in &mut self.bindings {
            if slot.is_none() {
                *slot = Some(ActiveBinding { press_id, effect });
                self.reconcile_nav_gui(out);
                return;
            }
        }
        self.bindings[0] = Some(ActiveBinding { press_id, effect });
        self.reconcile_nav_gui(out);
    }

    fn release_binding(&mut self, press_id: u32, out: &mut WireOut) -> bool {
        let mut removed = false;
        for slot in &mut self.bindings {
            if let Some(b) = *slot
                && b.press_id == press_id
            {
                *slot = None;
                removed = true;
                break;
            }
        }
        if removed {
            self.reconcile_nav_gui(out);
        }
        removed
    }

    fn record_unmapped_pid(&mut self, pid: u32, code: u16) {
        for slot in &mut self.unmapped_pids {
            if slot.is_none() {
                *slot = Some((pid, code));
                return;
            }
        }
        self.unmapped_pids[0] = Some((pid, code));
    }

    fn lookup_unmapped_pid(&self, pid: u32) -> Option<u16> {
        self.unmapped_pids
            .iter()
            .flatten()
            .find_map(|&(p, c)| (p == pid).then_some(c))
    }

    fn take_unmapped_pid(&mut self, pid: u32) -> Option<u16> {
        for slot in &mut self.unmapped_pids {
            if let Some((p, c)) = *slot
                && p == pid
            {
                *slot = None;
                return Some(c);
            }
        }
        None
    }

    fn drop_caps_word_ephemeral_shifts(&mut self, out: &mut WireOut) {
        let mut changed = false;
        for slot in &mut self.bindings {
            if let Some(ActiveBinding {
                effect: BindingEffect::CapsWordShifted { shift_held, .. },
                ..
            }) = slot
                && *shift_held
            {
                *shift_held = false;
                changed = true;
            }
        }
        if changed {
            self.sync_wire(out);
        }
    }

    fn activate_shift(
        &mut self,
        press_id: u32,
        is_left: bool,
        from_hrm: bool,
        now_ms: u32,
        out: &mut WireOut,
    ) {
        let toggle = if is_left {
            self.has_rshift() && self.last_shift == LastShiftKind::Right
        } else {
            self.has_lshift() && self.last_shift == LastShiftKind::Left
        };
        self.last_shift = if is_left {
            LastShiftKind::Left
        } else {
            LastShiftKind::Right
        };
        let eff = if is_left {
            BindingEffect::LeftShift { from_hrm }
        } else {
            BindingEffect::RightShift
        };
        self.insert_binding(press_id, eff, out);
        if toggle {
            if self.caps_word_active {
                self.deactivate_caps_word(out);
            } else {
                self.caps_word_active = true;
                self.caps_word_deadline_ms = now_ms.wrapping_add(CAPS_WORD_IDLE_MS);
            }
        } else if self.caps_word_active {
            self.caps_word_deadline_ms = now_ms.wrapping_add(CAPS_WORD_IDLE_MS);
        }
    }

    fn deactivate_caps_word(&mut self, out: &mut WireOut) {
        if self.caps_word_active {
            self.caps_word_active = false;
            self.drop_caps_word_ephemeral_shifts(out);
        }
    }

    fn flush_slash_dance_for_interrupt(&mut self, out: &mut WireOut) {
        match self.slash_dance {
            SlashDanceState::Idle => {}
            SlashDanceState::FirstDown { press_id, .. } => {
                self.slash_dance = SlashDanceState::Idle;
                self.deactivate_caps_word(out);
                self.insert_binding(press_id, BindingEffect::Key(evkey::KEY_SLASH), out);
            }
            SlashDanceState::WaitingSecond { .. } => {
                self.slash_dance = SlashDanceState::Idle;
                self.deactivate_caps_word(out);
                let base = self.compute_desired_bits();
                self.apply_wire(base.with(evkey::KEY_SLASH), out);
                self.apply_wire(base, out);
            }
        }
    }

    fn emit_standard_press(&mut self, press_id: u32, code: u16, now_ms: u32, out: &mut WireOut) {
        if code == evkey::KEY_BACKSPACE && (self.has_lshift() || self.has_rshift()) {
            self.drop_caps_word_ephemeral_shifts(out);
            if self.caps_word_active {
                self.caps_word_deadline_ms = now_ms.wrapping_add(CAPS_WORD_IDLE_MS);
            }
            self.insert_binding(press_id, BindingEffect::ShiftOverrideDel, out);
            return;
        }

        // Laptop paren-pair shortcut: HRM `F + 9` alone emits `()←` (cursor inside);
        // physical `LShift/RShift + 9` stays plain `(`, and `Super/Ctrl/Alt + F + 9` stays intact.
        if code == evkey::KEY_9 && self.is_sole_hrm_f_shift() {
            self.deactivate_caps_word(out);
            self.emit_literal_chord(&[evkey::KEY_LEFTSHIFT], evkey::KEY_9, out);
            self.emit_literal_chord(&[evkey::KEY_LEFTSHIFT], evkey::KEY_0, out);
            self.emit_literal_chord(&[], evkey::KEY_LEFT, out);
            return;
        }

        if self.caps_word_active {
            if evkey::is_caps_word_shifted(code) {
                self.caps_word_deadline_ms = now_ms.wrapping_add(CAPS_WORD_IDLE_MS);
                self.insert_binding(
                    press_id,
                    BindingEffect::CapsWordShifted {
                        code,
                        shift_held: true,
                    },
                    out,
                );
                return;
            } else if evkey::is_caps_word_continue(code) {
                self.drop_caps_word_ephemeral_shifts(out);
                self.caps_word_deadline_ms = now_ms.wrapping_add(CAPS_WORD_IDLE_MS);
                self.insert_binding(press_id, BindingEffect::Key(code), out);
                return;
            } else {
                self.deactivate_caps_word(out);
            }
        }

        self.insert_binding(press_id, BindingEffect::Key(code), out);
    }

    fn handle_kernel_emit(&mut self, ev: EmitEvent, now_ms: u32, out: &mut WireOut) {
        match ev.kind {
            EmitKind::HoldDown => {
                self.flush_slash_dance_for_interrupt(out);
                match ev.hrm_slot {
                    SLOT_F => self.activate_shift(ev.press_id, true, true, now_ms, out),
                    SLOT_J => self.activate_shift(ev.press_id, false, true, now_ms, out),
                    SLOT_A => {
                        self.last_shift = LastShiftKind::None;
                        self.deactivate_caps_word(out);
                        self.insert_binding(ev.press_id, BindingEffect::NavA, out);
                    }
                    SLOT_S => {
                        self.last_shift = LastShiftKind::None;
                        self.deactivate_caps_word(out);
                        self.insert_binding(ev.press_id, BindingEffect::NavS, out);
                    }
                    SLOT_D => {
                        self.last_shift = LastShiftKind::None;
                        self.deactivate_caps_word(out);
                        self.insert_binding(
                            ev.press_id,
                            BindingEffect::Key(evkey::KEY_LEFTCTRL),
                            out,
                        );
                    }
                    SLOT_K => {
                        self.last_shift = LastShiftKind::None;
                        self.deactivate_caps_word(out);
                        self.insert_binding(
                            ev.press_id,
                            BindingEffect::Key(evkey::KEY_RIGHTCTRL),
                            out,
                        );
                    }
                    SLOT_L => {
                        self.last_shift = LastShiftKind::None;
                        self.deactivate_caps_word(out);
                        self.insert_binding(
                            ev.press_id,
                            BindingEffect::Key(evkey::KEY_RIGHTMETA),
                            out,
                        );
                    }
                    SLOT_SCLN => {
                        self.last_shift = LastShiftKind::None;
                        self.deactivate_caps_word(out);
                        self.insert_binding(
                            ev.press_id,
                            BindingEffect::Key(evkey::KEY_LEFTALT),
                            out,
                        );
                    }
                    _ => {}
                }
            }
            EmitKind::HoldUp => {
                self.release_binding(ev.press_id, out);
            }
            EmitKind::TapDown | EmitKind::SpecTapDown => {
                if ev.pos_id == POS_OTHER {
                    if let Some(code) = self.lookup_unmapped_pid(ev.press_id) {
                        self.flush_slash_dance_for_interrupt(out);
                        if code == evkey::KEY_RIGHTSHIFT {
                            self.activate_shift(ev.press_id, false, false, now_ms, out);
                        } else {
                            self.last_shift = LastShiftKind::None;
                            self.emit_standard_press(ev.press_id, code, now_ms, out);
                        }
                    }
                    return;
                }

                if ev.pos_id == POS_LSFT {
                    self.flush_slash_dance_for_interrupt(out);
                    self.activate_shift(ev.press_id, true, false, now_ms, out);
                    return;
                }

                if self.is_nav_active() {
                    if ev.pos_id == POS_F {
                        self.flush_slash_dance_for_interrupt(out);
                        self.activate_shift(ev.press_id, true, false, now_ms, out);
                        return;
                    }
                    self.flush_slash_dance_for_interrupt(out);
                    self.last_shift = LastShiftKind::None;
                    let s_held = self.has_binding_effect(|e| matches!(e, BindingEffect::NavS));
                    match ev.pos_id {
                        POS_S => {
                            self.deactivate_caps_word(out);
                            self.insert_binding(ev.press_id, BindingEffect::NavS, out);
                            return;
                        }
                        POS_D => {
                            self.deactivate_caps_word(out);
                            self.insert_binding(
                                ev.press_id,
                                BindingEffect::Key(evkey::KEY_LEFTCTRL),
                                out,
                            );
                            return;
                        }
                        POS_SCLN => {
                            self.deactivate_caps_word(out);
                            self.insert_binding(
                                ev.press_id,
                                BindingEffect::Key(evkey::KEY_LEFTALT),
                                out,
                            );
                            return;
                        }
                        POS_H => {
                            self.deactivate_caps_word(out);
                            if s_held {
                                self.emit_literal_chord(
                                    &[evkey::KEY_LEFTCTRL, evkey::KEY_LEFTSHIFT],
                                    evkey::KEY_TAB,
                                    out,
                                );
                            } else {
                                self.insert_binding(
                                    ev.press_id,
                                    BindingEffect::Key(evkey::KEY_LEFT),
                                    out,
                                );
                            }
                            return;
                        }
                        POS_L => {
                            self.deactivate_caps_word(out);
                            if s_held {
                                self.emit_literal_chord(
                                    &[evkey::KEY_LEFTCTRL],
                                    evkey::KEY_TAB,
                                    out,
                                );
                            } else {
                                self.insert_binding(
                                    ev.press_id,
                                    BindingEffect::Key(evkey::KEY_RIGHT),
                                    out,
                                );
                            }
                            return;
                        }
                        POS_K => {
                            self.deactivate_caps_word(out);
                            if s_held {
                                self.emit_literal_chord(&[evkey::KEY_LEFTCTRL], evkey::KEY_UP, out);
                            } else {
                                self.insert_binding(
                                    ev.press_id,
                                    BindingEffect::Key(evkey::KEY_UP),
                                    out,
                                );
                            }
                            return;
                        }
                        POS_J => {
                            self.deactivate_caps_word(out);
                            if s_held {
                                self.emit_literal_chord(
                                    &[evkey::KEY_LEFTCTRL],
                                    evkey::KEY_DOWN,
                                    out,
                                );
                            } else {
                                self.insert_binding(
                                    ev.press_id,
                                    BindingEffect::Key(evkey::KEY_DOWN),
                                    out,
                                );
                            }
                            return;
                        }
                        POS_U => {
                            self.deactivate_caps_word(out);
                            self.insert_binding(
                                ev.press_id,
                                BindingEffect::Key(evkey::KEY_PAGEUP),
                                out,
                            );
                            return;
                        }
                        POS_I => {
                            self.deactivate_caps_word(out);
                            self.insert_binding(
                                ev.press_id,
                                BindingEffect::Key(evkey::KEY_PAGEDOWN),
                                out,
                            );
                            return;
                        }
                        _ => {}
                    }
                }

                if ev.pos_id == POS_SLSH {
                    self.last_shift = LastShiftKind::None;
                    let shift_held = self.has_lshift() || self.has_rshift();
                    match self.slash_dance {
                        SlashDanceState::Idle if shift_held => {
                            self.emit_standard_press(ev.press_id, evkey::KEY_SLASH, now_ms, out);
                        }
                        SlashDanceState::Idle => {
                            self.deactivate_caps_word(out);
                            self.slash_dance = SlashDanceState::FirstDown {
                                press_id: ev.press_id,
                                deadline_ms: now_ms.wrapping_add(SLASH_DANCE_MS),
                            };
                        }
                        SlashDanceState::WaitingSecond { .. } => {
                            self.slash_dance = SlashDanceState::Idle;
                            self.deactivate_caps_word(out);
                            self.insert_binding(
                                ev.press_id,
                                BindingEffect::UnmodKey(evkey::KEY_102ND),
                                out,
                            );
                        }
                        SlashDanceState::FirstDown { .. } => {
                            self.flush_slash_dance_for_interrupt(out);
                            self.emit_standard_press(ev.press_id, evkey::KEY_SLASH, now_ms, out);
                        }
                    }
                    return;
                }

                self.flush_slash_dance_for_interrupt(out);
                self.last_shift = LastShiftKind::None;
                if let Some(code) = pos_to_evdev(ev.pos_id) {
                    self.emit_standard_press(ev.press_id, code, now_ms, out);
                }
            }
            EmitKind::TapUp => {
                if ev.pos_id == POS_OTHER {
                    let _ = self.take_unmapped_pid(ev.press_id);
                    self.release_binding(ev.press_id, out);
                    return;
                }
                if let SlashDanceState::FirstDown {
                    press_id,
                    deadline_ms,
                } = self.slash_dance
                    && press_id == ev.press_id
                {
                    // Preserve original press-time deadline (exact 200ms window, never 320ms!).
                    if elapsed_u32(now_ms, deadline_ms) > 0 || now_ms == deadline_ms {
                        self.slash_dance = SlashDanceState::Idle;
                        let base = self.compute_desired_bits();
                        self.apply_wire(base.with(evkey::KEY_SLASH), out);
                        self.apply_wire(base, out);
                    } else {
                        self.slash_dance = SlashDanceState::WaitingSecond { deadline_ms };
                    }
                    return;
                }
                self.release_binding(ev.press_id, out);
            }
            EmitKind::RollbackBspc => {
                self.emit_literal_chord(&[], evkey::KEY_BACKSPACE, out);
            }
        }
    }

    fn drain_kernel_outputs(&mut self, now_ms: u32, out: &mut WireOut) {
        let mut stack_buf = [EmitEvent {
            kind: EmitKind::TapDown,
            pos_id: 0,
            hrm_slot: SLOT_NONE,
            action: HoldAction::None,
            press_id: 0,
            time_ms: 0,
        }; MAX_EMIT_EVENTS];
        let count = self.kernel.emits.len().min(MAX_EMIT_EVENTS);
        stack_buf[..count].copy_from_slice(&self.kernel.emits[..count]);
        self.kernel.emits.clear();
        for &ev in &stack_buf[..count] {
            self.handle_kernel_emit(ev, now_ms, out);
        }
        self.capture_kernel_telemetry();
    }

    fn record_recent_pid(&mut self, pid: u32, code: u16) {
        self.recent_pid_codes[self.recent_pid_head] = (pid, code);
        self.recent_pid_head = (self.recent_pid_head + 1) % self.recent_pid_codes.len();
    }

    fn lookup_recent_pid(&self, pid: u32) -> Option<u16> {
        if pid == 0 {
            return None;
        }
        self.recent_pid_codes
            .iter()
            .find_map(|&(p, c)| (p == pid).then_some(c))
    }

    /// Immediately drain `kernel`'s small fixed rings into `stats` and `telem_buf` after every
    /// event/tick so `raw_edges` (cap 4) can NEVER overflow during batched `evdev` reads or resyncs.
    fn capture_kernel_telemetry(&mut self) {
        const MAX_TELEM_BUF: usize = 256;
        for e in self.kernel.raw_edges.drain(..) {
            if self.telem_buf.len() < MAX_TELEM_BUF {
                self.telem_buf.push(encode_packet(&HidMessage::RawEdge(e)));
            }
        }
        let mut decs = Vec::new();
        std::mem::swap(&mut decs, &mut self.kernel.decisions);
        for d in decs {
            let target_pid = self.kernel.history_target_pid(d.press_id);
            let partner_code = if target_pid != 0 {
                self.lookup_recent_pid(target_pid)
                    .or_else(|| pos_to_evdev(d.partner_pos))
                    .unwrap_or(0)
            } else {
                0
            };
            let s = d.hrm_slot as usize;
            let theta_q8 = if s < NUM_SLOTS {
                if target_pid != 0 && (d.partner_pos as usize) < NUM_POS {
                    i16::from(self.kernel.params.theta_star_pair_q4[s][d.partner_pos as usize]) * 16
                } else {
                    self.kernel.params.theta_star_lone_q8[s]
                }
            } else {
                0
            };
            let near_boundary = (i32::from(d.final_log_odds_q8) - i32::from(theta_q8)).abs()
                <= NEAR_BOUNDARY_MARGIN_Q8;
            self.stats.record_decision(&d, partner_code, near_boundary);
            self.stats_dirty = true;
            self.recent_decisions[self.recent_dec_head] = Some((d, partner_code));
            self.recent_dec_head = (self.recent_dec_head + 1) % self.recent_decisions.len();
            if self.telem_buf.len() < MAX_TELEM_BUF {
                self.telem_buf.push(encode_packet(&HidMessage::Decision(d)));
            }
        }
        let mut reps = Vec::new();
        std::mem::swap(&mut reps, &mut self.kernel.repairs);
        for r in reps {
            if let Some((dec, orig_partner)) = self
                .recent_decisions
                .iter()
                .flatten()
                .find(|(d, _)| d.press_id == r.press_id)
                .copied()
            {
                let updated_target_pid = self.kernel.history_target_pid(r.press_id);
                let partner_code = if updated_target_pid != 0 {
                    self.lookup_recent_pid(updated_target_pid)
                        .unwrap_or(orig_partner)
                } else {
                    orig_partner
                };
                self.stats.record_repair(&dec, partner_code, &r);
                self.stats_dirty = true;
            }
            if self.telem_buf.len() < MAX_TELEM_BUF {
                self.telem_buf.push(encode_packet(&HidMessage::Repair(r)));
            }
        }
    }

    fn step_tick_internal(&mut self, now_ms: u32, out: &mut WireOut) {
        self.kernel.on_tick(now_ms);
        self.drain_kernel_outputs(now_ms, out);

        match self.slash_dance {
            SlashDanceState::FirstDown {
                press_id,
                deadline_ms,
            } if elapsed_u32(now_ms, deadline_ms) > 0 || now_ms == deadline_ms => {
                self.slash_dance = SlashDanceState::Idle;
                self.deactivate_caps_word(out);
                self.insert_binding(press_id, BindingEffect::Key(evkey::KEY_SLASH), out);
            }
            SlashDanceState::WaitingSecond { deadline_ms }
                if elapsed_u32(now_ms, deadline_ms) > 0 || now_ms == deadline_ms =>
            {
                self.slash_dance = SlashDanceState::Idle;
                self.deactivate_caps_word(out);
                let base = self.compute_desired_bits();
                self.apply_wire(base.with(evkey::KEY_SLASH), out);
                self.apply_wire(base, out);
            }
            _ => {}
        }

        if self.caps_word_active
            && (elapsed_u32(now_ms, self.caps_word_deadline_ms) > 0
                || now_ms == self.caps_word_deadline_ms)
        {
            self.deactivate_caps_word(out);
        }
    }

    /// Process one physical Linux `evdev` key transition (`value = 1` press, `value = 0` release).
    /// Automatically advances all deadlines `<= now_ms` first (exact schedule independence!).
    pub fn on_evdev_key(&mut self, code: u16, pressed: bool, now_ms: u32, out: &mut WireOut) {
        let idx = code as usize;
        if idx >= KEY_MAX_COUNT {
            return;
        }
        self.advance_clock(now_ms, out);

        if self.phys_down.get(code) == pressed {
            return;
        }

        if pressed {
            self.phys_down.set(code);
            let pid = self.alloc_pid();
            self.phys_pid[idx] = pid;
            self.record_recent_pid(pid, code);

            // 0 ms `A+S` intercept when `nav` (`A` hold) is already settled — still emits real
            // `RawEdge(POS_S)` telemetry and disables Flow Tap if `A` releases before `S`!
            if code == evkey::KEY_S && self.is_nav_active() && self.nav_s_intercept_pid == 0 {
                self.nav_s_intercept_pid = pid;
                self.kernel
                    .record_external_raw_edge(POS_S, true, now_ms, pid);
                self.capture_kernel_telemetry();
                self.flush_slash_dance_for_interrupt(out);
                self.last_shift = LastShiftKind::None;
                self.deactivate_caps_word(out);
                self.insert_binding(pid, BindingEffect::NavS, out);
                return;
            }

            let pos_id = match evdev_to_pos(code) {
                Some(p) => p,
                None => {
                    self.record_unmapped_pid(pid, code);
                    POS_OTHER
                }
            };
            self.kernel.on_ext_mod_event_with_pid(
                pos_id,
                evdev_ext_mod_action(code),
                true,
                now_ms,
                pid,
            );
            self.drain_kernel_outputs(now_ms, out);
        } else {
            self.phys_down.clear(code);
            let pid = self.phys_pid[idx];
            self.phys_pid[idx] = 0;
            if pid == 0 {
                // Physical key whose press was synced via SYN_DROPPED bitmap without a binding:
                return;
            }
            if code == evkey::KEY_S && self.nav_s_intercept_pid == pid {
                self.nav_s_intercept_pid = 0;
                self.kernel
                    .record_external_raw_edge(POS_S, false, now_ms, 0);
                self.capture_kernel_telemetry();
                self.release_binding(pid, out);
                return;
            }
            let pos_id = evdev_to_pos(code).unwrap_or(POS_OTHER);
            self.kernel.on_ext_mod_event_with_pid(
                pos_id,
                evdev_ext_mod_action(code),
                false,
                now_ms,
                pid,
            );
            self.drain_kernel_outputs(now_ms, out);
        }
    }

    /// Advance all timers up to and including `now_ms`.
    pub fn on_tick(&mut self, now_ms: u32, out: &mut WireOut) {
        self.advance_clock(now_ms, out);
    }

    /// Reconcile physical state after Linux `SYN_DROPPED` or suspend/resume using `EVIOCGKEY` bitmap.
    pub fn on_resync_bitmap(&mut self, phys_bits: &[u8; 96], now_ms: u32, out: &mut WireOut) {
        self.advance_clock(now_ms, out);
        let kernel_down = KeyBits::from_evdev_bitmap(phys_bits);
        let dropped_releases = self.phys_down.and_not(&kernel_down);
        dropped_releases.for_each_bit(|code| {
            self.on_evdev_key(code, false, now_ms, out);
        });
        // Sync dropped physical presses into `phys_down` so panic chord (`LCtrl+LAlt+Bspc`) always works.
        let dropped_presses = kernel_down.and_not(&self.phys_down);
        dropped_presses.for_each_bit(|code| {
            self.phys_down.set(code);
        });

        if kernel_down.is_empty() {
            // Preserve LCtrl neutralization even across an emergency all-keys-up SYN_DROPPED!
            if self.nav.gui_active && self.nav.chorded {
                self.release_gui_neutralized(out);
            }
            self.kernel.reset_transient_state();
            self.phys_down = KeyBits::ZERO;
            self.phys_pid = [0; KEY_MAX_COUNT];
            self.bindings = [None; MAX_ACTIVE_BINDINGS];
            self.unmapped_pids = [None; MAX_ACTIVE_BINDINGS];
            self.nav_s_intercept_pid = 0;
            self.nav = NavGuiFlags::default();
            self.slash_dance = SlashDanceState::Idle;
            self.sync_wire(out);
            self.capture_kernel_telemetry();
        }
    }

    /// Handle system suspend/resume (`CLOCK_BOOTTIME` jump), optionally reconciling an `EVIOCGKEY` bitmap.
    pub fn on_suspend_resume(
        &mut self,
        phys_bits: Option<&[u8; 96]>,
        now_ms: u32,
        out: &mut WireOut,
    ) {
        self.kernel.on_usb_suspend_resume();
        self.deactivate_caps_word(out);
        if let Some(bits) = phys_bits {
            self.on_resync_bitmap(bits, now_ms, out);
        }
        self.on_tick(now_ms, out);
    }

    /// Atomic exit / panic teardown: clears all bindings & kernel state, re-projects `0`.
    pub fn release_all(&mut self, out: &mut WireOut) {
        self.kernel.reset_transient_state();
        self.phys_down = KeyBits::ZERO;
        self.phys_pid = [0; KEY_MAX_COUNT];
        self.bindings = [None; MAX_ACTIVE_BINDINGS];
        self.unmapped_pids = [None; MAX_ACTIVE_BINDINGS];
        self.nav_s_intercept_pid = 0;
        self.nav = NavGuiFlags::default();
        self.last_shift = LastShiftKind::None;
        self.caps_word_active = false;
        self.slash_dance = SlashDanceState::Idle;
        self.sync_wire(out);
        self.telem_buf.clear();
    }

    /// Drain all buffered 32-byte CRC8 telemetry packets (`RawEdge`, `Decision`, `Repair`).
    pub fn drain_telemetry_packets(&mut self, pkts: &mut Vec<[u8; HID_PACKET_SIZE]>) {
        self.capture_kernel_telemetry();
        pkts.append(&mut self.telem_buf);
    }

    pub fn clear_telemetry_packets(&mut self) {
        self.capture_kernel_telemetry();
        self.telem_buf.clear();
    }
}
