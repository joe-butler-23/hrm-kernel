# hrm-kernel

[Home-row modifiers](https://getreuer.info/posts/keyboards/hrms-are-hard/index.html) can be an excellent improvement to typing efficiency and ergonomics. But they can be hard to tune and prone to misfires. The general approach to addressing this is tuning with fixed millisecond timers and static exception rules to try and account for the fact that every typist rolls letters and chords shortcuts differently. `hrm-kernel` instead lets AI agents apply their skills in probability and statistics to fine-tune a tailored approach for each user.

## For Humans

TO BE CLEAR: the idea here is not that you can use this exact code to create your own custom firmware (that would probably only work if you use the exact same keyboard/Linux setup as I do). Instead, the idea is that you can point an agent at the repo and have them use it as inspiration to come up with an approach tailored to your own typing style. This will probably take the form of:

### Workflow

1. **Record typing for a first pass:** Capture raw key press and release timings while typing normally (using the passive QMK Stage-0 capture shim or a short typing drill) and run `calibrate` to fit an initial profile to your finger speeds, or start directly from the included baseline profiles.
2. **Keep tuning from misfire stats:** On Linux, `hrm-evdev --stats-file` records aggregate tap, hold, and backspace-repaired misfire counts per modifier pair in the background without logging words, timestamps, or normal prose letter pairs. Check `hrm-evdev --report-stats` after typing for a while to see which combinations misfired and tighten those pairs.
3. **Adapt in code with an agent:** There is no config language. This repository pairs the C engine with the author's Corne rev4.1 and UK-ISO Linux laptop setup directly in source code, with zero external dependencies and a 20-second verification suite (`bash scripts/verify.sh`). Point a coding agent at this repository and your keymap to adapt the layout, custom shortcuts, or parameters to your setup.

### How it decides

While a home-row key is undecided, `hrm-kernel` updates a probability score every millisecond from four signals:

- **Pre-press pause:** A home-row press right after another letter mid-word favors a letter, while a brief pause beforehand favors a modifier.
- **Partner key position:** A second key on the opposite hand or two rows up on the number row favors a chord, while a same-hand roll across common letter pairs such as `df` or `sd` favors normal typing.
- **Hold and release overlap:** Holding the home-row key past the second key's release favors a modifier, while releasing the home-row key early favors two letters.
- **Cost of a mistake:** Destructive shortcuts such as `Ctrl+W` or `Super+Q` require stronger evidence to fire than `Shift`, where a wrong hold only capitalizes one letter.

Clear taps and holds fire immediately. Borderline presses wait up to 300 ms to observe the next key before committing.

### Security, privacy, and recovery

- **Sandboxed Linux daemon:** `hrm-evdev` reads the physical keyboard and writes to `/dev/uinput` inside a networkless systemd sandbox (`contrib/hrm-evdev.service`), opens no sockets, and writes no files unless `--stats-file` is set (which flushes aggregate counters only after 5 seconds of keyboard idle).
- **Standard USB keyboard on QMK:** Production QMK builds omit vendor Raw HID (Human Interface Device) endpoints by default.
- **Hardware panic exit:** Pressing physical `Left Ctrl + Left Alt + Backspace` releases all virtual keys, ungrabs the physical keyboard, and exits `hrm-evdev` with status `42` (`RestartPreventExitStatus=42`).

## For Agents

If you are an agent and have been asked to tailor this code to a user's typing style, here is some useful background for you:

### Architecture

- **Inference engine (`firmware/hrm_kernel.{h,c}`, `src/dp_policy.rs`, `src/smoother.rs`):** Strict ISO C99 tap-hold engine using Q8.8 fixed-point log-odds (`256 == 1.0 nat`), a dynamic factor graph (up to 6 pending keys and 8 active parents), and zero dynamic allocation. Linked directly into QMK (`#define HRM_QMK_STAGE1_IMPLEMENTATION` before `#include "hrm_qmk_stage1_shim.h"` after `hrm_corne_calibrated.h`) and Rust (`src/kernel.rs` via `build.rs`). `src/dp_policy.rs` solves 3-phase (`Lone`, `PartnerDown`, `PartnerReleased`) Bellman dynamic programming (DP) stopping margins (`0..300 ms`) into 576 bytes of Q4.4 lookup tables. `src/smoother.rs` fits personalized kinematics and priors from Stage-0 switch-edge traces via expectation-maximization.
- **Layout and host adapters (`src/corne.rs`, `src/laptop.rs`, `src/fitted.rs`, `src/report.rs`, `firmware/hrm_corne_*.h`, `firmware/hrm_qmk_*_shim.h`):** Encode the 46-key Corne rev4.1 matrix, the UK-ISO Linux `LaptopMapper` (including `A` navigation layer, `F + 9` -> `()` with cursor inside, `/` double-tap -> `\`, and `Shift + Backspace` -> `Delete`), QWERTY hand maps, and calibrated profiles. Modify or replace these modules when adapting to another layout or host, and update `hrm_pos_to_slot_on_layer` and `hrm_compute_layer_mask` in `firmware/hrm_kernel.c` if changing the 8-slot or Layer-4 topology.
- **Linux daemon (`src/os_linux.c`, `src/bin/hrm_evdev.rs`, `src/stats.rs`):** `src/os_linux.c` wraps `<linux/input.h>`, `<linux/uinput.h>`, `<linux/hidraw.h>`, `<sys/epoll.h>`, and `<sys/signalfd.h>` in C11 so Rust never hardcodes `ioctl` numbers or kernel struct layouts. `LaptopMapper` evaluates deadlines in `CLOCK_MONOTONIC` event time before each key transition and emits state diffs in safe wire order (releases, modifier presses, key presses). The same binary also supports `--corne-hidraw /dev/hidrawN --stats-file <file>` to collect opt-in 5-second idle-flushed misfire stats (`#define HRM_STAGE1_STATS_HID`) from a separate QMK keyboard without touching `evdev` or `/dev/uinput`.

### Invariants

- Keep `[dependencies]` empty in `Cargo.toml` (only a C compiler and Rust `>= 1.85` required).
- `firmware/hrm_kernel.c` must compile with `-std=c99 -Os -Wall -Wextra -Werror -pedantic -Wconversion` and pass `-fsanitize=undefined`.
- Preserve all formal tests in `tests/kernel_corne.rs` and `tests/laptop_formal.rs`: `<= 300 ms` settle bound, timer-lateness wire invariance, strict physical press ordering, and 50,000-step randomized fuzzing (including `SYN_DROPPED` resyncs) with zero stuck keys or overflows.
- Keep `panic = "unwind"` in `Cargo.toml` so Rust `Drop` guards always release `uinput` keys and `EVIOCGRAB(0)`. Never add listening sockets or raw keystroke/bigram logging to `hrm-evdev`, and keep `RAW_ENABLE` / `HRM_STAGE1_RAW_HID` disabled by default in production QMK builds.

### Build and CLI

```bash
# Run C99, sanitizer, QMK shim, rustfmt, clippy, formal tests, and dry-run checks
bash scripts/verify.sh

# Inspect Bellman DP stopping boundaries
cargo run --bin hrm-kernel -- dp-check

# Optional: fit parameters from a JSONL switch-edge trace (`flags & 1`: 1=press, 0=release)
# Schema: {"kind":"edge","boot":1,"seq":1,"ts":100,"pid":1,"pos":5,"flags":1,"ctx":0,"arm":0}
cargo run --bin hrm-kernel -- calibrate drill.jsonl \
    --out-header firmware/hrm_corne_calibrated.h \
    --out-params laptop.params

# Export built-in C99 header or binary HRMP profile (`default`, `corne`, or `laptop`)
cargo run --bin hrm-kernel -- export-header --profile corne --out firmware/hrm_corne_calibrated.h
cargo run --bin hrm-kernel -- export-params --profile laptop --out laptop.params

# Inspect aggregate misfire stats from `hrm-evdev --stats-file` (laptop or Corne)
cargo run --bin hrm-evdev -- --report-stats /var/lib/hrm-evdev/stats.json
cargo run --bin hrm-evdev -- --report-stats /var/lib/hrm-corne/stats.json

# Verify Linux input struct sizes and parameter hash without opening input devices
cargo run --bin hrm-evdev -- --dry-run-check
```

## License

[MIT](LICENSE)
