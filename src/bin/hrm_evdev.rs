//! Linux `evdev -> LaptopMapper -> uinput` keyboard daemon.
//!
//! Architecture:
//!   - Portable C11 OS shim (`src/os_linux.c`) compiled directly against `<linux/input.h>`,
//!     `<linux/uinput.h>`, `<sys/epoll.h>`, and `<sys/signalfd.h>`.
//!   - Zero network, zero listening sockets, zero raw keystroke logging: opens only the
//!     physical `evdev` keyboard read-only, `/dev/uinput` write-only, and an optional
//!     `--stats-file` for idle-flushed privacy-safe aggregate misfire counters.
//!   - Single-threaded `epoll` + `signalfd` loop with zero idle wakeups: sample `t0`, drain
//!     `evdev` hardware events (`CLOCK_MONOTONIC` IRQ timestamps), run a single `on_tick(t0)`,
//!     and block in `epoll_wait(timeout_ms)` until the next exact analytic deadline.
//!   - Startup grab waits for all physical keys up, grabs `evdev`, and re-checks `EVIOCGKEY`
//!     so a concurrent key press is never stranded in `libinput`.
//!   - `SIGINT`/`SIGTERM`/`SIGHUP` release all keys and ungrab cleanly; `SIGUSR1` reloads
//!     `--params` fail-closed (`O_NONBLOCK | O_NOFOLLOW`, `<= 16 KiB` regular file);
//!     `LCtrl + LAlt + Backspace` exits with code `42`.

#[cfg(not(target_os = "linux"))]
compile_error!("hrm-evdev requires Linux evdev/uinput");

use std::env;
use std::ffi::CString;
use std::os::unix::ffi::OsStrExt;
use std::path::{Path, PathBuf};
use std::process;

use hrm_kernel::fitted::laptop_default_profile;
use hrm_kernel::kernel::HrmParams;
use hrm_kernel::laptop::{KEY_MAX_COUNT, LaptopMapper, WireOp, WireOut, evkey};
use hrm_kernel::stats::{CorneStatsSession, MisfireStats};
use hrm_kernel::wire::{HID_PACKET_SIZE, HID_VERSION, HidMessage, decode_packet, encode_packet};

const DEFAULT_DEVICE: &str = "/dev/input/by-path/platform-i8042-serio-0-event-kbd";
const DEFAULT_UINPUT_NAME: &str = "hrm-evdev";
const CORNE_VENDOR_ID: u16 = 0x4653;
const CORNE_PRODUCT_ID: u16 = 0x0004;
const HID_BURST_SETTLE_MS: u64 = 250;
const PING_RETRY_INTERVAL_MS: u64 = 500;
const PING_MAX_RETRIES: u32 = 16;
const MAX_PARAMS_FILE_BYTES: usize = 16 * 1024;
const MAX_STATS_FILE_BYTES: usize = 64 * 1024;
const STATS_IDLE_QUIET_MS: u64 = 5_000;
const STATS_MIN_INTERVAL_MS: u64 = 60_000;
const STATS_FILE_MODE: u32 = 0o640;

const EV_SYN: u16 = 0;
const EV_KEY: u16 = 1;
const SYN_REPORT: u16 = 0;
const SYN_DROPPED: u16 = 3;

const TOK_EVDEV: u64 = 1;
const TOK_SIGNAL: u64 = 2;
const TOK_HIDRAW: u64 = 3;

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct OsInputEvent {
    time_ms: u64,
    ev_type: u16,
    code: u16,
    value: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct OsUinputOp {
    ev_type: u16,
    code: u16,
    value: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct OsEpollItem {
    token: u64,
    readable: u8,
    hangup_or_err: u8,
    _pad: [u8; 6],
}

unsafe extern "C" {
    fn os_clock_monotonic_ms() -> u64;
    fn os_clock_boottime_ms() -> u64;
    fn os_clock_realtime_ms() -> u64;
    fn os_sleep_ms(ms: u64);
    fn os_mlock_current(out_errno: *mut i32) -> i32;
    fn os_close_fd(fd: i32);
    fn os_read_regular_file_bounded(
        path: *const i8,
        out_buf: *mut u8,
        cap: u32,
        out_errno: *mut i32,
    ) -> i32;
    fn os_write_atomic_regular_file(
        tmp_path: *const i8,
        final_path: *const i8,
        buf: *const u8,
        len: u32,
        mode: u32,
        out_errno: *mut i32,
    ) -> i32;
    fn os_sd_notify(msg: *const u8, msg_len: u32);

    fn os_evdev_open(path: *const i8, out_errno: *mut i32) -> i32;
    fn os_evdev_read_keys(fd: i32, out_bits: *mut u8, out_errno: *mut i32) -> i32;
    fn os_evdev_read_key_caps(fd: i32, out_bits: *mut u8, out_errno: *mut i32) -> i32;
    fn os_evdev_read_id(fd: i32, out_id: *mut u16);
    fn os_evdev_grab(fd: i32, grab: i32, out_errno: *mut i32) -> i32;
    fn os_evdev_read_events(
        fd: i32,
        out_evs: *mut OsInputEvent,
        max_evs: u32,
        out_errno: *mut i32,
    ) -> i32;

    fn os_uinput_create(
        name: *const i8,
        id: *const u16,
        key_caps: *const u8,
        key_max_count: u32,
        out_errno: *mut i32,
    ) -> i32;
    fn os_uinput_write_batch(
        fd: i32,
        ops: *const OsUinputOp,
        count: u32,
        out_errno: *mut i32,
    ) -> i32;
    fn os_uinput_destroy(fd: i32);

    fn os_signalfd_open(out_errno: *mut i32) -> i32;
    fn os_signalfd_read(fd: i32, out_signo: *mut u32) -> i32;

    fn os_epoll_create(out_errno: *mut i32) -> i32;
    fn os_epoll_add(epfd: i32, fd: i32, token: u64, out_errno: *mut i32) -> i32;
    fn os_epoll_wait_events(
        epfd: i32,
        out: *mut OsEpollItem,
        max_evs: u32,
        timeout_ms: i32,
        out_errno: *mut i32,
    ) -> i32;

    fn os_sizeof_kernel_input_event() -> u32;
    fn os_sizeof_kernel_uinput_setup() -> u32;
    fn os_sizeof_kernel_epoll_event() -> u32;
    fn os_sizeof_kernel_hidraw_devinfo() -> u32;

    fn os_hidraw_open_corne_raw(
        path: *const i8,
        vendor_id: u16,
        product_id: u16,
        out_errno: *mut i32,
    ) -> i32;
    fn os_hidraw_read_packet(fd: i32, out_pkt: *mut u8, out_errno: *mut i32) -> i32;
    fn os_hidraw_write_packet(fd: i32, pkt: *const u8, out_errno: *mut i32) -> i32;
}

#[inline]
fn monotonic_ms() -> u64 {
    unsafe { os_clock_monotonic_ms() }
}

#[inline]
fn sd_notify(msg: &str) {
    unsafe {
        os_sd_notify(msg.as_ptr(), msg.len() as u32);
    }
}

fn parse_watchdog_interval_ms() -> Option<u64> {
    let usec = env::var("WATCHDOG_USEC").ok()?.parse::<u64>().ok()?;
    if usec < 200_000 {
        return None;
    }
    Some((usec / 2000).max(500))
}

struct OwnedFd(i32);

impl Drop for OwnedFd {
    fn drop(&mut self) {
        if self.0 >= 0 {
            unsafe { os_close_fd(self.0) };
            self.0 = -1;
        }
    }
}

struct EvdevDevice {
    fd: i32,
    grabbed: bool,
}

impl EvdevDevice {
    fn open(path: &Path) -> Result<Self, String> {
        let cpath = CString::new(path.as_os_str().as_bytes())
            .map_err(|_| "evdev path contains NUL".to_string())?;
        let mut errno = 0;
        let fd = unsafe { os_evdev_open(cpath.as_ptr(), &mut errno) };
        if fd < 0 {
            return Err(format!("open({}) failed (errno={errno})", path.display()));
        }
        Ok(Self { fd, grabbed: false })
    }

    fn read_key_bitmap(&self) -> Result<[u8; 96], i32> {
        let mut bits = [0u8; 96];
        let mut errno = 0;
        if unsafe { os_evdev_read_keys(self.fd, bits.as_mut_ptr(), &mut errno) } < 0 {
            return Err(errno);
        }
        Ok(bits)
    }

    fn read_key_capabilities(&self) -> Result<[u8; 96], i32> {
        let mut bits = [0u8; 96];
        let mut errno = 0;
        if unsafe { os_evdev_read_key_caps(self.fd, bits.as_mut_ptr(), &mut errno) } < 0 {
            return Err(errno);
        }
        Ok(bits)
    }

    fn read_input_id(&self) -> [u16; 4] {
        let mut id = [0u16; 4];
        unsafe { os_evdev_read_id(self.fd, id.as_mut_ptr()) };
        id
    }

    fn wait_all_keys_up(&self, max_wait_ms: u64) -> bool {
        let start = monotonic_ms();
        while monotonic_ms().saturating_sub(start) < max_wait_ms {
            match self.read_key_bitmap() {
                Ok(bits) if bits.iter().all(|&b| b == 0) => return true,
                Ok(_) => unsafe { os_sleep_ms(10) },
                Err(_) => return false,
            }
        }
        false
    }

    fn drain_until_empty(&self) {
        let mut discard = [OsInputEvent::default(); 64];
        let mut errno = 0;
        while unsafe { os_evdev_read_events(self.fd, discard.as_mut_ptr(), 64, &mut errno) } > 0 {}
    }

    fn grab_when_idle(&mut self) -> Result<(), String> {
        for _ in 0..3 {
            if !self.wait_all_keys_up(2000) {
                return Err(
                    "timed out waiting for all physical keys to release before grab".into(),
                );
            }
            let mut errno = 0;
            if unsafe { os_evdev_grab(self.fd, 1, &mut errno) } < 0 {
                return Err(format!("EVIOCGRAB(1) failed (errno={errno})"));
            }
            self.grabbed = true;
            if let Ok(bits) = self.read_key_bitmap()
                && bits.iter().all(|&b| b == 0)
            {
                self.drain_until_empty();
                return Ok(());
            }
            self.ungrab();
            unsafe { os_sleep_ms(30) };
        }
        Err("key remained pressed across grab retries; refusing to strand held key".into())
    }

    fn ungrab(&mut self) {
        if self.grabbed && self.fd >= 0 {
            let mut errno = 0;
            unsafe {
                let _ = os_evdev_grab(self.fd, 0, &mut errno);
            }
            self.grabbed = false;
        }
    }
}

impl Drop for EvdevDevice {
    fn drop(&mut self) {
        self.ungrab();
        if self.fd >= 0 {
            unsafe { os_close_fd(self.fd) };
            self.fd = -1;
        }
    }
}

struct UinputDevice {
    fd: i32,
    key_caps: [u8; 96],
}

impl UinputDevice {
    fn create(name: &str, id: [u16; 4], phys_key_caps: &[u8; 96]) -> Result<Self, String> {
        let cname = CString::new(name).map_err(|_| "uinput name contains NUL".to_string())?;
        let mut out_caps = *phys_key_caps;
        for code in 0x100usize..=0x15fusize {
            out_caps[code >> 3] &= !(1u8 << (code & 7));
        }
        for &code in &evkey::REQUIRED_SYNTH_KEYS {
            let c = code as usize;
            out_caps[c >> 3] |= 1u8 << (c & 7);
        }
        let mut errno = 0;
        let fd = unsafe {
            os_uinput_create(
                cname.as_ptr(),
                id.as_ptr(),
                out_caps.as_ptr(),
                KEY_MAX_COUNT as u32,
                &mut errno,
            )
        };
        if fd < 0 {
            return Err(format!("uinput setup failed (errno={errno})"));
        }
        Ok(Self {
            fd,
            key_caps: out_caps,
        })
    }

    fn write_ops(&self, ops: &[OsUinputOp]) -> bool {
        if ops.is_empty() {
            return true;
        }
        let mut errno = 0;
        let rc =
            unsafe { os_uinput_write_batch(self.fd, ops.as_ptr(), ops.len() as u32, &mut errno) };
        if rc < 0 {
            eprintln!("hrm-evdev: uinput write failed (errno={errno})");
            return false;
        }
        true
    }

    fn force_release_all_advertised(&self) {
        let mut ops = [OsUinputOp::default(); 128];
        let mut len = 0usize;
        for code in 1usize..KEY_MAX_COUNT {
            if ((self.key_caps[code >> 3] >> (code & 7)) & 1) == 0 {
                continue;
            }
            ops[len] = OsUinputOp {
                ev_type: EV_KEY,
                code: code as u16,
                value: 0,
            };
            len += 1;
            if len == ops.len() - 1 {
                ops[len] = OsUinputOp {
                    ev_type: EV_SYN,
                    code: SYN_REPORT,
                    value: 0,
                };
                let _ = self.write_ops(&ops[..=len]);
                len = 0;
            }
        }
        if len > 0 {
            ops[len] = OsUinputOp {
                ev_type: EV_SYN,
                code: SYN_REPORT,
                value: 0,
            };
            let _ = self.write_ops(&ops[..=len]);
        }
    }

    fn flush_wire_out(&self, out: &mut WireOut) -> bool {
        let had_overflow = out.overflow_drops > 0;
        if had_overflow {
            eprintln!(
                "hrm-evdev: WireOut overflow ({} drops); resyncing wire",
                out.overflow_drops
            );
            out.overflow_drops = 0;
        }
        if out.is_empty() {
            return !had_overflow;
        }
        let slice = out.as_slice();
        let mut ops = [OsUinputOp::default(); 256];
        let count = slice.len().min(ops.len());
        for (i, &op) in slice.iter().take(count).enumerate() {
            ops[i] = match op {
                WireOp::Key { code, pressed } => OsUinputOp {
                    ev_type: EV_KEY,
                    code,
                    value: i32::from(pressed),
                },
                WireOp::Syn => OsUinputOp {
                    ev_type: EV_SYN,
                    code: SYN_REPORT,
                    value: 0,
                },
            };
        }
        let ok = !had_overflow && self.write_ops(&ops[..count]);
        out.clear();
        ok
    }
}

impl Drop for UinputDevice {
    fn drop(&mut self) {
        if self.fd >= 0 {
            unsafe { os_uinput_destroy(self.fd) };
            self.fd = -1;
        }
    }
}

fn epoll_add(epfd: i32, fd: i32, token: u64) -> Result<(), String> {
    let mut errno = 0;
    if unsafe { os_epoll_add(epfd, fd, token, &mut errno) } < 0 {
        return Err(format!(
            "epoll_ctl(ADD, tok={token}) failed (errno={errno})"
        ));
    }
    Ok(())
}

struct CliConfig {
    device: PathBuf,
    corne_hidraw_path: Option<PathBuf>,
    uinput_name: String,
    params_path: Option<PathBuf>,
    stats_path: Option<PathBuf>,
    report_stats_path: Option<PathBuf>,
    dry_run_check: bool,
}

fn parse_cli() -> CliConfig {
    let mut cfg = CliConfig {
        device: PathBuf::from(DEFAULT_DEVICE),
        corne_hidraw_path: None,
        uinput_name: DEFAULT_UINPUT_NAME.to_string(),
        params_path: None,
        stats_path: None,
        report_stats_path: None,
        dry_run_check: false,
    };
    let args: Vec<String> = env::args().skip(1).collect();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--device" if i + 1 < args.len() => {
                cfg.device = PathBuf::from(&args[i + 1]);
                i += 2;
            }
            "--corne-hidraw" if i + 1 < args.len() => {
                cfg.corne_hidraw_path = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--name" if i + 1 < args.len() => {
                cfg.uinput_name = args[i + 1].clone();
                i += 2;
            }
            "--params" if i + 1 < args.len() => {
                cfg.params_path = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--stats-file" if i + 1 < args.len() => {
                cfg.stats_path = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--report-stats" if i + 1 < args.len() => {
                cfg.report_stats_path = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--dry-run-check" => {
                cfg.dry_run_check = true;
                i += 1;
            }
            "--help" | "-h" => {
                println!(
                    "hrm-evdev — Linux evdev -> HrmKernel -> uinput keyboard daemon & Corne stats receiver\n\
                     Options:\n\
                     \x20 --device <path>       Physical keyboard evdev (default: {DEFAULT_DEVICE})\n\
                     \x20 --corne-hidraw <path> Listen on Corne Raw HID (/dev/hidrawN) for idle-flushed stats only\n\
                     \x20 --name <name>         Virtual uinput device name (default: {DEFAULT_UINPUT_NAME})\n\
                     \x20 --params <file>       Optional binary HRMP parameter file (SIGUSR1 reloads)\n\
                     \x20 --stats-file <file>   Optional privacy-safe aggregate misfire stats JSON (idle-flushed)\n\
                     \x20 --report-stats <file> Print human-readable calibration summary from a stats JSON and exit\n\
                     \x20 --dry-run-check       Verify kernel UAPI sizes and parameters without opening devices\n\
                     Safety: zero sockets/IPC; SIGINT/SIGTERM/SIGHUP release all keys cleanly; LCtrl+LAlt+Backspace exits with code 42."
                );
                process::exit(0);
            }
            other => {
                eprintln!("Unknown argument: {other} (try --help)");
                process::exit(2);
            }
        }
    }
    cfg
}

fn load_stats_file(path: &Path) -> Result<Option<MisfireStats>, String> {
    let cpath = CString::new(path.as_os_str().as_bytes())
        .map_err(|_| "stats path contains NUL".to_string())?;
    let mut buf = vec![0u8; MAX_STATS_FILE_BYTES];
    let mut errno = 0;
    let n = unsafe {
        os_read_regular_file_bounded(
            cpath.as_ptr(),
            buf.as_mut_ptr(),
            MAX_STATS_FILE_BYTES as u32,
            &mut errno,
        )
    };
    if n < 0 {
        if errno == 2 {
            // ENOENT: first run before stats file exists
            return Ok(None);
        }
        return Err(format!(
            "failed to read regular stats file {} (errno={errno})",
            path.display()
        ));
    }
    let text = std::str::from_utf8(&buf[..n as usize])
        .map_err(|_| format!("stats file {} is not valid UTF-8", path.display()))?;
    MisfireStats::from_json(text)
        .map(Some)
        .map_err(|e| format!("invalid stats JSON in {}: {e}", path.display()))
}

fn write_stats_file_atomic(path: &Path, stats: &MisfireStats) -> Result<(), String> {
    let mut tmp_os = path.as_os_str().to_os_string();
    tmp_os.push(".tmp");
    let ctmp =
        CString::new(tmp_os.as_bytes()).map_err(|_| "stats tmp path contains NUL".to_string())?;
    let cfinal = CString::new(path.as_os_str().as_bytes())
        .map_err(|_| "stats path contains NUL".to_string())?;
    let payload = stats.to_json_pretty();
    let bytes = payload.as_bytes();
    if bytes.len() > MAX_STATS_FILE_BYTES {
        return Err(format!(
            "serialized stats exceed {MAX_STATS_FILE_BYTES} bytes"
        ));
    }
    let mut errno = 0;
    let rc = unsafe {
        os_write_atomic_regular_file(
            ctmp.as_ptr(),
            cfinal.as_ptr(),
            bytes.as_ptr(),
            bytes.len() as u32,
            STATS_FILE_MODE,
            &mut errno,
        )
    };
    if rc < 0 {
        return Err(format!(
            "failed atomic stats write to {} (errno={errno})",
            path.display()
        ));
    }
    Ok(())
}

fn load_params(path: Option<&Path>) -> Result<HrmParams, String> {
    match path {
        Some(p) => {
            let cpath = CString::new(p.as_os_str().as_bytes())
                .map_err(|_| "params path contains NUL".to_string())?;
            let mut buf = [0u8; MAX_PARAMS_FILE_BYTES];
            let mut errno = 0;
            let n = unsafe {
                os_read_regular_file_bounded(
                    cpath.as_ptr(),
                    buf.as_mut_ptr(),
                    MAX_PARAMS_FILE_BYTES as u32,
                    &mut errno,
                )
            };
            if n < 0 {
                return Err(format!(
                    "failed to read regular params file {} (errno={errno})",
                    p.display()
                ));
            }
            HrmParams::from_bytes(&buf[..n as usize])
                .map_err(|e| format!("invalid HRMP params {}: {e}", p.display()))
        }
        None => Ok(laptop_default_profile()),
    }
}

fn flush_uinput(uinput: &UinputDevice, mapper: &mut LaptopMapper, wire_out: &mut WireOut) {
    if !uinput.flush_wire_out(wire_out) {
        wire_out.clear();
        mapper.release_all(wire_out);
        wire_out.clear();
        uinput.force_release_all_advertised();
    }
    mapper.clear_telemetry_packets();
}

fn is_usb_disconnect_errno(errno: i32) -> bool {
    // ENOENT(2), EIO(5), ENXIO(6), ENODEV(19), ESHUTDOWN(108)
    matches!(errno, 2 | 5 | 6 | 19 | 108)
}

fn flush_corne_stats(stats_path: Option<&Path>, session: &mut CorneStatsSession) -> bool {
    if let (Some(path), Some(stats)) = (stats_path, session.stats())
        && session.dirty()
    {
        match write_stats_file_atomic(path, stats) {
            Ok(()) => {
                session.clear_dirty();
                return true;
            }
            Err(e) => eprintln!("hrm-evdev: Corne stats flush failed: {e}"),
        }
    }
    false
}

fn run_corne_hidraw(hidraw_path: &Path, stats_path: Option<&Path>) -> i32 {
    let mut sig_err = 0;
    let sig_raw = unsafe { os_signalfd_open(&mut sig_err) };
    if sig_raw < 0 {
        eprintln!("hrm-evdev: signalfd failed (errno={sig_err})");
        return 1;
    }
    let sig_fd = OwnedFd(sig_raw);

    let cpath = match CString::new(hidraw_path.as_os_str().as_bytes()) {
        Ok(c) => c,
        Err(_) => {
            eprintln!("hrm-evdev: hidraw path contains NUL");
            return 1;
        }
    };
    let mut open_err = 0;
    let hid_raw = unsafe {
        os_hidraw_open_corne_raw(
            cpath.as_ptr(),
            CORNE_VENDOR_ID,
            CORNE_PRODUCT_ID,
            &mut open_err,
        )
    };
    if hid_raw == -2 {
        eprintln!(
            "hrm-evdev: {} does not expose QMK Raw HID (0xFF60:0x0061); exiting cleanly",
            hidraw_path.display()
        );
        return 0;
    }
    if hid_raw < 0 {
        if is_usb_disconnect_errno(open_err) {
            eprintln!(
                "hrm-evdev: Corne disconnected during open on {} (errno={open_err}); exiting cleanly",
                hidraw_path.display()
            );
            return 0;
        }
        eprintln!(
            "hrm-evdev: failed to open Corne hidraw {} (errno={open_err})",
            hidraw_path.display()
        );
        return 1;
    }
    let hid_fd = OwnedFd(hid_raw);

    let mut ep_err = 0;
    let epfd_raw = unsafe { os_epoll_create(&mut ep_err) };
    if epfd_raw < 0 {
        eprintln!("hrm-evdev: epoll_create1 failed (errno={ep_err})");
        return 1;
    }
    let epoll_fd = OwnedFd(epfd_raw);

    if let Err(e) = epoll_add(epoll_fd.0, hid_fd.0, TOK_HIDRAW)
        .and_then(|_| epoll_add(epoll_fd.0, sig_fd.0, TOK_SIGNAL))
    {
        eprintln!("hrm-evdev: {e}");
        return 1;
    }

    let loaded = match stats_path {
        Some(p) => match load_stats_file(p) {
            Ok(v) => v,
            Err(e) => {
                eprintln!("hrm-evdev: starting fresh Corne stats ({e})");
                None
            }
        },
        None => None,
    };
    let mut session = CorneStatsSession::from_persisted(loaded);

    let ping = encode_packet(&HidMessage::Ping { nonce: 0x4852 });
    let mut wr_err = 0;
    if unsafe { os_hidraw_write_packet(hid_fd.0, ping.as_ptr(), &mut wr_err) } < 0 {
        if is_usb_disconnect_errno(wr_err) {
            eprintln!(
                "hrm-evdev: Corne disconnected during ping on {} (errno={wr_err}); exiting cleanly",
                hidraw_path.display()
            );
            return 0;
        }
        eprintln!(
            "hrm-evdev: Corne Raw HID ping failed on {} (errno={wr_err})",
            hidraw_path.display()
        );
        return 1;
    }

    eprintln!(
        "hrm-evdev corne-stats active: {} -> {}",
        hidraw_path.display(),
        stats_path
            .map(|p| p.display().to_string())
            .unwrap_or_else(|| "(disabled)".to_string()),
    );

    let start_ms = monotonic_ms();
    let mut last_pkt_ms = start_ms;
    let mut last_flush_ms = start_ms.saturating_sub(STATS_MIN_INTERVAL_MS);
    let mut last_ping_ms = start_ms;
    let mut ping_retries: u32 = 0;
    let mut handshake_done = false;
    let mut ep_events = [OsEpollItem::default(); 8];
    let mut pkt = [0u8; HID_PACKET_SIZE];

    'corne_loop: loop {
        loop {
            let mut rd_err = 0;
            let rc = unsafe { os_hidraw_read_packet(hid_fd.0, pkt.as_mut_ptr(), &mut rd_err) };
            if rc < 0 {
                eprintln!(
                    "hrm-evdev: Corne disconnected on {} (errno={rd_err})",
                    hidraw_path.display()
                );
                break 'corne_loop;
            }
            if rc == 0 {
                break;
            }
            if let Ok(msg) = decode_packet(&pkt) {
                if matches!(msg, HidMessage::Pong { .. } | HidMessage::StatsSlotDelta(_)) {
                    handshake_done = true;
                }
                session.ingest(&msg);
                last_pkt_ms = monotonic_ms();
            }
        }

        let now = monotonic_ms();
        if !handshake_done
            && ping_retries < PING_MAX_RETRIES
            && now.saturating_sub(last_ping_ms) >= PING_RETRY_INTERVAL_MS
        {
            let mut retry_err = 0;
            if unsafe { os_hidraw_write_packet(hid_fd.0, ping.as_ptr(), &mut retry_err) } < 0 {
                if is_usb_disconnect_errno(retry_err) {
                    eprintln!(
                        "hrm-evdev: Corne disconnected during ping retry on {} (errno={retry_err})",
                        hidraw_path.display()
                    );
                    break 'corne_loop;
                }
                eprintln!(
                    "hrm-evdev: Corne Raw HID ping retry failed on {} (errno={retry_err})",
                    hidraw_path.display()
                );
                break 'corne_loop;
            }
            ping_retries += 1;
            last_ping_ms = now;
        }

        if stats_path.is_some()
            && session.dirty()
            && now.saturating_sub(last_pkt_ms) >= HID_BURST_SETTLE_MS
            && now.saturating_sub(last_flush_ms) >= STATS_MIN_INTERVAL_MS
        {
            let _ = flush_corne_stats(stats_path, &mut session);
            last_flush_ms = now;
        }

        let mut next_rel: Option<u64> = None;
        if !handshake_done && ping_retries < PING_MAX_RETRIES {
            let rem = PING_RETRY_INTERVAL_MS
                .saturating_sub(now.saturating_sub(last_ping_ms))
                .max(1);
            next_rel = Some(rem);
        }
        if stats_path.is_some() && session.dirty() {
            let flush_at = last_pkt_ms
                .saturating_add(HID_BURST_SETTLE_MS)
                .max(last_flush_ms.saturating_add(STATS_MIN_INTERVAL_MS));
            let rem = flush_at.saturating_sub(now).max(1);
            next_rel = Some(match next_rel {
                Some(cur) => cur.min(rem),
                None => rem,
            });
        }
        let timeout_ms: i32 = match next_rel {
            Some(ms) => ms.min(i32::MAX as u64) as i32,
            None => -1,
        };

        let mut ep_errno = 0;
        let n = unsafe {
            os_epoll_wait_events(
                epoll_fd.0,
                ep_events.as_mut_ptr(),
                ep_events.len() as u32,
                timeout_ms,
                &mut ep_errno,
            )
        };
        if n < 0 {
            eprintln!("hrm-evdev: epoll_wait error (errno={ep_errno})");
            let _ = flush_corne_stats(stats_path, &mut session);
            return 1;
        }
        if n == 0 {
            continue;
        }

        let mut saw_signal = false;
        for ev in &ep_events[..n as usize] {
            match ev.token {
                TOK_SIGNAL => saw_signal = true,
                TOK_HIDRAW if ev.hangup_or_err != 0 && ev.readable == 0 => {
                    eprintln!(
                        "hrm-evdev: Corne Raw HID hangup on {}",
                        hidraw_path.display()
                    );
                    break 'corne_loop;
                }
                _ => {}
            }
        }

        if saw_signal {
            loop {
                let mut signo = 0u32;
                let kind = unsafe { os_signalfd_read(sig_fd.0, &mut signo) };
                match kind {
                    1 => {
                        if flush_corne_stats(stats_path, &mut session) {
                            last_flush_ms = monotonic_ms();
                        }
                    }
                    2 => {
                        eprintln!("hrm-evdev: corne-stats shutdown signal {signo}");
                        break 'corne_loop;
                    }
                    _ => break,
                }
            }
        }
    }

    let _ = flush_corne_stats(stats_path, &mut session);
    0
}

fn main() {
    let cfg = parse_cli();
    if let Some(report_path) = cfg.report_stats_path.as_deref() {
        match load_stats_file(report_path) {
            Ok(Some(stats)) => {
                print!("{}", stats.format_report());
                return;
            }
            Ok(None) => {
                eprintln!("hrm-evdev: stats file not found: {}", report_path.display());
                process::exit(1);
            }
            Err(e) => {
                eprintln!("hrm-evdev: {e}");
                process::exit(1);
            }
        }
    }

    let params = match load_params(cfg.params_path.as_deref()) {
        Ok(p) => p,
        Err(e) => {
            eprintln!("hrm-evdev: {e}");
            process::exit(1);
        }
    };

    if cfg.dry_run_check {
        let (sz_ie, sz_ui, sz_ep, sz_hd) = unsafe {
            (
                os_sizeof_kernel_input_event(),
                os_sizeof_kernel_uinput_setup(),
                os_sizeof_kernel_epoll_event(),
                os_sizeof_kernel_hidraw_devinfo(),
            )
        };
        println!(
            "hrm-evdev dry-run OK: abi=v{} param_hash=0x{:08X} sizeof(input_event)={} sizeof(uinput_setup)={} sizeof(epoll_event)={} sizeof(hidraw_devinfo)={}",
            HID_VERSION, params.param_hash, sz_ie, sz_ui, sz_ep, sz_hd,
        );
        return;
    }

    if let Some(hidraw_path) = cfg.corne_hidraw_path.as_deref() {
        let code = run_corne_hidraw(hidraw_path, cfg.stats_path.as_deref());
        if code != 0 {
            process::exit(code);
        }
        return;
    }

    let mut mlock_err = 0;
    if unsafe { os_mlock_current(&mut mlock_err) } < 0 {
        eprintln!("hrm-evdev: mlockall(MCL_CURRENT) skipped (errno={mlock_err}, non-fatal)");
    }

    let mut sig_err = 0;
    let sig_raw = unsafe { os_signalfd_open(&mut sig_err) };
    if sig_raw < 0 {
        eprintln!("hrm-evdev: signalfd failed (errno={sig_err})");
        process::exit(1);
    }
    let sig_fd = OwnedFd(sig_raw);

    let mut evdev = match EvdevDevice::open(&cfg.device) {
        Ok(d) => d,
        Err(e) => {
            eprintln!("hrm-evdev: {e}");
            process::exit(1);
        }
    };
    let phys_caps = match evdev.read_key_capabilities() {
        Ok(c) => c,
        Err(errno) => {
            eprintln!("hrm-evdev: EVIOCGBIT(EV_KEY) failed (errno={errno})");
            process::exit(1);
        }
    };
    let phys_id = evdev.read_input_id();

    let uinput = match UinputDevice::create(&cfg.uinput_name, phys_id, &phys_caps) {
        Ok(u) => u,
        Err(e) => {
            eprintln!("hrm-evdev: {e}");
            process::exit(1);
        }
    };

    unsafe { os_sleep_ms(100) };
    if let Err(e) = evdev.grab_when_idle() {
        eprintln!("hrm-evdev: {e}");
        process::exit(1);
    }

    let mut ep_err = 0;
    let epfd_raw = unsafe { os_epoll_create(&mut ep_err) };
    if epfd_raw < 0 {
        eprintln!("hrm-evdev: epoll_create1 failed (errno={ep_err})");
        process::exit(1);
    }
    let epoll_fd = OwnedFd(epfd_raw);

    if let Err(e) = epoll_add(epoll_fd.0, evdev.fd, TOK_EVDEV)
        .and_then(|_| epoll_add(epoll_fd.0, sig_fd.0, TOK_SIGNAL))
    {
        eprintln!("hrm-evdev: {e}");
        process::exit(1);
    }

    let boot_epoch = (((unsafe { os_clock_realtime_ms() }) / 1000) & 0xFFFF).max(1) as u16;
    let watchdog_ms = parse_watchdog_interval_ms();
    let mut last_watchdog_ms = monotonic_ms();

    sd_notify("READY=1\nSTATUS=Grabbing keyboard via HrmKernel");
    eprintln!(
        "hrm-evdev active: {} -> '{}' | param_hash=0x{:08X} | panic=LCtrl+LAlt+Bspc | reload=SIGUSR1",
        cfg.device.display(),
        cfg.uinput_name,
        params.param_hash,
    );

    let mut mapper = LaptopMapper::new(params, boot_epoch, 1);
    if let Some(stats_path) = cfg.stats_path.as_deref() {
        let loaded = match load_stats_file(stats_path) {
            Ok(v) => v,
            Err(e) => {
                eprintln!("hrm-evdev: starting fresh stats ({e})");
                None
            }
        };
        mapper.load_persisted_stats(loaded);
    }
    let mut wire_out = WireOut::new();
    let mut last_event_ms: u64 = monotonic_ms();
    let mut last_key_activity_ms: u64 = last_event_ms;
    let mut last_stats_flush_ms: u64 = last_event_ms.saturating_sub(STATS_MIN_INTERVAL_MS);
    let mut last_sleep_delta: u64 = unsafe { os_clock_boottime_ms() }.saturating_sub(last_event_ms);
    let mut ep_events = [OsEpollItem::default(); 8];
    let mut in_buf = [OsInputEvent::default(); 64];
    let mut exit_code: i32 = 0;

    'event_loop: loop {
        let t0 = monotonic_ms();
        let cur_sleep_delta = unsafe { os_clock_boottime_ms() }.saturating_sub(t0);
        if cur_sleep_delta.saturating_sub(last_sleep_delta) > 1000 {
            last_event_ms = last_event_ms.max(t0);
            let bits = evdev.read_key_bitmap().ok();
            mapper.on_suspend_resume(bits.as_ref(), last_event_ms as u32, &mut wire_out);
            flush_uinput(&uinput, &mut mapper, &mut wire_out);
        }
        last_sleep_delta = cur_sleep_delta;

        'ev_drain: loop {
            let mut errno = 0;
            let count =
                unsafe { os_evdev_read_events(evdev.fd, in_buf.as_mut_ptr(), 64, &mut errno) };
            if count < 0 {
                eprintln!("hrm-evdev: evdev read error (errno={errno})");
                exit_code = 1;
                break 'event_loop;
            }
            if count == 0 {
                break;
            }
            for ie in &in_buf[..count as usize] {
                if ie.time_ms > last_event_ms {
                    last_event_ms = ie.time_ms;
                }
                if ie.ev_type == EV_SYN && ie.code == SYN_DROPPED {
                    eprintln!("hrm-evdev: SYN_DROPPED; draining queue and resyncing EVIOCGKEY");
                    evdev.drain_until_empty();
                    last_event_ms = last_event_ms.max(monotonic_ms());
                    if let Ok(bits) = evdev.read_key_bitmap() {
                        mapper.on_resync_bitmap(&bits, last_event_ms as u32, &mut wire_out);
                    }
                    flush_uinput(&uinput, &mut mapper, &mut wire_out);
                    if mapper.is_panic_chord_held() {
                        eprintln!(
                            "hrm-evdev: panic chord (LCtrl+LAlt+Bspc) detected on resync; exiting"
                        );
                        exit_code = 42;
                        break 'event_loop;
                    }
                    break 'ev_drain;
                }
                if ie.ev_type != EV_KEY || (ie.value != 0 && ie.value != 1) {
                    continue;
                }
                last_key_activity_ms = last_event_ms;
                mapper.on_evdev_key(ie.code, ie.value == 1, last_event_ms as u32, &mut wire_out);
                flush_uinput(&uinput, &mut mapper, &mut wire_out);
                if mapper.is_panic_chord_held() {
                    eprintln!(
                        "hrm-evdev: panic chord (LCtrl+LAlt+Bspc) triggered; releasing all keys"
                    );
                    exit_code = 42;
                    break 'event_loop;
                }
            }
        }

        if t0 >= last_event_ms {
            last_event_ms = t0;
            mapper.on_tick(last_event_ms as u32, &mut wire_out);
            flush_uinput(&uinput, &mut mapper, &mut wire_out);
        }

        if let Some(stats_path) = cfg.stats_path.as_deref()
            && mapper.stats_dirty()
            && !mapper.kernel.has_pending()
            && mapper.wire_bits().is_empty()
            && last_event_ms.saturating_sub(last_key_activity_ms) >= STATS_IDLE_QUIET_MS
            && last_event_ms.saturating_sub(last_stats_flush_ms) >= STATS_MIN_INTERVAL_MS
        {
            match write_stats_file_atomic(stats_path, mapper.stats()) {
                Ok(()) => {
                    mapper.clear_stats_dirty();
                    last_stats_flush_ms = last_event_ms;
                }
                Err(e) => {
                    eprintln!("hrm-evdev: {e}");
                    last_stats_flush_ms = last_event_ms;
                }
            }
        }

        if let Some(wd) = watchdog_ms
            && last_event_ms.saturating_sub(last_watchdog_ms) >= wd
        {
            sd_notify("WATCHDOG=1");
            last_watchdog_ms = last_event_ms;
        }
        let mut next_rel = mapper
            .next_deadline_ms(last_event_ms as u32)
            .map(|rel| rel.max(1) as u64);
        if cfg.stats_path.is_some() && mapper.stats_dirty() {
            let flush_at = last_key_activity_ms
                .saturating_add(STATS_IDLE_QUIET_MS)
                .max(last_stats_flush_ms.saturating_add(STATS_MIN_INTERVAL_MS));
            let stats_rem = flush_at.saturating_sub(last_event_ms).max(1);
            next_rel = Some(match next_rel {
                Some(cur) => cur.min(stats_rem),
                None => stats_rem,
            });
        }
        if let Some(wd) = watchdog_ms {
            let wd_rem = last_watchdog_ms
                .saturating_add(wd)
                .saturating_sub(last_event_ms)
                .max(1);
            next_rel = Some(match next_rel {
                Some(cur) => cur.min(wd_rem),
                None => wd_rem,
            });
        }
        let timeout_ms: i32 = match next_rel {
            Some(ms) => ms.min(i32::MAX as u64) as i32,
            None => -1,
        };

        let mut ep_errno = 0;
        let n = unsafe {
            os_epoll_wait_events(
                epoll_fd.0,
                ep_events.as_mut_ptr(),
                ep_events.len() as u32,
                timeout_ms,
                &mut ep_errno,
            )
        };
        if n < 0 {
            eprintln!("hrm-evdev: epoll_wait error (errno={ep_errno})");
            exit_code = 1;
            break;
        }
        if n == 0 {
            continue;
        }

        let mut saw_signal = false;
        for ev in &ep_events[..n as usize] {
            match ev.token {
                TOK_SIGNAL => saw_signal = true,
                TOK_EVDEV if ev.hangup_or_err != 0 && ev.readable == 0 => {
                    eprintln!("hrm-evdev: input device disconnected");
                    exit_code = 1;
                    break 'event_loop;
                }
                _ => {}
            }
        }

        if saw_signal {
            loop {
                let mut signo = 0u32;
                let kind = unsafe { os_signalfd_read(sig_fd.0, &mut signo) };
                match kind {
                    1 => {
                        match load_params(cfg.params_path.as_deref()) {
                            Ok(new_p) => {
                                let h = new_p.param_hash;
                                mapper.update_params(new_p);
                                eprintln!(
                                    "hrm-evdev: SIGUSR1 reloaded params (param_hash=0x{h:08X})"
                                );
                            }
                            Err(e) => {
                                eprintln!(
                                    "hrm-evdev: SIGUSR1 reload rejected (keeping active params): {e}"
                                );
                            }
                        }
                        if let Some(stats_path) = cfg.stats_path.as_deref() {
                            match write_stats_file_atomic(stats_path, mapper.stats()) {
                                Ok(()) => {
                                    mapper.clear_stats_dirty();
                                    last_stats_flush_ms = monotonic_ms();
                                }
                                Err(e) => eprintln!("hrm-evdev: SIGUSR1 stats flush failed: {e}"),
                            }
                        }
                    }
                    2 => {
                        eprintln!("hrm-evdev: shutdown signal {signo}; releasing all keys cleanly");
                        break 'event_loop;
                    }
                    _ => break,
                }
            }
        }
    }

    sd_notify("STOPPING=1");
    wire_out.clear();
    mapper.release_all(&mut wire_out);
    let _ = uinput.flush_wire_out(&mut wire_out);
    evdev.ungrab();
    if let Some(stats_path) = cfg.stats_path.as_deref()
        && mapper.stats_dirty()
        && let Err(e) = write_stats_file_atomic(stats_path, mapper.stats())
    {
        eprintln!("hrm-evdev: shutdown stats flush failed: {e}");
    }
    drop(uinput);
    drop(evdev);
    if exit_code != 0 {
        process::exit(exit_code);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::fs::symlink;

    #[test]
    fn load_params_accepts_regular_hrmp_and_rejects_symlinks_char_devs_and_oversized() {
        let dir = env::temp_dir().join(format!("hrm_params_test_{}", process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();

        let valid = dir.join("valid.params");
        let expected = laptop_default_profile();
        std::fs::write(&valid, expected.to_bytes()).unwrap();
        let loaded = load_params(Some(&valid)).expect("valid HRMP must load");
        assert_eq!(loaded.param_hash, expected.param_hash);

        let link = dir.join("symlink.params");
        symlink(&valid, &link).unwrap();
        assert!(
            load_params(Some(&link)).is_err(),
            "symlink must fail O_NOFOLLOW"
        );

        assert!(
            load_params(Some(Path::new("/dev/null"))).is_err(),
            "character device must fail S_ISREG"
        );

        let huge = dir.join("huge.params");
        std::fs::write(&huge, vec![0u8; MAX_PARAMS_FILE_BYTES + 1]).unwrap();
        assert!(
            load_params(Some(&huge)).is_err(),
            "oversized file must fail EFBIG"
        );

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn stats_file_atomic_write_roundtrip_and_symlink_rejection() {
        let dir = env::temp_dir().join(format!("hrm_stats_test_{}", process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();

        let stats_path = dir.join("stats.json");
        assert_eq!(load_stats_file(&stats_path).unwrap(), None);

        let mut stats = MisfireStats::roll_or_resume(None, laptop_default_profile().param_hash);
        stats.slots[3].taps = 42;
        stats.slots[3].holds = 7;
        stats.slots[3].false_tap = 1;
        write_stats_file_atomic(&stats_path, &stats).expect("atomic stats write must succeed");
        let loaded = load_stats_file(&stats_path)
            .expect("stats read must succeed")
            .expect("stats must exist");
        assert_eq!(loaded, stats);

        let link = dir.join("symlink_stats.json");
        symlink(&stats_path, &link).unwrap();
        assert!(
            load_stats_file(&link).is_err(),
            "symlink stats path must fail O_NOFOLLOW"
        );

        let _ = std::fs::remove_dir_all(&dir);
    }
}
