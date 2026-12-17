/*
 * Portable Linux OS shim for hrm-evdev.
 * Compiles directly against system UAPI and libc headers (<linux/input.h>, <linux/uinput.h>,
 * <sys/epoll.h>, <sys/signalfd.h>, <sys/socket.h>) so Rust never hardcodes architecture-specific
 * ioctl numbers or struct layouts.
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <errno.h>
#include <fcntl.h>
#include <linux/hidraw.h>
#include <linux/input.h>
#include <linux/uinput.h>
#include <signal.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/epoll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/signalfd.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

typedef struct {
    uint64_t time_ms;
    uint16_t ev_type;
    uint16_t code;
    int32_t  value;
} os_input_event_t;

typedef struct {
    uint16_t ev_type;
    uint16_t code;
    int32_t  value;
} os_uinput_op_t;

typedef struct {
    uint64_t token;
    uint8_t  readable;
    uint8_t  hangup_or_err;
    uint8_t  _pad[6];
} os_epoll_item_t;

static uint64_t clock_ms_impl(clockid_t clk) {
    struct timespec ts;
    if (clock_gettime(clk, &ts) != 0) {
        return 0u;
    }
    uint64_t sec = (ts.tv_sec > 0) ? (uint64_t)ts.tv_sec : 0u;
    uint64_t nsec = (ts.tv_nsec > 0) ? (uint64_t)ts.tv_nsec : 0u;
    return sec * 1000u + (nsec / 1000000u);
}

uint64_t os_clock_monotonic_ms(void) {
    return clock_ms_impl(CLOCK_MONOTONIC);
}

uint64_t os_clock_boottime_ms(void) {
    return clock_ms_impl(CLOCK_BOOTTIME);
}

uint64_t os_clock_realtime_ms(void) {
    return clock_ms_impl(CLOCK_REALTIME);
}

void os_sleep_ms(uint64_t ms) {
    struct timespec req;
    req.tv_sec = (time_t)(ms / 1000u);
    req.tv_nsec = (long)((ms % 1000u) * 1000000u);
    (void)nanosleep(&req, NULL);
}

int os_mlock_current(int *out_errno) {
    if (mlockall(MCL_CURRENT) < 0) {
        *out_errno = errno;
        return -1;
    }
    return 0;
}

void os_close_fd(int fd) {
    if (fd >= 0) {
        (void)close(fd);
    }
}

int os_read_regular_file_bounded(const char *path, uint8_t *out_buf, uint32_t cap, int *out_errno) {
    int fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC | O_NOFOLLOW);
    if (fd < 0) {
        *out_errno = errno;
        return -1;
    }
    struct stat st;
    if (fstat(fd, &st) != 0) {
        *out_errno = errno;
        (void)close(fd);
        return -1;
    }
    if (!S_ISREG(st.st_mode)) {
        *out_errno = EINVAL;
        (void)close(fd);
        return -1;
    }
    if (st.st_size < 0 || (uint64_t)st.st_size > (uint64_t)cap) {
        *out_errno = EFBIG;
        (void)close(fd);
        return -1;
    }
    uint32_t total = 0u;
    while (total < cap) {
        ssize_t r = read(fd, out_buf + total, (size_t)(cap - total));
        if (r > 0) {
            total += (uint32_t)r;
        } else if (r == 0) {
            break;
        } else if (errno == EINTR) {
            continue;
        } else {
            *out_errno = errno;
            (void)close(fd);
            return -1;
        }
    }
    (void)close(fd);
    return (int)total;
}

int os_write_atomic_regular_file(const char *tmp_path, const char *final_path,
                                 const uint8_t *buf, uint32_t len, uint32_t mode,
                                 int *out_errno) {
    if (unlink(tmp_path) < 0 && errno != ENOENT) {
        *out_errno = errno;
        return -1;
    }
    int fd = open(tmp_path, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, (mode_t)mode);
    if (fd < 0) {
        *out_errno = errno;
        return -1;
    }
    uint32_t written = 0u;
    while (written < len) {
        ssize_t r = write(fd, buf + written, (size_t)(len - written));
        if (r > 0) {
            written += (uint32_t)r;
        } else if (r < 0 && errno == EINTR) {
            continue;
        } else {
            *out_errno = (r < 0) ? errno : EIO;
            (void)close(fd);
            (void)unlink(tmp_path);
            return -1;
        }
    }
    if (fsync(fd) < 0) {
        *out_errno = errno;
        (void)close(fd);
        (void)unlink(tmp_path);
        return -1;
    }
    if (close(fd) < 0) {
        *out_errno = errno;
        (void)unlink(tmp_path);
        return -1;
    }
    if (rename(tmp_path, final_path) < 0) {
        *out_errno = errno;
        (void)unlink(tmp_path);
        return -1;
    }
    return 0;
}

void os_sd_notify(const char *msg, uint32_t msg_len) {
    const char *sock_path = getenv("NOTIFY_SOCKET");
    if (sock_path == NULL || sock_path[0] == '\0') {
        return;
    }
    size_t path_len = strlen(sock_path);
    struct sockaddr_un addr;
    memset(&addr, 0, sizeof(addr));
    if (path_len >= sizeof(addr.sun_path) - 1u) {
        return;
    }
    int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (fd < 0) {
        return;
    }
    addr.sun_family = AF_UNIX;
    socklen_t addr_len;
    if (sock_path[0] == '@') {
        addr.sun_path[0] = '\0';
        memcpy(&addr.sun_path[1], &sock_path[1], path_len - 1u);
        addr_len = (socklen_t)(offsetof(struct sockaddr_un, sun_path) + path_len);
    } else {
        memcpy(addr.sun_path, sock_path, path_len);
        addr_len = (socklen_t)(offsetof(struct sockaddr_un, sun_path) + path_len + 1u);
    }
    (void)sendto(fd, msg, (size_t)msg_len, MSG_NOSIGNAL,
                 (const struct sockaddr *)&addr, addr_len);
    (void)close(fd);
}

int os_evdev_open(const char *path, int *out_errno) {
    int fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        *out_errno = errno;
        return -1;
    }
    int clk = CLOCK_MONOTONIC;
    if (ioctl(fd, EVIOCSCLOCKID, &clk) < 0) {
        *out_errno = errno;
        (void)close(fd);
        return -1;
    }
    return fd;
}

int os_evdev_read_keys(int fd, uint8_t out_bits[96], int *out_errno) {
    memset(out_bits, 0, 96u);
    if (ioctl(fd, EVIOCGKEY(96), out_bits) < 0) {
        *out_errno = errno;
        return -1;
    }
    return 0;
}

int os_evdev_read_key_caps(int fd, uint8_t out_bits[96], int *out_errno) {
    memset(out_bits, 0, 96u);
    if (ioctl(fd, EVIOCGBIT(EV_KEY, 96), out_bits) < 0) {
        *out_errno = errno;
        return -1;
    }
    return 0;
}

void os_evdev_read_id(int fd, uint16_t out_id[4]) {
    struct input_id id;
    id.bustype = BUS_I8042;
    id.vendor = 1u;
    id.product = 1u;
    id.version = 1u;
    (void)ioctl(fd, EVIOCGID, &id);
    out_id[0] = id.bustype;
    out_id[1] = id.vendor;
    out_id[2] = id.product;
    out_id[3] = id.version;
}

int os_evdev_grab(int fd, int grab, int *out_errno) {
    if (ioctl(fd, EVIOCGRAB, (unsigned long)(grab ? 1 : 0)) < 0) {
        *out_errno = errno;
        return -1;
    }
    return 0;
}

int os_evdev_read_events(int fd, os_input_event_t *out_evs, uint32_t max_evs, int *out_errno) {
    struct input_event raw[64];
    uint32_t cap = (max_evs < 64u) ? max_evs : 64u;
    for (;;) {
        ssize_t r = read(fd, raw, (size_t)cap * sizeof(struct input_event));
        if (r < 0) {
            if (errno == EINTR) {
                continue;
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                return 0;
            }
            *out_errno = errno;
            return -1;
        }
        if (r == 0) {
            return 0;
        }
        uint32_t count = (uint32_t)((size_t)r / sizeof(struct input_event));
        for (uint32_t i = 0u; i < count; ++i) {
            uint64_t sec = (raw[i].input_event_sec > 0) ? (uint64_t)raw[i].input_event_sec : 0u;
            uint64_t usec = (raw[i].input_event_usec > 0) ? (uint64_t)raw[i].input_event_usec : 0u;
            out_evs[i].time_ms = sec * 1000u + (usec / 1000u);
            out_evs[i].ev_type = raw[i].type;
            out_evs[i].code = raw[i].code;
            out_evs[i].value = raw[i].value;
        }
        return (int)count;
    }
}

int os_uinput_create(const char *name, const uint16_t id[4], const uint8_t key_caps[96],
                     uint32_t key_max_count, int *out_errno) {
    int fd = open("/dev/uinput", O_WRONLY | O_CLOEXEC);
    if (fd < 0) {
        *out_errno = errno;
        return -1;
    }
    if (ioctl(fd, UI_SET_EVBIT, EV_SYN) < 0 ||
        ioctl(fd, UI_SET_EVBIT, EV_KEY) < 0 ||
        ioctl(fd, UI_SET_EVBIT, EV_REP) < 0) {
        *out_errno = errno;
        (void)close(fd);
        return -1;
    }
    for (uint32_t code = 1u; code < key_max_count && (code >> 3) < 96u; ++code) {
        if (((key_caps[code >> 3] >> (code & 7u)) & 1u) != 0u) {
            if (ioctl(fd, UI_SET_KEYBIT, (int)code) < 0) {
                *out_errno = errno;
                (void)close(fd);
                return -1;
            }
        }
    }
    struct uinput_setup setup;
    memset(&setup, 0, sizeof(setup));
    setup.id.bustype = BUS_I8042;
    setup.id.vendor = id[1];
    setup.id.product = id[2];
    setup.id.version = id[3];
    if (name != NULL) {
        strncpy(setup.name, name, UINPUT_MAX_NAME_SIZE - 1u);
    }
    if (ioctl(fd, UI_DEV_SETUP, &setup) < 0 || ioctl(fd, UI_DEV_CREATE) < 0) {
        *out_errno = errno;
        (void)close(fd);
        return -1;
    }
    return fd;
}

static int write_raw_events(int fd, const struct input_event *evs, size_t count, int *out_errno) {
    const uint8_t *ptr = (const uint8_t *)evs;
    size_t total = count * sizeof(struct input_event);
    size_t written = 0u;
    while (written < total) {
        ssize_t r = write(fd, ptr + written, total - written);
        if (r > 0) {
            written += (size_t)r;
        } else if (r < 0 && errno == EINTR) {
            continue;
        } else {
            *out_errno = (r < 0) ? errno : EIO;
            return -1;
        }
    }
    return 0;
}

int os_uinput_write_batch(int fd, const os_uinput_op_t *ops, uint32_t count, int *out_errno) {
    struct input_event chunk[64];
    uint32_t idx = 0u;
    while (idx < count) {
        uint32_t n = count - idx;
        if (n > 64u) n = 64u;
        memset(chunk, 0, (size_t)n * sizeof(struct input_event));
        for (uint32_t i = 0u; i < n; ++i) {
            chunk[i].type = ops[idx + i].ev_type;
            chunk[i].code = ops[idx + i].code;
            chunk[i].value = ops[idx + i].value;
        }
        if (write_raw_events(fd, chunk, (size_t)n, out_errno) < 0) {
            return -1;
        }
        idx += n;
    }
    return 0;
}

void os_uinput_destroy(int fd) {
    if (fd >= 0) {
        (void)ioctl(fd, UI_DEV_DESTROY);
        (void)close(fd);
    }
}

int os_signalfd_open(int *out_errno) {
    sigset_t block_mask;
    sigemptyset(&block_mask);
    sigaddset(&block_mask, SIGHUP);
    sigaddset(&block_mask, SIGINT);
    sigaddset(&block_mask, SIGTERM);
    sigaddset(&block_mask, SIGUSR1);
    sigaddset(&block_mask, SIGPIPE);
    if (sigprocmask(SIG_BLOCK, &block_mask, NULL) < 0) {
        *out_errno = errno;
        return -1;
    }
    sigset_t sfd_mask;
    sigemptyset(&sfd_mask);
    sigaddset(&sfd_mask, SIGHUP);
    sigaddset(&sfd_mask, SIGINT);
    sigaddset(&sfd_mask, SIGTERM);
    sigaddset(&sfd_mask, SIGUSR1);
    int fd = signalfd(-1, &sfd_mask, SFD_NONBLOCK | SFD_CLOEXEC);
    if (fd < 0) {
        *out_errno = errno;
        return -1;
    }
    return fd;
}

/* Returns: 1 = SIGUSR1 reload, 2 = SIGHUP/SIGINT/SIGTERM shutdown, 0 = empty */
int os_signalfd_read(int fd, uint32_t *out_signo) {
    struct signalfd_siginfo info;
    for (;;) {
        ssize_t r = read(fd, &info, sizeof(info));
        if (r != (ssize_t)sizeof(info)) {
            if (r < 0 && errno == EINTR) {
                continue;
            }
            return 0;
        }
        *out_signo = info.ssi_signo;
        if ((int)info.ssi_signo == SIGUSR1) {
            return 1;
        }
        if ((int)info.ssi_signo == SIGHUP ||
            (int)info.ssi_signo == SIGINT ||
            (int)info.ssi_signo == SIGTERM) {
            return 2;
        }
    }
}

int os_epoll_create(int *out_errno) {
    int fd = epoll_create1(EPOLL_CLOEXEC);
    if (fd < 0) {
        *out_errno = errno;
        return -1;
    }
    return fd;
}

int os_epoll_add(int epfd, int fd, uint64_t token, int *out_errno) {
    struct epoll_event ev;
    memset(&ev, 0, sizeof(ev));
    ev.events = EPOLLIN | EPOLLERR | EPOLLHUP;
    ev.data.u64 = token;
    if (epoll_ctl(epfd, EPOLL_CTL_ADD, fd, &ev) < 0) {
        *out_errno = errno;
        return -1;
    }
    return 0;
}

int os_epoll_del(int epfd, int fd) {
    return epoll_ctl(epfd, EPOLL_CTL_DEL, fd, NULL);
}

int os_epoll_wait_events(int epfd, os_epoll_item_t *out, uint32_t max_evs,
                         int timeout_ms, int *out_errno) {
    struct epoll_event raw[16];
    uint32_t cap = (max_evs < 16u) ? max_evs : 16u;
    int n = epoll_wait(epfd, raw, (int)cap, timeout_ms);
    if (n < 0) {
        if (errno == EINTR) {
            return 0;
        }
        *out_errno = errno;
        return -1;
    }
    for (int i = 0; i < n; ++i) {
        out[i].token = raw[i].data.u64;
        out[i].readable = (uint8_t)((raw[i].events & EPOLLIN) != 0u);
        out[i].hangup_or_err = (uint8_t)((raw[i].events & (EPOLLHUP | EPOLLERR)) != 0u);
    }
    return n;
}

uint32_t os_sizeof_kernel_input_event(void) {
    return (uint32_t)sizeof(struct input_event);
}

uint32_t os_sizeof_kernel_uinput_setup(void) {
    return (uint32_t)sizeof(struct uinput_setup);
}

uint32_t os_sizeof_kernel_epoll_event(void) {
    return (uint32_t)sizeof(struct epoll_event);
}

/*
 * Open and verify a Corne QMK Raw HID character device (`/dev/hidrawN`).
 * Returns:
 *   >= 0 : verified non-blocking hidraw fd
 *   -2   : device matched vendor/product but lacks QMK Raw HID (0xFF60 / 0x0061) descriptor
 *   -1   : open/stat/ioctl error or vendor/product mismatch (`*out_errno` set)
 */
int os_hidraw_open_corne_raw(const char *path, uint16_t vendor_id, uint16_t product_id,
                             int *out_errno) {
    int fd = open(path, O_RDWR | O_NONBLOCK | O_CLOEXEC | O_NOFOLLOW);
    if (fd < 0) {
        *out_errno = errno;
        return -1;
    }
    struct stat st;
    if (fstat(fd, &st) != 0) {
        *out_errno = errno;
        (void)close(fd);
        return -1;
    }
    if (!S_ISCHR(st.st_mode)) {
        *out_errno = EINVAL;
        (void)close(fd);
        return -1;
    }
    struct hidraw_devinfo info;
    memset(&info, 0, sizeof(info));
    if (ioctl(fd, HIDIOCGRAWINFO, &info) < 0) {
        *out_errno = errno;
        (void)close(fd);
        return -1;
    }
    if ((uint16_t)info.vendor != vendor_id || (uint16_t)info.product != product_id) {
        *out_errno = ENODEV;
        (void)close(fd);
        return -1;
    }
    int rdesc_size = 0;
    if (ioctl(fd, HIDIOCGRDESCSIZE, &rdesc_size) < 0) {
        *out_errno = errno;
        (void)close(fd);
        return -1;
    }
    if (rdesc_size < 5 || rdesc_size > HID_MAX_DESCRIPTOR_SIZE) {
        *out_errno = ENOTSUP;
        (void)close(fd);
        return -2;
    }
    struct hidraw_report_descriptor rdesc;
    memset(&rdesc, 0, sizeof(rdesc));
    rdesc.size = (uint32_t)rdesc_size;
    if (ioctl(fd, HIDIOCGRDESC, &rdesc) < 0) {
        *out_errno = errno;
        (void)close(fd);
        return -1;
    }
    /* QMK Raw HID report descriptor header: Usage Page 0xFF60 (06 60 FF), Usage 0x61 (09 61). */
    if (rdesc.value[0] != 0x06u || rdesc.value[1] != 0x60u || rdesc.value[2] != 0xFFu ||
        rdesc.value[3] != 0x09u || rdesc.value[4] != 0x61u) {
        *out_errno = ENOTSUP;
        (void)close(fd);
        return -2;
    }
    return fd;
}

/* Returns: 1 = 32-byte packet read, 0 = empty/ignored, -1 = error (`*out_errno` set) */
int os_hidraw_read_packet(int fd, uint8_t out_pkt[32], int *out_errno) {
    uint8_t buf[33];
    for (;;) {
        ssize_t r = read(fd, buf, sizeof(buf));
        if (r < 0) {
            if (errno == EINTR) {
                continue;
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                return 0;
            }
            *out_errno = errno;
            return -1;
        }
        if (r == 32) {
            memcpy(out_pkt, buf, 32u);
            return 1;
        }
        if (r == 33 && buf[0] == 0u) {
            memcpy(out_pkt, &buf[1], 32u);
            return 1;
        }
        return 0;
    }
}

/* Writes 33 bytes ([0x00 report-ID prefix, 32-byte payload]) to Linux hidraw. */
int os_hidraw_write_packet(int fd, const uint8_t pkt[32], int *out_errno) {
    uint8_t buf[33];
    buf[0] = 0u;
    memcpy(&buf[1], pkt, 32u);
    for (;;) {
        ssize_t r = write(fd, buf, sizeof(buf));
        if (r == (ssize_t)sizeof(buf)) {
            return 0;
        }
        if (r < 0 && errno == EINTR) {
            continue;
        }
        *out_errno = (r < 0) ? errno : EIO;
        return -1;
    }
}

uint32_t os_sizeof_kernel_hidraw_devinfo(void) {
    return (uint32_t)sizeof(struct hidraw_devinfo);
}
