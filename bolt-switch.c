/*
 * bolt-switch.c — Standalone offline Logitech Flow & Coupled Easy-Switch for macOS
 *
 * Zero external dependencies. Communicates directly with Logi Bolt USB receivers
 * (046d:c548, vendor usage page 0xFF00) using raw HID++ 2.0 20-byte long reports:
 *   - Feature 0x0000 (IRoot):       dynamically discover 0x1814 and 0x0005 feature indices
 *   - Feature 0x0005 (DeviceName):  read device name and type (keyboard / mouse / trackball)
 *   - Feature 0x1814 (ChangeHost):  watch ChangeHostRequestedEvent(from, to) & send SetCurrentHost(ch)
 *
 * ============================================================================
 * COMPILING ON macOS (Apple Silicon or Intel, requires Xcode Command Line Tools)
 * ============================================================================
 *   clang -O2 -Wall -Wextra -framework IOKit -framework CoreFoundation -framework CoreGraphics bolt-switch.c -o bolt-switch
 *
 * Or simply run: make
 * (If `clang` is not installed yet, run: xcode-select --install)
 *
 * ============================================================================
 * CONFIG FILE (~/.config/bolt-switch.conf)
 * ============================================================================
 * Loaded automatically if present (CLI flags override config values). Example:
 *   follow=true
 *   edge=left
 *   target=1
 *   dwell=50
 *   cooldown=900
 *   ctrl=false
 *
 * ============================================================================
 * QUICKSTART (BOTH MACS)
 * ============================================================================
 * 1. Recommended: turn OFF Flow and Coupled Easy-Switch in Logi Options+
 *    (or quit Options+) so it doesn't race with bolt-switch.
 * 2. Run ./install-agent.sh to build, probe devices, configure ~/.config/bolt-switch.conf,
 *    and install a login LaunchAgent — or run directly:
 *    Computer 1: ./bolt-switch -d --follow --edge left --target 1
 *    Computer 2: ./bolt-switch -d --follow --edge right --target 0
 * 3. Grant permission in:
 *    System Settings -> Privacy & Security -> Input Monitoring
 * 4. Monitor or stop:
 *    tail -f /tmp/bolt-switch.log
 *    pkill -x bolt-switch
 */

#include <CoreFoundation/CoreFoundation.h>
#include <CoreGraphics/CoreGraphics.h>
#include <IOKit/hid/IOHIDManager.h>
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <mach-o/dyld.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define LOGI_VID        0x046d
#define BOLT_PID        0xc548
#define HIDPP_SHORT_ID  0x10
#define HIDPP_LONG_ID   0x11
#define HIDPP_SHORT_LEN 7
#define HIDPP_LONG_LEN  20
#define MAX_SLOTS       6
#define SW_ID           0x0f /* Software ID nibble (1..15) for our own requests */

typedef struct {
    bool     present;
    bool     active;
    uint8_t  slot;          /* 1..6 */
    uint8_t  feat_1814;     /* Feature index for 0x1814 ChangeHost, 0 if unsupported */
    uint8_t  feat_0005;     /* Feature index for 0x0005 DeviceName, 0 if unsupported */
    uint8_t  dev_type;      /* 0=kbd, 3=mouse, 5=trackball, 255=unknown */
    uint8_t  nb_hosts;
    uint8_t  curr_host;
    char     name[64];
} BoltDevice;

typedef struct {
    IOHIDDeviceRef dev_long;   /* usage 0x0002 (20-byte HID++ 2.0), if exposed */
    IOHIDDeviceRef dev_short;  /* usage 0x0001 (7/20-byte HID++ on macOS Bolt) */
    uint8_t        in_buf_long[64];
    uint8_t        in_buf_short[64];
    BoltDevice     slots[MAX_SLOTS + 1]; /* 1-indexed */
} BoltReceiver;

/* Pending synchronous response wait */
typedef struct {
    bool     waiting;
    bool     got;
    uint8_t  want_slot;
    uint8_t  want_feat;
    uint8_t  want_func_sw;
    uint8_t  resp[HIDPP_LONG_LEN];
    CFIndex  resp_len;
} SyncWait;

static BoltReceiver g_recv = {0};
static SyncWait     g_wait = {0};

/* Deferred scan flags (handled safely in timer callback, not inside IOKit callbacks) */
static uint8_t g_rescan_mask = 0;
static bool    g_rescan_all  = false;

/* Config / CLI options */
static bool        g_probe     = false;
static bool        g_follow    = false;
static bool        g_verbose   = false;
static bool        g_req_ctrl  = false;
static bool        g_daemon    = false;
static bool        g_no_config = false;
static const char *g_cfg_path  = NULL;
static const char *g_log_path  = "/tmp/bolt-switch.log";
static int         g_switch_to = -1;
static int         g_edge      = 0;     /* 0=none, -1=left, +1=right */
static int         g_target    = -1;
static int         g_dwell_ms  = 50;
static int         g_cool_ms   = 900;

static uint64_t now_ms(void) {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (uint64_t)tv.tv_sec * 1000ULL + (uint64_t)(tv.tv_usec / 1000);
}

/* Monotonic clock in ms (>= 1 so 0 is strictly reserved for "never") */
static uint64_t mono_ms(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0) {
        return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000ULL) + 1ULL;
    }
    return now_ms();
}

static bool elapsed_ms(uint64_t now, uint64_t since, uint64_t req_ms) {
    if (since == 0) return true;
    return (now >= since) && ((now - since) >= req_ms);
}

static const char *dev_type_str(uint8_t t) {
    switch (t) {
        case 0: return "keyboard";
        case 1: return "remote";
        case 2: return "numpad";
        case 3: return "mouse";
        case 4: return "touchpad";
        case 5: return "trackball";
        case 6: return "presenter";
        case 7: return "receiver";
        default: return "device";
    }
}

static char *trim_ws(char *s) {
    while (*s && isspace((unsigned char)*s)) s++;
    size_t n = strlen(s);
    while (n > 0 && isspace((unsigned char)s[n - 1])) s[--n] = '\0';
    return s;
}

static bool parse_bool(const char *v) {
    return (strcasecmp(v, "1") == 0 || strcasecmp(v, "true") == 0 ||
            strcasecmp(v, "yes") == 0 || strcasecmp(v, "on") == 0);
}

static bool load_config_file(const char *path, bool required) {
    FILE *fp = fopen(path, "r");
    if (!fp) {
        if (required) {
            fprintf(stderr, "Could not open config file: %s\n", path);
            return false;
        }
        return true;
    }

    char line[256];
    int lineno = 0;
    while (fgets(line, sizeof(line), fp)) {
        lineno++;
        char *s = trim_ws(line);
        if (*s == '\0' || *s == '#' || *s == ';') continue;
        char *eq = strchr(s, '=');
        if (!eq) {
            fprintf(stderr, "[config] %s:%d: ignoring malformed line\n", path, lineno);
            continue;
        }
        *eq = '\0';
        char *key = trim_ws(s);
        char *val = trim_ws(eq + 1);

        if (strcasecmp(key, "follow") == 0) {
            g_follow = parse_bool(val);
        } else if (strcasecmp(key, "edge") == 0) {
            if (strcasecmp(val, "left") == 0) g_edge = -1;
            else if (strcasecmp(val, "right") == 0) g_edge = 1;
            else if (strcasecmp(val, "none") == 0 || strcasecmp(val, "off") == 0) g_edge = 0;
            else fprintf(stderr, "[config] %s:%d: invalid edge '%s'\n", path, lineno, val);
        } else if (strcasecmp(key, "target") == 0) {
            g_target = atoi(val);
        } else if (strcasecmp(key, "dwell") == 0) {
            g_dwell_ms = atoi(val);
        } else if (strcasecmp(key, "cooldown") == 0) {
            g_cool_ms = atoi(val);
        } else if (strcasecmp(key, "ctrl") == 0) {
            g_req_ctrl = parse_bool(val);
        } else if (strcasecmp(key, "verbose") == 0) {
            g_verbose = parse_bool(val);
        } else if (strcasecmp(key, "log") == 0 && val[0] != '\0') {
            g_log_path = strdup(val);
        } else {
            fprintf(stderr, "[config] %s:%d: unknown key '%s'\n", path, lineno, key);
        }
    }
    fclose(fp);
    return true;
}

static bool has_receiver(const BoltReceiver *r) {
    return r && (r->dev_long != NULL || r->dev_short != NULL);
}

static bool send_hidpp(BoltReceiver *r, uint8_t report_id, const uint8_t *buf, CFIndex len) {
    if (!r) return false;
    IOHIDDeviceRef target = (report_id == HIDPP_LONG_ID)
        ? (r->dev_long ? r->dev_long : r->dev_short)
        : (r->dev_short ? r->dev_short : r->dev_long);
    if (!target) return false;
    IOReturn ret = IOHIDDeviceSetReport(target, kIOHIDReportTypeOutput, report_id, buf, len);
    if (ret != kIOReturnSuccess) {
        static uint64_t last_warn_ms = 0;
        static IOReturn last_warn_ret = kIOReturnSuccess;
        uint64_t now = mono_ms();
        if (g_verbose || ret != last_warn_ret || elapsed_ms(now, last_warn_ms, 10000ULL)) {
            last_warn_ms = now;
            last_warn_ret = ret;
            fprintf(stderr, "[warn] SetReport(0x%02x, len=%ld) failed: 0x%x%s\n",
                    report_id, (long)len, ret,
                    (ret == kIOReturnNotPermitted) ? " (grant Input Monitoring in System Settings)" : "");
            fflush(stderr);
        }
    }
    return ret == kIOReturnSuccess;
}

static bool hidpp_request(BoltReceiver *r, uint8_t slot, uint8_t feat_idx, uint8_t func_id,
                          const uint8_t *params, size_t param_len,
                          uint8_t out_resp[HIDPP_LONG_LEN], int timeout_ms) {
    uint8_t req[HIDPP_LONG_LEN];
    memset(req, 0, sizeof(req));
    /* Always use 20-byte HID++ 2.0 long reports (0x11): newer Bolt devices like
       MX Ergo S ignore 7-byte short reports (0x10) on macOS usage 0x0001. */
    uint8_t rid = HIDPP_LONG_ID;
    CFIndex rlen = HIDPP_LONG_LEN;

    req[0] = rid;
    req[1] = slot;
    req[2] = feat_idx;
    req[3] = (uint8_t)((func_id << 4) | SW_ID);
    if (params && param_len > 0) {
        size_t maxp = (size_t)(rlen - 4);
        if (param_len > maxp) param_len = maxp;
        memcpy(&req[4], params, param_len);
    }

    g_wait.waiting      = true;
    g_wait.got          = false;
    g_wait.want_slot    = slot;
    g_wait.want_feat    = feat_idx;
    g_wait.want_func_sw = req[3];
    memset(g_wait.resp, 0, sizeof(g_wait.resp));
    g_wait.resp_len     = 0;

    if (!send_hidpp(r, rid, req, rlen)) {
        g_wait.waiting = false;
        return false;
    }

    uint64_t deadline = mono_ms() + (uint64_t)timeout_ms;
    while (!g_wait.got && mono_ms() < deadline) {
        CFRunLoopRunInMode(kCFRunLoopDefaultMode, 0.005, true);
    }
    g_wait.waiting = false;
    if (!g_wait.got) return false;
    if (g_wait.resp[2] == 0xFF || g_wait.resp[2] == 0x8F) return false;
    if (out_resp) memcpy(out_resp, g_wait.resp, HIDPP_LONG_LEN);
    return true;
}

static bool send_set_current_host(BoltReceiver *r, uint8_t slot, uint8_t feat_1814, uint8_t target_host) {
    uint8_t req[HIDPP_LONG_LEN];
    memset(req, 0, sizeof(req));
    uint8_t rid = HIDPP_LONG_ID;
    CFIndex rlen = HIDPP_LONG_LEN;

    req[0] = rid;
    req[1] = slot;
    req[2] = feat_1814;
    req[3] = (uint8_t)((1 << 4) | SW_ID); /* Function 1 = SetCurrentHost */
    req[4] = target_host;
    return send_hidpp(r, rid, req, rlen);
}

/* Harmless read-only IRoot.ping() used to pre-wake an idle BLE keyboard
   as the cursor approaches the screen edge. */
static void send_iroot_ping(BoltReceiver *r, uint8_t slot) {
    uint8_t req[HIDPP_LONG_LEN];
    memset(req, 0, sizeof(req));
    req[0] = HIDPP_LONG_ID;
    req[1] = slot;
    req[2] = 0x00; /* IRoot */
    req[3] = (uint8_t)((1 << 4) | SW_ID); /* Function 1 = Ping */
    req[6] = 0xAA;
    send_hidpp(r, HIDPP_LONG_ID, req, HIDPP_LONG_LEN);
}

static void get_slot_cache_path(char *out, size_t out_sz) {
    const char *home = getenv("HOME");
    if (home && home[0] != '\0') {
        char dir[PATH_MAX];
        snprintf(dir, sizeof(dir), "%s/.config", home);
        mkdir(dir, 0755);
        snprintf(out, out_sz, "%s/.config/bolt-switch.slots", home);
    } else {
        snprintf(out, out_sz, "/tmp/bolt-switch-%u.slots", (unsigned)getuid());
    }
}

static void save_slot_cache(const BoltReceiver *r) {
    char path[PATH_MAX], tmp[PATH_MAX];
    get_slot_cache_path(path, sizeof(path));
    snprintf(tmp, sizeof(tmp), "%s.tmp", path);
    FILE *fp = fopen(tmp, "w");
    if (!fp) return;
    for (uint8_t s = 1; s <= MAX_SLOTS; s++) {
        const BoltDevice *d = &r->slots[s];
        if (!d->present || d->feat_1814 == 0) continue;
        fprintf(fp, "%u %02x %u %u %s\n",
                (unsigned)d->slot, (unsigned)d->feat_1814,
                (unsigned)d->dev_type, (unsigned)d->nb_hosts,
                d->name[0] ? d->name : "Device");
    }
    fclose(fp);
    rename(tmp, path);
}

static void load_slot_cache(BoltReceiver *r) {
    char path[PATH_MAX];
    get_slot_cache_path(path, sizeof(path));
    FILE *fp = fopen(path, "r");
    if (!fp) return;
    char line[256];
    while (fgets(line, sizeof(line), fp)) {
        unsigned slot = 0, feat = 0, dtype = 255, nbh = 3;
        char name[64] = {0};
        if (sscanf(line, "%u %x %u %u %63[^\n]", &slot, &feat, &dtype, &nbh, name) >= 4) {
            if (slot >= 1 && slot <= MAX_SLOTS && feat > 0 && feat < 0xFF && !r->slots[slot].present) {
                BoltDevice *d = &r->slots[slot];
                memset(d, 0, sizeof(*d));
                d->present   = true;
                d->active    = false;
                d->slot      = (uint8_t)slot;
                d->feat_1814 = (uint8_t)feat;
                d->dev_type  = (uint8_t)dtype;
                d->nb_hosts  = (uint8_t)nbh;
                snprintf(d->name, sizeof(d->name), "%s", name[0] ? name : "Cached-Device");
            }
        }
    }
    fclose(fp);
}

static void probe_slot(BoltReceiver *r, uint8_t slot) {
    BoltDevice tmp;
    memset(&tmp, 0, sizeof(tmp));
    tmp.slot = slot;
    tmp.dev_type = 255;

    uint8_t resp[HIDPP_LONG_LEN];
    /* 1. IRoot (0x0000) GetFeature(0x1814 ChangeHost) — 1500ms wake budget;
       offline/unpaired slots reply with 0x8F error in ~2ms so this adds zero delay for them. */
    uint8_t p1814[2] = {0x18, 0x14};
    if (!hidpp_request(r, slot, 0x00, 0x00, p1814, 2, resp, 1500)) {
        /* Preserve any cached/previously known slot metadata; just mark inactive */
        if (r->slots[slot].present) {
            r->slots[slot].active = false;
        }
        return;
    }
    tmp.present   = true;
    tmp.active    = true;
    tmp.feat_1814 = resp[4];

    /* 2. Feature 0x1814 GetHostInfo (func 0) */
    if (tmp.feat_1814 != 0) {
        if (hidpp_request(r, slot, tmp.feat_1814, 0x00, NULL, 0, resp, 600)) {
            tmp.nb_hosts  = resp[4];
            tmp.curr_host = resp[5];
        }
    }

    /* 3. IRoot GetFeature(0x0005 DeviceName) */
    uint8_t p0005[2] = {0x00, 0x05};
    if (hidpp_request(r, slot, 0x00, 0x00, p0005, 2, resp, 600) && resp[4] != 0) {
        tmp.feat_0005 = resp[4];
        if (hidpp_request(r, slot, tmp.feat_0005, 0x02, NULL, 0, resp, 600)) {
            tmp.dev_type = resp[4];
        }
        if (hidpp_request(r, slot, tmp.feat_0005, 0x00, NULL, 0, resp, 600)) {
            uint8_t name_len = resp[4];
            if (name_len > sizeof(tmp.name) - 1) name_len = sizeof(tmp.name) - 1;
            uint8_t off = 0;
            while (off < name_len) {
                if (!hidpp_request(r, slot, tmp.feat_0005, 0x01, &off, 1, resp, 600)) break;
                size_t chunk = (size_t)(HIDPP_LONG_LEN - 4);
                if (off + chunk > name_len) chunk = name_len - off;
                memcpy(tmp.name + off, &resp[4], chunk);
                off += (uint8_t)chunk;
            }
            tmp.name[name_len] = '\0';
        }
    }
    if (tmp.name[0] == '\0') {
        snprintf(tmp.name, sizeof(tmp.name), "Slot-%u", slot);
    }
    r->slots[slot] = tmp;
    if (tmp.feat_1814 != 0) {
        save_slot_cache(r);
    }
}

static int count_present_devices(const BoltReceiver *r) {
    int n = 0;
    for (uint8_t s = 1; s <= MAX_SLOTS; s++) {
        if (r->slots[s].present && r->slots[s].feat_1814 != 0) n++;
    }
    return n;
}

static void print_active_devices(const BoltReceiver *r) {
    int found = 0;
    printf("Bolt receiver (046d:c548) active devices:\n");
    for (uint8_t s = 1; s <= MAX_SLOTS; s++) {
        const BoltDevice *d = &r->slots[s];
        if (!d->present) continue;
        found++;
        printf("  slot %u: %-24s type=%-9s 0x1814=0x%02x host=%u/%u%s\n",
               s, d->name, dev_type_str(d->dev_type), d->feat_1814, d->curr_host, d->nb_hosts,
               d->active ? "" : " (cached/sleeping)");
    }
    if (found == 0) {
        printf("  (none currently awake/connected on this receiver)\n");
    }
    fflush(stdout);
}

/* Enable HID++ 1.0 wireless notifications + software-present flags on the Bolt
   receiver (slot 0xFF, register 0x00) so 0x41 connect/disconnect and 0x1814
   ChangeHostRequestedEvent work standalone even without Logi Options+ running. */
static void enable_receiver_notifications(BoltReceiver *r) {
    uint8_t req[HIDPP_SHORT_LEN] = {
        HIDPP_SHORT_ID, 0xFF, 0x80, 0x00, 0x00, 0x01, 0x01
    };
    send_hidpp(r, HIDPP_SHORT_ID, req, HIDPP_SHORT_LEN);
}

static void scan_all_slots(BoltReceiver *r) {
    if (!has_receiver(r)) return;
    load_slot_cache(r);
    enable_receiver_notifications(r);
    for (uint8_t s = 1; s <= MAX_SLOTS; s++) {
        probe_slot(r, s);
    }
}

#ifdef BOLT_SWITCH_TEST
static bool test_send_set_current_host(BoltReceiver *r, uint8_t slot, uint8_t feat_1814, uint8_t target_host);
#define SEND_SET_CURRENT_HOST(r, s, f, h) test_send_set_current_host((r), (s), (f), (h))
#else
#define SEND_SET_CURRENT_HOST(r, s, f, h) send_set_current_host((r), (s), (f), (h))
#endif

static bool is_pointer_device(const BoltDevice *d) {
    return d->dev_type == 3 || d->dev_type == 4 || d->dev_type == 5;
}

static bool pointer_is_away(const BoltReceiver *r) {
    bool has_pointer = false;
    for (uint8_t s = 1; s <= MAX_SLOTS; s++) {
        const BoltDevice *d = &r->slots[s];
        if (!d->present || d->feat_1814 == 0 || !is_pointer_device(d)) continue;
        has_pointer = true;
        if (d->active) return false;
    }
    return has_pointer;
}

/* Pending non-blocking switch retries (stops immediately when 0x41 link_lost
   confirms the device actually switched away). If a deep-sleeping keyboard still
   doesn't wake within 4.0s, switch_on_wake stays armed indefinitely until either
   the keyboard wakes (0x41 connect) or any pointer returns to this Mac.
   On 0x41 wake-catch, we wait WAKE_SETTLE_MS before sending SetCurrentHost so
   the BLE wake-up/encryption handshake settles (and any simultaneous pointer
   return cancels it), and arm a BOUNCE_GUARD_MS post-disconnect window to catch
   transient link drops or keyboards that bounce back while the pointer is away. */
#define WAKE_SETTLE_MS     150ULL
#define BOUNCE_GUARD_MS    5000ULL
#define KEY_GUARD_DELAY_MS 400ULL
#define MAX_BOUNCE_RETRIES 3

typedef struct {
    bool     pending;
    bool     switch_on_wake;
    bool     wait_settle;
    uint8_t  target_host;
    int      attempt;
    int      bounce_count;
    uint64_t started_ms;
    uint64_t next_retry_ms;
    uint64_t guard_armed_ms;
    uint64_t guard_until_ms;
} PendingSwitch;

static PendingSwitch g_retry[MAX_SLOTS + 1] = {0};
static const int     k_retry_delays_ms[] = {25, 60, 110, 170, 250, 350, 480, 620, 800, 1000, 1300, 1700, 2200, 3000, 4000};
#define NUM_RETRIES  ((int)(sizeof(k_retry_delays_ms) / sizeof(k_retry_delays_ms[0])))

static void clear_wake_and_guard(PendingSwitch *ps) {
    ps->switch_on_wake = false;
    ps->guard_armed_ms = 0;
    ps->guard_until_ms = 0;
    ps->bounce_count   = 0;
    if (ps->wait_settle) {
        ps->pending     = false;
        ps->wait_settle = false;
    }
}

static void handle_link_event(BoltReceiver *r, uint8_t slot, uint8_t flags,
                              uint64_t t_mono, uint64_t t_log) {
    bool link_lost = (flags & 0x40) != 0;
    if (!link_lost) {
        if (!r->slots[slot].present || r->slots[slot].feat_1814 == 0) {
            g_rescan_mask |= (uint8_t)(1u << slot);
            return;
        }
        r->slots[slot].active = true;
        if (is_pointer_device(&r->slots[slot])) {
            /* Pointer returned to this Mac — cancel any deferred wake-switch or bounce guard */
            for (uint8_t s = 1; s <= MAX_SLOTS; s++) {
                clear_wake_and_guard(&g_retry[s]);
            }
            return;
        }
        bool in_bounce_guard = (g_retry[slot].guard_until_ms != 0 &&
                                t_mono < g_retry[slot].guard_until_ms &&
                                pointer_is_away(r) &&
                                g_retry[slot].bounce_count < MAX_BOUNCE_RETRIES);
        if (g_retry[slot].switch_on_wake || in_bounce_guard) {
            bool is_bounce = !g_retry[slot].switch_on_wake;
            uint8_t th = g_retry[slot].target_host;
            g_retry[slot].switch_on_wake = false;
            g_retry[slot].guard_armed_ms = 0;
            g_retry[slot].guard_until_ms = 0;
            g_retry[slot].pending        = true;
            g_retry[slot].wait_settle    = true;
            g_retry[slot].attempt        = 0;
            if (is_bounce) g_retry[slot].bounce_count++;
            g_retry[slot].started_ms     = t_mono;
            g_retry[slot].next_retry_ms  = t_mono + WAKE_SETTLE_MS;
            printf("[%llu] %s -> slot %u (%s) connected (flags=0x%02x); scheduling SetCurrentHost(%u) in %llums\n",
                   (unsigned long long)t_log,
                   is_bounce ? "Wake-catch(bounce)" : "Wake-catch",
                   slot, r->slots[slot].name, flags, th, (unsigned long long)WAKE_SETTLE_MS);
            fflush(stdout);
        }
    } else {
        r->slots[slot].active = false;
        if (g_retry[slot].pending && g_retry[slot].wait_settle) {
            /* Transient link drop during wake settle BEFORE SetCurrentHost was sent;
               do not confirm switch — keep wake-catch armed for the reconnect. */
            g_retry[slot].pending        = false;
            g_retry[slot].wait_settle    = false;
            g_retry[slot].switch_on_wake = true;
            printf("[%llu] Transient disconnect during wake settle: slot %u (%s, flags=0x%02x); keeping wake-catch armed\n",
                   (unsigned long long)t_log, slot, r->slots[slot].name, flags);
            fflush(stdout);
        } else if (g_retry[slot].pending) {
            uint64_t elapsed = (t_mono >= g_retry[slot].started_ms)
                ? (t_mono - g_retry[slot].started_ms) : 0ULL;
            printf("[%llu] Confirmed switch: slot %u (%s) disconnected (retries=%d, %llums, flags=0x%02x)\n",
                   (unsigned long long)t_log, slot, r->slots[slot].name,
                   g_retry[slot].attempt, (unsigned long long)elapsed, flags);
            fflush(stdout);
            g_retry[slot].pending        = false;
            g_retry[slot].wait_settle    = false;
            g_retry[slot].switch_on_wake = false;
            if (!is_pointer_device(&r->slots[slot])) {
                g_retry[slot].guard_armed_ms = t_mono;
                g_retry[slot].guard_until_ms = t_mono + BOUNCE_GUARD_MS;
            }
        } else {
            /* Not pending: preserve switch_on_wake if already armed (e.g. delayed idle
               sleep disconnect arriving after retries timed out). */
            g_retry[slot].wait_settle = false;
        }
    }
}

static void process_pending_retries(BoltReceiver *r, uint64_t now, uint64_t t_log) {
    for (uint8_t s = 1; s <= MAX_SLOTS; s++) {
        if (!g_retry[s].pending) continue;
        BoltDevice *d = &r->slots[s];
        if (!d->present || !d->active || d->feat_1814 == 0) {
            g_retry[s].pending     = false;
            g_retry[s].wait_settle = false;
            continue;
        }
        if (now >= g_retry[s].next_retry_ms) {
            if (g_retry[s].wait_settle) {
                g_retry[s].wait_settle   = false;
                g_retry[s].attempt       = 0;
                g_retry[s].started_ms    = now;
                g_retry[s].next_retry_ms = now + (uint64_t)k_retry_delays_ms[0];
                bool ok = SEND_SET_CURRENT_HOST(r, s, d->feat_1814, g_retry[s].target_host);
                printf("[%llu] Wake-catch -> slot %u (%s) SetCurrentHost(%u): %s\n",
                       (unsigned long long)t_log, s, d->name,
                       g_retry[s].target_host, ok ? "sent" : "FAILED");
                fflush(stdout);
                continue;
            }
            SEND_SET_CURRENT_HOST(r, s, d->feat_1814, g_retry[s].target_host);
            if (g_verbose) {
                printf("[%llu] Retry #%d -> slot %u (%s) SetCurrentHost(%u)\n",
                       (unsigned long long)t_log, g_retry[s].attempt + 1, s, d->name,
                       g_retry[s].target_host);
                fflush(stdout);
            }
            g_retry[s].attempt++;
            if (g_retry[s].attempt >= NUM_RETRIES) {
                g_retry[s].pending = false;
                /* If a non-pointer (e.g. deep-sleeping keyboard) still didn't disconnect,
                   arm wake-catch indefinitely (cancelled automatically when pointer returns). */
                if (!is_pointer_device(d) && d->active) {
                    g_retry[s].switch_on_wake = true;
                    printf("[%llu] WARN: slot %u (%s) did not disconnect after %d retries (sleeping?); armed wake-catch\n",
                           (unsigned long long)t_log, s, d->name, NUM_RETRIES);
                    fflush(stdout);
                }
            } else {
                g_retry[s].next_retry_ms = g_retry[s].started_ms + (uint64_t)k_retry_delays_ms[g_retry[s].attempt];
            }
        }
    }
}

static bool slot_eligible_for_key_wake(const BoltReceiver *r, uint8_t s, uint64_t now, bool *out_is_bounce) {
    const BoltDevice *d = &r->slots[s];
    if (!d->present || d->feat_1814 == 0) return false;
    if (g_retry[s].switch_on_wake) {
        if (out_is_bounce) *out_is_bounce = false;
        return true;
    }
    if (!g_retry[s].pending &&
        g_retry[s].guard_until_ms != 0 &&
        now < g_retry[s].guard_until_ms &&
        now >= g_retry[s].guard_armed_ms + KEY_GUARD_DELAY_MS &&
        pointer_is_away(r) &&
        g_retry[s].bounce_count < MAX_BOUNCE_RETRIES) {
        if (out_is_bounce) *out_is_bounce = true;
        return true;
    }
    return false;
}

static void process_key_wake_fallback(BoltReceiver *r, uint64_t now, uint64_t t_log,
                                      uint64_t *last_key_wake_ms, double k_idle) {
    if (!elapsed_ms(now, *last_key_wake_ms, 500ULL)) return;
    if (!(k_idle >= 0.0 && k_idle < 0.25)) return;

    bool fired = false;
    for (uint8_t s = 1; s <= MAX_SLOTS; s++) {
        bool is_bounce = false;
        if (!slot_eligible_for_key_wake(r, s, now, &is_bounce)) continue;
        BoltDevice *d = &r->slots[s];
        uint8_t th = g_retry[s].target_host;
        d->active = true;
        g_retry[s].switch_on_wake = false;
        g_retry[s].guard_armed_ms = 0;
        g_retry[s].guard_until_ms = 0;
        g_retry[s].pending        = true;
        g_retry[s].wait_settle    = false;
        g_retry[s].attempt        = 0;
        if (is_bounce) g_retry[s].bounce_count++;
        g_retry[s].started_ms     = now;
        g_retry[s].next_retry_ms  = now + (uint64_t)k_retry_delays_ms[0];
        bool ok = SEND_SET_CURRENT_HOST(r, s, d->feat_1814, th);
        printf("[%llu] %s -> slot %u (%s) SetCurrentHost(%u): %s\n",
               (unsigned long long)t_log,
               is_bounce ? "Wake-catch(key/bounce)" : "Wake-catch(key)",
               s, d->name, th, ok ? "sent" : "FAILED");
        fflush(stdout);
        fired = true;
    }
    if (fired) {
        *last_key_wake_ms = now;
    }
}

static void switch_devices(BoltReceiver *r, uint8_t target_host, uint8_t skip_slot, const char *reason) {
    if (!has_receiver(r)) return;
    if (count_present_devices(r) == 0) {
        /* Lazy rescan if started while devices were on the other Mac */
        scan_all_slots(r);
    }

    /* Build ordered list: pointing devices (trackball/mouse) FIRST so cursor switches
       with zero delay behind the keyboard, then keyboards/other devices immediately after. */
    uint8_t order[MAX_SLOTS];
    int count = 0;
    for (int pass = 0; pass < 2; pass++) {
        for (uint8_t s = 1; s <= MAX_SLOTS; s++) {
            BoltDevice *d = &r->slots[s];
            if (!d->present || d->feat_1814 == 0 || s == skip_slot) continue;
            bool is_pointer = (d->dev_type == 3 || d->dev_type == 4 || d->dev_type == 5);
            if ((pass == 0 && is_pointer) || (pass == 1 && !is_pointer)) {
                order[count++] = s;
            }
        }
    }

    /* Pass 1: fire SetCurrentHost to ALL devices back-to-back with 0ms gap, and
       arm non-blocking retries at +40/+150/+350/+700ms in case a sleeping Bolt
       keyboard/mouse misses the initial frame during its low-power poll window. */
    uint64_t t_mono = mono_ms();
    uint64_t t_log  = now_ms();
    for (int i = 0; i < count; i++) {
        BoltDevice *d = &r->slots[order[i]];
        d->active = true;
        bool ok = SEND_SET_CURRENT_HOST(r, d->slot, d->feat_1814, target_host);
        g_retry[d->slot].pending        = true;
        g_retry[d->slot].switch_on_wake = false;
        g_retry[d->slot].wait_settle    = false;
        g_retry[d->slot].target_host    = target_host;
        g_retry[d->slot].attempt        = 0;
        g_retry[d->slot].bounce_count   = 0;
        g_retry[d->slot].started_ms     = t_mono;
        g_retry[d->slot].next_retry_ms  = t_mono + (uint64_t)k_retry_delays_ms[0];
        g_retry[d->slot].guard_armed_ms = 0;
        g_retry[d->slot].guard_until_ms = 0;
        printf("[%llu] %s -> slot %u (%s, %s) SetCurrentHost(%u): %s\n",
               (unsigned long long)t_log, reason, d->slot, d->name,
               dev_type_str(d->dev_type), target_host, ok ? "sent" : "FAILED");
    }
    if (count > 0) {
        fflush(stdout);
    } else {
        printf("[%llu] %s -> no eligible 0x1814 devices to switch\n",
               (unsigned long long)t_log, reason);
        fflush(stdout);
    }
}

static void input_report_cb(void *ctx, IOReturn result, void *sender,
                            IOHIDReportType type, uint32_t report_id,
                            uint8_t *report, CFIndex len) {
    (void)sender; (void)type;
    if (result != kIOReturnSuccess || len < 4) return;
    BoltReceiver *r = (BoltReceiver *)ctx;

    uint8_t buf[HIDPP_LONG_LEN];
    memset(buf, 0, sizeof(buf));
    if (report[0] == (uint8_t)report_id) {
        CFIndex cpy = len < HIDPP_LONG_LEN ? len : HIDPP_LONG_LEN;
        memcpy(buf, report, (size_t)cpy);
    } else {
        buf[0] = (uint8_t)report_id;
        CFIndex cpy = (len + 1) < HIDPP_LONG_LEN ? len : (HIDPP_LONG_LEN - 1);
        memcpy(&buf[1], report, (size_t)cpy);
    }

    if (buf[0] != HIDPP_SHORT_ID && buf[0] != HIDPP_LONG_ID) return;

    uint8_t slot    = buf[1];
    uint8_t feat    = buf[2];
    uint8_t func_sw = buf[3];

    if (g_verbose) {
        printf("[rx] id=0x%02x slot=%u feat=0x%02x fsw=0x%02x data=%02x %02x %02x %02x\n",
               buf[0], slot, feat, func_sw, buf[4], buf[5], buf[6], buf[7]);
        fflush(stdout);
    }

    /* 1. Fulfill synchronous probe request */
    if (g_wait.waiting && slot == g_wait.want_slot) {
        bool is_match = (feat == g_wait.want_feat && func_sw == g_wait.want_func_sw);
        bool is_err   = ((feat == 0xFF || feat == 0x8F) && buf[3] == g_wait.want_feat);
        if (is_match || is_err) {
            memcpy(g_wait.resp, buf, HIDPP_LONG_LEN);
            g_wait.resp_len = len;
            g_wait.got = true;
            return;
        }
    }

    /* 2. Bolt device connect/disconnect notification (HID++ 1.0 sub-id 0x41) */
    if (slot >= 1 && slot <= MAX_SLOTS && feat == 0x41) {
        handle_link_event(r, slot, buf[4], mono_ms(), now_ms());
        return;
    }

    /* 3. Feature 0x1814 ChangeHostRequestedEvent: MUST have sw_id == 0 (func_sw == 0x00).
          Responses to GetHostInfo() have func_id == 0 with sw_id >= 1 and carry
          (nbHosts, currHost), which must NOT be mistaken for a host-switch event. */
    if (g_follow && slot >= 1 && slot <= MAX_SLOTS) {
        BoltDevice *d = &r->slots[slot];
        if (d->present && d->feat_1814 != 0 && feat == d->feat_1814 && func_sw == 0x00) {
            uint8_t from_host = buf[4];
            uint8_t to_host   = buf[5];
            uint8_t max_h     = d->nb_hosts ? d->nb_hosts : 3;
            if (from_host < max_h && to_host < max_h && from_host != to_host) {
                char reason[64];
                snprintf(reason, sizeof(reason), "Fn-switch(slot %u: %u->%u)", slot, from_host, to_host);
                switch_devices(r, to_host, slot, reason);
            }
        }
    }
}

/* USB hotplug / sleep-wake matching & removal callbacks */
static void device_matched_cb(void *ctx, IOReturn result, void *sender, IOHIDDeviceRef dev) {
    (void)result; (void)sender;
    BoltReceiver *r = (BoltReceiver *)ctx;
    CFNumberRef uref = IOHIDDeviceGetProperty(dev, CFSTR(kIOHIDPrimaryUsageKey));
    int usage = 0;
    if (uref) CFNumberGetValue(uref, kCFNumberIntType, &usage);

    bool attached = false;
    if (usage == 0x0002 && r->dev_long != dev) {
        if (r->dev_long) CFRelease(r->dev_long);
        r->dev_long = (IOHIDDeviceRef)CFRetain(dev);
        IOHIDDeviceRegisterInputReportCallback(r->dev_long, r->in_buf_long,
                                               sizeof(r->in_buf_long), input_report_cb, r);
        attached = true;
    } else if (usage == 0x0001 && r->dev_short != dev) {
        if (r->dev_short) CFRelease(r->dev_short);
        r->dev_short = (IOHIDDeviceRef)CFRetain(dev);
        IOHIDDeviceRegisterInputReportCallback(r->dev_short, r->in_buf_short,
                                               sizeof(r->in_buf_short), input_report_cb, r);
        attached = true;
    }
    if (attached) {
        printf("[%llu] Bolt receiver attached (usage 0x%04x); scheduling slot scan\n",
               (unsigned long long)now_ms(), usage);
        fflush(stdout);
        g_rescan_all = true;
    }
}

static void device_removed_cb(void *ctx, IOReturn result, void *sender, IOHIDDeviceRef dev) {
    (void)result; (void)sender;
    BoltReceiver *r = (BoltReceiver *)ctx;
    bool removed = false;
    if (r->dev_long == dev) {
        CFRelease(r->dev_long);
        r->dev_long = NULL;
        removed = true;
    }
    if (r->dev_short == dev) {
        CFRelease(r->dev_short);
        r->dev_short = NULL;
        removed = true;
    }
    if (removed) {
        printf("[%llu] Bolt receiver detached (dock/sleep); waiting for reconnect\n",
               (unsigned long long)now_ms());
        fflush(stdout);
        memset(r->slots, 0, sizeof(r->slots));
    }
}

/* Compute bounding X of all active displays for multi-monitor edge detection */
static void get_display_x_bounds(double *min_x, double *max_x) {
    CGDirectDisplayID displays[16];
    uint32_t count = 0;
    if (CGGetActiveDisplayList(16, displays, &count) != kCGErrorSuccess || count == 0) {
        CGRect b = CGDisplayBounds(CGMainDisplayID());
        *min_x = CGRectGetMinX(b);
        *max_x = CGRectGetMaxX(b);
        return;
    }
    double lo = 1e9, hi = -1e9;
    for (uint32_t i = 0; i < count; i++) {
        CGRect b = CGDisplayBounds(displays[i]);
        if (CGRectGetMinX(b) < lo) lo = CGRectGetMinX(b);
        if (CGRectGetMaxX(b) > hi) hi = CGRectGetMaxX(b);
    }
    *min_x = lo;
    *max_x = hi;
}

typedef struct {
    uint64_t edge_enter_ms;
    uint64_t last_switch_ms;
    uint64_t last_prewake_ms;
    double   prev_cursor_x;
    bool     edge_armed;
} EdgeState;

static EdgeState g_edge_state = {0, 0, 0, -1e9, true};
static uint64_t  g_last_key_wake_ms     = 0;
static uint64_t  g_last_missing_scan_ms = 0;

/* Pure edge-trigger & pre-wake state machine step (64-bit monotonic timestamps).
   Returns true when an edge switch should fire. */
static bool edge_step(EdgeState *es, int edge, int dwell_ms, int cool_ms,
                      bool ctrl_ok, double cursor_x, double min_x, double max_x,
                      uint64_t t_mono, bool *out_prewake) {
    if (out_prewake) *out_prewake = false;
    if (edge == 0) return false;

    uint64_t dwell_req = (dwell_ms > 0) ? (uint64_t)dwell_ms : 0ULL;
    uint64_t cool_req  = (cool_ms  > 0) ? (uint64_t)cool_ms  : 0ULL;
    bool at_edge = (edge < 0) ? (cursor_x <= min_x + 1.0) : (cursor_x >= max_x - 2.0);
    bool cool_ok = elapsed_ms(t_mono, es->last_switch_ms, cool_req);

    /* Edge-approach pre-wake: when the cursor moves into the last 250px toward
       the switch edge, signal a read-only IRoot ping to idle keyboards so their
       BLE radio wakes before the cursor actually hits the edge. */
    bool approaching = false;
    if (es->prev_cursor_x > -1e8 && es->edge_armed && ctrl_ok && !at_edge) {
        if (edge < 0) {
            approaching = (cursor_x <= min_x + 250.0 && cursor_x < es->prev_cursor_x - 1.0);
        } else {
            approaching = (cursor_x >= max_x - 250.0 && cursor_x > es->prev_cursor_x + 1.0);
        }
    }
    es->prev_cursor_x = cursor_x;

    if (approaching && elapsed_ms(t_mono, es->last_prewake_ms, 2000ULL) && cool_ok) {
        es->last_prewake_ms = t_mono;
        if (out_prewake) *out_prewake = true;
    }

    if (at_edge && ctrl_ok) {
        if (!es->edge_armed) return false;
        if (es->edge_enter_ms == 0) {
            es->edge_enter_ms = t_mono;
        }
        bool dwell_ok = (t_mono >= es->edge_enter_ms) &&
                        ((t_mono - es->edge_enter_ms) >= dwell_req);
        if (dwell_ok && cool_ok) {
            es->last_switch_ms = t_mono;
            es->edge_enter_ms  = 0;
            es->edge_armed     = false;
            return true;
        }
    } else {
        es->edge_enter_ms = 0;
        if (!at_edge) es->edge_armed = true;
    }
    return false;
}

static void tick_cb(CFRunLoopTimerRef timer, void *info) {
    (void)timer;
    BoltReceiver *r = (BoltReceiver *)info;

    /* Handle deferred full rescan after USB attach / sleep-wake */
    if (g_rescan_all) {
        g_rescan_all  = false;
        g_rescan_mask = 0;
        scan_all_slots(r);
        print_active_devices(r);
    }

    /* Handle deferred single-slot rescans on 0x41 device connect */
    if (g_rescan_mask != 0) {
        uint8_t mask = g_rescan_mask;
        g_rescan_mask = 0;
        for (uint8_t s = 1; s <= MAX_SLOTS; s++) {
            if (mask & (1u << s)) {
                probe_slot(r, s);
                if (r->slots[s].present) {
                    printf("[%llu] Discovered slot %u: %s (%s) 0x1814=0x%02x host=%u/%u\n",
                           (unsigned long long)now_ms(), s, r->slots[s].name,
                           dev_type_str(r->slots[s].dev_type), r->slots[s].feat_1814,
                           r->slots[s].curr_host, r->slots[s].nb_hosts);
                    fflush(stdout);
                }
            }
        }
    }

    /* Handle non-blocking wake retries for any device still connected after SetCurrentHost */
    uint64_t now = mono_ms();
    uint64_t t_log_now = now_ms();
    process_pending_retries(r, now, t_log_now);

    /* Key-activity fallbacks (handles keyboards that stayed radio-linked without
       emitting 0x41 connect, keyboards that bounced back after a spurious disconnect,
       or keyboards that were asleep at startup):
       1. If switch_on_wake or post-switch bounce guard is eligible and a key was
          just pressed on THIS Mac, kick the now-awake keyboard over immediately.
       2. If we have zero known non-pointer slots and a key was just pressed,
          probe unknown slots so the keyboard is discovered immediately. */
    if (has_receiver(r)) {
        bool any_key_wake_eligible = false;
        bool has_non_pointer = false;
        for (uint8_t s = 1; s <= MAX_SLOTS; s++) {
            BoltDevice *d = &r->slots[s];
            if (slot_eligible_for_key_wake(r, s, now, NULL)) {
                any_key_wake_eligible = true;
            }
            if (d->present && d->feat_1814 != 0 && !is_pointer_device(d)) {
                has_non_pointer = true;
            }
        }
        if (any_key_wake_eligible && elapsed_ms(now, g_last_key_wake_ms, 500ULL)) {
            CFTimeInterval k_idle = CGEventSourceSecondsSinceLastEventType(
                kCGEventSourceStateHIDSystemState, kCGEventKeyDown);
            process_key_wake_fallback(r, now, t_log_now, &g_last_key_wake_ms, k_idle);
        } else if (!has_non_pointer && elapsed_ms(now, g_last_missing_scan_ms, 5000ULL)) {
            CFTimeInterval k_idle = CGEventSourceSecondsSinceLastEventType(
                kCGEventSourceStateHIDSystemState, kCGEventKeyDown);
            if (k_idle >= 0.0 && k_idle < 0.5) {
                g_last_missing_scan_ms = now;
                for (uint8_t s = 1; s <= MAX_SLOTS; s++) {
                    if (!r->slots[s].present) g_rescan_mask |= (uint8_t)(1u << s);
                }
            }
        }
    }

    if (g_edge == 0 || g_target < 0 || !has_receiver(r)) return;

    /* Mouse-drag guard: never switch computers while left mouse button is held down */
    if (CGEventSourceButtonState(kCGEventSourceStateCombinedSessionState, kCGMouseButtonLeft)) {
        g_edge_state.edge_enter_ms = 0;
        return;
    }

    CGEventRef ev = CGEventCreate(NULL);
    if (!ev) return;
    CGPoint pt = CGEventGetLocation(ev);
    CFRelease(ev);

    double min_x = 0, max_x = 0;
    get_display_x_bounds(&min_x, &max_x);

    bool ctrl_ok = true;
    if (g_req_ctrl) {
        CGEventFlags flags = CGEventSourceFlagsState(kCGEventSourceStateCombinedSessionState);
        ctrl_ok = (flags & kCGEventFlagMaskControl) != 0;
    }

    bool do_prewake = false;
    bool do_switch = edge_step(&g_edge_state, g_edge, g_dwell_ms, g_cool_ms,
                               ctrl_ok, pt.x, min_x, max_x, mono_ms(), &do_prewake);

    if (do_prewake) {
        uint64_t t_log = now_ms();
        for (uint8_t s = 1; s <= MAX_SLOTS; s++) {
            BoltDevice *d = &r->slots[s];
            if (!d->present || d->feat_1814 == 0) continue;
            bool is_pointer = (d->dev_type == 3 || d->dev_type == 4 || d->dev_type == 5);
            if (!is_pointer) {
                send_iroot_ping(r, s);
                if (g_verbose) {
                    printf("[%llu] Pre-wake ping -> slot %u (%s)\n",
                           (unsigned long long)t_log, s, d->name);
                    fflush(stdout);
                }
            }
        }
    }

    if (do_switch) {
        /* Nudge cursor 24px away from edge so returning doesn't immediately re-trigger */
        CGPoint nudge = pt;
        nudge.x = (g_edge < 0) ? (min_x + 24.0) : (max_x - 24.0);
        CGWarpMouseCursorPosition(nudge);
        switch_devices(r, (uint8_t)g_target, 0, g_edge < 0 ? "Edge(left)" : "Edge(right)");
    }
}

static bool init_hid_manager(IOHIDManagerRef mgr) {
    CFMutableDictionaryRef match = CFDictionaryCreateMutable(
        kCFAllocatorDefault, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    int vid = LOGI_VID, pid = BOLT_PID, up = 0xFF00;
    CFNumberRef n_vid = CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &vid);
    CFNumberRef n_pid = CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &pid);
    CFNumberRef n_up  = CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &up);
    CFDictionarySetValue(match, CFSTR(kIOHIDVendorIDKey), n_vid);
    CFDictionarySetValue(match, CFSTR(kIOHIDProductIDKey), n_pid);
    CFDictionarySetValue(match, CFSTR(kIOHIDPrimaryUsagePageKey), n_up);
    CFRelease(n_vid); CFRelease(n_pid); CFRelease(n_up);

    IOHIDManagerSetDeviceMatching(mgr, match);
    CFRelease(match);

    IOHIDManagerRegisterDeviceMatchingCallback(mgr, device_matched_cb, &g_recv);
    IOHIDManagerRegisterDeviceRemovalCallback(mgr, device_removed_cb, &g_recv);
    IOHIDManagerScheduleWithRunLoop(mgr, CFRunLoopGetCurrent(), kCFRunLoopDefaultMode);

    IOReturn ret = IOHIDManagerOpen(mgr, kIOHIDOptionsTypeNone);
    if (ret != kIOReturnSuccess) {
        fprintf(stderr, "IOHIDManagerOpen failed: 0x%x (grant Input Monitoring in System Settings)\n", ret);
        return false;
    }

    /* Pump RunLoop briefly so initial device_matched_cb fires for all matching interfaces */
    for (int i = 0; i < 10 && !(g_recv.dev_long && g_recv.dev_short); i++) {
        CFRunLoopRunInMode(kCFRunLoopDefaultMode, 0.01, true);
    }
    return true;
}

static void usage(const char *prog) {
    fprintf(stderr,
            "Usage: %s [options]\n"
            "  --config <path>               Load config file (default: ~/.config/bolt-switch.conf)\n"
            "  --no-config                   Ignore ~/.config/bolt-switch.conf\n"
            "  --probe                       List Bolt devices and 0x1814 host info (read-only)\n"
            "  --switch <0|1|2>              Immediately switch all Bolt 0x1814 devices to host\n"
            "  --follow                      Follow keyboard Fn+1/2 ChangeHostRequestedEvent\n"
            "  --edge <left|right|none>      Switch all devices when cursor hits screen edge\n"
            "  --target <0|1|2>              Target host channel for --edge\n"
            "  --dwell <ms>                  Edge dwell time in ms (default 50; 0 = instant)\n"
            "  --cooldown <ms>               Min ms between edge switches (default 900)\n"
            "  --ctrl                        Require Control key held at screen edge\n"
            "  -d, --daemon                  Run detached in background (logs to /tmp/bolt-switch.log)\n"
            "  --log <path>                  Log file path for -d/--daemon (default /tmp/bolt-switch.log)\n"
            "  --stop-options                Temporarily stop Logi Options+ agent & UI (reversible)\n"
            "  --start-options               Start Logi Options+ agent via launchctl\n"
            "  --restart-options             Restart Logi Options+ agent via launchctl\n"
            "  --status-options              Show whether Logi Options+ agent & UI are running\n"
            "  --upgrade                     Download latest source from GitHub, compile, and upgrade\n"
            "  --verbose                     Verbose HID++ packet logging\n",
            prog);
}

static int run_cmd(char *const argv[]) {
    pid_t pid = fork();
    if (pid < 0) return -1;
    if (pid == 0) {
        execvp(argv[0], argv);
        _exit(127);
    }
    int status = 0;
    if (waitpid(pid, &status, 0) < 0) return -1;
    return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

static int control_options_plus(const char *action) {
    char domain[64], target[128];
    uid_t uid = getuid();
    snprintf(domain, sizeof(domain), "gui/%u", (unsigned)uid);
    snprintf(target, sizeof(target), "gui/%u/com.logi.cp-dev-mgr", (unsigned)uid);
    const char *plist = "/Library/LaunchAgents/com.logi.optionsplus.plist";

    if (strcmp(action, "status") == 0) {
        char cmd[256];
        snprintf(cmd, sizeof(cmd), "launchctl print %s 2>/dev/null", target);
        FILE *fp = popen(cmd, "r");
        int agent_pid = -1;
        char state[64] = "not loaded";
        if (fp) {
            char line[256];
            while (fgets(line, sizeof(line), fp)) {
                char *s = trim_ws(line);
                if (strncmp(s, "pid = ", 6) == 0 && agent_pid < 0) {
                    agent_pid = atoi(s + 6);
                } else if (strncmp(s, "state = ", 8) == 0 && strcmp(state, "not loaded") == 0) {
                    snprintf(state, sizeof(state), "%s", s + 8);
                }
            }
            pclose(fp);
        }

        int ui_pid = -1;
        FILE *ufp = popen("pgrep -x logioptionsplus 2>/dev/null", "r");
        if (ufp) {
            char uline[64];
            if (fgets(uline, sizeof(uline), ufp)) ui_pid = atoi(uline);
            pclose(ufp);
        }

        if (agent_pid < 0) {
            FILE *afp = popen("pgrep -f '/MacOS/logioptionsplus_agent$' 2>/dev/null", "r");
            if (afp) {
                char aline[64];
                if (fgets(aline, sizeof(aline), afp)) {
                    agent_pid = atoi(aline);
                    snprintf(state, sizeof(state), "unmanaged/lingering");
                }
                pclose(afp);
            }
        }

        if (agent_pid > 0) {
            printf("Logi Options+ agent (com.logi.cp-dev-mgr): RUNNING (pid %d, state=%s)\n",
                   agent_pid, state);
        } else {
            printf("Logi Options+ agent (com.logi.cp-dev-mgr): STOPPED (%s)\n", state);
        }
        if (ui_pid > 0) {
            printf("Logi Options+ UI (logioptionsplus):        RUNNING (pid %d)\n", ui_pid);
        } else {
            printf("Logi Options+ UI (logioptionsplus):        STOPPED\n");
        }
        return (agent_pid > 0 || ui_pid > 0) ? 0 : 1;
    }

    if (strcmp(action, "stop") == 0) {
        printf("Stopping Logi Options+ agent (com.logi.cp-dev-mgr) and UI...\n");
        char *const bootout[] = {"launchctl", "bootout", target, NULL};
        int rc = run_cmd(bootout);
        char *const kill_ui[] = {"pkill", "-x", "logioptionsplus", NULL};
        run_cmd(kill_ui);

        /* logioptionsplus_agent frequently hangs after SIGTERM; wait up to 2s, then SIGKILL */
        char *const check_agent[] = {"pgrep", "-q", "-f", "/MacOS/logioptionsplus_agent$", NULL};
        bool still_alive = false;
        for (int i = 0; i < 20; i++) {
            if (run_cmd(check_agent) != 0) {
                still_alive = false;
                break;
            }
            still_alive = true;
            usleep(100000);
        }
        if (still_alive) {
            printf("Agent hung on SIGTERM; sending SIGKILL...\n");
            char *const kill9_agent[] = {"pkill", "-9", "-f", "/MacOS/logioptionsplus_agent$", NULL};
            run_cmd(kill9_agent);
            usleep(100000);
        }

        if (rc == 0 || still_alive) {
            printf("Logi Options+ stopped. Re-enable anytime with: bolt-switch --start-options\n");
            return 0;
        }
        printf("launchctl bootout returned %d (agent may already be stopped).\n", rc);
        return 0;
    }

    if (strcmp(action, "start") == 0) {
        printf("Starting Logi Options+ agent (%s)...\n", plist);
        char *const boot[] = {"launchctl", "bootstrap", domain, (char *)plist, NULL};
        int rc = run_cmd(boot);
        if (rc == 0) {
            printf("Logi Options+ agent started.\n");
            return 0;
        }
        /* Already loaded — kickstart it */
        char *const kick[] = {"launchctl", "kickstart", "-k", target, NULL};
        rc = run_cmd(kick);
        printf("Logi Options+ agent %s (rc=%d).\n", rc == 0 ? "restarted" : "start failed", rc);
        return rc == 0 ? 0 : 1;
    }

    if (strcmp(action, "restart") == 0) {
        printf("Restarting Logi Options+ agent...\n");
        char *const kick[] = {"launchctl", "kickstart", "-k", target, NULL};
        int rc = run_cmd(kick);
        if (rc != 0) {
            char *const boot[] = {"launchctl", "bootstrap", domain, (char *)plist, NULL};
            rc = run_cmd(boot);
        }
        printf("Logi Options+ agent %s (rc=%d).\n", rc == 0 ? "restarted" : "restart failed", rc);
        return rc == 0 ? 0 : 1;
    }
    return 1;
}

static bool copy_file_atomic(const char *src, const char *dst) {
    char tmp[PATH_MAX];
    snprintf(tmp, sizeof(tmp), "%s.new.%d", dst, (int)getpid());
    int in_fd = open(src, O_RDONLY);
    if (in_fd < 0) return false;
    int out_fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC, 0755);
    if (out_fd < 0) {
        close(in_fd);
        return false;
    }
    char buf[16384];
    ssize_t n;
    bool ok = true;
    while ((n = read(in_fd, buf, sizeof(buf))) > 0) {
        ssize_t off = 0;
        while (off < n) {
            ssize_t w = write(out_fd, buf + off, (size_t)(n - off));
            if (w < 0) { ok = false; break; }
            off += w;
        }
        if (!ok) break;
    }
    if (n < 0) ok = false;
    close(in_fd);
    if (fchmod(out_fd, 0755) != 0) ok = false;
    if (close(out_fd) != 0) ok = false;
    if (!ok || rename(tmp, dst) != 0) {
        unlink(tmp);
        return false;
    }
    return true;
}

static bool get_pid_argv(pid_t pid, char *buf, size_t buf_sz, char **out_argv, int max_args, int *out_argc) {
    int mib[3] = {CTL_KERN, KERN_PROCARGS2, pid};
    size_t sz = buf_sz;
    if (sysctl(mib, 3, buf, &sz, NULL, 0) != 0 || sz < sizeof(int) + 2) return false;
    int argc = 0;
    memcpy(&argc, buf, sizeof(int));
    if (argc <= 0 || argc >= max_args) return false;
    char *p = buf + sizeof(int);
    char *end = buf + sz;
    /* Skip exec_path and trailing NUL padding */
    while (p < end && *p != '\0') p++;
    while (p < end && *p == '\0') p++;
    int got = 0;
    while (got < argc && p < end) {
        out_argv[got++] = p;
        while (p < end && *p != '\0') p++;
        p++;
    }
    if (got != argc) return false;
    out_argv[got] = NULL;
    *out_argc = got;
    return true;
}

static void get_lock_path(char *out, size_t out_sz) {
    const char *home = getenv("HOME");
    if (home && home[0] != '\0') {
        char dir[PATH_MAX];
        snprintf(dir, sizeof(dir), "%s/.config", home);
        mkdir(dir, 0755);
        snprintf(out, out_sz, "%s/.config/bolt-switch.lock", home);
    } else {
        snprintf(out, out_sz, "/tmp/bolt-switch-%u.lock", (unsigned)getuid());
    }
}

static pid_t read_pid_from_file(const char *path) {
    int fd = open(path, O_RDONLY);
    if (fd < 0) return 0;
    char pidbuf[32] = {0};
    ssize_t n = pread(fd, pidbuf, sizeof(pidbuf) - 1, 0);
    close(fd);
    return (n > 0) ? (pid_t)atoi(pidbuf) : 0;
}

static int find_other_bolt_switch_pids(pid_t *out_pids, int max_pids) {
    int count = 0;
    pid_t self = getpid();

    /* 1. Check persistent lockfile and legacy /tmp lockfile */
    char lock_path[PATH_MAX], legacy_lock[128];
    get_lock_path(lock_path, sizeof(lock_path));
    snprintf(legacy_lock, sizeof(legacy_lock), "/tmp/bolt-switch-%u.lock", (unsigned)getuid());
    const char *candidates[2] = {lock_path, legacy_lock};
    for (int i = 0; i < 2 && count < max_pids; i++) {
        pid_t p = read_pid_from_file(candidates[i]);
        if (p > 1 && p != self && kill(p, 0) == 0) {
            bool dup = false;
            for (int j = 0; j < count; j++) {
                if (out_pids[j] == p) { dup = true; break; }
            }
            if (!dup) out_pids[count++] = p;
        }
    }

    /* 2. Fallback to pgrep -x bolt-switch (handles purged /tmp lockfiles or older builds) */
    FILE *fp = popen("pgrep -x bolt-switch 2>/dev/null", "r");
    if (fp) {
        char line[64];
        while (fgets(line, sizeof(line), fp) && count < max_pids) {
            pid_t p = (pid_t)atoi(line);
            if (p > 1 && p != self && kill(p, 0) == 0) {
                bool dup = false;
                for (int j = 0; j < count; j++) {
                    if (out_pids[j] == p) { dup = true; break; }
                }
                if (!dup) out_pids[count++] = p;
            }
        }
        pclose(fp);
    }
    return count;
}

static void stop_pid_gracefully(pid_t pid) {
    if (pid <= 1 || kill(pid, 0) != 0) return;
    kill(pid, SIGTERM);
    for (int i = 0; i < 20; i++) {
        if (kill(pid, 0) != 0) return;
        usleep(100000);
    }
    if (kill(pid, 0) == 0) {
        fprintf(stderr, "Process %d hung on SIGTERM; sending SIGKILL...\n", (int)pid);
        kill(pid, SIGKILL);
        for (int i = 0; i < 10; i++) {
            if (kill(pid, 0) != 0) return;
            usleep(50000);
        }
    }
}

static int self_upgrade(void) {
    const char *src_url = "https://raw.githubusercontent.com/asrprivate/bolt-switch/main/bolt-switch.c";

    char raw_exe[PATH_MAX], exe_path[PATH_MAX];
    uint32_t exe_sz = (uint32_t)sizeof(raw_exe);
    if (_NSGetExecutablePath(raw_exe, &exe_sz) != 0 || !realpath(raw_exe, exe_path)) {
        fprintf(stderr, "Could not resolve current executable path.\n");
        return 1;
    }

    char tmpdir[] = "/tmp/bolt-switch-upgrade.XXXXXX";
    if (!mkdtemp(tmpdir)) {
        perror("mkdtemp");
        return 1;
    }

    char src_path[PATH_MAX], bin_path[PATH_MAX];
    snprintf(src_path, sizeof(src_path), "%s/bolt-switch.c", tmpdir);
    snprintf(bin_path, sizeof(bin_path), "%s/bolt-switch", tmpdir);

    printf("Downloading latest bolt-switch.c from GitHub...\n");
    char *const curl_cmd[] = {"curl", "-fsSL", (char *)src_url, "-o", src_path, NULL};
    if (run_cmd(curl_cmd) != 0) {
        fprintf(stderr, "Download failed (%s).\n", src_url);
        unlink(src_path);
        rmdir(tmpdir);
        return 1;
    }

    /* Basic sanity check: ensure we downloaded C source, not an HTML error page */
    FILE *sfp = fopen(src_path, "r");
    char hdr[4] = {0};
    bool looks_valid = false;
    if (sfp) {
        if (fread(hdr, 1, 2, sfp) == 2 && hdr[0] == '/' && hdr[1] == '*') {
            looks_valid = true;
        }
        fclose(sfp);
    }
    if (!looks_valid) {
        fprintf(stderr, "Downloaded file does not look like valid bolt-switch.c; aborting.\n");
        unlink(src_path);
        rmdir(tmpdir);
        return 1;
    }

    printf("Compiling %s...\n", src_path);
    char *const cc_cmd[] = {
        "clang", "-O2", "-Wall", "-Wextra",
        "-framework", "IOKit",
        "-framework", "CoreFoundation",
        "-framework", "CoreGraphics",
        src_path, "-o", bin_path, NULL
    };
    if (run_cmd(cc_cmd) != 0) {
        fprintf(stderr, "Compilation failed. Existing binary untouched.\n");
        unlink(src_path);
        unlink(bin_path);
        rmdir(tmpdir);
        return 1;
    }

    printf("Installing to %s...\n", exe_path);
    if (!copy_file_atomic(bin_path, exe_path)) {
        perror("install binary");
        fprintf(stderr, "Failed to replace %s (try with sudo if installed in /usr/local/bin).\n", exe_path);
        unlink(src_path);
        unlink(bin_path);
        rmdir(tmpdir);
        return 1;
    }

    unlink(src_path);
    unlink(bin_path);
    rmdir(tmpdir);
    printf("Upgraded %s successfully.\n", exe_path);

    /* Restart LaunchAgent if loaded, otherwise restart running daemon with its previous flags */
    char la_target[128];
    snprintf(la_target, sizeof(la_target), "gui/%u/com.local.bolt-switch", (unsigned)getuid());
    char la_check[256];
    snprintf(la_check, sizeof(la_check), "launchctl print %s >/dev/null 2>&1", la_target);
    if (system(la_check) == 0) {
        char *const kick[] = {"launchctl", "kickstart", "-k", la_target, NULL};
        if (run_cmd(kick) == 0) {
            printf("Restarted LaunchAgent com.local.bolt-switch.\n");
            return 0;
        }
    }

    pid_t running_pids[16];
    int n_running = find_other_bolt_switch_pids(running_pids, 16);
    if (n_running == 0) {
        printf("No running bolt-switch daemon found to restart.\n");
        return 0;
    }

    /* Capture argv from the first running daemon/long-running instance before stopping it */
    char argbuf[8192];
    char *saved_argv[64];
    int saved_argc = 0;
    bool has_args = false;
    pid_t primary_pid = 0;
    for (int i = 0; i < n_running; i++) {
        if (get_pid_argv(running_pids[i], argbuf, sizeof(argbuf), saved_argv, 62, &saved_argc)) {
            has_args = true;
            primary_pid = running_pids[i];
            break;
        }
    }

    for (int i = 0; i < n_running; i++) {
        printf("Stopping running bolt-switch (pid %d)...\n", (int)running_pids[i]);
        stop_pid_gracefully(running_pids[i]);
    }

    if (!has_args) {
        fprintf(stderr, "Could not inspect previous arguments; please restart %s manually.\n", exe_path);
        return 1;
    }

    bool has_daemon_flag = false;
    for (int i = 1; i < saved_argc; i++) {
        if (strcmp(saved_argv[i], "-d") == 0 || strcmp(saved_argv[i], "--daemon") == 0) {
            has_daemon_flag = true;
            break;
        }
    }
    if (!has_daemon_flag && saved_argc < 62) {
        saved_argv[saved_argc++] = "-d";
        saved_argv[saved_argc] = NULL;
    }

    saved_argv[0] = exe_path;
    printf("Restarting bolt-switch (was pid %d):", (int)primary_pid);
    for (int i = 0; i < saved_argc; i++) {
        printf(" %s", saved_argv[i]);
    }
    printf("\n");
    fflush(stdout);

    int rc = run_cmd(saved_argv);
    if (rc != 0) {
        fprintf(stderr, "Failed to restart %s (exit code %d).\n", exe_path, rc);
        return 1;
    }
    return 0;
}

static int g_lock_fd = -1;

static void write_lock_pid(void) {
    if (g_lock_fd < 0) return;
    char pidbuf[32];
    int n = snprintf(pidbuf, sizeof(pidbuf), "%d\n", (int)getpid());
    if (n > 0) {
        if (ftruncate(g_lock_fd, 0) == 0) {
            (void)pwrite(g_lock_fd, pidbuf, (size_t)n, 0);
        }
    }
}

static bool acquire_instance_lock(void) {
    char lock_path[PATH_MAX];
    get_lock_path(lock_path, sizeof(lock_path));
    int fd = open(lock_path, O_RDWR | O_CREAT, 0644);
    if (fd < 0) {
        perror("open lockfile");
        return true; /* non-fatal fallback */
    }
    if (flock(fd, LOCK_EX | LOCK_NB) != 0) {
        if (errno == EWOULDBLOCK || errno == EAGAIN) {
            char pidbuf[32] = {0};
            ssize_t n = pread(fd, pidbuf, sizeof(pidbuf) - 1, 0);
            int other_pid = (n > 0) ? atoi(pidbuf) : 0;
            if (other_pid > 0) {
                fprintf(stderr, "bolt-switch is already running (pid %d); exiting.\n", other_pid);
            } else {
                fprintf(stderr, "bolt-switch is already running; exiting.\n");
            }
            close(fd);
            return false;
        }
        close(fd);
        return true;
    }
    g_lock_fd = fd;
    write_lock_pid();
    return true;
}

static bool daemonize_early(const char *log_path) {
    /* Must fork BEFORE initializing CoreFoundation/IOKit/CoreGraphics (Mach ports are not fork-safe). */
    pid_t pid = fork();
    if (pid < 0) {
        perror("fork");
        return false;
    }
    if (pid > 0) {
        printf("bolt-switch started in background (pid %d, log: %s)\n", (int)pid, log_path);
        _exit(0);
    }
    if (setsid() < 0) {
        perror("setsid");
        return false;
    }
    int devnull = open("/dev/null", O_RDONLY);
    if (devnull >= 0) {
        dup2(devnull, STDIN_FILENO);
        close(devnull);
    }
    int logfd = open(log_path, O_WRONLY | O_CREAT | O_APPEND, 0644);
    if (logfd >= 0) {
        dup2(logfd, STDOUT_FILENO);
        dup2(logfd, STDERR_FILENO);
        close(logfd);
    }
    return true;
}

#ifndef BOLT_SWITCH_NO_MAIN
int main(int argc, char **argv) {
    const char *options_action = NULL;
    bool has_cli_action = false;

    /* Pre-scan for --config / --no-config / --help / --upgrade */
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            usage(argv[0]);
            return 0;
        } else if (strcmp(argv[i], "--upgrade") == 0) {
            return self_upgrade();
        } else if (strcmp(argv[i], "--no-config") == 0) {
            g_no_config = true;
        } else if (strcmp(argv[i], "--config") == 0 && i + 1 < argc) {
            g_cfg_path = argv[++i];
        }
    }

    if (!g_no_config) {
        if (g_cfg_path) {
            if (!load_config_file(g_cfg_path, true)) return 1;
        } else {
            const char *home = getenv("HOME");
            if (home && home[0] != '\0') {
                char def_cfg[PATH_MAX];
                snprintf(def_cfg, sizeof(def_cfg), "%s/.config/bolt-switch.conf", home);
                load_config_file(def_cfg, false);
            }
        }
    }

    /* CLI flags override config file values */
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--no-config") == 0) continue;
        else if (strcmp(argv[i], "--config") == 0 && i + 1 < argc) { i++; continue; }
        else if (strcmp(argv[i], "--stop-options") == 0) options_action = "stop";
        else if (strcmp(argv[i], "--start-options") == 0) options_action = "start";
        else if (strcmp(argv[i], "--restart-options") == 0) options_action = "restart";
        else if (strcmp(argv[i], "--status-options") == 0) options_action = "status";
        else if (strcmp(argv[i], "--probe") == 0) { g_probe = true; has_cli_action = true; }
        else if (strcmp(argv[i], "--follow") == 0) { g_follow = true; has_cli_action = true; }
        else if (strcmp(argv[i], "--verbose") == 0) g_verbose = true;
        else if (strcmp(argv[i], "--ctrl") == 0) g_req_ctrl = true;
        else if (strcmp(argv[i], "-d") == 0 || strcmp(argv[i], "--daemon") == 0) { g_daemon = true; has_cli_action = true; }
        else if (strcmp(argv[i], "--log") == 0 && i + 1 < argc) g_log_path = argv[++i];
        else if (strcmp(argv[i], "--switch") == 0 && i + 1 < argc) { g_switch_to = atoi(argv[++i]); has_cli_action = true; }
        else if (strcmp(argv[i], "--target") == 0 && i + 1 < argc) g_target = atoi(argv[++i]);
        else if (strcmp(argv[i], "--dwell") == 0 && i + 1 < argc) g_dwell_ms = atoi(argv[++i]);
        else if (strcmp(argv[i], "--cooldown") == 0 && i + 1 < argc) g_cool_ms = atoi(argv[++i]);
        else if (strcmp(argv[i], "--edge") == 0 && i + 1 < argc) {
            const char *e = argv[++i];
            if (strcmp(e, "left") == 0) g_edge = -1;
            else if (strcmp(e, "right") == 0) g_edge = 1;
            else if (strcmp(e, "none") == 0 || strcmp(e, "off") == 0) g_edge = 0;
            else { fprintf(stderr, "Invalid --edge: %s\n", e); return 1; }
            has_cli_action = true;
        } else { usage(argv[0]); return 1; }
    }

    if (options_action && !has_cli_action) {
        return control_options_plus(options_action);
    }

    if (g_dwell_ms < 0) g_dwell_ms = 0;
    if (g_cool_ms  < 0) g_cool_ms  = 0;

    if (g_edge != 0 && (g_target < 0 || g_target > 2)) {
        fprintf(stderr, "--edge requires --target <0|1|2>\n");
        return 1;
    }

    if (g_daemon && (g_probe || g_switch_to >= 0)) {
        fprintf(stderr, "-d/--daemon only applies to --follow or --edge mode\n");
        return 1;
    }
    if (!g_probe && g_switch_to < 0 && !g_follow && g_edge == 0) {
        usage(argv[0]);
        return 1;
    }
    if (!g_probe && g_switch_to < 0) {
        if (!acquire_instance_lock()) {
            return 1;
        }
    }
    if (options_action) {
        int orc = control_options_plus(options_action);
        if (orc != 0 && strcmp(options_action, "status") != 0) {
            return orc;
        }
    }
    if (g_daemon && !daemonize_early(g_log_path)) {
        return 1;
    }
    if (!g_probe && g_switch_to < 0) {
        write_lock_pid();
    }

    IOHIDManagerRef mgr = IOHIDManagerCreate(kCFAllocatorDefault, kIOHIDOptionsTypeNone);
    if (!init_hid_manager(mgr)) return 1;

    if (!has_receiver(&g_recv)) {
        if (g_probe || g_switch_to >= 0) {
            fprintf(stderr, "No Logi Bolt receiver (046d:c548, usage page 0xFF00) found.\n");
            return 1;
        }
        printf("No Bolt receiver attached yet; waiting for USB hotplug...\n");
        fflush(stdout);
    } else {
        g_rescan_all = false;
        scan_all_slots(&g_recv);
        print_active_devices(&g_recv);
    }

    if (g_probe) return 0;

    if (g_switch_to >= 0) {
        switch_devices(&g_recv, (uint8_t)g_switch_to, 0, "CLI(--switch)");
        return 0;
    }

    printf("Running: follow=%s edge=%s target=%d dwell=%dms cooldown=%dms ctrl=%s\n",
           g_follow ? "on" : "off",
           g_edge < 0 ? "left" : (g_edge > 0 ? "right" : "off"),
           g_target, g_dwell_ms, g_cool_ms, g_req_ctrl ? "required" : "no");
    fflush(stdout);

    CFRunLoopTimerContext tctx = {0, &g_recv, NULL, NULL, NULL};
    CFRunLoopTimerRef timer = CFRunLoopTimerCreate(
        kCFAllocatorDefault, CFAbsoluteTimeGetCurrent() + 0.008, 0.008, 0, 0, tick_cb, &tctx);
    CFRunLoopAddTimer(CFRunLoopGetCurrent(), timer, kCFRunLoopDefaultMode);

    CFRunLoopRun();
    return 0;
}
#endif
