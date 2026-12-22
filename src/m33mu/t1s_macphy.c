/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "m33mu/t1s_macphy.h"
#include "m33mu/eth_backend.h"
#include "m33mu/gpio.h"
#include "m33mu/host_rng.h"
#include "m33mu/signal.h"
#include "m33mu/spi_bus.h"

#define T1S_MAX            4
#define T1S_RX_BUF         8192u
#define T1S_RX_FRAMES      128u
#define T1S_TX_BUF         4096u
#define T1S_TX_CAPACITY    3840u
#define T1S_TX_FRAMES      512u
#define T1S_NET_FRAME_MAX  2048u
#define T1S_NET_BURST      4
#define T1S_BOOT_NS        5300000ull
#define T1S_NET_PERIOD_NS  10000ull
#define T1S_FILLER         0xC0000001u
#define T1S_MIN_FRAME      60u
#define T1S_MAX_RX_FRAME   1522u
#define T1S_RCA_WALK_MAX   256u

#define T1S_CFG0_SYNC      (1u << 15)
#define T1S_CFG0_TXFCSVE   (1u << 14)
#define T1S_CFG0_CSARFE    (1u << 13)
#define T1S_CFG0_ZARFE     (1u << 12)
#define T1S_CFG0_FTSE      (1u << 7)
#define T1S_CFG0_PROTE     (1u << 5)
#define T1S_CFG0_RW        0x7FE0u

#define T1S_ST0_CDPE       (1u << 12)
#define T1S_ST0_TXFCSE     (1u << 11)
#define T1S_ST0_PHYINT     (1u << 7)
#define T1S_ST0_RESETC     (1u << 6)
#define T1S_ST0_HDRE       (1u << 5)
#define T1S_ST0_LOFE       (1u << 4)
#define T1S_ST0_RXBOE      (1u << 3)
#define T1S_ST0_TXBOE      (1u << 1)
#define T1S_ST0_TXPE       (1u << 0)
#define T1S_ST0_W1C        0x1F7Fu

#define T1S_MC0_MCSF       (1u << 18)
#define T1S_MC0_BCSF       (1u << 17)
#define T1S_MC0_ADRF       (1u << 16)
#define T1S_MC0_FCSA       (1u << 8)
#define T1S_MC0_TXEN       (1u << 1)
#define T1S_MC0_RXEN       (1u << 0)
#define T1S_MC0_RW         0x003F0103u

#define T1S_CTL_RESET      (1u << 15)
#define T1S_CTL_LOOP       (1u << 14)
#define T1S_CTL_LCTL       (1u << 12)
#define T1S_CTL_LRST       (1u << 9)
#define T1S_CTL_CTEST      (1u << 7)

#define T1S_PHYRST         1u

#define T1S_W_KIND         (1u << 0)
#define T1S_W_CPS          (1u << 1)
#define T1S_W_FTSE         (1u << 2)
#define T1S_W_LCTL         (1u << 3)

struct t1s_reg_desc {
    mm_u8 mms;
    mm_u16 addr;
    mm_u32 reset;
    mm_u32 wmask;
    mm_u32 flags;
};

#define T1S_RO(m, a, r)     { m, a, r, 0u, 0u }
#define T1S_RW(m, a, r, w)  { m, a, r, w, 0u }
#define T1S_RWP(m, a, r, w) { m, a, r, w, T1S_PHYRST }

/* Plain storage registers; the rest are handled in t1s_reg_read/write. */
static const struct t1s_reg_desc g_t1s_regs[] = {
    T1S_RO(0, 0x0000, 0x00000011u),
    T1S_RO(0, 0x0001, 0x180FF411u),
    T1S_RO(0, 0x0002, 0x000005E3u),
    T1S_RO(0, 0x0010, 0u), T1S_RO(0, 0x0011, 0u), T1S_RO(0, 0x0012, 0u),
    T1S_RO(0, 0x0013, 0u), T1S_RO(0, 0x0014, 0u), T1S_RO(0, 0x0015, 0u),
    T1S_RO(0, 0xFF02, 0x0000180Fu),
    T1S_RO(0, 0xFF03, 0x0000F411u),
    T1S_RW(1, 0x0010, 0u, 0xFFFFFFFFu), T1S_RW(1, 0x0011, 0u, 0x8000FFFFu),
    T1S_RW(1, 0x0012, 0u, 0xFFFFFFFFu), T1S_RW(1, 0x0013, 0u, 0x8000FFFFu),
    T1S_RW(1, 0x0014, 0u, 0xFFFFFFFFu), T1S_RW(1, 0x0015, 0u, 0x8000FFFFu),
    T1S_RW(1, 0x0016, 0u, 0xFFFFFFFFu), T1S_RW(1, 0x0017, 0u, 0x8000FFFFu),
    T1S_RW(1, 0x0020, 0xFFFFFFFFu, 0xFFFFFFFFu), T1S_RW(1, 0x0021, 0xFFFFu, 0xFFFFu),
    T1S_RW(1, 0x0022, 0xFFFFFFFFu, 0xFFFFFFFFu), T1S_RW(1, 0x0023, 0xFFFFu, 0xFFFFu),
    T1S_RW(1, 0x0024, 0xFFFFFFFFu, 0xFFFFFFFFu), T1S_RW(1, 0x0025, 0xFFFFu, 0xFFFFu),
    T1S_RW(1, 0x0026, 0xFFFFFFFFu, 0xFFFFFFFFu), T1S_RW(1, 0x0027, 0xFFFFu, 0xFFFFu),
    T1S_RWP(2, 0x08F3, 0u, 0x4000u),
    T1S_RO(2, 0x08F4, 0u), T1S_RO(2, 0x08F5, 0u), T1S_RO(2, 0x08F6, 0u),
    T1S_RO(3, 0x0005, 0x000Bu),
    T1S_RO(3, 0x0006, 0u),
    T1S_RO(3, 0x000B, 0x0800u),
    T1S_RO(3, 0x0012, 0x0008u),
    T1S_RWP(3, 0x08F9, 0x0400u, 0x4000u),
    T1S_RO(3, 0x08FA, 0x2600u),
    T1S_RWP(3, 0x08FB, 0u, 0xE000u),
    T1S_RO(4, 0xCA00, 0x0A12u),
    T1S_RWP(4, 0xCA04, 0x0020u, 0x00FFu),
    T1S_RWP(4, 0xCA05, 0x0080u, 0xFFFFu),
    T1S_RO(4, 0xCA06, 0u),
    T1S_RO(4, 0xCC00, 0x0C0Bu),
    T1S_RO(4, 0xCC01, 0u),
    T1S_RW(4, 0xCC02, 0x00FFu, 0x00FFu),
    T1S_RW(4, 0xCD00, 0xA040u, 0xFFFFu),
    T1S_RW(4, 0xCD01, 0x60A0u, 0xFFFFu),
    T1S_RW(4, 0xCD02, 0x80C0u, 0x9FFFu),
    T1S_RW(4, 0xCE00, 0u, 0xDE00u),
    T1S_RO(4, 0xCE01, 0u), T1S_RO(4, 0xCE02, 0u), T1S_RO(4, 0xCE03, 0u),
    T1S_RO(4, 0xCE04, 0u), T1S_RO(4, 0xCE05, 0u), T1S_RO(4, 0xCE06, 0u),
    T1S_RO(4, 0xCE07, 0u), T1S_RO(4, 0xCE08, 0u),
    T1S_RO(4, 0xD000, 0x8000u),
    T1S_RO(4, 0xD001, 0u),
    T1S_RO(4, 0xD100, 0u),
    T1S_RW(4, 0xD101, 0u, 0xFF00u),
    T1S_RO(4, 0x8000, 0x30C0u),
    T1S_RWP(4, 0x8001, 0x00C1u, 0x80C7u),
    T1S_RWP(4, 0x8002, 0x0800u, 0x8007u),
    T1S_RWP(4, 0x8003, 0x0A04u, 0x0F07u),
    T1S_RWP(4, 0x8004, 0x030Au, 0x0F0Fu),
    T1S_RWP(4, 0x8007, 0x000Au, 0x000Fu),
    T1S_RWP(12, 0x0012, 0xC0C0u, 0xFFFFu),
    T1S_RO(12, 0x1000, 0xA7A813D3u),
    T1S_RW(12, 0x1001, 0x2CC1u, 0xFFFFu),
    T1S_RO(12, 0x1005, 0u),
    T1S_RO(12, 0x1010, 0u),
    T1S_RO(12, 0x1011, 0u),
    T1S_RW(12, 0x1012, 0u, 0xFFFFFFFFu),
    T1S_RW(12, 0x1013, 0u, 0x3FFFFFFFu),
    T1S_RW(12, 0x1014, 0u, 0x8FFFFFFFu),
    T1S_RW(12, 0x1015, 0u, 0x3u),
    T1S_RW(12, 0x1016, 0u, 0xFFFFFFFFu),
    T1S_RW(12, 0x1017, 0u, 0x3FFFFFFFu),
    T1S_RW(12, 0x1018, 0u, 0x3FFFFFFFu),
    T1S_RW(12, 0x1019, 0u, 0xFu),
    T1S_RO(12, 0x101A, 0u),
    T1S_RO(12, 0x101B, 0u),
    T1S_RO(12, 0x101C, 0u)
};

#define T1S_NREGS (sizeof(g_t1s_regs) / sizeof(g_t1s_regs[0]))

enum t1s_unit_mode {
    T1S_U_HDR = 0,
    T1S_U_DATA,
    T1S_U_CTRL,
    T1S_U_SYNC0,
    T1S_U_FILLER
};

enum t1s_tx_action {
    T1S_TX_NONE = 0,
    T1S_TX_ACCEPT,
    T1S_TX_PE,
    T1S_TX_BOE
};

struct t1s_rx_chunk {
    mm_u8 payload[64];
    mm_bool dv;
    mm_bool sv;
    mm_bool ev;
    mm_bool fd;
    mm_bool terminate;
    mm_u32 swo;
    mm_u32 ebo;
    mm_u32 frames_done;
    mm_u32 next_off;
};

struct t1s_tx_frame {
    mm_u32 len;
    mm_u32 credits;
    mm_bool done;
};

struct mm_t1s {
    int bus;
    mm_bool cs_valid;
    int cs_bank;
    int cs_pin;
    mm_bool irq_valid;
    int irq_bank;
    int irq_pin;
    mm_bool rst_valid;
    int rst_bank;
    int rst_pin;
    struct mm_eth_backend *net;
    mm_u8 mac[6];

    mm_u32 regs[T1S_NREGS];
    mm_u32 config0;
    mm_u32 status0;
    mm_u32 status1;
    mm_u32 imsk0;
    mm_u32 imsk1;
    mm_u32 mcontrol0;
    mm_u32 control;
    mm_u32 reset_reg;
    mm_u32 phyirqm;
    mm_u32 phyirqs;
    mm_u32 plcactl0;
    mm_u32 plcactl1;
    mm_u32 stats[0x53];
    mm_u64 octets_tx;
    mm_u64 octets_rx;
    mm_u32 latch_tx;
    mm_u32 latch_rx;
    mm_bool latched_tx;
    mm_bool latched_rx;
    mm_bool lrst_pulse;
    mm_bool link_prev;
    mm_bool pst_prev;

    mm_bool time_valid;
    mm_u64 last_cycles;
    mm_u64 last_hz;
    mm_u64 time_ns;
    mm_u64 frac;
    mm_bool booting;
    mm_u64 boot_end_ns;
    mm_bool net_read_valid;
    mm_u64 net_last_ns;

    mm_u8 cs_cached;
    mm_bool in_reset;
    mm_bool txn_active;
    mm_bool pin_guard;
    mm_bool soft_reset_pending;

    mm_bool irq_asserted;
    mm_bool irq_exst_only;
    mm_bool irq_redrive;
    mm_bool pexst;
    mm_bool recv;
    mm_bool tx_stop;

    enum t1s_unit_mode umode;
    mm_u32 upos;
    mm_u32 ulen;
    mm_u32 hdr;
    mm_u32 ucps;
    mm_u32 txn_data_chunks;
    int last_kind;
    struct t1s_rx_chunk stage;
    mm_u32 footer;
    mm_bool commit;

    mm_bool norx;
    enum t1s_tx_action tx_act;
    mm_bool tx_sv;
    mm_bool tx_ev;
    mm_u32 tx_swo;
    mm_u32 tx_ebo;
    mm_u8 tx_payload[64];

    mm_bool c_write;
    mm_bool c_aid;
    mm_u32 c_mms;
    mm_u32 c_addr;
    mm_u32 c_len;
    mm_u32 c_k;
    mm_u32 c_word;
    mm_u32 c_prev;
    mm_u32 c_rd;
    mm_u32 c_v;

    mm_u8 tx_buf[T1S_TX_BUF];
    mm_u32 tx_bytes;
    struct t1s_tx_frame tx_frames[T1S_TX_FRAMES];
    mm_u32 tx_nframes;
    mm_bool tx_open;
    mm_u32 tx_held_credits;
    mm_u32 tx_returning;

    mm_u8 rx_buf[T1S_RX_BUF];
    mm_u32 rx_bytes;
    mm_u32 rx_len[T1S_RX_FRAMES];
    mm_u32 rx_nframes;
    mm_u32 rx_off;
    mm_bool rx_terminate;

    mm_u8 scratch[T1S_TX_BUF + 64u];
    mm_u8 net_buf[T1S_NET_FRAME_MAX];
    mm_u32 warned;
};

static struct mm_t1s g_t1s[T1S_MAX];
static size_t g_t1s_count = 0;
static mm_u32 g_t1s_warnings = 0;

static void t1s_rx_frame(struct mm_t1s *d, const mm_u8 *data, mm_u32 len);

static mm_bool t1s_trace_on(void)
{
    static mm_bool init = MM_FALSE;
    static mm_bool enabled = MM_FALSE;
    if (!init) {
        const char *env = getenv("M33MU_T1S_TRACE");
        enabled = (env != 0 && env[0] != '\0' && env[0] != '0') ? MM_TRUE : MM_FALSE;
        init = MM_TRUE;
    }
    return enabled;
}

static void t1s_vlog(const struct mm_t1s *d, const char *tag, const char *fmt, va_list ap)
{
    if (d != 0) {
        fprintf(stderr, "[T1S] SPI%d %s", d->bus, tag);
    } else {
        fprintf(stderr, "[T1S] %s", tag);
    }
    vfprintf(stderr, fmt, ap);
    fputc('\n', stderr);
}

static void t1s_trace(const struct mm_t1s *d, const char *fmt, ...)
{
    va_list ap;
    if (!t1s_trace_on()) {
        return;
    }
    va_start(ap, fmt);
    t1s_vlog(d, "", fmt, ap);
    va_end(ap);
}

static void t1s_warn(const struct mm_t1s *d, const char *fmt, ...)
{
    va_list ap;
    g_t1s_warnings++;
    if (!t1s_trace_on()) {
        return;
    }
    va_start(ap, fmt);
    t1s_vlog(d, "warning: ", fmt, ap);
    va_end(ap);
}

static void t1s_warn_always(const struct mm_t1s *d, const char *fmt, ...)
{
    va_list ap;
    g_t1s_warnings++;
    va_start(ap, fmt);
    t1s_vlog(d, "warning: ", fmt, ap);
    va_end(ap);
}

static void t1s_warn_once(struct mm_t1s *d, mm_u32 bit, const char *msg)
{
    if ((d->warned & bit) != 0u) {
        return;
    }
    d->warned |= bit;
    t1s_warn(d, "%s", msg);
}

static mm_bool t1s_parity_odd(mm_u32 w)
{
    w ^= w >> 16;
    w ^= w >> 8;
    w ^= w >> 4;
    w ^= w >> 2;
    w ^= w >> 1;
    return (w & 1u) ? MM_TRUE : MM_FALSE;
}

static mm_u32 t1s_set_parity(mm_u32 w)
{
    w &= ~1u;
    if (!t1s_parity_odd(w)) {
        w |= 1u;
    }
    return w;
}

static mm_u32 t1s_crc32(const mm_u8 *p, mm_u32 n)
{
    mm_u32 crc = 0xFFFFFFFFu;
    mm_u32 i;
    int b;
    for (i = 0; i < n; ++i) {
        crc ^= p[i];
        for (b = 0; b < 8; ++b) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

static int t1s_reg_index(mm_u32 mms, mm_u32 addr)
{
    size_t i;
    for (i = 0; i < T1S_NREGS; ++i) {
        if ((mm_u32)g_t1s_regs[i].mms == mms && (mm_u32)g_t1s_regs[i].addr == addr) {
            return (int)i;
        }
    }
    return -1;
}

static mm_u32 t1s_reg_get(const struct mm_t1s *d, mm_u32 mms, mm_u32 addr)
{
    int idx = t1s_reg_index(mms, addr);
    return (idx >= 0) ? d->regs[idx] : 0u;
}

static void t1s_reg_set(struct mm_t1s *d, mm_u32 mms, mm_u32 addr, mm_u32 v)
{
    int idx = t1s_reg_index(mms, addr);
    if (idx >= 0) {
        d->regs[idx] = v;
    }
}

static mm_u8 t1s_pin_level(int bank, int pin)
{
    mm_u32 moder;
    if (!mm_gpio_bank_reader_present()) {
        return 1u;
    }
    moder = mm_gpio_bank_read_moder(bank);
    if (((moder >> ((mm_u32)pin * 2u)) & 0x3u) != 1u) {
        return 1u;
    }
    return ((mm_gpio_bank_read(bank) >> (mm_u32)pin) & 1u) ? 1u : 0u;
}

static mm_bool t1s_sync_ok(const struct mm_t1s *d)
{
    return ((d->config0 & T1S_CFG0_SYNC) != 0u && !d->booting) ? MM_TRUE : MM_FALSE;
}

static mm_u32 t1s_cps(const struct mm_t1s *d)
{
    return 1u << (d->config0 & 0x7u);
}

static mm_u32 t1s_free_credits(const struct mm_t1s *d)
{
    mm_u32 total = T1S_TX_CAPACITY / t1s_cps(d);
    mm_u32 used = d->tx_held_credits + d->tx_returning;
    return (total > used) ? total - used : 0u;
}

static mm_bool t1s_link_up(const struct mm_t1s *d)
{
    return ((d->control & T1S_CTL_LCTL) != 0u && !d->lrst_pulse) ? MM_TRUE : MM_FALSE;
}

static mm_bool t1s_pst(const struct mm_t1s *d)
{
    return (t1s_link_up(d) && (d->plcactl0 & 0x8000u) != 0u &&
            (d->plcactl1 & 0xFFu) != 0xFFu) ? MM_TRUE : MM_FALSE;
}

static mm_u32 t1s_status0_value(const struct mm_t1s *d)
{
    if (d->booting) {
        return 0u;
    }
    return d->status0 | ((d->phyirqs != 0u) ? T1S_ST0_PHYINT : 0u);
}

static mm_bool t1s_exst(const struct mm_t1s *d)
{
    mm_u32 st0 = t1s_status0_value(d);
    if ((st0 & T1S_ST0_RESETC) != 0u) {
        return MM_TRUE;
    }
    if ((st0 & ~d->imsk0 & 0x1FBFu) != 0u) {
        return MM_TRUE;
    }
    if ((d->status1 & ~d->imsk1 & 0x3u) != 0u) {
        return MM_TRUE;
    }
    return MM_FALSE;
}

static void t1s_irq_drive(struct mm_t1s *d)
{
    if (!d->irq_valid) {
        return;
    }
    d->pin_guard = MM_TRUE;
    (void)mm_gpio_set_external_input(d->irq_bank, d->irq_pin,
                                     d->irq_asserted ? MM_FALSE : MM_TRUE, 0u);
    d->pin_guard = MM_FALSE;
}

static void t1s_irq_set(struct mm_t1s *d, mm_bool asserted)
{
    asserted = asserted ? MM_TRUE : MM_FALSE;
    if (asserted == d->irq_asserted) {
        return;
    }
    d->irq_asserted = asserted;
    if (!asserted) {
        d->irq_exst_only = MM_FALSE;
    }
    t1s_trace(d, "IRQ_N %s", asserted ? "asserted" : "released");
    if (!d->irq_redrive) {
        t1s_irq_drive(d);
    }
}

/* ---- RX buffer ---- */

static void t1s_rx_layout(const struct mm_t1s *d, mm_u32 idx, mm_u32 off, mm_u32 cps,
                          mm_bool allow_start, mm_bool allow_mid, mm_bool terminate,
                          struct t1s_rx_chunk *c, mm_bool copy)
{
    mm_u32 pos = 0u;
    mm_u32 base = 0u;
    mm_u32 i;
    memset(c, 0, sizeof(*c));
    c->next_off = off;
    if (terminate) {
        c->dv = MM_TRUE;
        c->ev = MM_TRUE;
        c->fd = MM_TRUE;
        c->terminate = MM_TRUE;
        return;
    }
    if (copy) {
        for (i = 0; i < idx && i < d->rx_nframes; ++i) {
            base += d->rx_len[i];
        }
    }
    if (idx < d->rx_nframes && off > 0u) {
        mm_u32 rem = d->rx_len[idx] - off;
        mm_u32 n = (rem < cps) ? rem : cps;
        if (copy) {
            memcpy(c->payload, &d->rx_buf[base + off], n);
        }
        c->dv = MM_TRUE;
        if (rem <= cps) {
            c->ev = MM_TRUE;
            c->ebo = rem - 1u;
            base += d->rx_len[idx];
            idx++;
            off = 0u;
            c->frames_done++;
        } else {
            off += cps;
        }
        pos = n;
    }
    if (pos < cps && idx < d->rx_nframes && off == 0u) {
        mm_u32 len = d->rx_len[idx];
        mm_u32 word = (pos + 3u) / 4u;
        mm_bool ok;
        if (pos == 0u) {
            ok = allow_start;
        } else {
            ok = (allow_mid && word * 4u < cps && len > cps - word * 4u) ? MM_TRUE : MM_FALSE;
        }
        if (ok) {
            mm_u32 start = word * 4u;
            mm_u32 avail = cps - start;
            mm_u32 n = (len < avail) ? len : avail;
            if (copy) {
                memcpy(&c->payload[start], &d->rx_buf[base], n);
            }
            c->dv = MM_TRUE;
            c->sv = MM_TRUE;
            c->swo = word;
            if (len <= avail) {
                c->ev = MM_TRUE;
                c->ebo = start + len - 1u;
                c->frames_done++;
                off = 0u;
            } else {
                off = n;
            }
        }
    }
    c->next_off = off;
}

static mm_u32 t1s_rx_count_from(const struct mm_t1s *d, mm_u32 idx, mm_u32 off)
{
    struct t1s_rx_chunk c;
    mm_u32 n = 0u;
    mm_u32 cps = t1s_cps(d);
    mm_bool allow_mid = ((d->config0 & (T1S_CFG0_CSARFE | T1S_CFG0_ZARFE)) == 0u) ? MM_TRUE : MM_FALSE;
    if (!t1s_sync_ok(d)) {
        return 0u;
    }
    while (n < T1S_RCA_WALK_MAX && idx < d->rx_nframes) {
        t1s_rx_layout(d, idx, off, cps, MM_TRUE, allow_mid, MM_FALSE, &c, MM_FALSE);
        if (!c.dv) {
            break;
        }
        n++;
        idx += c.frames_done;
        off = c.next_off;
    }
    return n;
}

static mm_u32 t1s_rca_now(const struct mm_t1s *d)
{
    if (!t1s_sync_ok(d)) {
        return 0u;
    }
    return t1s_rx_count_from(d, 0u, d->rx_off) + (d->rx_terminate ? 1u : 0u);
}

static void t1s_rx_remove(struct mm_t1s *d, mm_u32 count)
{
    mm_u32 bytes = 0u;
    mm_u32 i;
    if (count > d->rx_nframes) {
        count = d->rx_nframes;
    }
    if (count == 0u) {
        return;
    }
    for (i = 0; i < count; ++i) {
        bytes += d->rx_len[i];
    }
    memmove(d->rx_buf, d->rx_buf + bytes, d->rx_bytes - bytes);
    memmove(d->rx_len, d->rx_len + count, (d->rx_nframes - count) * sizeof(d->rx_len[0]));
    d->rx_nframes -= count;
    d->rx_bytes -= bytes;
}

static void t1s_rx_commit(struct mm_t1s *d, const struct t1s_rx_chunk *c)
{
    if (c->terminate) {
        d->rx_terminate = MM_FALSE;
        return;
    }
    t1s_rx_remove(d, c->frames_done);
    d->rx_off = c->next_off;
}

static void t1s_rx_cut(struct mm_t1s *d)
{
    if (d->rx_nframes > 0u && d->rx_off > 0u) {
        t1s_rx_remove(d, 1u);
        d->rx_off = 0u;
        d->rx_terminate = MM_TRUE;
        t1s_trace(d, "RX frame terminated");
    }
}

static void t1s_stage(struct mm_t1s *d)
{
    mm_bool first = (d->txn_data_chunks == 0u) ? MM_TRUE : MM_FALSE;
    mm_bool csarfe = ((d->config0 & T1S_CFG0_CSARFE) != 0u) ? MM_TRUE : MM_FALSE;
    mm_bool zarfe = ((d->config0 & T1S_CFG0_ZARFE) != 0u) ? MM_TRUE : MM_FALSE;
    d->ucps = t1s_cps(d);
    if (!t1s_sync_ok(d)) {
        memset(&d->stage, 0, sizeof(d->stage));
        return;
    }
    t1s_rx_layout(d, 0u, d->rx_off, d->ucps,
                  (!csarfe || first) ? MM_TRUE : MM_FALSE,
                  (!csarfe && !zarfe) ? MM_TRUE : MM_FALSE,
                  d->rx_terminate, &d->stage, MM_TRUE);
}

/* ---- statistics ---- */

static mm_u32 t1s_stat_max(mm_u32 addr)
{
    switch (addr) {
    case 0x3Bu:
    case 0x3Eu:
    case 0x40u:
        return 0x3FFu;
    case 0x3Cu:
    case 0x3Du:
    case 0x3Fu:
        return 0x3FFFFu;
    default:
        break;
    }
    if (addr >= 0x4Cu && addr <= 0x51u) {
        return 0x3FFu;
    }
    return 0xFFFFFFFFu;
}

static void t1s_stat_inc(struct mm_t1s *d, mm_u32 addr)
{
    if (d->stats[addr] < t1s_stat_max(addr)) {
        d->stats[addr]++;
    }
}

static mm_u32 t1s_size_bin(mm_u32 size)
{
    if (size <= 64u) return 0u;
    if (size <= 127u) return 1u;
    if (size <= 255u) return 2u;
    if (size <= 511u) return 3u;
    if (size <= 1023u) return 4u;
    return 5u;
}

static void t1s_count_frame(struct mm_t1s *d, const mm_u8 *frame, mm_u32 size, mm_bool tx)
{
    mm_bool bcast = (frame[0] == 0xFFu && frame[1] == 0xFFu && frame[2] == 0xFFu &&
                     frame[3] == 0xFFu && frame[4] == 0xFFu && frame[5] == 0xFFu) ? MM_TRUE : MM_FALSE;
    mm_bool group = ((frame[0] & 1u) != 0u) ? MM_TRUE : MM_FALSE;
    mm_u32 base = tx ? 0x32u : 0x43u;
    if (tx) {
        d->octets_tx = (d->octets_tx + size) & 0xFFFFFFFFFFFFull;
    } else {
        d->octets_rx = (d->octets_rx + size) & 0xFFFFFFFFFFFFull;
    }
    t1s_stat_inc(d, base);
    if (bcast) {
        t1s_stat_inc(d, base + 1u);
    } else if (group) {
        t1s_stat_inc(d, base + 2u);
    }
    t1s_stat_inc(d, base + 3u + t1s_size_bin(size));
}

static void t1s_stats_clear(struct mm_t1s *d, mm_bool tx)
{
    mm_u32 a;
    mm_u32 lo = tx ? 0x32u : 0x43u;
    mm_u32 hi = tx ? 0x40u : 0x52u;
    for (a = lo; a <= hi; ++a) {
        d->stats[a] = 0u;
    }
    if (tx) {
        d->octets_tx = 0u;
        d->latched_tx = MM_FALSE;
    } else {
        d->octets_rx = 0u;
        d->latched_rx = MM_FALSE;
    }
}

static mm_u32 t1s_stat_read(struct mm_t1s *d, mm_u32 addr)
{
    mm_u32 v;
    switch (addr) {
    case 0x30u:
        d->latch_tx = (mm_u32)((d->octets_tx >> 32) & 0xFFFFu);
        d->latched_tx = MM_TRUE;
        return (mm_u32)(d->octets_tx & 0xFFFFFFFFu);
    case 0x31u:
        if (d->latched_tx) {
            d->latched_tx = MM_FALSE;
            d->octets_tx = 0u;
            return d->latch_tx;
        }
        return (mm_u32)((d->octets_tx >> 32) & 0xFFFFu);
    case 0x41u:
        d->latch_rx = (mm_u32)((d->octets_rx >> 32) & 0xFFFFu);
        d->latched_rx = MM_TRUE;
        return (mm_u32)(d->octets_rx & 0xFFFFFFFFu);
    case 0x42u:
        if (d->latched_rx) {
            d->latched_rx = MM_FALSE;
            d->octets_rx = 0u;
            return d->latch_rx;
        }
        return (mm_u32)((d->octets_rx >> 32) & 0xFFFFu);
    default:
        break;
    }
    v = d->stats[addr];
    d->stats[addr] = 0u;
    return v;
}

/* ---- TX buffer ---- */

static void t1s_tx_drop_open(struct mm_t1s *d)
{
    struct t1s_tx_frame *f;
    if (!d->tx_open || d->tx_nframes == 0u) {
        d->tx_open = MM_FALSE;
        return;
    }
    f = &d->tx_frames[d->tx_nframes - 1u];
    d->tx_bytes -= f->len;
    d->tx_held_credits -= f->credits;
    d->tx_nframes--;
    d->tx_open = MM_FALSE;
    t1s_trace(d, "TX frame dropped");
}

static mm_bool t1s_tx_start(struct mm_t1s *d)
{
    struct t1s_tx_frame *f;
    if (d->tx_nframes >= T1S_TX_FRAMES) {
        return MM_FALSE;
    }
    f = &d->tx_frames[d->tx_nframes++];
    f->len = 0u;
    f->credits = 0u;
    f->done = MM_FALSE;
    d->tx_open = MM_TRUE;
    return MM_TRUE;
}

static mm_bool t1s_tx_append(struct mm_t1s *d, const mm_u8 *p, mm_u32 n)
{
    if (!d->tx_open) {
        return MM_FALSE;
    }
    if (d->tx_bytes + n > T1S_TX_BUF) {
        t1s_warn(d, "TX buffer full, frame dropped");
        t1s_tx_drop_open(d);
        return MM_FALSE;
    }
    memcpy(d->tx_buf + d->tx_bytes, p, n);
    d->tx_bytes += n;
    d->tx_frames[d->tx_nframes - 1u].len += n;
    return MM_TRUE;
}

static void t1s_tx_credit(struct mm_t1s *d)
{
    if (d->tx_open) {
        d->tx_frames[d->tx_nframes - 1u].credits++;
        d->tx_held_credits++;
    }
}

static void t1s_tx_finish(struct mm_t1s *d)
{
    if (d->tx_open) {
        d->tx_frames[d->tx_nframes - 1u].done = MM_TRUE;
        d->tx_open = MM_FALSE;
    }
}

static void t1s_tx_transmit(struct mm_t1s *d, mm_u8 *frame, mm_u32 len)
{
    if ((d->mcontrol0 & T1S_MC0_FCSA) != 0u) {
        if (len < T1S_MIN_FRAME) {
            memset(frame + len, 0, T1S_MIN_FRAME - len);
            len = T1S_MIN_FRAME;
        }
    } else {
        if (len < 4u) {
            t1s_trace(d, "TX frame of %lu bytes without room for an FCS dropped", (unsigned long)len);
            return;
        }
        if ((d->config0 & T1S_CFG0_TXFCSVE) != 0u) {
            mm_u32 crc = t1s_crc32(frame, len - 4u);
            mm_u32 got = (mm_u32)frame[len - 4u] | ((mm_u32)frame[len - 3u] << 8) |
                         ((mm_u32)frame[len - 2u] << 16) | ((mm_u32)frame[len - 1u] << 24);
            if (crc != got) {
                d->status0 |= T1S_ST0_TXFCSE;
                t1s_trace(d, "TX FCS error, frame dropped");
                return;
            }
        }
        len -= 4u;
    }
    if ((t1s_reg_get(d, 3u, 0x08F9u) & 0x4000u) != 0u ||
        (t1s_reg_get(d, 4u, 0xCE00u) & 0x8000u) != 0u ||
        (t1s_reg_get(d, 4u, 0xCC01u) & 0x8000u) != 0u) {
        t1s_trace(d, "TX frame discarded (TXDIS/TD_EN/HDD_CTRL)");
        return;
    }
    if (len < 6u) {
        memset(frame + len, 0, 6u - len);
    }
    t1s_count_frame(d, frame, len + 4u, MM_TRUE);
    t1s_trace(d, "TX frame len=%lu da=%02x:%02x:%02x:%02x:%02x:%02x", (unsigned long)len,
              frame[0], frame[1], frame[2], frame[3], frame[4], frame[5]);
    if ((d->control & T1S_CTL_LOOP) != 0u || (t1s_reg_get(d, 2u, 0x08F3u) & 0x4000u) != 0u) {
        t1s_rx_frame(d, frame, len);
    } else if (d->net != 0) {
        (void)mm_eth_backend_send_on(d->net, frame, len);
    }
}

static void t1s_tx_send_held(struct mm_t1s *d)
{
    while (d->tx_nframes > 0u && d->tx_frames[0].done) {
        mm_u32 len = d->tx_frames[0].len;
        mm_u32 credits = d->tx_frames[0].credits;
        if ((d->mcontrol0 & T1S_MC0_TXEN) == 0u) {
            return;
        }
        if ((d->control & T1S_CTL_LCTL) == 0u) {
            t1s_warn_once(d, T1S_W_LCTL, "TX frame held until CONTROL.LCTL is set");
            return;
        }
        memcpy(d->scratch, d->tx_buf, len);
        memmove(d->tx_buf, d->tx_buf + len, d->tx_bytes - len);
        d->tx_bytes -= len;
        memmove(d->tx_frames, d->tx_frames + 1, (d->tx_nframes - 1u) * sizeof(d->tx_frames[0]));
        d->tx_nframes--;
        d->tx_held_credits -= credits;
        d->tx_returning += credits;
        t1s_tx_transmit(d, d->scratch, len);
    }
}

static void t1s_tx_apply(struct mm_t1s *d)
{
    mm_u32 cps = d->ucps;
    mm_u32 start = d->tx_sv ? d->tx_swo * 4u : 0u;
    mm_u32 end = d->tx_ev ? d->tx_ebo : cps - 1u;
    mm_u32 n = (end >= start) ? end - start + 1u : 0u;
    switch (d->tx_act) {
    case T1S_TX_NONE:
        return;
    case T1S_TX_PE:
        t1s_trace(d, "TXPE");
        t1s_tx_drop_open(d);
        return;
    case T1S_TX_BOE:
        t1s_trace(d, "TXBOE");
        t1s_tx_drop_open(d);
        return;
    default:
        break;
    }
    if (!d->tx_open) {
        if (!t1s_tx_start(d)) {
            d->status0 |= T1S_ST0_TXBOE;
            return;
        }
        t1s_tx_credit(d);
        if (t1s_tx_append(d, d->tx_payload + start, n) && d->tx_ev) {
            t1s_tx_finish(d);
        }
    } else if (d->tx_sv && d->tx_ev) {
        t1s_tx_credit(d);
        if (t1s_tx_append(d, d->tx_payload, d->tx_ebo + 1u)) {
            t1s_tx_finish(d);
        }
        if (t1s_tx_start(d)) {
            (void)t1s_tx_append(d, d->tx_payload + start, cps - start);
        }
    } else {
        t1s_tx_credit(d);
        if (t1s_tx_append(d, d->tx_payload + start, n) && d->tx_ev) {
            t1s_tx_finish(d);
        }
    }
    t1s_tx_send_held(d);
}

/* ---- RX path ---- */

static mm_bool t1s_rx_accept(const struct mm_t1s *d, const mm_u8 da[6])
{
    mm_bool bcast = (da[0] == 0xFFu && da[1] == 0xFFu && da[2] == 0xFFu &&
                     da[3] == 0xFFu && da[4] == 0xFFu && da[5] == 0xFFu) ? MM_TRUE : MM_FALSE;
    mm_u64 a;
    mm_u32 x;
    if (bcast) {
        return ((d->mcontrol0 & T1S_MC0_BCSF) == 0u) ? MM_TRUE : MM_FALSE;
    }
    if ((da[0] & 1u) != 0u && (d->mcontrol0 & T1S_MC0_MCSF) != 0u) {
        return MM_FALSE;
    }
    if ((d->mcontrol0 & T1S_MC0_ADRF) == 0u) {
        return MM_TRUE;
    }
    a = ((mm_u64)da[0] << 40) | ((mm_u64)da[1] << 32) | ((mm_u64)da[2] << 24) |
        ((mm_u64)da[3] << 16) | ((mm_u64)da[4] << 8) | (mm_u64)da[5];
    for (x = 0; x < 4u; ++x) {
        mm_u32 fh = t1s_reg_get(d, 1u, 0x11u + 2u * x);
        mm_u64 f;
        mm_u64 m;
        if ((fh & 0x80000000u) == 0u) {
            continue;
        }
        f = ((mm_u64)(fh & 0xFFFFu) << 32) | (mm_u64)t1s_reg_get(d, 1u, 0x10u + 2u * x);
        m = ((mm_u64)(t1s_reg_get(d, 1u, 0x21u + 2u * x) & 0xFFFFu) << 32) |
            (mm_u64)t1s_reg_get(d, 1u, 0x20u + 2u * x);
        if ((a & m) == f) {
            return MM_TRUE;
        }
    }
    return MM_FALSE;
}

static void t1s_rx_frame(struct mm_t1s *d, const mm_u8 *data, mm_u32 len)
{
    mm_u8 da[6];
    mm_u32 padded;
    mm_u32 total;
    mm_u32 crc;
    mm_u8 *p;
    if (!t1s_sync_ok(d) || (d->mcontrol0 & T1S_MC0_RXEN) == 0u || !t1s_link_up(d) ||
        (t1s_reg_get(d, 4u, 0xCC01u) & 0x8000u) != 0u) {
        t1s_trace(d, "RX frame len=%lu discarded (path disabled)", (unsigned long)len);
        return;
    }
    padded = (len < T1S_MIN_FRAME) ? T1S_MIN_FRAME : len;
    total = padded + 4u;
    if (total > T1S_MAX_RX_FRAME) {
        t1s_stat_inc(d, 0x4Du);
        t1s_trace(d, "RX frame len=%lu too long", (unsigned long)len);
        return;
    }
    memset(da, 0, sizeof(da));
    memcpy(da, data, (len < 6u) ? len : 6u);
    if (!t1s_rx_accept(d, da)) {
        t1s_stat_inc(d, 0x52u);
        t1s_trace(d, "RX frame len=%lu filtered", (unsigned long)len);
        return;
    }
    if (d->rx_bytes + total > T1S_RX_BUF || d->rx_nframes >= T1S_RX_FRAMES) {
        d->status0 |= T1S_ST0_RXBOE;
        t1s_stat_inc(d, 0x51u);
        t1s_trace(d, "RX overflow");
        return;
    }
    p = d->rx_buf + d->rx_bytes;
    memcpy(p, data, len);
    if (len < padded) {
        memset(p + len, 0, padded - len);
    }
    crc = t1s_crc32(p, padded);
    p[padded] = (mm_u8)(crc & 0xFFu);
    p[padded + 1u] = (mm_u8)((crc >> 8) & 0xFFu);
    p[padded + 2u] = (mm_u8)((crc >> 16) & 0xFFu);
    p[padded + 3u] = (mm_u8)((crc >> 24) & 0xFFu);
    d->rx_len[d->rx_nframes++] = total;
    d->rx_bytes += total;
    t1s_count_frame(d, p, total, MM_FALSE);
    t1s_trace(d, "RX frame queued len=%lu", (unsigned long)total);
}

/* ---- registers ---- */

static void t1s_phy_reset(struct mm_t1s *d)
{
    size_t i;
    for (i = 0; i < T1S_NREGS; ++i) {
        if ((g_t1s_regs[i].flags & T1S_PHYRST) != 0u) {
            d->regs[i] = g_t1s_regs[i].reset;
        }
    }
    d->control = 0u;
    d->plcactl0 = 0u;
    d->plcactl1 = 0x08FFu;
    d->phyirqm = 0x7Fu;
    d->lrst_pulse = MM_FALSE;
}

static void t1s_write_config0(struct mm_t1s *d, mm_u32 v)
{
    mm_u32 old_cps = d->config0 & 0x7u;
    mm_u32 cps = v & 0x7u;
    mm_u32 nv = (d->config0 & T1S_CFG0_SYNC) | (v & T1S_CFG0_SYNC) | (v & T1S_CFG0_RW);
    if (cps >= 3u && cps <= 6u) {
        if (cps != old_cps && (d->config0 & T1S_CFG0_SYNC) != 0u) {
            t1s_warn_once(d, T1S_W_CPS, "CONFIG0.CPS changed while SYNC = 1");
        }
        nv |= cps;
    } else {
        t1s_warn(d, "CONFIG0.CPS = %lu not supported, kept %lu", (unsigned long)cps,
                 (unsigned long)old_cps);
        nv |= old_cps;
    }
    if ((v & T1S_CFG0_FTSE) != 0u) {
        t1s_warn_once(d, T1S_W_FTSE, "CONFIG0.FTSE = 1: frame timestamping is not implemented");
    }
    d->config0 = nv;
}

static void t1s_write_control(struct mm_t1s *d, mm_u32 v)
{
    if ((v & T1S_CTL_RESET) != 0u) {
        t1s_phy_reset(d);
        return;
    }
    d->control = v & (T1S_CTL_LOOP | T1S_CTL_LCTL | T1S_CTL_CTEST);
    if ((v & T1S_CTL_LRST) != 0u) {
        d->lrst_pulse = MM_TRUE;
    }
    t1s_tx_send_held(d);
}

static void t1s_write_mcontrol0(struct mm_t1s *d, mm_u32 v)
{
    mm_u32 old = d->mcontrol0;
    d->mcontrol0 = v & T1S_MC0_RW;
    if ((old & T1S_MC0_TXEN) != 0u && (d->mcontrol0 & T1S_MC0_TXEN) == 0u) {
        t1s_stats_clear(d, MM_TRUE);
    }
    if ((old & T1S_MC0_RXEN) != 0u && (d->mcontrol0 & T1S_MC0_RXEN) == 0u) {
        t1s_stats_clear(d, MM_FALSE);
    }
    t1s_tx_send_held(d);
}

static void t1s_write_hdd(struct mm_t1s *d, mm_u32 v)
{
    mm_u32 old = t1s_reg_get(d, 4u, 0xCC01u);
    mm_u32 nv = v & 0x8000u;
    if (nv != 0u) {
        if ((v & 0x2000u) != 0u) {
            nv |= 0x4004u;
        } else {
            nv |= old & 0x400Fu;
        }
    }
    t1s_reg_set(d, 4u, 0xCC01u, nv);
}

static void t1s_sleep_request(struct mm_t1s *d)
{
    t1s_reg_set(d, 4u, 0xD000u, t1s_reg_get(d, 4u, 0xD000u) | 0x4000u);
    t1s_reg_set(d, 4u, 0xD100u, t1s_reg_get(d, 4u, 0xD100u) | 0x0001u);
    t1s_trace(d, "sleep request refused (LP_FAIL)");
}

static mm_u32 t1s_reg_read(struct mm_t1s *d, mm_u32 mms, mm_u32 addr)
{
    mm_u32 v;
    switch (mms) {
    case 0u:
        switch (addr) {
        case 0x0003u: return d->reset_reg;
        case 0x0004u: return d->config0;
        case 0x0008u: return t1s_status0_value(d);
        case 0x0009u: return d->status1;
        case 0x000Bu: {
            mm_u32 txc = t1s_free_credits(d);
            mm_u32 rca = t1s_rca_now(d);
            return ((txc > 255u ? 255u : txc) << 8) | (rca > 255u ? 255u : rca);
        }
        case 0x000Cu: return d->imsk0;
        case 0x000Du: return d->imsk1;
        case 0xFF00u: return d->control;
        case 0xFF01u: return 0x0809u | (t1s_link_up(d) ? 0x24u : 0u);
        default: break;
        }
        break;
    case 1u:
        if (addr == 0x0000u) {
            return d->mcontrol0;
        }
        if (addr >= 0x30u && addr <= 0x52u) {
            return t1s_stat_read(d, addr);
        }
        break;
    case 2u:
        break;
    case 3u:
        if (addr == 0x08F9u) {
            return (t1s_reg_get(d, 3u, 0x08F9u) & 0xFFFEu) | ((d->control & T1S_CTL_LOOP) ? 1u : 0u);
        }
        break;
    case 4u:
        switch (addr) {
        case 0xCA01u: return d->plcactl0;
        case 0xCA02u: return d->plcactl1;
        case 0xCA03u: return t1s_pst(d) ? 0x8000u : 0u;
        case 0xCC03u: return t1s_link_up(d) ? 0x0007u : 0u;
        case 0xCC04u: return t1s_link_up(d) ? 0x00F8u : 0x0007u;
        default: break;
        }
        break;
    case 12u:
        switch (addr) {
        case 0x0010u: return d->phyirqm;
        case 0x0011u:
            v = d->phyirqs;
            d->phyirqs = 0u;
            return v;
        case 0x1002u: return ((mm_u32)d->mac[4] << 8) | (mm_u32)d->mac[5];
        case 0x1003u: return (mm_u32)d->mac[3];
        default: break;
        }
        break;
    default:
        return 0u;
    }
    return t1s_reg_get(d, mms, addr);
}

static void t1s_reg_write(struct mm_t1s *d, mm_u32 mms, mm_u32 addr, mm_u32 v)
{
    int idx;
    if (mms >= 2u && mms <= 4u) {
        v &= 0xFFFFu;
    }
    switch (mms) {
    case 0u:
        switch (addr) {
        case 0x0003u:
            if ((v & 1u) != 0u) {
                d->reset_reg = 1u;
                d->soft_reset_pending = MM_TRUE;
            }
            return;
        case 0x0004u: t1s_write_config0(d, v); return;
        case 0x0008u: d->status0 &= ~(v & T1S_ST0_W1C); return;
        case 0x0009u: d->status1 &= ~(v & 0x3u); return;
        case 0x000Cu: d->imsk0 = v & 0x1FBFu; return;
        case 0x000Du: d->imsk1 = v & 0x3u; return;
        case 0xFF00u: t1s_write_control(d, v); return;
        default: break;
        }
        break;
    case 1u:
        if (addr == 0x0000u) {
            t1s_write_mcontrol0(d, v);
            return;
        }
        break;
    case 2u:
        if (addr == 0x08F3u && (v & 0x8000u) != 0u) {
            t1s_reg_set(d, 2u, 0x08F3u, 0u);
            return;
        }
        break;
    case 3u:
        if (addr == 0x08F9u) {
            d->control = (d->control & ~T1S_CTL_LOOP) | ((v & 1u) ? T1S_CTL_LOOP : 0u);
        }
        break;
    case 4u:
        switch (addr) {
        case 0xCA01u: d->plcactl0 = v & 0x8000u; return;
        case 0xCA02u: d->plcactl1 = v; return;
        case 0xCC01u: t1s_write_hdd(d, v); return;
        case 0xD001u:
            if ((v & 0x8000u) != 0u) {
                t1s_sleep_request(d);
            }
            return;
        case 0xD101u:
            if ((v & 0x2u) != 0u) {
                t1s_sleep_request(d);
            }
            break;
        default: break;
        }
        break;
    case 12u:
        if (addr == 0x0010u) {
            d->phyirqm = v & 0x7Fu;
            return;
        }
        break;
    default:
        return;
    }
    idx = t1s_reg_index(mms, addr);
    if (idx < 0) {
        return;
    }
    d->regs[idx] = (d->regs[idx] & ~g_t1s_regs[idx].wmask) | (v & g_t1s_regs[idx].wmask);
    if (mms == 12u && addr == 0x1013u && (v & 0x80000000u) != 0u) {
        t1s_reg_set(d, 12u, 0x1010u, t1s_reg_get(d, 12u, 0x1012u));
        t1s_reg_set(d, 12u, 0x1011u, t1s_reg_get(d, 12u, 0x1013u));
    }
}

/* ---- chip state ---- */

static void t1s_chip_reset(struct mm_t1s *d, mm_u32 ws_status1)
{
    size_t i;
    for (i = 0; i < T1S_NREGS; ++i) {
        d->regs[i] = g_t1s_regs[i].reset;
    }
    t1s_reg_set(d, 4u, 0xD100u, ws_status1);
    d->config0 = 0x00000006u;
    d->status0 = 0u;
    d->status1 = 0u;
    d->imsk0 = 0x00001FBFu;
    d->imsk1 = 0x00000003u;
    d->mcontrol0 = 0x00010100u;
    d->control = 0u;
    d->reset_reg = 0u;
    d->phyirqm = 0x7Fu;
    d->phyirqs = 0u;
    d->plcactl0 = 0u;
    d->plcactl1 = 0x08FFu;
    memset(d->stats, 0, sizeof(d->stats));
    d->octets_tx = 0u;
    d->octets_rx = 0u;
    d->latched_tx = MM_FALSE;
    d->latched_rx = MM_FALSE;
    d->lrst_pulse = MM_FALSE;
    d->link_prev = MM_FALSE;
    d->pst_prev = MM_FALSE;
    d->rx_nframes = 0u;
    d->rx_bytes = 0u;
    d->rx_off = 0u;
    d->rx_terminate = MM_FALSE;
    d->tx_nframes = 0u;
    d->tx_bytes = 0u;
    d->tx_open = MM_FALSE;
    d->tx_held_credits = 0u;
    d->tx_returning = 0u;
    d->pexst = MM_FALSE;
    d->recv = MM_FALSE;
    d->tx_stop = MM_FALSE;
    d->soft_reset_pending = MM_FALSE;
    d->txn_active = MM_FALSE;
    d->cs_cached = 1u;
    d->umode = T1S_U_HDR;
    d->upos = 0u;
    d->hdr = 0u;
    d->txn_data_chunks = 0u;
    d->last_kind = -1;
    memset(&d->stage, 0, sizeof(d->stage));
    d->ucps = t1s_cps(d);
    d->booting = MM_TRUE;
    d->boot_end_ns = d->time_ns + T1S_BOOT_NS;
    d->irq_asserted = MM_FALSE;
    d->irq_exst_only = MM_FALSE;
    if (!d->irq_redrive) {
        t1s_irq_drive(d);
    }
    t1s_trace(d, "reset (WS_STATUS_1=0x%04lx), boot starts", (unsigned long)ws_status1);
}

static void t1s_irq_eval(struct mm_t1s *d)
{
    static const mm_u32 thresholds[4] = { 1u, 4u, 8u, 16u };
    mm_bool exst;
    mm_bool rx_avail;
    mm_bool src_exst;
    mm_bool src_rx;
    mm_bool src_tx;
    if (d->in_reset || d->txn_active) {
        return;
    }
    exst = t1s_exst(d);
    if (d->irq_asserted && d->irq_exst_only && !exst) {
        t1s_irq_set(d, MM_FALSE);
    }
    rx_avail = (t1s_sync_ok(d) && (d->rx_nframes > 0u || d->rx_terminate)) ? MM_TRUE : MM_FALSE;
    src_exst = (exst && !d->pexst) ? MM_TRUE : MM_FALSE;
    src_rx = (rx_avail && !d->recv && (!d->tx_open || d->tx_stop)) ? MM_TRUE : MM_FALSE;
    src_tx = (!d->recv && d->tx_stop &&
              t1s_free_credits(d) >= thresholds[(d->config0 >> 10) & 0x3u]) ? MM_TRUE : MM_FALSE;
    if (src_tx) {
        d->tx_stop = MM_FALSE;
    }
    if (src_exst || src_rx || src_tx) {
        mm_bool only = (src_exst && !src_rx && !src_tx) ? MM_TRUE : MM_FALSE;
        if (!d->irq_asserted) {
            t1s_irq_set(d, MM_TRUE);
            d->irq_exst_only = only;
        } else if (!only) {
            d->irq_exst_only = MM_FALSE;
        }
    }
}

/* ---- SPI framing ---- */

static mm_u32 t1s_build_footer(struct mm_t1s *d, mm_bool commit, mm_bool tx_credit)
{
    const struct t1s_rx_chunk *c = &d->stage;
    mm_u32 f = 0u;
    mm_u32 rca;
    mm_u32 txc;
    if (t1s_exst(d)) {
        f |= 1u << 31;
    }
    if (t1s_sync_ok(d)) {
        f |= 1u << 29;
    }
    if (!t1s_sync_ok(d)) {
        rca = 0u;
    } else if (commit) {
        if (c->terminate) {
            rca = t1s_rx_count_from(d, 0u, d->rx_off);
        } else {
            rca = t1s_rx_count_from(d, c->frames_done, c->next_off) + (d->rx_terminate ? 1u : 0u);
        }
    } else {
        rca = t1s_rca_now(d);
    }
    f |= ((rca > 31u) ? 31u : rca) << 24;
    if (commit) {
        f |= 1u << 21;
        if (c->sv) {
            f |= (1u << 20) | ((c->swo & 0xFu) << 16);
        }
        if (c->fd) {
            f |= 1u << 15;
        }
        if (c->ev) {
            f |= (1u << 14) | ((c->ebo & 0x3Fu) << 8);
        }
    }
    txc = t1s_free_credits(d);
    if (tx_credit && txc > 0u) {
        txc--;
    }
    f |= ((txc > 31u) ? 31u : txc) << 1;
    return t1s_set_parity(f);
}

static void t1s_footer_sent(struct mm_t1s *d, mm_u32 f)
{
    d->pexst = ((f >> 31) & 1u) ? MM_TRUE : MM_FALSE;
    d->recv = (((f >> 24) & 0x1Fu) != 0u) ? MM_TRUE : MM_FALSE;
    if (((f >> 1) & 0x1Fu) == 0u) {
        d->tx_stop = MM_TRUE;
    }
    t1s_trace(d, "footer 0x%08lx", (unsigned long)f);
}

static void t1s_unit_done(struct mm_t1s *d)
{
    d->umode = T1S_U_HDR;
    d->upos = 0u;
    d->hdr = 0u;
    t1s_stage(d);
}

static void t1s_data_header(struct mm_t1s *d, mm_u32 h)
{
    mm_u32 cps = d->ucps;
    mm_bool dv = ((h >> 21) & 1u) ? MM_TRUE : MM_FALSE;
    t1s_irq_set(d, MM_FALSE);
    d->txn_data_chunks++;
    if (!t1s_sync_ok(d)) {
        d->umode = T1S_U_SYNC0;
        d->footer = t1s_build_footer(d, MM_FALSE, MM_FALSE);
        t1s_trace(d, "data header 0x%08lx with SYNC = 0", (unsigned long)h);
        return;
    }
    d->umode = T1S_U_DATA;
    d->norx = ((h >> 29) & 1u) ? MM_TRUE : MM_FALSE;
    d->tx_sv = ((h >> 20) & 1u) ? MM_TRUE : MM_FALSE;
    d->tx_swo = (h >> 16) & 0xFu;
    d->tx_ev = ((h >> 14) & 1u) ? MM_TRUE : MM_FALSE;
    d->tx_ebo = (h >> 8) & 0x3Fu;
    d->tx_act = T1S_TX_NONE;
    if (dv) {
        if ((d->tx_sv && 4u * d->tx_swo >= cps) || (d->tx_ev && d->tx_ebo >= cps)) {
            d->tx_act = T1S_TX_PE;
        } else if (!d->tx_open) {
            if (!d->tx_sv || (d->tx_ev && d->tx_ebo < 4u * d->tx_swo)) {
                d->tx_act = T1S_TX_PE;
            }
        } else if (d->tx_sv && (!d->tx_ev || d->tx_ebo >= 4u * d->tx_swo)) {
            d->tx_act = T1S_TX_PE;
        }
        if (d->tx_act == T1S_TX_NONE) {
            d->tx_act = (t1s_free_credits(d) == 0u) ? T1S_TX_BOE : T1S_TX_ACCEPT;
        }
        if (d->tx_act == T1S_TX_PE) {
            d->status0 |= T1S_ST0_TXPE;
        } else if (d->tx_act == T1S_TX_BOE) {
            d->status0 |= T1S_ST0_TXBOE;
        }
    }
    d->commit = (d->stage.dv && !d->norx) ? MM_TRUE : MM_FALSE;
    t1s_trace(d, "data header 0x%08lx", (unsigned long)h);
}

static void t1s_ctrl_header(struct mm_t1s *d, mm_u32 h)
{
    d->umode = T1S_U_CTRL;
    d->c_write = ((h >> 29) & 1u) ? MM_TRUE : MM_FALSE;
    d->c_aid = ((h >> 28) & 1u) ? MM_TRUE : MM_FALSE;
    d->c_mms = (h >> 24) & 0xFu;
    d->c_addr = (h >> 8) & 0xFFFFu;
    d->c_len = (h >> 1) & 0x7Fu;
    d->c_k = ((d->config0 & T1S_CFG0_PROTE) != 0u) ? 2u : 1u;
    d->ulen = (2u + (d->c_len + 1u) * d->c_k) * 4u;
    d->c_prev = h;
    d->c_word = 0u;
    t1s_trace(d, "control %s MMS%lu 0x%04lx x%lu", d->c_write ? "write" : "read",
              (unsigned long)d->c_mms, (unsigned long)d->c_addr, (unsigned long)(d->c_len + 1u));
    if (d->c_write) {
        d->pexst = MM_FALSE;
    } else {
        d->c_rd = t1s_reg_read(d, d->c_mms, d->c_addr);
    }
}

static void t1s_parse_header(struct mm_t1s *d)
{
    mm_u32 h = d->hdr;
    int kind = (int)((h >> 31) & 1u);
    if (!t1s_parity_odd(h)) {
        d->status0 |= T1S_ST0_HDRE;
        d->umode = T1S_U_FILLER;
        t1s_trace(d, "header 0x%08lx parity error", (unsigned long)h);
        t1s_tx_drop_open(d);
        t1s_rx_cut(d);
        d->recv = MM_FALSE;
        return;
    }
    if (d->last_kind >= 0 && d->last_kind != kind) {
        t1s_warn_once(d, T1S_W_KIND, "data and control units mixed in one transaction");
    }
    d->last_kind = kind;
    if (kind != 0) {
        t1s_data_header(d, h);
    } else {
        t1s_ctrl_header(d, h);
    }
}

static mm_u32 t1s_ctrl_addr(const struct mm_t1s *d, mm_u32 r)
{
    return d->c_aid ? d->c_addr : ((d->c_addr + r) & 0xFFFFu);
}

static void t1s_ctrl_write_word(struct mm_t1s *d, mm_u32 i, mm_u32 word)
{
    mm_u32 r = i / d->c_k;
    if (d->c_k == 2u) {
        if ((i & 1u) == 0u) {
            d->c_v = word;
            return;
        }
        if ((d->c_v ^ word) != 0xFFFFFFFFu) {
            d->status0 |= T1S_ST0_CDPE;
            t1s_trace(d, "protected write to MMS%lu 0x%04lx discarded", (unsigned long)d->c_mms,
                      (unsigned long)t1s_ctrl_addr(d, r));
            return;
        }
        word = d->c_v;
    }
    t1s_reg_write(d, d->c_mms, t1s_ctrl_addr(d, r), word);
}

static mm_u8 t1s_ctrl_byte(struct mm_t1s *d, mm_u8 out)
{
    mm_u32 pos = d->upos;
    mm_u32 w = pos / 4u;
    mm_u32 shift = 24u - 8u * (pos & 3u);
    mm_u32 nd = (d->c_len + 1u) * d->c_k;
    mm_u8 miso;
    if (d->c_write) {
        miso = (mm_u8)((d->c_prev >> shift) & 0xFFu);
        d->c_word = (d->c_word << 8) | out;
        if ((pos & 3u) == 3u) {
            if (w >= 1u && w <= nd) {
                t1s_ctrl_write_word(d, w - 1u, d->c_word);
            }
            d->c_prev = d->c_word;
        }
    } else if (w == 1u) {
        miso = (mm_u8)((d->hdr >> shift) & 0xFFu);
    } else {
        mm_u32 i = w - 2u;
        mm_u32 sub = i % d->c_k;
        mm_u32 val = (sub != 0u) ? ~d->c_rd : d->c_rd;
        miso = (mm_u8)((val >> shift) & 0xFFu);
        if ((pos & 3u) == 3u && sub == d->c_k - 1u && i / d->c_k < d->c_len) {
            d->c_rd = t1s_reg_read(d, d->c_mms, t1s_ctrl_addr(d, i / d->c_k + 1u));
        }
    }
    d->upos++;
    if (d->upos == d->ulen) {
        t1s_unit_done(d);
    }
    return miso;
}

static mm_u8 t1s_data_byte(struct mm_t1s *d, mm_u8 out)
{
    mm_u32 pos = d->upos;
    mm_u32 cps = d->ucps;
    mm_u8 miso;
    if (pos == cps) {
        d->footer = t1s_build_footer(d, d->commit, (d->tx_act == T1S_TX_ACCEPT) ? MM_TRUE : MM_FALSE);
    }
    if (pos < cps) {
        miso = d->stage.payload[pos];
    } else {
        miso = (mm_u8)((d->footer >> (24u - 8u * (pos - cps))) & 0xFFu);
    }
    d->tx_payload[pos - 4u] = out;
    d->upos++;
    if (d->upos == cps + 4u) {
        t1s_tx_apply(d);
        if (d->commit) {
            t1s_rx_commit(d, &d->stage);
        }
        t1s_footer_sent(d, d->footer);
        t1s_unit_done(d);
    }
    return miso;
}

static mm_u8 t1s_byte(struct mm_t1s *d, mm_u8 out)
{
    mm_u32 pos = d->upos;
    mm_u8 miso;
    switch (d->umode) {
    case T1S_U_FILLER:
        d->upos = (pos + 1u) & 3u;
        return (mm_u8)((T1S_FILLER >> (24u - 8u * (pos & 3u))) & 0xFFu);
    case T1S_U_SYNC0:
        miso = (mm_u8)((d->footer >> (24u - 8u * (pos & 3u))) & 0xFFu);
        if ((pos & 3u) == 3u) {
            t1s_footer_sent(d, d->footer);
        }
        d->upos = (pos + 1u) & 3u;
        return miso;
    case T1S_U_DATA:
        return t1s_data_byte(d, out);
    case T1S_U_CTRL:
        return t1s_ctrl_byte(d, out);
    default:
        break;
    }
    miso = d->stage.payload[pos & 3u];
    d->hdr = (d->hdr << 8) | out;
    d->upos++;
    if (d->upos == 4u) {
        t1s_parse_header(d);
    }
    return miso;
}

static void t1s_txn_begin(struct mm_t1s *d)
{
    d->txn_active = MM_TRUE;
    d->umode = T1S_U_HDR;
    d->upos = 0u;
    d->hdr = 0u;
    d->txn_data_chunks = 0u;
    d->last_kind = -1;
    t1s_stage(d);
}

static void t1s_txn_end(struct mm_t1s *d)
{
    mm_bool in_unit = (d->umode == T1S_U_DATA || d->umode == T1S_U_CTRL ||
                       (d->umode == T1S_U_HDR && d->upos > 0u)) ? MM_TRUE : MM_FALSE;
    d->txn_active = MM_FALSE;
    if (in_unit) {
        d->status0 |= T1S_ST0_LOFE;
        t1s_trace(d, "loss of framing");
        t1s_tx_drop_open(d);
        t1s_rx_cut(d);
        d->recv = MM_FALSE;
    }
    d->umode = T1S_U_HDR;
    d->upos = 0u;
    if (d->soft_reset_pending) {
        t1s_chip_reset(d, 0u);
    }
    t1s_irq_eval(d);
}

static void t1s_sample_rst(struct mm_t1s *d)
{
    mm_u8 lvl;
    if (!d->rst_valid || d->pin_guard) {
        return;
    }
    lvl = t1s_pin_level(d->rst_bank, d->rst_pin);
    if (lvl == 0u && !d->in_reset) {
        d->in_reset = MM_TRUE;
        d->txn_active = MM_FALSE;
        d->umode = T1S_U_HDR;
        d->upos = 0u;
        t1s_trace(d, "RST_N low");
        t1s_irq_set(d, MM_FALSE);
    } else if (lvl != 0u && d->in_reset) {
        d->in_reset = MM_FALSE;
        t1s_chip_reset(d, 0x1000u);
    }
}

static mm_u8 t1s_sample_cs(struct mm_t1s *d)
{
    mm_u8 lvl = t1s_pin_level(d->cs_bank, d->cs_pin);
    if (d->pin_guard || d->in_reset) {
        return lvl;
    }
    if (lvl != d->cs_cached) {
        d->cs_cached = lvl;
        if (lvl == 0u) {
            t1s_txn_begin(d);
        } else if (d->txn_active) {
            t1s_txn_end(d);
        }
    }
    return lvl;
}

static mm_u8 t1s_cs_level(void *opaque)
{
    struct mm_t1s *d = (struct mm_t1s *)opaque;
    if (d == 0) {
        return 1u;
    }
    t1s_sample_rst(d);
    return t1s_sample_cs(d);
}

static mm_u8 t1s_xfer(void *opaque, mm_u8 out)
{
    struct mm_t1s *d = (struct mm_t1s *)opaque;
    if (d == 0) {
        return 0xFFu;
    }
    t1s_sample_rst(d);
    if (d->in_reset) {
        return 0xFFu;
    }
    if (d->cs_valid) {
        if (t1s_sample_cs(d) != 0u) {
            return 0xFFu;
        }
    } else if (!d->txn_active) {
        t1s_txn_begin(d);
    }
    if (!d->txn_active) {
        return 0xFFu;
    }
    return t1s_byte(d, out);
}

static void t1s_end(void *opaque)
{
    struct mm_t1s *d = (struct mm_t1s *)opaque;
    if (d == 0 || d->cs_valid || d->in_reset) {
        return;
    }
    if (d->txn_active) {
        t1s_txn_end(d);
    }
}

/* ---- polling ---- */

static void t1s_advance_time(struct mm_t1s *d, mm_u64 now, mm_u64 hz)
{
    mm_u64 delta;
    mm_u64 acc;
    if (!d->time_valid || now < d->last_cycles || hz == 0u) {
        d->time_valid = MM_TRUE;
        d->last_cycles = now;
        d->last_hz = hz;
        d->frac = 0u;
        return;
    }
    if (hz != d->last_hz) {
        d->last_hz = hz;
        d->frac = 0u;
    }
    delta = now - d->last_cycles;
    d->last_cycles = now;
    acc = (delta % hz) * 1000000000ull + d->frac;
    d->time_ns += (delta / hz) * 1000000000ull + acc / hz;
    d->frac = acc % hz;
}

static void t1s_net_read(struct mm_t1s *d)
{
    int i;
    if (d->net == 0) {
        return;
    }
    if (d->net_read_valid && d->time_ns - d->net_last_ns < T1S_NET_PERIOD_NS) {
        return;
    }
    d->net_read_valid = MM_TRUE;
    d->net_last_ns = d->time_ns;
    for (i = 0; i < T1S_NET_BURST; ++i) {
        int n = mm_eth_backend_recv_on(d->net, d->net_buf, (mm_u32)sizeof(d->net_buf));
        if (n <= 0) {
            break;
        }
        if (!d->in_reset) {
            t1s_rx_frame(d, d->net_buf, (mm_u32)n);
        }
    }
}

static void t1s_link_poll(struct mm_t1s *d)
{
    mm_bool link = t1s_link_up(d);
    mm_bool pst = t1s_pst(d);
    if (link != d->link_prev && (d->phyirqm & 0x1u) == 0u) {
        d->phyirqs |= 0x1u;
    }
    if (pst != d->pst_prev && (d->phyirqm & 0x2u) == 0u) {
        d->phyirqs |= 0x2u;
    }
    d->link_prev = link;
    d->pst_prev = pst;
    d->lrst_pulse = MM_FALSE;
}

static void t1s_poll_one(struct mm_t1s *d, mm_u64 now, mm_u64 hz)
{
    t1s_advance_time(d, now, hz);
    if (d->irq_redrive) {
        d->irq_redrive = MM_FALSE;
        t1s_irq_drive(d);
    }
    t1s_sample_rst(d);
    if (d->in_reset) {
        t1s_net_read(d);
        return;
    }
    if (d->booting && d->time_ns >= d->boot_end_ns) {
        d->booting = MM_FALSE;
        d->status0 = T1S_ST0_RESETC;
        t1s_trace(d, "boot complete");
    }
    d->tx_returning = 0u;
    t1s_tx_send_held(d);
    t1s_net_read(d);
    t1s_link_poll(d);
    if (d->cs_valid) {
        (void)t1s_sample_cs(d);
    }
    t1s_irq_eval(d);
}

static mm_u64 t1s_ns_to_cycles(mm_u64 ns, mm_u64 hz)
{
    return (ns * hz + 999999999ull) / 1000000000ull;
}

/* ---- configuration ---- */

static int t1s_parse_bus(const char *s)
{
    int n = 0;
    if (strncmp(s, "SPI", 3) != 0) {
        return -1;
    }
    s += 3;
    if (*s < '0' || *s > '9') {
        return -1;
    }
    while (*s >= '0' && *s <= '9') {
        n = n * 10 + (*s - '0');
        if (n > 64) {
            return -1;
        }
        s++;
    }
    return (*s == '\0') ? n : -1;
}

static mm_bool t1s_parse_pin(const char *s, int *bank_out, int *pin_out)
{
    int bank;
    int pin = 0;
    const char *p;
    if (s[0] != 'P' && s[0] != 'p') return MM_FALSE;
    if (s[1] < 'A' || (s[1] > 'Z' && s[1] < 'a') || s[1] > 'z') return MM_FALSE;
    bank = (s[1] >= 'a') ? (s[1] - 'a') : (s[1] - 'A');
    p = s + 2;
    if (*p < '0' || *p > '9') return MM_FALSE;
    while (*p >= '0' && *p <= '9') {
        pin = pin * 10 + (*p - '0');
        if (pin > 15) return MM_FALSE;
        p++;
    }
    if (*p != '\0') return MM_FALSE;
    *bank_out = bank;
    *pin_out = pin;
    return MM_TRUE;
}

static int t1s_hex(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static mm_bool t1s_parse_octet(const char **pp, mm_u8 *out)
{
    const char *p = *pp;
    int hi = t1s_hex(p[0]);
    int lo;
    if (hi < 0) {
        return MM_FALSE;
    }
    lo = t1s_hex(p[1]);
    if (lo < 0) {
        *out = (mm_u8)hi;
        *pp = p + 1;
    } else {
        *out = (mm_u8)(hi * 16 + lo);
        *pp = p + 2;
    }
    return MM_TRUE;
}

/* "xx-xx-xx-xx-xx-xx" in one token, or "xx" followed by five ':' tokens. */
static mm_bool t1s_parse_mac(const char *first, mm_u8 mac[6])
{
    const char *p = first;
    int i;
    if (strchr(first, '-') != 0) {
        for (i = 0; i < 6; ++i) {
            if (!t1s_parse_octet(&p, &mac[i])) {
                return MM_FALSE;
            }
            if (i < 5) {
                if (*p != '-') {
                    return MM_FALSE;
                }
                p++;
            }
        }
        return (*p == '\0') ? MM_TRUE : MM_FALSE;
    }
    if (!t1s_parse_octet(&p, &mac[0]) || *p != '\0') {
        return MM_FALSE;
    }
    for (i = 1; i < 6; ++i) {
        const char *tok = strtok(0, ":");
        if (tok == 0) {
            return MM_FALSE;
        }
        p = tok;
        if (!t1s_parse_octet(&p, &mac[i]) || *p != '\0') {
            return MM_FALSE;
        }
    }
    return MM_TRUE;
}

static mm_bool t1s_pin_exists(int bank, int pin)
{
    int pins = 0;
    if (!mm_gpio_bank_info(bank, 0, 0, &pins)) {
        return MM_FALSE;
    }
    return (pin >= 0 && pin < pins) ? MM_TRUE : MM_FALSE;
}

mm_bool mm_t1s_macphy_parse_spec(const char *spec, struct mm_t1s_macphy_cfg *out)
{
    char tmp[512];
    char *tok;
    size_t n;
    if (spec == 0 || out == 0) {
        return MM_FALSE;
    }
    memset(out, 0, sizeof(*out));
    n = strlen(spec);
    if (n >= sizeof(tmp)) {
        return MM_FALSE;
    }
    memcpy(tmp, spec, n + 1u);
    tok = strtok(tmp, ":");
    if (tok == 0) {
        return MM_FALSE;
    }
    out->bus = t1s_parse_bus(tok);
    if (out->bus <= 0) {
        return MM_FALSE;
    }
    while ((tok = strtok(0, ":")) != 0) {
        if (strncmp(tok, "cs=", 3) == 0) {
            if (!t1s_parse_pin(tok + 3, &out->cs_bank, &out->cs_pin)) return MM_FALSE;
            out->cs_valid = MM_TRUE;
        } else if (strncmp(tok, "irq=", 4) == 0) {
            if (!t1s_parse_pin(tok + 4, &out->irq_bank, &out->irq_pin)) return MM_FALSE;
            out->irq_valid = MM_TRUE;
        } else if (strncmp(tok, "rst=", 4) == 0) {
            if (!t1s_parse_pin(tok + 4, &out->rst_bank, &out->rst_pin)) return MM_FALSE;
            out->rst_valid = MM_TRUE;
        } else if (strncmp(tok, "vde=", 4) == 0 || strncmp(tok, "tap=", 4) == 0 ||
                   strncmp(tok, "hub=", 4) == 0) {
            const char *val = tok + 4;
            enum mm_eth_backend_type type = MM_ETH_BACKEND_HUB;
            if (tok[0] == 'v') {
                type = MM_ETH_BACKEND_VDE;
            } else if (tok[0] == 't') {
                type = MM_ETH_BACKEND_TAP;
            }
            if (out->net != MM_ETH_BACKEND_NONE) {
                fprintf(stderr, "--t1s: only one of vde=, tap=, hub= may be given\n");
                return MM_FALSE;
            }
#ifndef M33MU_HAS_VDE
            if (type == MM_ETH_BACKEND_VDE) {
                fprintf(stderr, "--t1s: vde= needs a build with libvdeplug\n");
                return MM_FALSE;
            }
#endif
            if (val[0] == '\0' || strlen(val) >= sizeof(out->net_spec)) {
                return MM_FALSE;
            }
            memcpy(out->net_spec, val, strlen(val) + 1u);
            out->net = type;
        } else if (strncmp(tok, "mac=", 4) == 0) {
            if (!t1s_parse_mac(tok + 4, out->mac)) return MM_FALSE;
            out->has_mac = MM_TRUE;
        } else {
            return MM_FALSE;
        }
    }
    if (out->has_mac && (out->mac[0] != 0x60u || out->mac[1] != 0xC0u || out->mac[2] != 0xBFu)) {
        t1s_warn_always(0, "SPI%d mac= octets 0-2 are not the onsemi OUI 60:c0:bf and are ignored",
                        out->bus);
    }
    return MM_TRUE;
}

mm_bool mm_t1s_macphy_register_cfg(const struct mm_t1s_macphy_cfg *cfg)
{
    struct mm_t1s *d;
    struct mm_spi_device dev;
    if (cfg == 0 || cfg->bus <= 0 || g_t1s_count >= T1S_MAX) {
        return MM_FALSE;
    }
    d = &g_t1s[g_t1s_count];
    memset(d, 0, sizeof(*d));
    d->bus = cfg->bus;
    d->cs_valid = cfg->cs_valid;
    d->cs_bank = cfg->cs_bank;
    d->cs_pin = cfg->cs_pin;
    d->irq_valid = cfg->irq_valid;
    d->irq_bank = cfg->irq_bank;
    d->irq_pin = cfg->irq_pin;
    d->rst_valid = cfg->rst_valid;
    d->rst_bank = cfg->rst_bank;
    d->rst_pin = cfg->rst_pin;
    d->mac[0] = 0x60u;
    d->mac[1] = 0xC0u;
    d->mac[2] = 0xBFu;
    if (cfg->has_mac) {
        memcpy(&d->mac[3], &cfg->mac[3], 3u);
    } else {
        mm_u32 v;
        do {
            v = mm_host_rng_u32() & 0xFFFFFFu;
        } while (v == 0u);
        d->mac[3] = (mm_u8)((v >> 16) & 0xFFu);
        d->mac[4] = (mm_u8)((v >> 8) & 0xFFu);
        d->mac[5] = (mm_u8)(v & 0xFFu);
    }
    if (cfg->net != MM_ETH_BACKEND_NONE) {
        d->net = mm_eth_backend_open(cfg->net, cfg->net_spec);
        if (d->net == 0) {
            fprintf(stderr, "[T1S] SPI%d: cannot open network backend %s\n", d->bus, cfg->net_spec);
            return MM_FALSE;
        }
    }
    d->irq_redrive = MM_TRUE;
    t1s_chip_reset(d, 0xC000u);
    memset(&dev, 0, sizeof(dev));
    dev.bus = d->bus;
    dev.xfer = t1s_xfer;
    dev.end = t1s_end;
    dev.cs_level = d->cs_valid ? t1s_cs_level : 0;
    dev.opaque = d;
    if (!mm_spi_bus_register_device(&dev)) {
        fprintf(stderr, "[T1S] failed to register SPI%d device\n", d->bus);
        if (d->net != 0) {
            mm_eth_backend_close(d->net);
            d->net = 0;
        }
        return MM_FALSE;
    }
    g_t1s_count++;
    printf("[T1S] SPI%d attached, MAC %02x:%02x:%02x:%02x:%02x:%02x\n", d->bus,
           d->mac[0], d->mac[1], d->mac[2], d->mac[3], d->mac[4], d->mac[5]);
    return MM_TRUE;
}

mm_bool mm_t1s_macphy_validate_pins(void)
{
    size_t i;
    mm_bool ok = MM_TRUE;
    for (i = 0; i < g_t1s_count; ++i) {
        struct mm_t1s *d = &g_t1s[i];
        if (d->irq_valid && !mm_gpio_external_input_writer_present()) {
            fprintf(stderr, "--t1s: SPI%d: this CPU cannot drive an irq= pin\n", d->bus);
            ok = MM_FALSE;
        }
        if (d->cs_valid && !t1s_pin_exists(d->cs_bank, d->cs_pin)) {
            fprintf(stderr, "--t1s: SPI%d: no pin P%c%d for cs=\n", d->bus, 'A' + d->cs_bank, d->cs_pin);
            ok = MM_FALSE;
        }
        if (d->irq_valid && !t1s_pin_exists(d->irq_bank, d->irq_pin)) {
            fprintf(stderr, "--t1s: SPI%d: no pin P%c%d for irq=\n", d->bus, 'A' + d->irq_bank, d->irq_pin);
            ok = MM_FALSE;
        }
        if (d->rst_valid && !t1s_pin_exists(d->rst_bank, d->rst_pin)) {
            fprintf(stderr, "--t1s: SPI%d: no pin P%c%d for rst=\n", d->bus, 'A' + d->rst_bank, d->rst_pin);
            ok = MM_FALSE;
        }
        if (d->irq_valid) {
            mm_i32 mv = 0;
            if (mm_signal_sample_mv(d->irq_bank, d->irq_pin, 0u, &mv)) {
                fprintf(stderr, "--t1s: SPI%d: irq= pin P%c%d is also bound by --signal-bind\n",
                        d->bus, 'A' + d->irq_bank, d->irq_pin);
                ok = MM_FALSE;
            }
            if (!d->rst_valid) {
                t1s_warn(d, "irq= without rst=: a host that pulses RST_N and waits for "
                         "IRQ_N never sees it");
            }
        }
    }
    return ok;
}

void mm_t1s_macphy_reset_all(mm_bool power_on)
{
    size_t i;
    for (i = 0; i < g_t1s_count; ++i) {
        struct mm_t1s *d = &g_t1s[i];
        d->irq_redrive = MM_TRUE;
        if (power_on || !d->rst_valid) {
            d->in_reset = MM_FALSE;
            t1s_chip_reset(d, 0xC000u);
        }
    }
}

void mm_t1s_macphy_poll_all(mm_u64 now_cycles, mm_u64 cpu_hz)
{
    size_t i;
    for (i = 0; i < g_t1s_count; ++i) {
        t1s_poll_one(&g_t1s[i], now_cycles, cpu_hz);
    }
}

mm_u64 mm_t1s_macphy_cycles_until_event(mm_u64 cpu_hz)
{
    mm_u64 best = (mm_u64)-1;
    size_t i;
    if (cpu_hz == 0u) {
        return best;
    }
    for (i = 0; i < g_t1s_count; ++i) {
        const struct mm_t1s *d = &g_t1s[i];
        mm_u64 c;
        if (d->in_reset) {
            continue;
        }
        if (d->booting) {
            c = t1s_ns_to_cycles((d->boot_end_ns > d->time_ns) ? d->boot_end_ns - d->time_ns : 0u, cpu_hz);
            if (c < best) {
                best = c;
            }
        }
        if (d->net != 0) {
            mm_u64 next = d->net_read_valid ? d->net_last_ns + T1S_NET_PERIOD_NS : d->time_ns;
            c = t1s_ns_to_cycles((next > d->time_ns) ? next - d->time_ns : 0u, cpu_hz);
            if (c < best) {
                best = c;
            }
        }
    }
    return best;
}

void mm_t1s_macphy_shutdown_all(void)
{
    size_t i;
    for (i = 0; i < g_t1s_count; ++i) {
        if (g_t1s[i].net != 0) {
            mm_eth_backend_close(g_t1s[i].net);
            g_t1s[i].net = 0;
        }
    }
    g_t1s_count = 0;
}

size_t mm_t1s_macphy_count(void)
{
    return g_t1s_count;
}
