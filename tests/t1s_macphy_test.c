/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */

#include <stdio.h>
#include <string.h>

#define mm_t1s_macphy_parse_spec test_mm_t1s_macphy_parse_spec
#define mm_t1s_macphy_register_cfg test_mm_t1s_macphy_register_cfg
#define mm_t1s_macphy_validate_pins test_mm_t1s_macphy_validate_pins
#define mm_t1s_macphy_reset_all test_mm_t1s_macphy_reset_all
#define mm_t1s_macphy_poll_all test_mm_t1s_macphy_poll_all
#define mm_t1s_macphy_cycles_until_event test_mm_t1s_macphy_cycles_until_event
#define mm_t1s_macphy_shutdown_all test_mm_t1s_macphy_shutdown_all
#define mm_t1s_macphy_count test_mm_t1s_macphy_count
#include "../src/m33mu/t1s_macphy.c"
#undef mm_t1s_macphy_parse_spec
#undef mm_t1s_macphy_register_cfg
#undef mm_t1s_macphy_validate_pins
#undef mm_t1s_macphy_reset_all
#undef mm_t1s_macphy_poll_all
#undef mm_t1s_macphy_cycles_until_event
#undef mm_t1s_macphy_shutdown_all
#undef mm_t1s_macphy_count

#define HZ       100000000ull   /* 10 ns per cycle */
#define BOOT     530000ull      /* 5.3 ms */
#define BUS      1
#define CS_PIN   4
#define IRQ_PIN  5
#define RST_PIN  6
#define HUB_NAME "t1s-test"

#define H_SEQ    (1u << 30)
#define H_NORX   (1u << 29)
#define H_DV     (1u << 21)
#define H_SV     (1u << 20)
#define H_EV     (1u << 14)
#define H0       0x80000000u    /* empty data chunk, parity already odd */

#define F_EXST(f) (((f) >> 31) & 1u)
#define F_SYNC(f) (((f) >> 29) & 1u)
#define F_RCA(f)  (((f) >> 24) & 0x1Fu)
#define F_DV(f)   (((f) >> 21) & 1u)
#define F_SV(f)   (((f) >> 20) & 1u)
#define F_SWO(f)  (((f) >> 16) & 0xFu)
#define F_FD(f)   (((f) >> 15) & 1u)
#define F_EV(f)   (((f) >> 14) & 1u)
#define F_EBO(f)  (((f) >> 8) & 0x3Fu)
#define F_TXC(f)  (((f) >> 1) & 0x1Fu)

#define CHECK(c) do { \
        if (!(c)) { \
            printf("t1s_macphy_test:%d: CHECK(%s) failed\n", __LINE__, #c); \
            return 1; \
        } \
    } while (0)

static const mm_u8 g_da_self[6] = { 0x60u, 0xC0u, 0xBFu, 0x00u, 0x00u, 0x01u };
static const mm_u8 g_da_other[6] = { 0x60u, 0xC0u, 0xBFu, 0x00u, 0x00u, 0x02u };
static const mm_u8 g_da_bc[6] = { 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu };
static const mm_u8 g_da_mc[6] = { 0x01u, 0x00u, 0x5Eu, 0x00u, 0x00u, 0x01u };

static mm_u32 g_odr;
static mm_u32 g_moder;
static mm_u64 g_now;
static mm_u64 g_hz = HZ;
static mm_u32 g_cps = 64u;
static int g_irq_writes;
static int g_irq_level;
static int g_echo_bad;
static int g_footer_bad;
static struct mm_eth_backend *g_peer;
static struct mm_t1s *g_d;

static mm_u32 fake_read(void *opaque, int bank)
{
    (void)opaque;
    return (bank == 0) ? g_odr : 0u;
}

static mm_u32 fake_moder(void *opaque, int bank)
{
    (void)opaque;
    return (bank == 0) ? g_moder : 0u;
}

static mm_bool fake_writer(void *opaque, int bank, int pin, mm_bool level, mm_u64 late_cycles)
{
    (void)opaque;
    (void)late_cycles;
    g_irq_writes++;
    if (bank == 0 && pin == IRQ_PIN) {
        g_irq_level = level ? 1 : 0;
    }
    return MM_TRUE;
}

static mm_bool fake_analog(void *opaque, int bank, int pin, mm_u64 cycles_ahead, mm_i32 *mv_out)
{
    (void)opaque;
    (void)cycles_ahead;
    if (bank == 0 && pin == IRQ_PIN) {
        *mv_out = 3300;
        return MM_TRUE;
    }
    return MM_FALSE;
}

static int ones(mm_u32 w)
{
    int n = 0;
    while (w != 0u) {
        n += (int)(w & 1u);
        w >>= 1;
    }
    return n;
}

static mm_u32 par(mm_u32 w)
{
    w &= ~1u;
    return ((ones(w) % 2) == 0) ? (w | 1u) : w;
}

static mm_u32 crc32_ref(const mm_u8 *p, mm_u32 n)
{
    mm_u32 c = 0xFFFFFFFFu;
    mm_u32 i;
    int k;
    for (i = 0; i < n; ++i) {
        c ^= p[i];
        for (k = 0; k < 8; ++k) {
            c = (c & 1u) ? ((c >> 1) ^ 0xEDB88320u) : (c >> 1);
        }
    }
    return ~c;
}

static void cs(int level)
{
    if (level) {
        g_odr |= 1u << CS_PIN;
    } else {
        g_odr &= ~(1u << CS_PIN);
    }
    mm_spi_bus_poll_all();
}

static void advance(mm_u64 cycles)
{
    g_now += cycles;
    test_mm_t1s_macphy_poll_all(g_now, g_hz);
}

static mm_u32 xw(mm_u32 w)
{
    mm_u32 r = 0u;
    int i;
    for (i = 0; i < 4; ++i) {
        r = (r << 8) | mm_spi_bus_xfer(BUS, (mm_u8)((w >> (24 - 8 * i)) & 0xFFu));
    }
    return r;
}

static void send_bytes(mm_u32 hdr, mm_u32 nbytes)
{
    mm_u32 j;
    for (j = 0; j < nbytes; ++j) {
        mm_u8 o = (j < 4u) ? (mm_u8)((hdr >> (24u - 8u * j)) & 0xFFu) : 0u;
        (void)mm_spi_bus_xfer(BUS, o);
    }
}

static void partial(mm_u32 hdr, mm_u32 nbytes)
{
    cs(0);
    send_bytes(hdr, nbytes);
    cs(1);
}

static mm_u32 chunk(mm_u32 hdr, const mm_u8 *tx, mm_u8 *rx)
{
    mm_u32 j;
    mm_u32 f = 0u;
    for (j = 0; j < g_cps + 4u; ++j) {
        mm_u8 o;
        mm_u8 in;
        if (j < 4u) {
            o = (mm_u8)((hdr >> (24u - 8u * j)) & 0xFFu);
        } else {
            o = (tx != 0) ? tx[j - 4u] : 0u;
        }
        in = mm_spi_bus_xfer(BUS, o);
        if (j < g_cps) {
            if (rx != 0) {
                rx[j] = in;
            }
        } else {
            f = (f << 8) | in;
        }
    }
    if (par(f) != f) {
        g_footer_bad++;
    }
    return f;
}

static mm_u32 dhdr(mm_u32 flags, mm_u32 swo, mm_u32 ebo)
{
    return par(0x80000000u | flags | (swo << 16) | (ebo << 8));
}

static mm_u32 chdr(mm_u32 wnr, mm_u32 aid, mm_u32 mms, mm_u32 addr, mm_u32 n)
{
    return par((wnr << 29) | (aid << 28) | (mms << 24) | (addr << 8) | ((n - 1u) << 1));
}

static mm_u32 rd(mm_u32 mms, mm_u32 addr)
{
    mm_u32 h = chdr(0u, 0u, mms, addr, 1u);
    mm_u32 v;
    cs(0);
    (void)xw(h);
    if (xw(0u) != h) {
        g_echo_bad++;
    }
    v = xw(0u);
    cs(1);
    return v;
}

static void rdn(mm_u32 aid, mm_u32 mms, mm_u32 addr, mm_u32 n, mm_u32 *out)
{
    mm_u32 h = chdr(0u, aid, mms, addr, n);
    mm_u32 i;
    cs(0);
    (void)xw(h);
    if (xw(0u) != h) {
        g_echo_bad++;
    }
    for (i = 0; i < n; ++i) {
        out[i] = xw(0u);
    }
    cs(1);
}

static void rdp(mm_u32 mms, mm_u32 addr, mm_u32 *v, mm_u32 *c)
{
    mm_u32 h = chdr(0u, 0u, mms, addr, 1u);
    cs(0);
    (void)xw(h);
    if (xw(0u) != h) {
        g_echo_bad++;
    }
    *v = xw(0u);
    *c = xw(0u);
    cs(1);
}

static void wrn(mm_u32 aid, mm_u32 mms, mm_u32 addr, const mm_u32 *vals, mm_u32 n)
{
    mm_u32 h = chdr(1u, aid, mms, addr, n);
    mm_u32 prev = h;
    mm_u32 i;
    cs(0);
    (void)xw(h);
    for (i = 0; i < n; ++i) {
        if (xw(vals[i]) != prev) {
            g_echo_bad++;
        }
        prev = vals[i];
    }
    if (xw(0u) != prev) {
        g_echo_bad++;
    }
    cs(1);
}

static void wr(mm_u32 mms, mm_u32 addr, mm_u32 v)
{
    wrn(0u, mms, addr, &v, 1u);
}

static void mkframe(mm_u8 *f, mm_u32 len, const mm_u8 *da, mm_u32 seed)
{
    mm_u32 i;
    for (i = 0; i < len; ++i) {
        f[i] = (mm_u8)((seed * 31u + i * 7u) & 0xFFu);
    }
    memcpy(f, da, 6);
}

static mm_u32 send1(const mm_u8 *frame, mm_u32 len, mm_u32 extra)
{
    mm_u8 tx[64];
    mm_u32 f;
    memset(tx, 0, sizeof(tx));
    memcpy(tx, frame, len);
    cs(0);
    f = chunk(dhdr(H_DV | H_SV | H_EV | extra, 0u, len - 1u), tx, 0);
    cs(1);
    return f;
}

static int peer_recv(mm_u8 *buf)
{
    return mm_eth_backend_recv_on(g_peer, buf, 2048u);
}

static void inject(const mm_u8 *f, mm_u32 len)
{
    (void)mm_eth_backend_send_on(g_peer, f, len);
    advance(2000u);
}

static int setup(mm_bool with_rst, mm_bool with_hub)
{
    struct mm_t1s_macphy_cfg cfg;
    test_mm_t1s_macphy_shutdown_all();
    mm_spi_bus_clear();
    if (g_peer != 0) {
        mm_eth_backend_close(g_peer);
        g_peer = 0;
    }
    g_odr = 0xFFFFu;
    g_moder = 1u << (CS_PIN * 2);
    g_now = 0u;
    g_hz = HZ;
    g_cps = 64u;
    g_irq_writes = 0;
    g_irq_level = -1;
    g_echo_bad = 0;
    g_footer_bad = 0;
    mm_gpio_bank_set_reader(fake_read, 0);
    mm_gpio_bank_set_moder_reader(fake_moder, 0);
    mm_gpio_set_external_input_writer(fake_writer, 0);
    memset(&cfg, 0, sizeof(cfg));
    cfg.bus = BUS;
    cfg.cs_valid = MM_TRUE;
    cfg.cs_bank = 0;
    cfg.cs_pin = CS_PIN;
    cfg.irq_valid = MM_TRUE;
    cfg.irq_bank = 0;
    cfg.irq_pin = IRQ_PIN;
    cfg.rst_valid = with_rst;
    cfg.rst_bank = 0;
    cfg.rst_pin = RST_PIN;
    cfg.has_mac = MM_TRUE;
    memcpy(cfg.mac, g_da_self, 6);
    if (with_hub) {
        cfg.net = MM_ETH_BACKEND_HUB;
        strcpy(cfg.net_spec, HUB_NAME);
    }
    if (!test_mm_t1s_macphy_register_cfg(&cfg)) {
        printf("t1s_macphy_test: register failed\n");
        return 1;
    }
    if (with_hub) {
        g_peer = mm_eth_backend_open(MM_ETH_BACKEND_HUB, HUB_NAME);
        if (g_peer == 0) {
            printf("t1s_macphy_test: hub open failed\n");
            return 1;
        }
    }
    g_d = &g_t1s[0];
    test_mm_t1s_macphy_reset_all(MM_TRUE);
    test_mm_t1s_macphy_poll_all(0u, g_hz);
    return 0;
}

static int boot(mm_bool with_rst, mm_bool with_hub)
{
    if (setup(with_rst, with_hub) != 0) {
        return 1;
    }
    advance(BOOT);
    return 0;
}

static int init_host(mm_u32 mcontrol0)
{
    mm_u32 f;
    wr(0u, 0x0008u, 0x40u);
    wr(0u, 0x0004u, 0x8006u);
    cs(0);
    f = chunk(H0, 0, 0);
    cs(1);
    CHECK(F_SYNC(f) == 1u);
    wr(1u, 0x0000u, mcontrol0);
    wr(0u, 0xFF00u, 0x1000u);
    advance(2000u);
    CHECK(g_echo_bad == 0);
    CHECK(g_irq_level == 1);
    return 0;
}

static int test_parity(void)
{
    CHECK(t1s_set_parity(0x00000800u) == 0x00000800u);
    CHECK(t1s_set_parity(0x20000400u) == 0x20000401u);
    CHECK(t1s_set_parity(0x80000000u) == 0x80000000u);
    CHECK(t1s_parity_odd(0xC0000001u));
    CHECK(!t1s_parity_odd(0x80000001u));
    CHECK(par(0x00000800u) == 0x00000800u);
    CHECK(par(0x20000400u) == 0x20000401u);
    CHECK(chdr(0u, 0u, 0u, 0x0008u, 1u) == 0x00000800u);
    CHECK(chdr(1u, 0u, 0u, 0x0004u, 1u) == 0x20000401u);
    CHECK(dhdr(0u, 0u, 0u) == H0);
    CHECK(crc32_ref((const mm_u8 *)"123456789", 9u) == 0xCBF43926u);
    CHECK(t1s_crc32((const mm_u8 *)"123456789", 9u) == 0xCBF43926u);
    return 0;
}

static int test_control(void)
{
    static const mm_u32 exp_st[14] = {
        0x40u, 0u, 0u, 0x3C00u, 0x1F00u, 0x3u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u
    };
    static const mm_u32 exp_cfg[9] = {
        0x6u, 0u, 0u, 0u, 0x40u, 0u, 0u, 0x3C00u, 0x1F00u
    };
    mm_u32 v[14];
    mm_u32 vals[2];
    mm_u32 h;
    mm_u32 h2;
    mm_u32 c;
    mm_u32 i;
    if (boot(MM_FALSE, MM_FALSE) != 0) return 1;
    CHECK(rd(0u, 0x0000u) == 0x00000011u);
    CHECK(rd(0u, 0x0001u) == 0x180FF411u);
    CHECK(rd(0u, 0x0002u) == 0x000005E3u);
    CHECK(rd(4u, 0xD100u) == 0xC000u);

    h = chdr(1u, 0u, 0u, 0x000Cu, 1u);
    cs(0);
    CHECK(xw(h) == 0u);
    CHECK(xw(0x00001F00u) == h);
    CHECK(xw(0u) == 0x00001F00u);
    cs(1);
    CHECK(rd(0u, 0x000Cu) == 0x00001F00u);

    rdn(0u, 0u, 0x0008u, 14u, v);
    for (i = 0; i < 14u; ++i) {
        CHECK(v[i] == exp_st[i]);
    }
    rdn(0u, 0u, 0x0004u, 9u, v);
    for (i = 0; i < 9u; ++i) {
        CHECK(v[i] == exp_cfg[i]);
    }

    rdn(1u, 0u, 0x0000u, 3u, v);
    CHECK(v[0] == 0x11u && v[1] == 0x11u && v[2] == 0x11u);
    vals[0] = 0x0001u;
    vals[1] = 0x0002u;
    wrn(1u, 0u, 0x000Cu, vals, 2u);
    CHECK(rd(0u, 0x000Cu) == 0x0002u);

    CHECK(rd(3u, 0x08FAu) == 0x2600u);
    wr(4u, 0xCA02u, 0xABCD1234u);
    CHECK(rd(4u, 0xCA02u) == 0x1234u);
    CHECK(rd(5u, 0x0000u) == 0u);
    CHECK(rd(6u, 0x0001u) == 0u);
    CHECK(rd(0u, 0xFF04u) == 0u);
    CHECK(rd(1u, 0x0001u) == 0u);

    /* protected mode */
    wr(0u, 0x0004u, 0x00000026u);
    rdp(0u, 0x0000u, &v[0], &c);
    CHECK(v[0] == 0x11u && c == 0xFFFFFFEEu);
    h = chdr(1u, 0u, 0u, 0x000Cu, 1u);
    cs(0);
    (void)xw(h);
    CHECK(xw(0x0F00u) == h);
    CHECK(xw(~0x0F00u) == 0x0F00u);
    CHECK(xw(0u) == ~0x0F00u);
    cs(1);
    rdp(0u, 0x000Cu, &v[0], &c);
    CHECK(v[0] == 0x0F00u && c == ~0x0F00u);
    cs(0);
    (void)xw(h);
    (void)xw(0x0001u);
    (void)xw(0x12345678u);
    (void)xw(0u);
    cs(1);
    rdp(0u, 0x000Cu, &v[0], &c);
    CHECK(v[0] == 0x0F00u);
    rdp(0u, 0x0008u, &v[0], &c);
    CHECK((v[0] & 0x1000u) != 0u && c == ~v[0]);
    h = chdr(1u, 0u, 0u, 0x0004u, 1u);
    cs(0);
    (void)xw(h);
    (void)xw(0x6u);
    (void)xw(~0x6u);
    (void)xw(0u);
    cs(1);
    CHECK(rd(0u, 0x0004u) == 0x6u);

    /* two commands in one transaction */
    h = chdr(1u, 0u, 0u, 0x000Cu, 1u);
    h2 = chdr(0u, 0u, 0u, 0x000Cu, 1u);
    cs(0);
    (void)xw(h);
    CHECK(xw(0x0100u) == h);
    CHECK(xw(0u) == 0x0100u);
    CHECK(xw(h2) == 0u);
    CHECK(xw(0u) == h2);
    CHECK(xw(0u) == 0x0100u);
    cs(1);
    CHECK(g_echo_bad == 0);
    return 0;
}

static int test_boot_and_resetc(void)
{
    if (setup(MM_FALSE, MM_FALSE) != 0) return 1;
    CHECK(g_irq_writes == 1 && g_irq_level == 1);
    CHECK(test_mm_t1s_macphy_cycles_until_event(HZ) == BOOT);
    CHECK(rd(0u, 0x0008u) == 0u);
    advance(BOOT - 100u);
    CHECK(rd(0u, 0x0008u) == 0u);
    CHECK(g_irq_level == 1);
    advance(100u);
    CHECK(g_irq_writes == 2 && g_irq_level == 0);
    CHECK(test_mm_t1s_macphy_cycles_until_event(HZ) == (mm_u64)-1);
    CHECK(rd(0u, 0x0008u) == 0x40u);
    wr(0u, 0x0008u, 0x40u);
    CHECK(rd(0u, 0x0008u) == 0u);
    CHECK(g_irq_writes == 3 && g_irq_level == 1);
    return 0;
}

static int test_soft_reset(void)
{
    mm_u32 h;
    if (boot(MM_FALSE, MM_FALSE) != 0) return 1;
    if (init_host(0x0103u) != 0) return 1;
    CHECK(rd(0u, 0x0004u) == 0x8006u);
    h = chdr(1u, 0u, 0u, 0x0003u, 1u);
    cs(0);
    (void)xw(h);
    CHECK(xw(1u) == h);
    CHECK(xw(0u) == 1u);
    CHECK(!g_d->booting);
    (void)xw(chdr(0u, 0u, 0u, 0x0004u, 1u));
    (void)xw(0u);
    CHECK(xw(0u) == 0x8006u);
    cs(1);
    CHECK(g_d->booting);
    CHECK(rd(0u, 0x0004u) == 0x6u);
    CHECK(rd(0u, 0x0008u) == 0u);
    CHECK(rd(0u, 0x0003u) == 0u);
    CHECK(rd(4u, 0xD100u) == 0u);
    advance(BOOT);
    CHECK(rd(0u, 0x0008u) == 0x40u);
    CHECK(g_irq_level == 0);
    return 0;
}

/* RX IRQ_N is held off while a TX frame is open, unless TX ran out of credits; RESET clears it all. */
static int test_tx_open_rx_irq_and_reset(void)
{
    mm_u8 fr[64];
    mm_u8 rx[2048];
    mm_u32 f = 0u;
    mm_u32 i;
    if (boot(MM_FALSE, MM_TRUE) != 0) return 1;
    if (init_host(0x0101u) != 0) return 1;
    mkframe(fr, 64u, g_da_other, 5u);
    cs(0);
    (void)chunk(dhdr(H_DV | H_SV, 0u, 0u), fr, 0);
    cs(1);
    CHECK(g_d->tx_open && !g_d->tx_stop && !g_d->recv);
    inject(fr, 60u);
    CHECK(g_d->rx_nframes == 1u);
    CHECK(g_irq_level == 1);

    cs(0);
    for (i = 0; i < 59u; ++i) {
        f = chunk(dhdr(H_NORX | H_DV, 0u, 0u), fr, 0);
    }
    cs(1);
    CHECK(F_TXC(f) == 0u && F_RCA(f) == 1u);
    CHECK(g_d->tx_open && g_d->tx_stop && g_d->recv);
    CHECK(g_irq_level == 1);
    cs(0);
    f = chunk(H0, 0, rx);
    cs(1);
    CHECK(F_DV(f) && F_EV(f) && F_RCA(f) == 0u && F_TXC(f) == 0u);
    CHECK(memcmp(rx, fr, 60) == 0);
    CHECK(g_d->tx_stop && !g_d->recv);
    CHECK(g_irq_level == 1);
    inject(fr, 60u);
    CHECK(g_irq_level == 0);

    wr(0u, 0x0003u, 1u);
    CHECK(g_d->booting);
    CHECK(g_irq_level == 1);
    CHECK(!g_d->tx_open && g_d->tx_nframes == 0u && g_d->tx_held_credits == 0u);
    CHECK(g_d->rx_nframes == 0u && !g_d->rx_terminate);
    CHECK(rd(0u, 0x000Bu) == 0x3C00u);
    cs(0);
    CHECK(xw(H0) == 0u);
    CHECK(xw(0u) == 0x0000003Eu);
    cs(1);
    CHECK(rd(0u, 0x0008u) == 0u);
    advance(BOOT);
    CHECK(rd(0u, 0x0008u) == 0x40u);
    CHECK(g_irq_level == 0);
    CHECK(peer_recv(rx) == 0);
    CHECK(g_footer_bad == 0 && g_echo_bad == 0);
    return 0;
}

static int test_rst_pin(void)
{
    if (boot(MM_TRUE, MM_FALSE) != 0) return 1;
    CHECK(g_irq_level == 0);
    wr(0u, 0x0004u, 0x8006u);
    wr(0u, 0x000Cu, 0x0F00u);
    wr(0u, 0x0008u, 0x40u);
    CHECK(rd(0u, 0x0004u) == 0x8006u && rd(0u, 0x000Cu) == 0x0F00u && rd(0u, 0x0008u) == 0u);
    g_moder |= 1u << (RST_PIN * 2);
    g_odr &= ~(1u << RST_PIN);
    advance(64u);
    CHECK(g_d->in_reset);
    CHECK(g_irq_level == 1);
    cs(0);
    CHECK(xw(chdr(0u, 0u, 0u, 0x0000u, 1u)) == 0xFFFFFFFFu);
    CHECK(xw(0u) == 0xFFFFFFFFu);
    CHECK(xw(0u) == 0xFFFFFFFFu);
    cs(1);
    g_odr |= 1u << RST_PIN;
    advance(64u);
    CHECK(!g_d->in_reset);
    CHECK(g_d->booting);
    advance(BOOT);
    CHECK(rd(0u, 0x0008u) == 0x40u);
    CHECK(rd(0u, 0x0004u) == 0x6u);
    CHECK(rd(0u, 0x000Cu) == 0x1FBFu);
    CHECK(rd(4u, 0xD100u) == 0x1000u);
    CHECK(g_irq_level == 0);
    return 0;
}

static int test_mcu_reset(void)
{
    int writes;
    if (boot(MM_FALSE, MM_FALSE) != 0) return 1;
    if (init_host(0x0103u) != 0) return 1;
    g_irq_level = -1;
    writes = g_irq_writes;
    test_mm_t1s_macphy_reset_all(MM_FALSE);
    CHECK(g_irq_writes == writes);
    CHECK(g_d->booting);
    advance(64u);
    CHECK(g_irq_writes == writes + 1 && g_irq_level == 1);
    CHECK(rd(0u, 0x0004u) == 0x6u);

    if (boot(MM_TRUE, MM_FALSE) != 0) return 1;
    CHECK(g_irq_level == 0);
    wr(0u, 0x0004u, 0x8006u);
    g_irq_level = -1;
    writes = g_irq_writes;
    test_mm_t1s_macphy_reset_all(MM_FALSE);
    CHECK(g_irq_writes == writes);
    CHECK(!g_d->booting);
    advance(64u);
    CHECK(g_irq_writes == writes + 1 && g_irq_level == 0);
    CHECK(rd(0u, 0x0004u) == 0x8006u);
    CHECK(rd(0u, 0x0008u) == 0x40u);
    return 0;
}

static int test_timebase(void)
{
    if (setup(MM_TRUE, MM_FALSE) != 0) return 1;
    advance(300000u);
    CHECK(g_d->booting);
    g_now = 0u;
    advance(0u);
    CHECK(g_d->booting);
    advance(229900u);
    CHECK(g_d->booting);
    advance(100u);
    CHECK(!g_d->booting);

    if (setup(MM_FALSE, MM_FALSE) != 0) return 1;
    advance(265000u);
    g_hz = 200000000ull;
    advance(529000u);
    CHECK(g_d->booting);
    advance(1000u);
    CHECK(!g_d->booting);
    return 0;
}

static int test_sync0(void)
{
    mm_u8 fr[64];
    mm_u8 rx[2048];
    mm_u32 f;
    mm_u32 i;
    if (boot(MM_FALSE, MM_FALSE) != 0) return 1;
    cs(0);
    CHECK(xw(H0) == 0u);
    for (i = 0; i < 16u; ++i) {
        CHECK(xw(0u) == 0x8000003Fu);
    }
    cs(1);
    CHECK(rd(0u, 0x0008u) == 0x40u);
    /* CS rise mid-word and mid-chunk is no LOFE */
    cs(0);
    CHECK(xw(H0) == 0u);
    for (i = 0; i < 5u; ++i) {
        CHECK(xw(0u) == 0x8000003Fu);
    }
    (void)mm_spi_bus_xfer(BUS, 0u);
    (void)mm_spi_bus_xfer(BUS, 0u);
    cs(1);
    CHECK(rd(0u, 0x0008u) == 0x40u);
    /* the footer repeats past one chunk length */
    cs(0);
    CHECK(xw(H0) == 0u);
    for (i = 0; i < 20u; ++i) {
        CHECK(xw(0u) == 0x8000003Fu);
    }
    cs(1);
    CHECK(rd(0u, 0x0008u) == 0x40u);
    CHECK(g_irq_level == 1);

    /* TX chunks and backend frames are ignored until SYNC is set */
    if (boot(MM_FALSE, MM_TRUE) != 0) return 1;
    wr(1u, 0x0000u, 0x0103u);
    wr(0u, 0xFF00u, 0x1000u);
    mkframe(fr, 60u, g_da_other, 7u);
    f = send1(fr, 60u, 0u);
    CHECK(f == 0x8000003Fu);
    CHECK(peer_recv(rx) == 0);
    CHECK(rd(0u, 0x000Bu) == 0x3C00u);
    CHECK((rd(0u, 0x0008u) & 0x3u) == 0u);
    CHECK(!g_d->tx_open && g_d->tx_nframes == 0u);
    inject(fr, 60u);
    CHECK(g_d->rx_nframes == 0u && g_d->stats[0x43] == 0u && g_d->stats[0x52] == 0u);
    CHECK(g_footer_bad == 0 && g_echo_bad == 0);
    return 0;
}

static int test_tx_basic(void)
{
    mm_u8 fr[200];
    mm_u8 tx[64];
    mm_u8 rx[2048];
    mm_u32 f;
    int n;
    if (boot(MM_FALSE, MM_TRUE) != 0) return 1;
    if (init_host(0x0103u) != 0) return 1;

    mkframe(fr, 60u, g_da_other, 1u);
    f = send1(fr, 60u, 0u);
    CHECK(F_DV(f) == 0u && F_TXC(f) == 31u && F_SYNC(f) == 1u);
    n = peer_recv(rx);
    CHECK(n == 60 && memcmp(rx, fr, 60) == 0);
    CHECK(rd(0u, 0x000Bu) == 0x3B00u);
    advance(64u);
    CHECK(rd(0u, 0x000Bu) == 0x3C00u);

    mkframe(fr, 100u, g_da_other, 2u);
    cs(0);
    memcpy(tx, fr, 64);
    (void)chunk(dhdr(H_DV | H_SV, 0u, 0u), tx, 0);
    memset(tx, 0, sizeof(tx));
    memcpy(tx, fr + 64, 36);
    (void)chunk(dhdr(H_DV | H_EV, 0u, 35u), tx, 0);
    cs(1);
    n = peer_recv(rx);
    CHECK(n == 100 && memcmp(rx, fr, 100) == 0);

    /* A ends at byte 7 and B starts at word 2 of the same chunk */
    mkframe(fr, 72u, g_da_other, 3u);
    mkframe(fr + 100, 60u, g_da_other, 4u);
    cs(0);
    memcpy(tx, fr, 64);
    (void)chunk(dhdr(H_DV | H_SV, 0u, 0u), tx, 0);
    memset(tx, 0, sizeof(tx));
    memcpy(tx, fr + 64, 8);
    memcpy(tx + 8, fr + 100, 56);
    (void)chunk(dhdr(H_DV | H_SV | H_EV, 2u, 7u), tx, 0);
    memset(tx, 0, sizeof(tx));
    memcpy(tx, fr + 156, 4);
    (void)chunk(dhdr(H_DV | H_EV, 0u, 3u), tx, 0);
    cs(1);
    n = peer_recv(rx);
    CHECK(n == 72 && memcmp(rx, fr, 72) == 0);
    n = peer_recv(rx);
    CHECK(n == 60 && memcmp(rx, fr + 100, 60) == 0);
    CHECK((rd(0u, 0x0008u) & 0x3u) == 0u);

    /* one frame across two CS assertions */
    mkframe(fr, 100u, g_da_other, 5u);
    cs(0);
    memcpy(tx, fr, 64);
    (void)chunk(dhdr(H_DV | H_SV, 0u, 0u), tx, 0);
    cs(1);
    CHECK(peer_recv(rx) == 0);
    cs(0);
    memset(tx, 0, sizeof(tx));
    memcpy(tx, fr + 64, 36);
    (void)chunk(dhdr(H_DV | H_EV, 0u, 35u), tx, 0);
    cs(1);
    n = peer_recv(rx);
    CHECK(n == 100 && memcmp(rx, fr, 100) == 0);

    /* NORX and SEQ do not affect TX */
    mkframe(fr, 60u, g_da_other, 6u);
    f = send1(fr, 60u, H_NORX | H_SEQ);
    CHECK(F_DV(f) == 0u);
    n = peer_recv(rx);
    CHECK(n == 60 && memcmp(rx, fr, 60) == 0);
    CHECK((rd(0u, 0x0008u) & 0x3u) == 0u);
    CHECK(g_footer_bad == 0 && g_echo_bad == 0);
    return 0;
}

static int test_txpe(void)
{
    mm_u8 fr[64];
    mm_u8 rx[2048];
    mm_u32 f;
    int n;
    if (boot(MM_FALSE, MM_TRUE) != 0) return 1;
    if (init_host(0x0103u) != 0) return 1;
    mkframe(fr, 64u, g_da_other, 9u);

    /* the footer of the offending chunk already carries EXST */
    wr(0u, 0x000Cu, 0x1FBEu);
    cs(0);
    f = chunk(dhdr(H_DV, 0u, 0u), fr, 0);
    cs(1);
    CHECK(F_EXST(f) == 1u && F_TXC(f) == 31u);
    CHECK((rd(0u, 0x0008u) & 0x1u) == 0x1u);
    wr(0u, 0x0008u, 0x1u);
    wr(0u, 0x000Cu, 0x1FBFu);

    cs(0);
    (void)chunk(dhdr(H_DV | H_SV | H_EV, 2u, 3u), fr, 0);
    cs(1);
    CHECK((rd(0u, 0x0008u) & 0x1u) == 0x1u);
    wr(0u, 0x0008u, 0x1u);

    cs(0);
    (void)chunk(dhdr(H_DV | H_SV, 0u, 0u), fr, 0);
    CHECK(g_d->tx_open);
    (void)chunk(dhdr(H_DV | H_SV, 0u, 0u), fr, 0);
    cs(1);
    CHECK((rd(0u, 0x0008u) & 0x1u) == 0x1u);
    CHECK(!g_d->tx_open);
    CHECK(rd(0u, 0x000Bu) == 0x3C00u);
    wr(0u, 0x0008u, 0x1u);

    cs(0);
    (void)chunk(dhdr(H_DV | H_SV, 0u, 0u), fr, 0);
    (void)chunk(dhdr(H_DV | H_SV | H_EV, 1u, 4u), fr, 0);
    cs(1);
    CHECK((rd(0u, 0x0008u) & 0x1u) == 0x1u);
    CHECK(!g_d->tx_open);
    wr(0u, 0x0008u, 0x1u);
    CHECK(peer_recv(rx) == 0);

    /* SWO/EBO bounds need CPS = 8 */
    if (boot(MM_FALSE, MM_TRUE) != 0) return 1;
    wr(0u, 0x0008u, 0x40u);
    wr(0u, 0x0004u, 0x8003u);
    g_cps = 8u;
    cs(0);
    (void)chunk(H0, 0, 0);
    cs(1);
    wr(1u, 0x0000u, 0x0103u);
    wr(0u, 0xFF00u, 0x1000u);
    cs(0);
    (void)chunk(dhdr(H_DV | H_SV | H_EV, 0u, 8u), fr, 0);
    cs(1);
    CHECK((rd(0u, 0x0008u) & 0x1u) == 0x1u);
    wr(0u, 0x0008u, 0x1u);
    cs(0);
    (void)chunk(dhdr(H_DV | H_SV | H_EV, 2u, 7u), fr, 0);
    cs(1);
    CHECK((rd(0u, 0x0008u) & 0x1u) == 0x1u);
    wr(0u, 0x0008u, 0x1u);
    cs(0);
    (void)chunk(dhdr(H_DV | H_SV, 2u, 0u), fr, 0);
    cs(1);
    CHECK((rd(0u, 0x0008u) & 0x1u) == 0x1u);
    CHECK(!g_d->tx_open);
    wr(0u, 0x0008u, 0x1u);
    /* SWO and EBO of a chunk without SV and EV are ignored */
    mkframe(fr, 20u, g_da_other, 10u);
    cs(0);
    (void)chunk(dhdr(H_DV | H_SV, 0u, 0u), fr, 0);
    (void)chunk(dhdr(H_DV, 2u, 9u), fr + 8, 0);
    (void)chunk(dhdr(H_DV | H_EV, 0u, 3u), fr + 16, 0);
    cs(1);
    n = peer_recv(rx);
    CHECK(n == 60 && memcmp(rx, fr, 20) == 0);
    for (n = 20; n < 60; ++n) {
        CHECK(rx[n] == 0u);
    }
    CHECK(rd(0u, 0x000Bu) == 0xFF00u);
    CHECK((rd(0u, 0x0008u) & 0x1u) == 0u);
    CHECK(g_footer_bad == 0 && g_echo_bad == 0);
    return 0;
}

static int test_txboe_hold(void)
{
    mm_u8 fr[64];
    mm_u8 rx[2048];
    mm_u32 i;
    mm_u32 f;
    int got = 0;
    if (boot(MM_FALSE, MM_TRUE) != 0) return 1;
    if (init_host(0x0101u) != 0) return 1;
    mkframe(fr, 64u, g_da_other, 11u);
    cs(0);
    for (i = 1u; i <= 60u; ++i) {
        f = chunk(dhdr(H_DV | H_SV | H_EV, 0u, 59u), fr, 0);
        CHECK(F_TXC(f) == ((60u - i > 31u) ? 31u : 60u - i));
    }
    f = chunk(dhdr(H_DV | H_SV | H_EV, 0u, 59u), fr, 0);
    CHECK(F_TXC(f) == 0u);
    cs(1);
    CHECK((rd(0u, 0x0008u) & 0x2u) == 0x2u);
    CHECK(peer_recv(rx) == 0);
    CHECK(g_irq_level == 1);
    wr(1u, 0x0000u, 0x0103u);
    while (peer_recv(rx) > 0) {
        got++;
    }
    CHECK(got == 60);
    CHECK(rd(0u, 0x000Bu) == 0u);
    CHECK(g_irq_level == 1);
    advance(64u);
    CHECK(rd(0u, 0x000Bu) == 0x3C00u);
    CHECK(g_irq_level == 0);
    CHECK(g_footer_bad == 0 && g_echo_bad == 0);
    return 0;
}

static int test_txcthresh(void)
{
    mm_u8 fr[64];
    mm_u32 i;
    if (boot(MM_FALSE, MM_TRUE) != 0) return 1;
    if (init_host(0x0101u) != 0) return 1;
    wr(0u, 0x0004u, 0x8C06u);
    mkframe(fr, 64u, g_da_other, 12u);
    cs(0);
    for (i = 0; i < 10u; ++i) {
        (void)chunk(dhdr(H_DV | H_SV | H_EV, 0u, 59u), fr, 0);
    }
    (void)chunk(dhdr(H_DV | H_SV, 0u, 0u), fr, 0);
    for (i = 0; i < 49u; ++i) {
        (void)chunk(dhdr(H_DV, 0u, 0u), fr, 0);
    }
    cs(1);
    CHECK(g_d->tx_stop && g_d->tx_open);
    CHECK(g_irq_level == 1);
    wr(1u, 0x0000u, 0x0103u);
    advance(64u);
    CHECK(t1s_free_credits(g_d) == 10u);
    CHECK(g_irq_level == 1);
    wr(0u, 0x0004u, 0x8806u);
    CHECK(g_irq_level == 0);
    CHECK(!g_d->tx_stop);

    /* TXBOE drops the open frame and returns its credits */
    cs(0);
    for (i = 0; i < 10u; ++i) {
        (void)chunk(dhdr(H_DV, 0u, 0u), fr, 0);
    }
    CHECK(g_d->tx_open && t1s_free_credits(g_d) == 0u);
    (void)chunk(dhdr(H_DV, 0u, 0u), fr, 0);
    cs(1);
    CHECK((rd(0u, 0x0008u) & 0x2u) == 0x2u);
    CHECK(!g_d->tx_open && g_d->tx_nframes == 0u);
    CHECK(t1s_free_credits(g_d) == 60u);
    wr(0u, 0x0008u, 0x2u);
    CHECK(g_footer_bad == 0 && g_echo_bad == 0);
    return 0;
}

static int test_tx_fcs(void)
{
    mm_u8 fr[64];
    mm_u8 rx[2048];
    mm_u32 crc;
    int n;
    if (boot(MM_FALSE, MM_TRUE) != 0) return 1;
    if (init_host(0x0103u) != 0) return 1;

    mkframe(fr, 42u, g_da_other, 13u);
    (void)send1(fr, 42u, 0u);
    n = peer_recv(rx);
    CHECK(n == 60 && memcmp(rx, fr, 42) == 0);
    for (n = 42; n < 60; ++n) {
        CHECK(rx[n] == 0u);
    }

    wr(1u, 0x0000u, 0x0003u);
    wr(0u, 0x0004u, 0xC006u);
    mkframe(fr, 60u, g_da_other, 14u);
    crc = crc32_ref(fr, 60u);
    fr[60] = (mm_u8)(crc & 0xFFu);
    fr[61] = (mm_u8)((crc >> 8) & 0xFFu);
    fr[62] = (mm_u8)((crc >> 16) & 0xFFu);
    fr[63] = (mm_u8)((crc >> 24) & 0xFFu);
    (void)send1(fr, 64u, 0u);
    n = peer_recv(rx);
    CHECK(n == 60 && memcmp(rx, fr, 60) == 0);
    CHECK((rd(0u, 0x0008u) & 0x800u) == 0u);
    fr[63] ^= 0x01u;
    (void)send1(fr, 64u, 0u);
    CHECK(peer_recv(rx) == 0);
    CHECK((rd(0u, 0x0008u) & 0x800u) != 0u);
    wr(0u, 0x0008u, 0x800u);

    wr(1u, 0x0000u, 0x0103u);
    mkframe(fr, 60u, g_da_other, 15u);
    wr(4u, 0xCE00u, 0x8000u);
    (void)send1(fr, 60u, 0u);
    CHECK(peer_recv(rx) == 0);
    wr(4u, 0xCE00u, 0u);
    wr(4u, 0xCC01u, 0x8000u);
    (void)send1(fr, 60u, 0u);
    CHECK(peer_recv(rx) == 0);
    wr(4u, 0xCC01u, 0u);
    (void)send1(fr, 60u, 0u);
    CHECK(peer_recv(rx) == 60);

    wr(3u, 0x08F9u, 0x4400u);
    (void)send1(fr, 60u, 0u);
    CHECK(peer_recv(rx) == 0);
    wr(3u, 0x08F9u, 0x0400u);
    wr(2u, 0x08F3u, 0x4000u);
    (void)send1(fr, 60u, 0u);
    CHECK(peer_recv(rx) == 0);
    CHECK(g_d->rx_nframes == 1u && g_d->rx_len[0] == 64u);
    wr(2u, 0x08F3u, 0u);
    (void)send1(fr, 60u, 0u);
    CHECK(peer_recv(rx) == 60);
    CHECK(g_footer_bad == 0 && g_echo_bad == 0);
    return 0;
}

static int test_rx_basic(void)
{
    mm_u8 fr[64];
    mm_u8 pad[60];
    mm_u8 rx[64];
    mm_u32 f;
    mm_u32 crc;
    if (boot(MM_FALSE, MM_TRUE) != 0) return 1;
    if (init_host(0x0103u) != 0) return 1;

    mkframe(fr, 60u, g_da_other, 20u);
    inject(fr, 60u);
    CHECK(rd(0u, 0x000Bu) == 0x3C01u);
    cs(0);
    f = chunk(H0, 0, rx);
    cs(1);
    CHECK(f == 0x20307F3Eu);
    CHECK(memcmp(rx, fr, 60) == 0);
    crc = crc32_ref(fr, 60u);
    CHECK(rx[60] == (crc & 0xFFu) && rx[61] == ((crc >> 8) & 0xFFu) &&
          rx[62] == ((crc >> 16) & 0xFFu) && rx[63] == ((crc >> 24) & 0xFFu));
    cs(0);
    f = chunk(H0, 0, rx);
    cs(1);
    CHECK(f == 0x2000003Fu);

    /* runt padded to 60 before the FCS */
    mkframe(fr, 42u, g_da_other, 21u);
    inject(fr, 42u);
    cs(0);
    f = chunk(H0, 0, rx);
    cs(1);
    CHECK(f == 0x20307F3Eu);
    memset(pad, 0, sizeof(pad));
    memcpy(pad, fr, 42);
    CHECK(memcmp(rx, pad, 60) == 0);
    crc = crc32_ref(pad, 60u);
    CHECK(rx[60] == (crc & 0xFFu) && rx[63] == ((crc >> 24) & 0xFFu));

    /* NORX keeps the data for the next chunk */
    mkframe(fr, 60u, g_da_other, 22u);
    inject(fr, 60u);
    cs(0);
    f = chunk(par(H0 | H_NORX), 0, rx);
    cs(1);
    CHECK(f == 0x2100003Eu);
    cs(0);
    f = chunk(H0, 0, rx);
    cs(1);
    CHECK(f == 0x20307F3Eu && memcmp(rx, fr, 60) == 0);
    CHECK(g_footer_bad == 0);
    return 0;
}

static int test_rx_packing(void)
{
    mm_u8 a[100];
    mm_u8 b[60];
    mm_u8 rx[64];
    mm_u32 f;
    if (boot(MM_FALSE, MM_TRUE) != 0) return 1;
    if (init_host(0x0103u) != 0) return 1;
    mkframe(a, 100u, g_da_other, 30u);
    mkframe(b, 60u, g_da_other, 31u);

    inject(a, 100u);
    inject(b, 60u);
    CHECK(rd(0u, 0x000Bu) == 0x3C03u);
    cs(0);
    f = chunk(H0, 0, rx);
    CHECK(F_DV(f) && F_SV(f) && F_SWO(f) == 0u && !F_EV(f) && F_RCA(f) == 2u);
    CHECK(memcmp(rx, a, 64) == 0);
    f = chunk(H0, 0, rx);
    CHECK(F_DV(f) && F_EV(f) && F_EBO(f) == 39u && F_SV(f) && F_SWO(f) == 10u);
    CHECK(F_RCA(f) == 1u && !F_FD(f));
    CHECK(memcmp(rx, a + 64, 36) == 0 && memcmp(rx + 40, b, 24) == 0);
    f = chunk(H0, 0, rx);
    CHECK(F_DV(f) && !F_SV(f) && F_EV(f) && F_EBO(f) == 39u && F_RCA(f) == 0u);
    CHECK(memcmp(rx, b + 24, 36) == 0);
    f = chunk(H0, 0, rx);
    CHECK(f == 0x2000003Fu);
    cs(1);

    wr(0u, 0x0004u, 0x9006u);
    inject(a, 100u);
    inject(b, 60u);
    CHECK(rd(0u, 0x000Bu) == 0x3C03u);
    cs(0);
    f = chunk(H0, 0, rx);
    CHECK(F_DV(f) && F_SV(f) && F_SWO(f) == 0u && !F_EV(f) && F_RCA(f) == 2u);
    f = chunk(H0, 0, rx);
    CHECK(F_DV(f) && !F_SV(f) && F_EV(f) && F_EBO(f) == 39u && F_RCA(f) == 1u);
    f = chunk(H0, 0, rx);
    CHECK(F_DV(f) && F_SV(f) && F_SWO(f) == 0u && F_EV(f) && F_EBO(f) == 63u && F_RCA(f) == 0u);
    CHECK(memcmp(rx, b, 60) == 0);
    cs(1);

    wr(0u, 0x0004u, 0xA006u);
    inject(a, 100u);
    inject(b, 60u);
    cs(0);
    f = chunk(H0, 0, rx);
    CHECK(F_DV(f) && F_SV(f) && F_SWO(f) == 0u && F_RCA(f) == 2u);
    f = chunk(H0, 0, rx);
    CHECK(F_DV(f) && !F_SV(f) && F_EV(f) && F_EBO(f) == 39u && F_RCA(f) == 1u);
    f = chunk(H0, 0, rx);
    CHECK(!F_DV(f) && F_RCA(f) == 1u);
    cs(1);
    cs(0);
    f = chunk(H0, 0, rx);
    cs(1);
    CHECK(F_DV(f) && F_SV(f) && F_SWO(f) == 0u && F_EV(f) && F_EBO(f) == 63u && F_RCA(f) == 0u);
    CHECK(memcmp(rx, b, 60) == 0);
    CHECK(g_footer_bad == 0);
    return 0;
}

static int test_rx_filters(void)
{
    static mm_u8 fr[1519];
    mm_u32 i;
    if (boot(MM_FALSE, MM_TRUE) != 0) return 1;
    if (init_host(0x00010103u) != 0) return 1;
    wr(1u, 0x0010u, 0xBF000001u);
    wr(1u, 0x0011u, 0x800060C0u);

    mkframe(fr, 60u, g_da_self, 40u);
    inject(fr, 60u);
    CHECK(g_d->rx_nframes == 1u);
    mkframe(fr, 60u, g_da_other, 41u);
    inject(fr, 60u);
    CHECK(g_d->rx_nframes == 1u && g_d->stats[0x52] == 1u);
    mkframe(fr, 60u, g_da_bc, 42u);
    inject(fr, 60u);
    CHECK(g_d->rx_nframes == 2u);
    wr(1u, 0x0000u, 0x00030103u);
    inject(fr, 60u);
    CHECK(g_d->rx_nframes == 2u && g_d->stats[0x52] == 2u);
    wr(1u, 0x0000u, 0x00050103u);
    inject(fr, 60u);
    CHECK(g_d->rx_nframes == 3u);
    mkframe(fr, 60u, g_da_mc, 43u);
    inject(fr, 60u);
    CHECK(g_d->rx_nframes == 3u && g_d->stats[0x52] == 3u);
    wr(1u, 0x0000u, 0x00010103u);
    inject(fr, 60u);
    CHECK(g_d->rx_nframes == 3u && g_d->stats[0x52] == 4u);
    wr(1u, 0x0023u, 0x0100u);
    wr(1u, 0x0022u, 0u);
    wr(1u, 0x0012u, 0u);
    wr(1u, 0x0013u, 0x80000100u);
    inject(fr, 60u);
    CHECK(g_d->rx_nframes == 4u);
    wr(1u, 0x0000u, 0x00000103u);
    mkframe(fr, 60u, g_da_other, 44u);
    inject(fr, 60u);
    CHECK(g_d->rx_nframes == 5u);
    CHECK(rd(1u, 0x0052u) == 4u);
    CHECK(rd(1u, 0x0052u) == 0u);
    CHECK(rd(1u, 0x0044u) == 2u);
    CHECK(rd(1u, 0x0045u) == 1u);
    CHECK(rd(1u, 0x0043u) == 5u);
    CHECK(rd(1u, 0x0046u) == 5u);

    /* 1519 bytes + FCS is too long */
    mkframe(fr, 1519u, g_da_other, 45u);
    inject(fr, 1519u);
    CHECK(g_d->rx_nframes == 5u);
    CHECK(rd(1u, 0x004Du) == 1u);
    CHECK(rd(1u, 0x004Du) == 0u);
    CHECK(g_d->stats[0x52] == 0u && g_d->stats[0x51] == 0u && g_d->stats[0x43] == 0u);

    /* RX buffer overflow at 8192 bytes */
    if (boot(MM_FALSE, MM_TRUE) != 0) return 1;
    if (init_host(0x0103u) != 0) return 1;
    mkframe(fr, 1518u, g_da_other, 50u);
    for (i = 0; i < 6u; ++i) {
        (void)mm_eth_backend_send_on(g_peer, fr, 1518u);
    }
    advance(2000u);
    advance(2000u);
    CHECK(g_d->rx_nframes == 5u && g_d->rx_bytes == 5u * 1522u);
    CHECK((rd(0u, 0x0008u) & 0x8u) != 0u);
    CHECK(rd(1u, 0x0051u) == 1u);
    CHECK(rd(1u, 0x004Bu) == 5u);

    /* RXEN = 0: dropped and not counted */
    wr(1u, 0x0000u, 0x0102u);
    mkframe(fr, 60u, g_da_other, 51u);
    inject(fr, 60u);
    CHECK(g_d->rx_nframes == 5u);
    CHECK(g_d->stats[0x43] == 0u && g_d->stats[0x52] == 0u && g_d->stats[0x51] == 0u);

    /* LCTL = 0 and HDD_CTRL = 1 drop frames without counting them */
    wr(1u, 0x0000u, 0x0103u);
    wr(0u, 0xFF00u, 0u);
    inject(fr, 60u);
    CHECK(g_d->rx_nframes == 5u && g_d->stats[0x43] == 0u);
    wr(0u, 0xFF00u, 0x1000u);
    wr(4u, 0xCC01u, 0x8000u);
    inject(fr, 60u);
    CHECK(g_d->rx_nframes == 5u && g_d->stats[0x43] == 0u);
    wr(4u, 0xCC01u, 0u);
    inject(fr, 60u);
    CHECK(g_d->rx_nframes == 6u && g_d->stats[0x43] == 1u);
    CHECK(g_echo_bad == 0);
    return 0;
}

static int test_errors(void)
{
    mm_u8 fr[100];
    mm_u8 rx[2048];
    mm_u32 i;
    mm_u32 f;
    mm_u32 h;
    if (boot(MM_FALSE, MM_TRUE) != 0) return 1;
    if (init_host(0x0103u) != 0) return 1;

    cs(0);
    (void)xw(0x80000001u);
    for (i = 0; i < 16u; ++i) {
        CHECK(xw(0u) == 0xC0000001u);
    }
    cs(1);
    CHECK((rd(0u, 0x0008u) & 0x30u) == 0x20u);
    wr(0u, 0x0008u, 0x20u);

    /* a CS rise mid-chunk after a header error is no LOFE */
    cs(0);
    (void)xw(0x80000001u);
    for (i = 0; i < 5u; ++i) {
        CHECK(xw(0u) == 0xC0000001u);
    }
    cs(1);
    CHECK((rd(0u, 0x0008u) & 0x30u) == 0x20u);
    wr(0u, 0x0008u, 0x20u);

    /* earlier units of the transaction stand */
    cs(0);
    (void)xw(chdr(1u, 0u, 1u, 0x0010u, 1u));
    (void)xw(0x0456u);
    (void)xw(0u);
    (void)xw(chdr(0u, 0u, 0u, 0x0000u, 1u) ^ 1u);
    CHECK(xw(0u) == 0xC0000001u);
    cs(1);
    CHECK(rd(1u, 0x0010u) == 0x0456u);
    CHECK((rd(0u, 0x0008u) & 0x30u) == 0x20u);
    wr(0u, 0x0008u, 0x20u);

    /* a header error drops the open TX frame */
    mkframe(fr, 100u, g_da_other, 59u);
    cs(0);
    (void)chunk(dhdr(H_DV | H_SV, 0u, 0u), fr, 0);
    CHECK(g_d->tx_open);
    (void)xw(H0 ^ 1u);
    cs(1);
    CHECK(!g_d->tx_open);
    CHECK(rd(0u, 0x000Bu) == 0x3C00u);
    CHECK(peer_recv(rx) == 0);
    CHECK((rd(0u, 0x0008u) & 0x30u) == 0x20u);
    wr(0u, 0x0008u, 0x20u);

    /* and terminates the RX frame being read */
    inject(fr, 100u);
    cs(0);
    f = chunk(H0, 0, rx);
    CHECK(F_DV(f) && F_SV(f) && !F_EV(f));
    (void)xw(H0 ^ 1u);
    cs(1);
    CHECK(g_d->rx_nframes == 0u && g_d->rx_terminate);
    CHECK(rd(0u, 0x000Bu) == 0x3C01u);
    CHECK((rd(0u, 0x0008u) & 0x30u) == 0x20u);
    wr(0u, 0x0008u, 0x20u);
    cs(0);
    f = chunk(H0, 0, rx);
    cs(1);
    CHECK(f == 0x2020C03Eu);
    CHECK(!g_d->rx_terminate);

    partial(H0, 10u);
    CHECK((rd(0u, 0x0008u) & 0x10u) != 0u);
    wr(0u, 0x0008u, 0x10u);
    partial(H0, 2u);
    CHECK((rd(0u, 0x0008u) & 0x10u) != 0u);
    wr(0u, 0x0008u, 0x10u);

    /* LOFE drops the open TX frame */
    cs(0);
    (void)chunk(dhdr(H_DV | H_SV, 0u, 0u), fr, 0);
    send_bytes(H0, 10u);
    cs(1);
    CHECK((rd(0u, 0x0008u) & 0x10u) != 0u);
    CHECK(!g_d->tx_open);
    CHECK(rd(0u, 0x000Bu) == 0x3C00u);
    CHECK(peer_recv(rx) == 0);
    wr(0u, 0x0008u, 0x10u);
    cs(0);
    (void)chunk(dhdr(H_DV | H_EV, 0u, 35u), fr, 0);
    cs(1);
    CHECK((rd(0u, 0x0008u) & 0x11u) == 0x1u);
    wr(0u, 0x0008u, 0x1u);
    CHECK(peer_recv(rx) == 0);

    h = chdr(1u, 0u, 0u, 0x000Cu, 1u);
    cs(0);
    (void)xw(h);
    (void)xw(0x0123u);
    cs(1);
    CHECK((rd(0u, 0x0008u) & 0x10u) != 0u);
    wr(0u, 0x0008u, 0x10u);
    CHECK(rd(0u, 0x000Cu) == 0x0123u);
    h = chdr(0u, 0u, 0u, 0x0000u, 1u);
    cs(0);
    (void)xw(h);
    (void)xw(0u);
    cs(1);
    CHECK((rd(0u, 0x0008u) & 0x10u) != 0u);
    wr(0u, 0x0008u, 0x10u);

    /* a frame cut after a committed chunk ends with the terminate footer */
    mkframe(fr, 100u, g_da_other, 60u);
    inject(fr, 100u);
    cs(0);
    f = chunk(H0, 0, rx);
    CHECK(F_DV(f) && F_SV(f) && !F_EV(f));
    send_bytes(H0, 10u);
    cs(1);
    CHECK((rd(0u, 0x0008u) & 0x10u) != 0u);
    wr(0u, 0x0008u, 0x10u);
    CHECK(g_d->rx_nframes == 0u && g_d->rx_terminate);
    CHECK(rd(0u, 0x000Bu) == 0x3C01u);
    cs(0);
    f = chunk(H0, 0, rx);
    cs(1);
    CHECK(f == 0x2020C03Eu);
    CHECK(!g_d->rx_terminate);
    cs(0);
    f = chunk(H0, 0, rx);
    cs(1);
    CHECK(f == 0x2000003Fu);

    /* CS rise inside the footer leaves the chunk staged */
    mkframe(fr, 60u, g_da_other, 61u);
    inject(fr, 60u);
    partial(H0, 66u);
    CHECK((rd(0u, 0x0008u) & 0x10u) != 0u);
    wr(0u, 0x0008u, 0x10u);
    CHECK(g_d->rx_nframes == 1u && !g_d->rx_terminate);
    cs(0);
    f = chunk(H0, 0, rx);
    cs(1);
    CHECK(f == 0x20307F3Eu && memcmp(rx, fr, 60) == 0);
    CHECK(g_footer_bad == 0 && g_echo_bad == 0);
    return 0;
}

static int test_irq(void)
{
    mm_u8 fr[64];
    mm_u8 rx[64];
    mm_u32 f = 0u;
    mm_u32 i;
    if (boot(MM_FALSE, MM_TRUE) != 0) return 1;
    CHECK(g_irq_level == 0);
    cs(0);
    (void)xw(H0);
    CHECK(g_irq_level == 1);
    for (i = 0; i < 16u; ++i) {
        (void)xw(0u);
    }
    cs(1);
    CHECK(g_irq_level == 1);
    wr(0u, 0x000Du, 0x3u);
    CHECK(g_irq_level == 0);
    wr(0u, 0x0008u, 0x40u);
    CHECK(g_irq_level == 1);

    wr(0u, 0x0004u, 0x8006u);
    cs(0);
    (void)chunk(H0, 0, 0);
    cs(1);
    wr(0u, 0x000Cu, 0x1FAFu);
    partial(H0, 6u);
    CHECK(g_irq_level == 0);
    wr(0u, 0x0008u, 0x10u);
    CHECK(g_irq_level == 1);

    wr(1u, 0x0000u, 0x0103u);
    wr(0u, 0xFF00u, 0x1000u);
    mkframe(fr, 64u, g_da_other, 70u);
    (void)mm_eth_backend_send_on(g_peer, fr, 60u);
    (void)mm_eth_backend_send_on(g_peer, fr, 60u);
    advance(2000u);
    CHECK(g_irq_level == 0);
    cs(0);
    f = chunk(H0, 0, rx);
    cs(1);
    CHECK(F_RCA(f) == 1u);
    CHECK(g_irq_level == 1);
    inject(fr, 60u);
    CHECK(g_irq_level == 1);
    cs(0);
    (void)chunk(H0, 0, rx);
    f = chunk(H0, 0, rx);
    cs(1);
    CHECK(F_RCA(f) == 0u);
    CHECK(g_irq_level == 1);
    inject(fr, 60u);
    CHECK(g_irq_level == 0);
    cs(0);
    f = chunk(H0, 0, rx);
    cs(1);
    CHECK(F_RCA(f) == 0u);

    /* credits coming back while recv = 1 give no edge */
    wr(1u, 0x0000u, 0x0101u);
    inject(fr, 60u);
    inject(fr, 60u);
    CHECK(g_irq_level == 0);
    cs(0);
    for (i = 0; i < 60u; ++i) {
        f = chunk(dhdr(H_NORX | H_DV | H_SV | H_EV, 0u, 59u), fr, 0);
    }
    cs(1);
    CHECK(F_TXC(f) == 0u && F_RCA(f) == 2u);
    CHECK(g_d->tx_stop && g_d->recv);
    CHECK(g_irq_level == 1);
    wr(1u, 0x0000u, 0x0103u);
    advance(64u);
    CHECK(t1s_free_credits(g_d) == 60u);
    CHECK(g_irq_level == 1);

    /* LOFE clears recv, so the frame still queued reasserts IRQ_N at the CS rise */
    wr(0u, 0x000Cu, 0x1FBFu);
    cs(0);
    f = chunk(H0, 0, rx);
    CHECK(F_RCA(f) == 1u && F_EV(f) == 1u);
    send_bytes(H0, 10u);
    cs(1);
    CHECK(!g_d->recv && g_d->rx_nframes == 1u);
    CHECK(g_irq_level == 0);
    CHECK((rd(0u, 0x0008u) & 0x10u) != 0u);
    CHECK(g_footer_bad == 0 && g_echo_bad == 0);
    return 0;
}

static int test_host_sequence(void)
{
    mm_u8 fr[64];
    mm_u8 rx[2048];
    mm_u32 v;
    mm_u32 f;
    int polls = 0;
    if (boot(MM_FALSE, MM_TRUE) != 0) return 1;
    CHECK(rd(0u, 0x0004u) == 0x6u);
    wr(0u, 0x0003u, 1u);
    CHECK(rd(0u, 0x0008u) == 0u);
    do {
        advance(100000u);
        polls++;
        v = rd(0u, 0x0008u);
    } while ((v & 0x40u) == 0u && polls < 100);
    CHECK(v == 0x40u && polls == 6);
    wr(0u, 0x0008u, v);
    CHECK(rd(0u, 0x0008u) == 0u);
    CHECK(g_irq_level == 1);
    CHECK(rd(0u, 0x0002u) == 0x5E3u);
    v = rd(0u, 0x0004u);
    wr(0u, 0x0004u, v | 0x100u);
    v = rd(0u, 0x000Cu);
    wr(0u, 0x000Cu, v & ~0x3Bu);
    CHECK(rd(0u, 0x000Cu) == 0x1F84u);
    CHECK(rd(0u, 0x0002u) == 0x5E3u);
    CHECK(rd(0u, 0xFF02u) == 0x180Fu);
    CHECK(rd(0u, 0xFF03u) == 0xF411u);
    wr(0u, 0xFF00u, 0x8000u);
    CHECK((rd(0u, 0xFF00u) & 0x8000u) == 0u);
    v = rd(0u, 0x0004u);
    wr(0u, 0x0004u, v | 0x8000u);
    CHECK(rd(0u, 0x0004u) == 0x8106u);
    CHECK(rd(0u, 0x000Bu) == 0x3C00u);
    cs(0);
    f = chunk(H0, 0, 0);
    cs(1);
    CHECK(f == 0x2000003Fu);

    CHECK(rd(12u, 0x1003u) == 0x00u);
    CHECK(rd(12u, 0x1002u) == 0x0001u);
    CHECK(rd(0u, 0x0001u) == 0x180FF411u);
    v = rd(0u, 0x0004u);
    wr(0u, 0x0004u, v | 0x400u);
    CHECK(rd(0u, 0x0004u) == 0x8506u);
    CHECK((g_d->warned & T1S_W_CPS) == 0u);
    CHECK(rd(1u, 0x0011u) == 0u && rd(1u, 0x0010u) == 0u);
    wr(1u, 0x0011u, 0u);
    wr(1u, 0x0010u, 0xBF000001u);
    wr(1u, 0x0011u, 0x800060C0u);
    v = rd(1u, 0x0000u);
    wr(1u, 0x0000u, v | 0x00010100u);

    v = rd(1u, 0x0000u);
    wr(1u, 0x0000u, v | 0x3u);
    CHECK(rd(1u, 0x0000u) == 0x00010103u);
    mkframe(fr, 60u, g_da_self, 80u);
    (void)send1(fr, 60u, 0u);
    CHECK(peer_recv(rx) == 0);
    wr(0u, 0xFF00u, 0x1000u);
    CHECK(peer_recv(rx) == 60 && memcmp(rx, fr, 60) == 0);
    CHECK(g_footer_bad == 0 && g_echo_bad == 0);
    return 0;
}

static int test_cli(void)
{
    struct mm_t1s_macphy_cfg c;
    mm_u32 w;
    CHECK(test_mm_t1s_macphy_parse_spec("SPI1:cs=PB0:irq=PB1:rst=PB2:mac=60:c0:bf:00:00:01", &c));
    CHECK(c.bus == 1 && c.cs_valid && c.cs_bank == 1 && c.cs_pin == 0);
    CHECK(c.irq_valid && c.irq_bank == 1 && c.irq_pin == 1 && c.rst_valid && c.rst_pin == 2);
    CHECK(c.has_mac && c.mac[0] == 0x60u && c.mac[1] == 0xC0u && c.mac[2] == 0xBFu);
    CHECK(c.mac[3] == 0u && c.mac[4] == 0u && c.mac[5] == 0x01u && c.net == MM_ETH_BACKEND_NONE);
    CHECK(test_mm_t1s_macphy_parse_spec("SPI2:mac=60-c0-bf-12-34-56:hub=seg", &c));
    CHECK(c.bus == 2 && !c.cs_valid && !c.irq_valid);
    CHECK(c.mac[3] == 0x12u && c.mac[4] == 0x34u && c.mac[5] == 0x56u);
    CHECK(c.net == MM_ETH_BACKEND_HUB && strcmp(c.net_spec, "seg") == 0);
    w = g_t1s_warnings;
    CHECK(test_mm_t1s_macphy_parse_spec("SPI1:mac=02:00:00:00:00:01", &c));
    CHECK(g_t1s_warnings == w + 1u);
    w = g_t1s_warnings;
    CHECK(test_mm_t1s_macphy_parse_spec("SPI1:mac=60:C0:BF:00:00:02", &c));
    CHECK(g_t1s_warnings == w);
    CHECK(!test_mm_t1s_macphy_parse_spec("SPI1:foo=1", &c));
    CHECK(!test_mm_t1s_macphy_parse_spec("SPI1:hub=a:hub=b", &c));
    CHECK(!test_mm_t1s_macphy_parse_spec("SPI1:hub=a:tap=t0", &c));
    CHECK(!test_mm_t1s_macphy_parse_spec("SPI1:mac=60:c0:bf", &c));
    CHECK(!test_mm_t1s_macphy_parse_spec("SPI0", &c));
    CHECK(!test_mm_t1s_macphy_parse_spec("UART1", &c));
    CHECK(!test_mm_t1s_macphy_parse_spec("SPI1:cs=PB16", &c));
    CHECK(!test_mm_t1s_macphy_parse_spec("SPI1:hub=", &c));
#ifdef M33MU_HAS_VDE
    CHECK(test_mm_t1s_macphy_parse_spec("SPI1:vde=/tmp/t1s.ctl", &c));
    CHECK(c.net == MM_ETH_BACKEND_VDE && strcmp(c.net_spec, "/tmp/t1s.ctl") == 0);
#else
    CHECK(!test_mm_t1s_macphy_parse_spec("SPI1:vde=/tmp/t1s.ctl", &c));
#endif
    CHECK(test_mm_t1s_macphy_parse_spec("SPI1:tap=t1stap1", &c));
    CHECK(c.net == MM_ETH_BACKEND_TAP && strcmp(c.net_spec, "t1stap1") == 0);

    if (setup(MM_TRUE, MM_FALSE) != 0) return 1;
    w = g_t1s_warnings;
    CHECK(test_mm_t1s_macphy_validate_pins());
    CHECK(g_t1s_warnings == w);
    mm_gpio_set_external_input_writer(0, 0);
    CHECK(!test_mm_t1s_macphy_validate_pins());
    mm_gpio_set_external_input_writer(fake_writer, 0);
    mm_signal_set_analog_source(fake_analog, 0);
    CHECK(!test_mm_t1s_macphy_validate_pins());
    mm_signal_set_analog_source(0, 0);
    CHECK(test_mm_t1s_macphy_validate_pins());

    if (setup(MM_FALSE, MM_FALSE) != 0) return 1;
    w = g_t1s_warnings;
    CHECK(test_mm_t1s_macphy_validate_pins());
    CHECK(g_t1s_warnings == w + 1u);
    g_t1s[0].cs_bank = 9;
    CHECK(!test_mm_t1s_macphy_validate_pins());
    g_t1s[0].cs_bank = 0;
    CHECK(test_mm_t1s_macphy_validate_pins());
    g_t1s[0].irq_pin = 16;
    CHECK(!test_mm_t1s_macphy_validate_pins());
    g_t1s[0].irq_pin = IRQ_PIN;
    g_t1s[0].rst_valid = MM_TRUE;
    g_t1s[0].rst_bank = 9;
    CHECK(!test_mm_t1s_macphy_validate_pins());
    g_t1s[0].rst_valid = MM_FALSE;

    /* MACID holds octets 3-5; octets 0-2 are always the onsemi OUI */
    CHECK(test_mm_t1s_macphy_parse_spec("SPI2:mac=60:c0:bf:12:34:56", &c));
    CHECK(test_mm_t1s_macphy_register_cfg(&c));
    CHECK(test_mm_t1s_macphy_parse_spec("SPI3:mac=02:00:00:12:34:56", &c));
    CHECK(test_mm_t1s_macphy_register_cfg(&c));
    CHECK(test_mm_t1s_macphy_count() == 3u);
    for (w = 1u; w < 3u; ++w) {
        CHECK(t1s_reg_read(&g_t1s[w], 12u, 0x1003u) == 0x12u);
        CHECK(t1s_reg_read(&g_t1s[w], 12u, 0x1002u) == 0x3456u);
        CHECK(g_t1s[w].mac[0] == 0x60u && g_t1s[w].mac[1] == 0xC0u && g_t1s[w].mac[2] == 0xBFu);
    }
    return 0;
}

static int test_registers(void)
{
    mm_u8 fr[64];
    mm_u8 rx[2048];
    if (boot(MM_FALSE, MM_TRUE) != 0) return 1;
    wr(0u, 0x0004u, 0x8006u);
    wr(0u, 0x0008u, 0x40u);
    CHECK(rd(0u, 0xFF01u) == 0x0809u);
    wr(0u, 0xFF00u, 0x1000u);
    advance(64u);
    CHECK(rd(12u, 0x0011u) == 0u);
    CHECK((rd(0u, 0x0008u) & 0x80u) == 0u);
    wr(0u, 0xFF00u, 0u);
    advance(64u);
    CHECK(rd(12u, 0x0011u) == 0u);
    wr(12u, 0x0010u, 0x7Cu);
    wr(0u, 0xFF00u, 0x1000u);
    CHECK(rd(0u, 0xFF01u) == 0x082Du);
    CHECK((rd(0u, 0x0008u) & 0x80u) == 0u);
    advance(64u);
    CHECK((rd(0u, 0x0008u) & 0x80u) != 0u);
    CHECK(rd(12u, 0x0011u) == 0x1u);
    CHECK(rd(12u, 0x0011u) == 0u);
    CHECK((rd(0u, 0x0008u) & 0x80u) == 0u);

    wr(4u, 0xCA02u, 0x0800u);
    wr(4u, 0xCA01u, 0x8000u);
    CHECK(rd(4u, 0xCA03u) == 0x8000u);
    advance(64u);
    CHECK(rd(12u, 0x0011u) == 0x2u);
    wr(4u, 0xCA02u, 0x08FFu);
    CHECK(rd(4u, 0xCA03u) == 0u);
    advance(64u);
    CHECK(rd(12u, 0x0011u) == 0x2u);

    wr(0u, 0xFF00u, 0x1200u);
    CHECK(rd(0u, 0xFF00u) == 0x1000u);
    CHECK(rd(0u, 0xFF01u) == 0x0809u);
    advance(64u);
    CHECK(rd(0u, 0xFF01u) == 0x082Du);
    CHECK(rd(12u, 0x0011u) == 0x1u);
    advance(64u);
    CHECK(rd(12u, 0x0011u) == 0x1u);

    wr(4u, 0xCA02u, 0x0305u);
    wr(4u, 0x8001u, 0x0001u);
    wr(0u, 0xFF00u, 0x5000u);
    CHECK(rd(3u, 0x08F9u) == 0x0401u);
    wr(0u, 0xFF00u, 0x8000u);
    CHECK(rd(0u, 0xFF00u) == 0u);
    CHECK(rd(3u, 0x08F9u) == 0x0400u);
    CHECK(rd(4u, 0xCA02u) == 0x08FFu);
    CHECK(rd(4u, 0x8001u) == 0x00C1u);
    CHECK(rd(12u, 0x0010u) == 0x7Fu);
    CHECK(rd(0u, 0x0004u) == 0x8006u);
    CHECK((rd(0u, 0x0008u) & 0x40u) == 0u);

    g_d->status0 |= 0x13u;
    wr(0u, 0x0008u, 0x10u);
    CHECK((rd(0u, 0x0008u) & 0x1Fu) == 0x03u);
    wr(0u, 0x0008u, 0x3u);
    CHECK((rd(0u, 0x0008u) & 0x1Fu) == 0u);

    wr(0u, 0xFF00u, 0x1000u);
    wr(1u, 0x0000u, 0x0103u);
    mkframe(fr, 60u, g_da_bc, 90u);
    (void)send1(fr, 60u, 0u);
    CHECK(peer_recv(rx) == 60);
    CHECK(rd(1u, 0x0032u) == 1u);
    CHECK(rd(1u, 0x0032u) == 0u);
    CHECK(rd(1u, 0x0033u) == 1u);
    CHECK(rd(1u, 0x0034u) == 0u);
    CHECK(rd(1u, 0x0035u) == 1u);
    CHECK(rd(1u, 0x0030u) == 64u);
    CHECK(rd(1u, 0x0031u) == 0u);
    CHECK(rd(1u, 0x0030u) == 0u);
    g_d->octets_tx = 0x123400000010ull;
    CHECK(rd(1u, 0x0030u) == 0x10u);
    CHECK(rd(1u, 0x0031u) == 0x1234u);
    CHECK(rd(1u, 0x0031u) == 0u);
    CHECK(rd(1u, 0x0030u) == 0u);

    (void)send1(fr, 60u, 0u);
    CHECK(g_d->stats[0x32] == 1u && g_d->octets_tx == 64u);
    inject(fr, 60u);
    CHECK(g_d->stats[0x43] == 1u && g_d->octets_rx == 64u);
    wr(1u, 0x0000u, 0x0101u);
    CHECK(g_d->stats[0x32] == 0u && g_d->octets_tx == 0u && g_d->stats[0x43] == 1u);
    wr(1u, 0x0000u, 0x0100u);
    CHECK(g_d->stats[0x43] == 0u && g_d->octets_rx == 0u);
    CHECK(g_footer_bad == 0 && g_echo_bad == 0);
    return 0;
}

int main(void)
{
    int rc = 0;
    rc |= test_parity();
    rc |= test_control();
    rc |= test_boot_and_resetc();
    rc |= test_soft_reset();
    rc |= test_tx_open_rx_irq_and_reset();
    rc |= test_rst_pin();
    rc |= test_mcu_reset();
    rc |= test_timebase();
    rc |= test_sync0();
    rc |= test_tx_basic();
    rc |= test_txpe();
    rc |= test_txboe_hold();
    rc |= test_txcthresh();
    rc |= test_tx_fcs();
    rc |= test_rx_basic();
    rc |= test_rx_packing();
    rc |= test_rx_filters();
    rc |= test_errors();
    rc |= test_irq();
    rc |= test_host_sequence();
    rc |= test_cli();
    rc |= test_registers();
    test_mm_t1s_macphy_shutdown_all();
    mm_spi_bus_clear();
    if (g_peer != 0) {
        mm_eth_backend_close(g_peer);
        g_peer = 0;
    }
    if (rc == 0) {
        printf("t1s_macphy_test: OK\n");
    }
    return rc;
}
