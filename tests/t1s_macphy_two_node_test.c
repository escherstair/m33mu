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

#define HZ       100000000ull
#define BOOT     530000ull
#define CPS      64u
#define HUB_NAME "t1s-two-node"

#define H_DV     (1u << 21)
#define H_SV     (1u << 20)
#define H_EV     (1u << 14)
#define H0       0x80000000u

#define F_SYNC(f) (((f) >> 29) & 1u)
#define F_DV(f)   (((f) >> 21) & 1u)
#define F_SV(f)   (((f) >> 20) & 1u)
#define F_SWO(f)  (((f) >> 16) & 0xFu)
#define F_EV(f)   (((f) >> 14) & 1u)
#define F_EBO(f)  (((f) >> 8) & 0x3Fu)

#define CHECK(c) do { \
        if (!(c)) { \
            printf("t1s_macphy_two_node_test:%d: CHECK(%s) failed\n", __LINE__, #c); \
            return 1; \
        } \
    } while (0)

static const mm_u8 g_mac_a[6] = { 0x60u, 0xC0u, 0xBFu, 0x00u, 0x00u, 0x01u };
static const mm_u8 g_mac_b[6] = { 0x60u, 0xC0u, 0xBFu, 0x00u, 0x00u, 0x02u };
static const mm_u8 g_mac_c[6] = { 0x60u, 0xC0u, 0xBFu, 0x00u, 0x00u, 0x03u };
static const mm_u8 g_mac_bc[6] = { 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu };

static const int g_node_bus[2] = { 1, 2 };
static const int g_node_cs[2] = { 4, 7 };

static mm_u32 g_odr;
static mm_u64 g_now;
static int g_node;
static int g_echo_bad;
static int g_footer_bad;
static struct mm_eth_backend *g_peer;

static mm_u32 fake_read(void *opaque, int bank)
{
    (void)opaque;
    return (bank == 0) ? g_odr : 0u;
}

static mm_u32 fake_moder(void *opaque, int bank)
{
    (void)opaque;
    return (bank == 0) ? ((1u << (4 * 2)) | (1u << (7 * 2))) : 0u;
}

static mm_u32 par(mm_u32 w)
{
    mm_u32 v = w & ~1u;
    int n = 0;
    while (v != 0u) {
        n += (int)(v & 1u);
        v >>= 1;
    }
    return ((n % 2) == 0) ? ((w & ~1u) | 1u) : (w & ~1u);
}

static void cs(int level)
{
    mm_u32 bit = 1u << g_node_cs[g_node];
    if (level) {
        g_odr |= bit;
    } else {
        g_odr &= ~bit;
    }
    mm_spi_bus_poll_all();
}

static void advance(mm_u64 cycles)
{
    g_now += cycles;
    test_mm_t1s_macphy_poll_all(g_now, HZ);
}

static mm_u32 xw(mm_u32 w)
{
    mm_u32 r = 0u;
    int i;
    for (i = 0; i < 4; ++i) {
        r = (r << 8) | mm_spi_bus_xfer(g_node_bus[g_node],
                                       (mm_u8)((w >> (24 - 8 * i)) & 0xFFu));
    }
    return r;
}

static mm_u32 chunk(mm_u32 hdr, const mm_u8 *tx, mm_u8 *rx)
{
    mm_u32 j;
    mm_u32 f = 0u;
    for (j = 0; j < CPS + 4u; ++j) {
        mm_u8 o;
        mm_u8 in;
        if (j < 4u) {
            o = (mm_u8)((hdr >> (24u - 8u * j)) & 0xFFu);
        } else {
            o = (tx != 0) ? tx[j - 4u] : 0u;
        }
        in = mm_spi_bus_xfer(g_node_bus[g_node], o);
        if (j < CPS) {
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

static mm_u32 chdr(mm_u32 wnr, mm_u32 mms, mm_u32 addr)
{
    return par((wnr << 29) | (mms << 24) | (addr << 8));
}

static mm_u32 rd(mm_u32 mms, mm_u32 addr)
{
    mm_u32 h = chdr(0u, mms, addr);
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

static void wr(mm_u32 mms, mm_u32 addr, mm_u32 v)
{
    mm_u32 h = chdr(1u, mms, addr);
    cs(0);
    (void)xw(h);
    if (xw(v) != h) {
        g_echo_bad++;
    }
    if (xw(0u) != v) {
        g_echo_bad++;
    }
    cs(1);
}

static void mkframe(mm_u8 *f, const mm_u8 *da, const mm_u8 *sa, mm_u32 seed)
{
    mm_u32 i;
    for (i = 0; i < 60u; ++i) {
        f[i] = (mm_u8)((seed * 31u + i * 7u) & 0xFFu);
    }
    memcpy(f, da, 6);
    memcpy(f + 6, sa, 6);
}

static void send_frame(const mm_u8 *frame)
{
    mm_u8 tx[CPS];
    memset(tx, 0, sizeof(tx));
    memcpy(tx, frame, 60);
    cs(0);
    (void)chunk(par(0x80000000u | H_DV | H_SV | H_EV | (59u << 8)), tx, 0);
    cs(1);
}

static int drain_peer(void)
{
    mm_u8 buf[2048];
    int n = 0;
    while (mm_eth_backend_recv_on(g_peer, buf, sizeof(buf)) > 0) {
        n++;
    }
    return n;
}

static int init_node(int node, const mm_u8 *mac)
{
    mm_u32 f;
    g_node = node;
    wr(0u, 0x0008u, 0x40u);
    wr(0u, 0x0004u, 0x8006u);
    cs(0);
    f = chunk(H0, 0, 0);
    cs(1);
    CHECK(F_SYNC(f) == 1u);
    wr(1u, 0x0000u, 0x00010103u);
    wr(1u, 0x0010u, ((mm_u32)mac[2] << 24) | ((mm_u32)mac[3] << 16) |
                    ((mm_u32)mac[4] << 8) | mac[5]);
    wr(1u, 0x0011u, 0x80000000u | ((mm_u32)mac[0] << 8) | mac[1]);
    wr(0u, 0xFF00u, 0x1000u);
    CHECK(g_echo_bad == 0);
    return 0;
}

static int setup(void)
{
    struct mm_t1s_macphy_cfg cfg;
    int i;
    g_odr = 0xFFFFu;
    g_now = 0u;
    g_echo_bad = 0;
    mm_spi_bus_clear();
    mm_gpio_bank_set_reader(fake_read, 0);
    mm_gpio_bank_set_moder_reader(fake_moder, 0);
    for (i = 0; i < 2; ++i) {
        memset(&cfg, 0, sizeof(cfg));
        cfg.bus = g_node_bus[i];
        cfg.cs_valid = MM_TRUE;
        cfg.cs_bank = 0;
        cfg.cs_pin = g_node_cs[i];
        cfg.has_mac = MM_TRUE;
        memcpy(cfg.mac, (i == 0) ? g_mac_a : g_mac_b, 6);
        cfg.net = MM_ETH_BACKEND_HUB;
        strcpy(cfg.net_spec, HUB_NAME);
        CHECK(test_mm_t1s_macphy_register_cfg(&cfg));
    }
    CHECK(test_mm_t1s_macphy_count() == 2u);
    g_peer = mm_eth_backend_open(MM_ETH_BACKEND_HUB, HUB_NAME);
    CHECK(g_peer != 0);
    test_mm_t1s_macphy_reset_all(MM_TRUE);
    test_mm_t1s_macphy_poll_all(0u, HZ);
    advance(BOOT);
    if (init_node(0, g_mac_a) != 0) return 1;
    if (init_node(1, g_mac_b) != 0) return 1;
    advance(2000u);
    return 0;
}

static int run(void)
{
    struct mm_t1s *a = &g_t1s[0];
    struct mm_t1s *b = &g_t1s[1];
    mm_u8 fr[60];
    mm_u8 rx[CPS];
    mm_u32 f;

    if (setup() != 0) return 1;

    mkframe(fr, g_mac_b, g_mac_a, 1u);
    g_node = 0;
    send_frame(fr);
    advance(2000u);
    CHECK(drain_peer() == 1);
    CHECK(b->rx_nframes == 1u);
    CHECK(a->rx_nframes == 0u);
    g_node = 1;
    cs(0);
    f = chunk(H0, 0, rx);
    cs(1);
    CHECK(F_DV(f) == 1u && F_SV(f) == 1u && F_SWO(f) == 0u);
    CHECK(F_EV(f) == 1u && F_EBO(f) == 63u);
    CHECK(memcmp(rx, fr, 60) == 0);
    CHECK(b->rx_nframes == 0u);

    mkframe(fr, g_mac_c, g_mac_a, 2u);
    g_node = 0;
    send_frame(fr);
    advance(2000u);
    CHECK(drain_peer() == 1);
    CHECK(b->rx_nframes == 0u);
    g_node = 1;
    CHECK(rd(1u, 0x0052u) == 1u);

    mkframe(fr, g_mac_bc, g_mac_a, 3u);
    g_node = 0;
    send_frame(fr);
    advance(2000u);
    CHECK(drain_peer() == 1);
    CHECK(b->rx_nframes == 1u);
    CHECK(a->rx_nframes == 0u);
    g_node = 1;
    cs(0);
    f = chunk(H0, 0, rx);
    cs(1);
    CHECK(F_DV(f) == 1u && F_EV(f) == 1u && memcmp(rx, fr, 60) == 0);
    g_node = 0;
    CHECK(rd(1u, 0x0032u) == 3u);

    g_node = 0;
    wr(0u, 0xFF00u, 0x5000u);
    mkframe(fr, g_mac_bc, g_mac_a, 4u);
    send_frame(fr);
    advance(2000u);
    CHECK(drain_peer() == 0);
    CHECK(b->rx_nframes == 0u);
    CHECK(a->rx_nframes == 1u);
    cs(0);
    f = chunk(H0, 0, rx);
    cs(1);
    CHECK(F_DV(f) == 1u && F_SV(f) == 1u && F_EV(f) == 1u && F_EBO(f) == 63u);
    CHECK(memcmp(rx, fr, 60) == 0);
    CHECK(g_echo_bad == 0);
    CHECK(g_footer_bad == 0);
    return 0;
}

int main(void)
{
    int rc = run();
    test_mm_t1s_macphy_shutdown_all();
    if (g_peer != 0) {
        mm_eth_backend_close(g_peer);
    }
    mm_spi_bus_clear();
    if (rc == 0) {
        printf("t1s_macphy_two_node_test: OK\n");
    }
    return rc;
}
