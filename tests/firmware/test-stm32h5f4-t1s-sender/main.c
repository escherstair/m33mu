/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */

/* Two TC6 hosts on one vde_switch, each with --t1s:SPI1:cs=PB0:irq=PB1:vde=...
 * The default build sends frames to the echo node and checks the replies;
 * -DT1S_ROLE_ECHO builds the echo node, which returns unicast frames to it. */

#include <stdint.h>
#include "signal_test.h"

#define POLL_MAX     200000u
#define IRQ_WAIT_MAX 20000000u
#define DRAIN_MAX    1024u

#define RCC_AHB1ENR          REG32(RCC_BASE + 0x88u)
#define RCC_AHB1ENR_GPDMA1EN (1u << 0)
#define RCC_APB2ENR          REG32(RCC_BASE + 0xA4u)
#define RCC_APB2ENR_SPI1EN   (1u << 12)

#define DEMCR         REG32(0xE000EDFCu)
#define DEMCR_TRCENA  (1u << 24)
#define DWT_CTRL      REG32(0xE0001000u)
#define DWT_CYCCNT    REG32(0xE0001004u)

#define SPI1_BASE     0x40013000u
#define SPI_CR1       REG32(SPI1_BASE + 0x00u)
#define SPI_CR2       REG32(SPI1_BASE + 0x04u)
#define SPI_CFG1      REG32(SPI1_BASE + 0x08u)
#define SPI_CFG2      REG32(SPI1_BASE + 0x0Cu)
#define SPI_SR        REG32(SPI1_BASE + 0x14u)
#define SPI_IFCR      REG32(SPI1_BASE + 0x18u)
#define SPI_TXDR_ADDR (SPI1_BASE + 0x20u)
#define SPI_RXDR_ADDR (SPI1_BASE + 0x30u)

#define CR1_SPE      (1u << 0)
#define CR1_CSTART   (1u << 9)
#define CFG1_RXDMAEN (1u << 14)
#define CFG1_TXDMAEN (1u << 15)
#define CFG2_MASTER  (1u << 22)
#define SR_EOT       (1u << 3)
#define IFCR_EOTC    (1u << 3)
#define IFCR_TXTFC   (1u << 4)

#define GPDMA1_BASE  0x50020000u   /* secure alias: channels 0 and 1 are secure */
#define DMA_SECCFGR  REG32(GPDMA1_BASE + 0x00u)
#define DMA_PRIVCFGR REG32(GPDMA1_BASE + 0x04u)
#define DMA_CH(c, off) REG32(GPDMA1_BASE + 0x50u + 0x80u * (c) + (off))
#define CFCR(c)      DMA_CH(c, 0x0Cu)
#define CSR(c)       DMA_CH(c, 0x10u)
#define CCR(c)       DMA_CH(c, 0x14u)
#define CTR1(c)      DMA_CH(c, 0x40u)
#define CTR2(c)      DMA_CH(c, 0x44u)
#define CBR1(c)      DMA_CH(c, 0x48u)
#define CSAR(c)      DMA_CH(c, 0x4Cu)
#define CDAR(c)      DMA_CH(c, 0x50u)
#define CLLR(c)      DMA_CH(c, 0x7Cu)
#define CH_RX        0u
#define CH_TX        1u

#define CCR_EN       (1u << 0)
#define SR_TCF       (1u << 8)
#define SR_ERRORS    (0x7u << 10)
#define SR_ALL       0x7F00u

#define TR1_RX       ((1u << 19) | (1u << 31))   /* DINC, DSEC */
#define TR1_TX       ((1u << 3) | (1u << 15))    /* SINC, SSEC */
#define REQ_SPI1_RX  6u
#define REQ_SPI1_TX  7u

#define CS_PIN       0
#define IRQ_PIN      1

#define TC6_DNC      (1u << 31)
#define TC6_NORX     (1u << 29)
#define TC6_WNR      (1u << 29)
#define TC6_DV       (1u << 21)
#define TC6_SV       (1u << 20)
#define TC6_EV       (1u << 14)
#define TC6_EBO(x)   ((uint32_t)(x) << 8)

#define FTR_SYNC     (1u << 29)
#define FTR_RCA(f)   (((f) >> 24) & 0x1Fu)
#define FTR_DV       (1u << 21)
#define FTR_SV       (1u << 20)
#define FTR_SWO(f)   (((f) >> 16) & 0xFu)
#define FTR_FD       (1u << 15)
#define FTR_EV       (1u << 14)
#define FTR_EBO(f)   (((f) >> 8) & 0x3Fu)
#define FTR_TXC(f)   (((f) >> 1) & 0x1Fu)

#define MMS_STD      0u
#define MMS_MAC      1u
#define MMS_VS       12u

#define REG_IDVER       0x0000u
#define REG_RESET       0x0003u
#define REG_CONFIG0     0x0004u
#define REG_STATUS0     0x0008u
#define REG_BUFSTS      0x000Bu
#define REG_IMSK0       0x000Cu
#define REG_CONTROL     0xFF00u
#define REG_MCONTROL0   0x0000u
#define REG_MADDRFILT0L 0x0010u
#define REG_MADDRFILT0H 0x0011u
#define REG_FRAMESTXOK  0x0032u
#define REG_FRAMESRXOK  0x0043u
#define REG_RXDROPPED   0x0052u
#define REG_MACID0      0x1002u
#define REG_MACID1      0x1003u

#define ST0_TXPE     (1u << 0)
#define ST0_TXBOE    (1u << 1)
#define ST0_TXBUE    (1u << 2)
#define ST0_RXBOE    (1u << 3)
#define ST0_LOFE     (1u << 4)
#define ST0_HDRE     (1u << 5)
#define ST0_RESETC   (1u << 6)
#define ST0_ERRORS   (ST0_TXPE | ST0_TXBOE | ST0_TXBUE | ST0_RXBOE | ST0_LOFE | ST0_HDRE)
#define CFG0_SYNC    (1u << 15)
#define CFG0_ZARFE   (1u << 12)
#define CFG0_CPS     0x7u
#define CTL_LCTL     (1u << 12)
#define MCTL_RXEN    (1u << 0)
#define MCTL_TXEN    (1u << 1)
#define MCTL_RESET   0x00010100u   /* ADRF | FCSA */
#define FILT_EN      (1u << 31)

#define CPS          64u
#define CHUNK        (4u + CPS)
#define MAX_CHUNKS   4u
#define MAX_FRAME    (MAX_CHUNKS * CPS)
#define XFER_MAX     (MAX_CHUNKS * CHUNK)
#define RXF_MAX      (MAX_FRAME + CPS)

#define MS_CYCLES    (SIGNAL_CPU_HZ / 1000u)
#define POLL_CYCLES  MS_CYCLES
#define RETRY_CYCLES (20u * MS_CYCLES)
#define MAX_TRIES    250u
#define NFRAMES      5u

#define ADDR(p) ((uint32_t)(uintptr_t)(p))

static const uint8_t g_echo_mac[6] = { 0x60u, 0xC0u, 0xBFu, 0x00u, 0x00u, 0x02u };

static volatile uint8_t g_tx[XFER_MAX];
static volatile uint8_t g_rx[XFER_MAX];
static uint8_t g_rxf[RXF_MAX];
static uint32_t g_rxf_len;
static uint32_t g_rxf_open;
static uint8_t g_mac[6];
static volatile uint32_t g_irq;

static void handle_frame(uint32_t len);

void EXTI1_Handler(void)
{
    EXTI_FPR1 = 1u << IRQ_PIN;
    g_irq++;
}

static void cs_low(void)
{
    GPIO_ODR(GPIOB_BASE) &= ~(1u << CS_PIN);
}

static void cs_high(void)
{
    GPIO_ODR(GPIOB_BASE) |= 1u << CS_PIN;
}

static void wait_reg(volatile uint32_t *reg, uint32_t mask, uint32_t value)
{
    uint32_t n;

    for (n = 0; (*reg & mask) != value; ++n) {
        if (n > POLL_MAX) test_fail();
    }
}

static void wait_irq(void)
{
    uint32_t n;

    for (n = 0; g_irq == 0u; ++n) {
        if (n > IRQ_WAIT_MAX) test_fail();
    }
    g_irq = 0u;
}

/* IRQ_N falling edge or a timeout, whichever comes first. */
static void wait_irq_or(uint32_t cycles)
{
    uint32_t t0 = DWT_CYCCNT;

    while (g_irq == 0u && (uint32_t)(DWT_CYCCNT - t0) < cycles) {
    }
    g_irq = 0u;
}

static void dma_start(uint32_t c, uint32_t tr1, uint32_t req, uint32_t sar, uint32_t dar, uint32_t bytes)
{
    CTR1(c) = tr1;
    CTR2(c) = req;
    CLLR(c) = 0u;
    CBR1(c) = bytes;
    CSAR(c) = sar;
    CDAR(c) = dar;
    CFCR(c) = SR_ALL;
    CCR(c) = CCR_EN;
}

static void spi_txrx_dma(uint32_t len)
{
    SPI_CFG2 = CFG2_MASTER;
    SPI_CFG1 &= ~(CFG1_TXDMAEN | CFG1_RXDMAEN);
    dma_start(CH_RX, TR1_RX, REQ_SPI1_RX, SPI_RXDR_ADDR, ADDR(g_rx), len);
    SPI_CFG1 |= CFG1_RXDMAEN;
    dma_start(CH_TX, TR1_TX, REQ_SPI1_TX, ADDR(g_tx), SPI_TXDR_ADDR, len);
    SPI_CFG1 |= CFG1_TXDMAEN;
    SPI_CR2 = len;
    SPI_CR1 = CR1_SPE;
    SPI_CR1 = CR1_SPE | CR1_CSTART;
    wait_reg(&SPI_SR, SR_EOT, SR_EOT);
    wait_reg(&CSR(CH_RX), SR_TCF, SR_TCF);
    if (((CSR(CH_RX) | CSR(CH_TX)) & SR_ERRORS) != 0u) test_fail();
    SPI_IFCR = IFCR_EOTC | IFCR_TXTFC;
    SPI_CR1 = 0u;
    SPI_CFG1 &= ~(CFG1_TXDMAEN | CFG1_RXDMAEN);
}

static void tc6_xfer(uint32_t len)
{
    cs_low();
    spi_txrx_dma(len);
    cs_high();
}

static uint32_t tc6_parity(uint32_t w)
{
    uint32_t v = w >> 1;
    uint32_t ones = 0u;

    while (v != 0u) {
        ones += v & 1u;
        v >>= 1;
    }
    return (w & ~1u) | (((ones & 1u) == 0u) ? 1u : 0u);
}

static void put_be32(uint32_t off, uint32_t v)
{
    g_tx[off] = (uint8_t)(v >> 24);
    g_tx[off + 1u] = (uint8_t)(v >> 16);
    g_tx[off + 2u] = (uint8_t)(v >> 8);
    g_tx[off + 3u] = (uint8_t)v;
}

static uint32_t get_be32(uint32_t off)
{
    return ((uint32_t)g_rx[off] << 24) | ((uint32_t)g_rx[off + 1u] << 16) |
           ((uint32_t)g_rx[off + 2u] << 8) | (uint32_t)g_rx[off + 3u];
}

static void clear_tx(uint32_t len)
{
    uint32_t i;

    for (i = 0; i < len; ++i) {
        g_tx[i] = 0u;
    }
}

static uint32_t ctl_hdr(uint32_t wnr, uint32_t mms, uint32_t addr, uint32_t count)
{
    return tc6_parity((wnr != 0u ? TC6_WNR : 0u) | ((mms & 0xFu) << 24) | ((addr & 0xFFFFu) << 8) |
                      (((count - 1u) & 0x7Fu) << 1));
}

static void tc6_read_n(uint32_t mms, uint32_t addr, uint32_t count, uint32_t *out)
{
    uint32_t hdr = ctl_hdr(0u, mms, addr, count);
    uint32_t len = 4u * (count + 2u);
    uint32_t i;

    clear_tx(len);
    put_be32(0u, hdr);
    tc6_xfer(len);
    if (get_be32(4u) != hdr) test_fail();
    for (i = 0; i < count; ++i) {
        out[i] = get_be32(8u + 4u * i);
    }
}

static uint32_t tc6_read(uint32_t mms, uint32_t addr)
{
    uint32_t v;

    tc6_read_n(mms, addr, 1u, &v);
    return v;
}

static void tc6_write(uint32_t mms, uint32_t addr, uint32_t value)
{
    uint32_t hdr = ctl_hdr(1u, mms, addr, 1u);

    clear_tx(12u);
    put_be32(0u, hdr);
    put_be32(4u, value);
    tc6_xfer(12u);
    if (get_be32(4u) != hdr || get_be32(8u) != value) test_fail();
}

static uint32_t footer(uint32_t chunk)
{
    uint32_t f = get_be32(chunk * CHUNK + CPS);

    if (tc6_parity(f) != f) test_fail();
    if ((f & FTR_SYNC) == 0u) test_fail();
    return f;
}

static uint8_t bitrev8(uint32_t v)
{
    uint32_t r = 0u;
    uint32_t i;

    for (i = 0; i < 8u; ++i) {
        r = (r << 1) | ((v >> i) & 1u);
    }
    return (uint8_t)r;
}

static int mac_equal(const uint8_t *a, const uint8_t *b)
{
    uint32_t i;

    for (i = 0; i < 6u; ++i) {
        if (a[i] != b[i]) return 0;
    }
    return 1;
}

static void board_init(void)
{
    crt_init();
    DEMCR |= DEMCR_TRCENA;
    DWT_CYCCNT = 0u;
    DWT_CTRL |= 1u;
    RCC_AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
    RCC_AHB1ENR |= RCC_AHB1ENR_GPDMA1EN;
    RCC_APB2ENR |= RCC_APB2ENR_SPI1EN;
    (void)RCC_AHB1ENR;
    cs_high();
    gpio_set_output(GPIOB_BASE, CS_PIN);
    gpio_set_input(GPIOB_BASE, IRQ_PIN);
    DMA_SECCFGR |= 0x3u;
    DMA_PRIVCFGR |= 0x3u;
    EXTI_FPR1 = 1u << IRQ_PIN;
    exti_enable(IRQ_PIN, 1, 0, 1);
}

static void tc6_reset(void)
{
    g_irq = 0u;
    tc6_write(MMS_STD, REG_RESET, 1u);
    wait_irq();
    if ((tc6_read(MMS_STD, REG_STATUS0) & ST0_RESETC) == 0u) test_fail();
    tc6_write(MMS_STD, REG_STATUS0, ST0_RESETC);
}

/* OUI from PHYID, octets 3-5 from MACID1/MACID0 (set by mac=). */
static void tc6_mac_setup(void)
{
    uint32_t phyid = tc6_read(MMS_STD, 0x0001u);
    uint32_t oui = phyid >> 10;
    uint32_t macid0;
    uint32_t macid1;
    uint32_t filt_h;
    uint32_t filt_l;

    tc6_write(MMS_STD, REG_IMSK0, tc6_read(MMS_STD, REG_IMSK0) & ~(ST0_TXPE | ST0_RXBOE | ST0_LOFE | ST0_HDRE));
    macid1 = tc6_read(MMS_VS, REG_MACID1);
    macid0 = tc6_read(MMS_VS, REG_MACID0);
    g_mac[0] = bitrev8((oui >> 16) & 0x3Fu);
    g_mac[1] = bitrev8((oui >> 8) & 0xFFu);
    g_mac[2] = bitrev8(oui & 0xFFu);
    g_mac[3] = (uint8_t)(macid1 & 0xFFu);
    g_mac[4] = (uint8_t)((macid0 >> 8) & 0xFFu);
    g_mac[5] = (uint8_t)(macid0 & 0xFFu);
    if (g_mac[0] != 0x60u || g_mac[1] != 0xC0u || g_mac[2] != 0xBFu) test_fail();

    filt_h = ((uint32_t)g_mac[0] << 8) | g_mac[1];
    filt_l = ((uint32_t)g_mac[2] << 24) | ((uint32_t)g_mac[3] << 16) |
             ((uint32_t)g_mac[4] << 8) | g_mac[5];
    tc6_write(MMS_MAC, REG_MADDRFILT0H, 0u);
    tc6_write(MMS_MAC, REG_MADDRFILT0L, filt_l);
    tc6_write(MMS_MAC, REG_MADDRFILT0H, filt_h | FILT_EN);
}

/* No CONTROL.LOOP: frames go to the backend. ZARFE keeps one frame start per chunk. */
static void tc6_bring_up(void)
{
    uint32_t cfg;
    uint32_t mctl;
    uint32_t f;

    tc6_write(MMS_STD, REG_CONTROL, CTL_LCTL);
    cfg = tc6_read(MMS_STD, REG_CONFIG0);
    if ((cfg & CFG0_CPS) != 6u) test_fail();
    tc6_write(MMS_STD, REG_CONFIG0, cfg | CFG0_SYNC | CFG0_ZARFE);

    clear_tx(CHUNK);
    put_be32(0u, tc6_parity(TC6_DNC));
    tc6_xfer(CHUNK);
    f = footer(0u);
    if (FTR_TXC(f) != 31u) test_fail();

    mctl = tc6_read(MMS_MAC, REG_MCONTROL0);
    if (mctl != MCTL_RESET) test_fail();
    tc6_write(MMS_MAC, REG_MCONTROL0, mctl | MCTL_TXEN | MCTL_RXEN);
}

static void wait_tx_credits(uint32_t n)
{
    uint32_t t;

    for (t = 0; ((tc6_read(MMS_STD, REG_BUFSTS) >> 8) & 0xFFu) < n; ++t) {
        if (t > POLL_MAX) test_fail();
    }
}

/* One frame, FCS appended by the MAC; NORX keeps RX data staged. */
static void tx_frame(const uint8_t *p, uint32_t len)
{
    uint32_t nch = (len + CPS - 1u) / CPS;
    uint32_t hdr;
    uint32_t c;
    uint32_t i;

    if (len == 0u || len > MAX_FRAME) test_fail();
    wait_tx_credits(nch);
    clear_tx(nch * CHUNK);
    for (c = 0; c < nch; ++c) {
        hdr = TC6_DNC | TC6_NORX | TC6_DV;
        if (c == 0u) hdr |= TC6_SV;
        if (c == nch - 1u) hdr |= TC6_EV | TC6_EBO((len - 1u) % CPS);
        put_be32(c * CHUNK, tc6_parity(hdr));
        for (i = 0; i < CPS && c * CPS + i < len; ++i) {
            g_tx[c * CHUNK + 4u + i] = p[c * CPS + i];
        }
    }
    tc6_xfer(nch * CHUNK);
    for (c = 0; c < nch; ++c) {
        if ((footer(c) & FTR_DV) != 0u) test_fail();
    }
}

/* One RX chunk; a completed frame (FCS included) goes to handle_frame(). */
static uint32_t rx_chunk(void)
{
    uint32_t f;
    uint32_t n;
    uint32_t i;

    clear_tx(CHUNK);
    put_be32(0u, tc6_parity(TC6_DNC));
    tc6_xfer(CHUNK);
    f = footer(0u);
    if ((f & FTR_DV) == 0u) return f;
    if ((f & FTR_FD) != 0u) test_fail();
    if ((f & FTR_SV) != 0u) {
        if (g_rxf_open != 0u || FTR_SWO(f) != 0u) test_fail();
        g_rxf_open = 1u;
        g_rxf_len = 0u;
    } else if (g_rxf_open == 0u) {
        test_fail();
    }
    n = ((f & FTR_EV) != 0u) ? FTR_EBO(f) + 1u : CPS;
    if (g_rxf_len + n > RXF_MAX) test_fail();
    for (i = 0; i < n; ++i) {
        g_rxf[g_rxf_len + i] = g_rx[i];
    }
    g_rxf_len += n;
    if ((f & FTR_EV) != 0u) {
        g_rxf_open = 0u;
        handle_frame(g_rxf_len);
    }
    return f;
}

/* Until RCA = 0, so the next frame asserts IRQ_N again. */
static void rx_drain(void)
{
    uint32_t n;

    for (n = 0; FTR_RCA(rx_chunk()) != 0u || g_rxf_open != 0u; ++n) {
        if (n > DRAIN_MAX) test_fail();
    }
}

#ifdef T1S_ROLE_ECHO

static void handle_frame(uint32_t len)
{
    uint32_t n = len - 4u;
    uint32_t i;
    uint8_t t;

    if (len < 18u || n > MAX_FRAME || !mac_equal(g_rxf, g_mac)) return;
    for (i = 0; i < 6u; ++i) {
        t = g_rxf[i];
        g_rxf[i] = g_rxf[6u + i];
        g_rxf[6u + i] = t;
    }
    tx_frame(g_rxf, n);
}

void Reset_Handler(void)
{
    board_init();
    tc6_reset();
    tc6_mac_setup();
    if (!mac_equal(g_mac, g_echo_mac)) test_fail();
    tc6_bring_up();
    for (;;) {
        wait_irq_or(POLL_CYCLES);
        rx_drain();
    }
}

#else

static uint8_t g_frame[MAX_FRAME];
static uint32_t g_seq;
static uint32_t g_done;
static uint32_t g_sent;
static uint32_t g_received;

/* 60, 97, 134, 171 and 208 bytes: one to four chunks each way. */
static uint32_t frame_len(uint32_t seq)
{
    return 60u + 37u * seq;
}

static uint8_t payload_byte(uint32_t seq, uint32_t i)
{
    return (uint8_t)(i * 13u + seq * 29u + 5u);
}

static uint32_t crc32_eth(const uint8_t *p, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    uint32_t i;
    uint32_t b;

    for (i = 0; i < len; ++i) {
        crc ^= p[i];
        for (b = 0; b < 8u; ++b) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

static void build_frame(uint32_t seq)
{
    uint32_t i;

    for (i = 0; i < 6u; ++i) {
        g_frame[i] = g_echo_mac[i];
        g_frame[6u + i] = g_mac[i];
    }
    g_frame[12] = 0x88u;
    g_frame[13] = 0xB5u;
    g_frame[14] = (uint8_t)seq;
    for (i = 15u; i < frame_len(seq); ++i) {
        g_frame[i] = payload_byte(seq, i);
    }
}

/* Frame seq with DA and SA swapped and its FCS appended. */
static int is_reply(uint32_t seq, uint32_t len)
{
    uint32_t n = frame_len(seq);
    uint32_t crc;
    uint32_t i;

    if (len != n + 4u) return 0;
    if (!mac_equal(g_rxf, g_mac) || !mac_equal(g_rxf + 6, g_echo_mac)) return 0;
    if (g_rxf[12] != 0x88u || g_rxf[13] != 0xB5u || g_rxf[14] != (uint8_t)seq) return 0;
    for (i = 15u; i < n; ++i) {
        if (g_rxf[i] != payload_byte(seq, i)) return 0;
    }
    crc = crc32_eth(g_rxf, n);
    for (i = 0; i < 4u; ++i) {
        if (g_rxf[n + i] != (uint8_t)(crc >> (8u * i))) return 0;
    }
    return 1;
}

/* Late replies to retried frames are accepted and ignored. */
static void handle_frame(uint32_t len)
{
    uint32_t seq = (len > 14u) ? g_rxf[14] : 0xFFu;

    g_received++;
    if (seq > g_seq || !is_reply(seq, len)) test_fail();
    if (seq == g_seq && g_done == seq) g_done = seq + 1u;
}

/* The echo may not be listening yet: resend every RETRY_CYCLES. */
static void send_and_wait(uint32_t seq)
{
    uint32_t tries;
    uint32_t t0;

    g_seq = seq;
    build_frame(seq);
    for (tries = 0; g_done == seq; ++tries) {
        if (tries >= MAX_TRIES) test_fail();
        tx_frame(g_frame, frame_len(seq));
        g_sent++;
        t0 = DWT_CYCCNT;
        while (g_done == seq && (uint32_t)(DWT_CYCCNT - t0) < RETRY_CYCLES) {
            wait_irq_or(POLL_CYCLES);
            rx_drain();
        }
    }
}

static void check_counters(void)
{
    uint32_t txok;
    uint32_t rxok;

    rx_drain();
    txok = tc6_read(MMS_MAC, REG_FRAMESTXOK);
    rxok = tc6_read(MMS_MAC, REG_FRAMESRXOK);
    if (txok != g_sent) test_fail();
    if (rxok < g_received || rxok > g_sent) test_fail();
    if (g_sent == NFRAMES && rxok != NFRAMES) test_fail();
    if (tc6_read(MMS_MAC, REG_RXDROPPED) != 0u) test_fail();
    if ((tc6_read(MMS_STD, REG_STATUS0) & ST0_ERRORS) != 0u) test_fail();
}

void Reset_Handler(void)
{
    uint32_t seq;

    board_init();
    tc6_reset();
    tc6_mac_setup();
    if (mac_equal(g_mac, g_echo_mac)) test_fail();
    tc6_bring_up();
    for (seq = 0; seq < NFRAMES; ++seq) {
        send_and_wait(seq);
    }
    check_counters();
    test_pass();
}

#endif
