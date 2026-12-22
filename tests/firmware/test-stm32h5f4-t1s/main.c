/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */

/* A minimal TC6 host against --t1s:SPI1:cs=PB0:irq=PB1 over SPI1 full-duplex
 * GPDMA (channel 0 RX, channel 1 TX): reset, registers, MAC filter and two
 * frames looped back by CONTROL.LOOP. */

#include <stdint.h>
#include "signal_test.h"

#define POLL_MAX     200000u
#define IRQ_WAIT_MAX 20000000u
#define SETTLE_LOOPS 20000u

#define RCC_AHB1ENR          REG32(RCC_BASE + 0x88u)
#define RCC_AHB1ENR_GPDMA1EN (1u << 0)
#define RCC_APB2ENR          REG32(RCC_BASE + 0xA4u)
#define RCC_APB2ENR_SPI1EN   (1u << 12)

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

/* Byte beats; the SPI stays non-secure, SRAM is secure. */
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
#define CFG0_CPS     0x7u
#define CTL_LOOP     (1u << 14)
#define CTL_LCTL     (1u << 12)
#define MCTL_RXEN    (1u << 0)
#define MCTL_TXEN    (1u << 1)
#define MCTL_RESET   0x00010100u   /* ADRF | FCSA */
#define FILT_EN      (1u << 31)

#define CPS          64u
#define CHUNK        (4u + CPS)
#define FRAME_LEN    100u
#define RX_LEN       (FRAME_LEN + 4u)
#define XFER_MAX     (2u * CHUNK)

#define ADDR(p) ((uint32_t)(uintptr_t)(p))

static volatile uint8_t g_tx[XFER_MAX];
static volatile uint8_t g_rx[XFER_MAX];
static uint8_t g_frame[FRAME_LEN];
static uint8_t g_mac[6];
static volatile uint32_t g_irq;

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

/* HAL_SPI_TransmitReceive_DMA order, completion polled. */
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

/* Odd parity over the word: bit 0 set when bits 31:1 hold an even number of ones. */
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

static uint8_t bitrev8(uint32_t v)
{
    uint32_t r = 0u;
    uint32_t i;

    for (i = 0; i < 8u; ++i) {
        r = (r << 1) | ((v >> i) & 1u);
    }
    return (uint8_t)r;
}

static void board_init(void)
{
    crt_init();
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

/* The boot delay after the soft reset covers the EXTI arming done before it. */
static void test_reset(void)
{
    g_irq = 0u;
    tc6_write(MMS_STD, REG_RESET, 1u);
    wait_irq();
    if ((tc6_read(MMS_STD, REG_STATUS0) & ST0_RESETC) == 0u) test_fail();
    tc6_write(MMS_STD, REG_STATUS0, ST0_RESETC);
    if ((tc6_read(MMS_STD, REG_STATUS0) & ST0_RESETC) != 0u) test_fail();
}

static void test_ids_and_mac(void)
{
    uint32_t id[3];
    uint32_t oui;
    uint32_t macid0;
    uint32_t macid1;
    uint32_t imsk;
    uint32_t filt_h;
    uint32_t filt_l;

    tc6_read_n(MMS_STD, REG_IDVER, 3u, id);
    if (id[0] != 0x00000011u || id[1] != 0x180FF411u || id[2] != 0x000005E3u) test_fail();
    if (tc6_read(MMS_STD, REG_BUFSTS) != 0x00003C00u) test_fail();

    imsk = tc6_read(MMS_STD, REG_IMSK0);
    if (imsk != 0x00001FBFu) test_fail();
    tc6_write(MMS_STD, REG_IMSK0, imsk & ~(ST0_TXPE | ST0_RXBOE | ST0_LOFE | ST0_HDRE));

    macid1 = tc6_read(MMS_VS, REG_MACID1);
    macid0 = tc6_read(MMS_VS, REG_MACID0);
    if (macid0 == 0u && macid1 == 0u) test_fail();
    oui = id[1] >> 10;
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
    if (tc6_read(MMS_MAC, REG_MADDRFILT0H) != (filt_h | FILT_EN)) test_fail();
}

static void test_bring_up(void)
{
    uint32_t cfg;
    uint32_t mctl;
    uint32_t f;

    tc6_write(MMS_STD, REG_CONTROL, CTL_LCTL | CTL_LOOP);
    cfg = tc6_read(MMS_STD, REG_CONFIG0);
    if ((cfg & CFG0_CPS) != 6u) test_fail();
    tc6_write(MMS_STD, REG_CONFIG0, cfg | CFG0_SYNC);

    clear_tx(CHUNK);
    put_be32(0u, tc6_parity(TC6_DNC));
    tc6_xfer(CHUNK);
    f = footer(0u);
    if ((f & FTR_DV) != 0u || FTR_TXC(f) != 31u) test_fail();

    mctl = tc6_read(MMS_MAC, REG_MCONTROL0);
    if (mctl != MCTL_RESET) test_fail();
    tc6_write(MMS_MAC, REG_MCONTROL0, mctl | MCTL_TXEN | MCTL_RXEN);
}

static void build_frame(const uint8_t *da)
{
    static const uint8_t sa[6] = { 0x02u, 0x00u, 0x00u, 0x00u, 0x00u, 0x02u };
    uint32_t i;

    for (i = 0; i < 6u; ++i) {
        g_frame[i] = da[i];
        g_frame[6u + i] = sa[i];
    }
    g_frame[12] = 0x88u;
    g_frame[13] = 0xB5u;
    for (i = 14u; i < FRAME_LEN; ++i) {
        g_frame[i] = (uint8_t)(i * 7u + 3u);
    }
}

/* FRAME_LEN bytes in two chunks of one transaction; NORX keeps RX data staged. */
static void send_frame(void)
{
    uint32_t i;

    clear_tx(2u * CHUNK);
    put_be32(0u, tc6_parity(TC6_DNC | TC6_NORX | TC6_DV | TC6_SV));
    put_be32(CHUNK, tc6_parity(TC6_DNC | TC6_NORX | TC6_DV | TC6_EV | TC6_EBO(FRAME_LEN - CPS - 1u)));
    for (i = 0; i < CPS; ++i) {
        g_tx[4u + i] = g_frame[i];
    }
    for (i = CPS; i < FRAME_LEN; ++i) {
        g_tx[CHUNK + 4u + (i - CPS)] = g_frame[i];
    }
    tc6_xfer(2u * CHUNK);
    if ((footer(0u) & FTR_DV) != 0u || (footer(1u) & FTR_DV) != 0u) test_fail();
}

static void test_loopback_own_mac(void)
{
    uint32_t f0;
    uint32_t f1;
    uint32_t crc;
    uint32_t i;

    build_frame(g_mac);
    g_irq = 0u;
    send_frame();
    wait_irq();

    clear_tx(2u * CHUNK);
    put_be32(0u, tc6_parity(TC6_DNC));
    put_be32(CHUNK, tc6_parity(TC6_DNC));
    tc6_xfer(2u * CHUNK);
    f0 = footer(0u);
    f1 = footer(1u);
    if ((f0 & (FTR_DV | FTR_SV | FTR_EV | FTR_FD)) != (FTR_DV | FTR_SV)) test_fail();
    if (FTR_SWO(f0) != 0u || FTR_RCA(f0) != 1u) test_fail();
    if ((f1 & (FTR_DV | FTR_SV | FTR_EV | FTR_FD)) != (FTR_DV | FTR_EV)) test_fail();
    if (FTR_EBO(f1) != RX_LEN - CPS - 1u || FTR_RCA(f1) != 0u) test_fail();

    for (i = 0; i < CPS; ++i) {
        if (g_rx[i] != g_frame[i]) test_fail();
    }
    for (i = CPS; i < FRAME_LEN; ++i) {
        if (g_rx[CHUNK + (i - CPS)] != g_frame[i]) test_fail();
    }
    crc = crc32_eth(g_frame, FRAME_LEN);
    for (i = 0; i < 4u; ++i) {
        if (g_rx[CHUNK + (FRAME_LEN - CPS) + i] != (uint8_t)(crc >> (8u * i))) test_fail();
    }
}

static void test_filtered_and_counters(void)
{
    uint8_t other[6];
    uint32_t i;

    for (i = 0; i < 6u; ++i) {
        other[i] = g_mac[i];
    }
    other[5] ^= 0x5Au;
    build_frame(other);
    send_frame();
    for (i = 0; i < SETTLE_LOOPS; ++i) {
        __asm volatile("nop");
    }

    if (tc6_read(MMS_MAC, REG_RXDROPPED) != 1u) test_fail();
    if (tc6_read(MMS_MAC, REG_FRAMESTXOK) != 2u) test_fail();
    if (tc6_read(MMS_MAC, REG_FRAMESRXOK) != 1u) test_fail();
    if (tc6_read(MMS_MAC, REG_RXDROPPED) != 0u) test_fail();
    if (tc6_read(MMS_MAC, REG_FRAMESTXOK) != 0u) test_fail();
    if (tc6_read(MMS_MAC, REG_FRAMESRXOK) != 0u) test_fail();
    if ((tc6_read(MMS_STD, REG_STATUS0) & ST0_ERRORS) != 0u) test_fail();
}

void Reset_Handler(void)
{
    board_init();
    test_reset();
    test_ids_and_mac();
    test_bring_up();
    test_loopback_own_mac();
    test_filtered_and_counters();
    test_pass();
}
