/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */

/* TC6 through the real H5 SPI1, GPDMA and GPIO: CS on PB0 or hardware NSS, IRQ_N on PB1. */

#include <stdio.h>
#include <string.h>
#include "m33mu/cpu_db.h"
#include "m33mu/memmap.h"
#include "m33mu/mmio.h"
#include "m33mu/nvic.h"
#include "m33mu/spi_bus.h"
#include "m33mu/target.h"
#include "m33mu/target_hal.h"
#include "m33mu/t1s_macphy.h"
#include "stm32_gpdma.h"
#include "stm32h563/stm32h563_mmio.h"
#include "stm32h533/stm32h533_mmio.h"
#include "stm32h5f4/stm32h5f4_mmio.h"

#define SPI1      0x40013000u
#define SPI_CR1   0x00u
#define SPI_CR2   0x04u
#define SPI_CFG1  0x08u
#define SPI_CFG2  0x0Cu
#define SPI_SR    0x14u
#define SPI_IFCR  0x18u
#define SPI_TXDR  0x20u
#define SPI_RXDR  0x30u

#define SPE       (1u << 0)
#define CSTART    (1u << 9)
#define RXDMAEN   (1u << 14)
#define TXDMAEN   (1u << 15)
#define MASTER    (1u << 22)
#define SSOE      (1u << 29)
#define SR_EOT    (1u << 3)
#define EOTC      (1u << 3)
#define TXTFC     (1u << 4)

#define SPI1_RX   6u
#define SPI1_TX   7u

#define GP1      0x40020000u
#define CH(c, r) (STM32_GPDMA_CH_BASE + STM32_GPDMA_CH_STRIDE * (c) + (r))
#define SINC     (1u << 3)
#define DINC     (1u << 19)
#define EN       STM32_GPDMA_CxCR_EN
#define TCF      STM32_GPDMA_CxSR_TCF
#define FCR_ALL  0x7F00u

#define RCC_AHB2ENR 0x44020C8Cu
#define GPIOBEN     (1u << 1)
#define GPIOB       0x42020400u
#define GPIO_MODER  0x00u
#define GPIO_IDR    0x10u
#define GPIO_ODR    0x14u

#define CPU_HZ      64000000u
#define MS_CYCLES   (CPU_HZ / 1000u)

#define TC6_DNC     (1u << 31)
#define TC6_WNR     (1u << 29)
#define FTR_EXST    (1u << 31)
#define FTR_SYNC    (1u << 29)
#define FTR_DV      (1u << 21)
#define REG_STATUS0 0x0008u
#define REG_CONFIG0 0x0004u
#define ST0_LOFE    (1u << 4)
#define ST0_RESETC  (1u << 6)
#define CFG0_SYNC   (1u << 15)
#define CHUNK       68u

#define RAM_SIZE 0x10000u

#define CHECK(c) do { if (!(c)) { printf("  line %d: %s\n", __LINE__, #c); goto out; } } while (0)

struct part {
    const char *name;
    void (*mmio_reset)(void);
    mm_bool (*register_mmio)(struct mmio_bus *bus);
    void (*gpdma_set_nvic)(struct mm_nvic *nvic);
};

static const struct part g_parts[] = {
    { "stm32h5f4", mm_stm32h5f4_mmio_reset, mm_stm32h5f4_register_mmio, mm_stm32h5f4_gpdma_set_nvic },
    { "stm32h563", mm_stm32h563_mmio_reset, mm_stm32h563_register_mmio, mm_stm32h563_gpdma_set_nvic },
    { "stm32h533", mm_stm32h533_mmio_reset, mm_stm32h533_register_mmio, mm_stm32h533_gpdma_set_nvic },
};

static struct mm_target_cfg g_cfg;
static struct mm_memmap g_map;
static struct mmio_region g_regions[512];
static mm_u8 g_ram[RAM_SIZE];
static struct mm_nvic g_nvic;
static mm_u32 g_base;
static mm_u32 g_rx;
static mm_u32 g_tx;
static mm_bool g_hw_nss;
static mm_u64 g_now;

static void wr(mm_u32 addr, mm_u32 v)
{
    (void)mmio_bus_write(&g_map.mmio, addr, 4, v);
}

static mm_u32 rd(mm_u32 addr)
{
    mm_u32 v = 0xDEADBEEFu;
    if (!mmio_bus_read(&g_map.mmio, addr, 4, &v)) return 0xDEADBEEFu;
    return v;
}

static mm_u32 tc6_parity(mm_u32 w)
{
    mm_u32 v = w >> 1;
    mm_u32 ones = 0u;
    while (v != 0u) {
        ones += v & 1u;
        v >>= 1;
    }
    return (w & ~1u) | (((ones & 1u) == 0u) ? 1u : 0u);
}

static mm_bool odd_parity(mm_u32 w)
{
    mm_u32 ones = 0u;
    while (w != 0u) {
        ones += w & 1u;
        w >>= 1;
    }
    return (ones & 1u) != 0u ? MM_TRUE : MM_FALSE;
}

static mm_u32 ctl_hdr(mm_bool wnr, mm_u32 mms, mm_u32 addr, mm_u32 count)
{
    return tc6_parity((wnr ? TC6_WNR : 0u) | ((mms & 0xFu) << 24) | ((addr & 0xFFFFu) << 8) |
                      (((count - 1u) & 0x7Fu) << 1));
}

static void put_be32(mm_u8 *buf, mm_u32 word, mm_u32 v)
{
    buf[word * 4u] = (mm_u8)(v >> 24);
    buf[word * 4u + 1u] = (mm_u8)(v >> 16);
    buf[word * 4u + 2u] = (mm_u8)(v >> 8);
    buf[word * 4u + 3u] = (mm_u8)v;
}

static mm_u32 rx_word(mm_u32 word)
{
    mm_u32 o = g_rx - g_base + word * 4u;
    return ((mm_u32)g_ram[o] << 24) | ((mm_u32)g_ram[o + 1u] << 16) |
           ((mm_u32)g_ram[o + 2u] << 8) | (mm_u32)g_ram[o + 3u];
}

static void advance_ms(mm_u32 ms)
{
    mm_u32 i;
    for (i = 0; i < ms; ++i) {
        g_now += MS_CYCLES;
        mm_t1s_macphy_poll_all(g_now, CPU_HZ);
    }
}

static void cs_set(mm_u32 level)
{
    mm_u32 odr = rd(GPIOB + GPIO_ODR);
    wr(GPIOB + GPIO_ODR, level != 0u ? (odr | 1u) : (odr & ~1u));
}

static mm_u32 irq_level(void)
{
    return (rd(GPIOB + GPIO_IDR) >> 1) & 1u;
}

static void dma_prog(mm_u32 c, mm_u32 tr1, mm_u32 line, mm_u32 sar, mm_u32 bytes, mm_u32 dar)
{
    wr(GP1 + CH(c, STM32_GPDMA_CxFCR), FCR_ALL);
    wr(GP1 + CH(c, STM32_GPDMA_CxLBAR), g_base & 0xFFFF0000u);
    wr(GP1 + CH(c, STM32_GPDMA_CxTR1), tr1);
    wr(GP1 + CH(c, STM32_GPDMA_CxTR2), line);
    wr(GP1 + CH(c, STM32_GPDMA_CxBR1), bytes);
    wr(GP1 + CH(c, STM32_GPDMA_CxSAR), sar);
    wr(GP1 + CH(c, STM32_GPDMA_CxDAR), dar);
    wr(GP1 + CH(c, STM32_GPDMA_CxLLR), 0u);
    wr(GP1 + CH(c, STM32_GPDMA_CxCR), EN);
}

/* HAL_SPI_TransmitReceive_DMA order; SPE off at the end, which is `end` under hardware NSS. */
static int spi_txrx(const mm_u8 *out, mm_u32 len)
{
    mm_u32 i;
    mm_bool ok;
    for (i = 0; i < len; ++i) {
        g_ram[g_tx - g_base + i] = out[i];
        g_ram[g_rx - g_base + i] = 0xEEu;
    }
    wr(SPI1 + SPI_CFG2, MASTER | (g_hw_nss ? SSOE : 0u));
    wr(SPI1 + SPI_CFG1, 0u);
    dma_prog(0, DINC, SPI1_RX, SPI1 + SPI_RXDR, len, g_rx);
    wr(SPI1 + SPI_CFG1, RXDMAEN);
    dma_prog(1, SINC, SPI1_TX, g_tx, len, SPI1 + SPI_TXDR);
    wr(SPI1 + SPI_CR2, len);
    wr(SPI1 + SPI_CFG1, RXDMAEN | TXDMAEN);
    wr(SPI1 + SPI_CR1, SPE);
    wr(SPI1 + SPI_CR1, SPE | CSTART);
    ok = ((rd(SPI1 + SPI_SR) & SR_EOT) != 0u &&
          (rd(GP1 + CH(0, STM32_GPDMA_CxSR)) & TCF) != 0u) ? MM_TRUE : MM_FALSE;
    wr(SPI1 + SPI_IFCR, EOTC | TXTFC);
    wr(SPI1 + SPI_CR1, 0u);
    wr(SPI1 + SPI_CFG1, 0u);
    return ok ? 0 : 1;
}

static int transact(const mm_u8 *out, mm_u32 len)
{
    int rc;
    if (!g_hw_nss) cs_set(0u);
    rc = spi_txrx(out, len);
    if (!g_hw_nss) cs_set(1u);
    return rc;
}

static int ctl_read_n(mm_u32 mms, mm_u32 addr, mm_u32 n, mm_u32 *vals)
{
    mm_u8 out[64];
    mm_u32 hdr = ctl_hdr(MM_FALSE, mms, addr, n);
    mm_u32 i;
    memset(out, 0, sizeof(out));
    put_be32(out, 0u, hdr);
    if (transact(out, 4u * (n + 2u))) return 1;
    if (rx_word(1u) != hdr) return 1;
    for (i = 0; i < n; ++i) {
        vals[i] = rx_word(2u + i);
    }
    return 0;
}

static int ctl_read(mm_u32 mms, mm_u32 addr, mm_u32 *val)
{
    return ctl_read_n(mms, addr, 1u, val);
}

static int ctl_write(mm_u32 mms, mm_u32 addr, mm_u32 val)
{
    mm_u8 out[12];
    mm_u32 hdr = ctl_hdr(MM_TRUE, mms, addr, 1u);
    memset(out, 0, sizeof(out));
    put_be32(out, 0u, hdr);
    put_be32(out, 1u, val);
    if (transact(out, sizeof(out))) return 1;
    return (rx_word(1u) == hdr && rx_word(2u) == val) ? 0 : 1;
}

/* The way mm_execution_state brings a part up: devices, chip reset, MMIO, SPI init, then polls. */
static int setup(const struct part *p, mm_bool gpio_cs)
{
    struct mm_target_cfg ram;
    struct mm_t1s_macphy_cfg cfg;

    if (!mm_cpu_lookup(p->name, &g_cfg)) return 1;
    mmio_set_active_sec(MM_SECURE);
    memset(g_ram, 0, sizeof(g_ram));
    mm_memmap_init(&g_map, g_regions, sizeof(g_regions) / sizeof(g_regions[0]));
    ram = g_cfg;
    ram.ram_regions = 0;
    ram.ram_region_count = 0u;
    ram.ram_size_s = RAM_SIZE;
    ram.ram_size_ns = RAM_SIZE;
    if (!mm_memmap_configure_ram(&g_map, &ram, g_ram, MM_TRUE)) return 1;
    g_base = ram.ram_base_ns;
    g_rx = g_base + 0x1000u;
    g_tx = g_base + 0x2000u;
    mm_spi_bus_clear();
    memset(&cfg, 0, sizeof(cfg));
    cfg.bus = 1;
    cfg.cs_valid = gpio_cs;
    cfg.cs_bank = 1;
    cfg.cs_pin = 0;
    cfg.irq_valid = MM_TRUE;
    cfg.irq_bank = 1;
    cfg.irq_pin = 1;
    if (!mm_t1s_macphy_register_cfg(&cfg)) return 1;
    mm_t1s_macphy_reset_all(MM_TRUE);
    p->mmio_reset();
    if (!p->register_mmio(&g_map.mmio)) return 1;
    mm_nvic_init(&g_nvic);
    mm_nvic_set_lines(&g_nvic, g_cfg.irq_lines);
    p->gpdma_set_nvic(&g_nvic);
    mm_target_spi_reset(&g_cfg);
    mm_target_spi_init(&g_cfg, &g_map.mmio, &g_nvic);
    wr(RCC_AHB2ENR, rd(RCC_AHB2ENR) | GPIOBEN);
    wr(GPIOB + GPIO_ODR, rd(GPIOB + GPIO_ODR) | 1u);
    wr(GPIOB + GPIO_MODER, (rd(GPIOB + GPIO_MODER) & ~0xFu) | 0x1u);
    g_hw_nss = gpio_cs ? MM_FALSE : MM_TRUE;
    g_now = 0u;
    mm_t1s_macphy_poll_all(g_now, CPU_HZ);
    return 0;
}

static void teardown(void)
{
    mm_target_spi_reset(&g_cfg);
    mm_t1s_macphy_shutdown_all();
    mm_spi_bus_clear();
    mmio_set_active_sec(MM_SECURE);
}

/* Control reads during and after boot; the W1C of RESETC releases IRQ_N from inside cs_level. */
static int test_control_gpio_cs(const struct part *p)
{
    int rc = 1;
    mm_u32 v[3];
    if (setup(p, MM_TRUE)) goto out;
    CHECK(mm_t1s_macphy_count() == 1u);
    CHECK(irq_level() == 1u);
    CHECK(ctl_read_n(0u, 0x0000u, 3u, v) == 0);
    CHECK(v[0] == 0x00000011u && v[1] == 0x180FF411u && v[2] == 0x000005E3u);
    CHECK(ctl_read(0u, REG_STATUS0, v) == 0 && v[0] == 0u);
    advance_ms(10u);
    CHECK(irq_level() == 0u);
    CHECK(ctl_read(0u, REG_STATUS0, v) == 0 && v[0] == ST0_RESETC);
    CHECK(irq_level() == 0u);
    CHECK(ctl_write(0u, REG_STATUS0, ST0_RESETC) == 0);
    CHECK(irq_level() == 1u);
    CHECK(ctl_read(0u, REG_STATUS0, v) == 0 && v[0] == 0u);
    CHECK(irq_level() == 1u);
    rc = 0;
out:
    teardown();
    return rc;
}

/* An empty chunk with SYNC = 0 (footer from word 1, IRQ_N released at the header), then with SYNC = 1. */
static int test_data_chunk_gpio_cs(const struct part *p)
{
    int rc = 1;
    mm_u8 buf[CHUNK];
    mm_u32 footer;
    mm_u32 i;
    if (setup(p, MM_TRUE)) goto out;
    advance_ms(10u);
    CHECK(irq_level() == 0u);
    memset(buf, 0, sizeof(buf));
    put_be32(buf, 0u, tc6_parity(TC6_DNC));
    CHECK(tc6_parity(TC6_DNC) == 0x80000000u);
    cs_set(0u);
    CHECK(spi_txrx(buf, CHUNK) == 0);
    CHECK(irq_level() == 1u);
    footer = rx_word(CHUNK / 4u - 1u);
    CHECK(odd_parity(footer));
    CHECK((footer & (FTR_SYNC | FTR_DV)) == 0u);
    CHECK((footer & FTR_EXST) != 0u);
    for (i = 1; i < CHUNK / 4u; ++i) {
        CHECK(rx_word(i) == footer);
    }
    cs_set(1u);
    CHECK(irq_level() == 1u);
    /* the control write clears pexst, so IRQ_N reasserts from inside cs_level */
    CHECK(ctl_write(0u, 0x000Du, 0x3u) == 0);
    CHECK(irq_level() == 0u);
    CHECK(ctl_read(0u, REG_STATUS0, &footer) == 0 && footer == ST0_RESETC);
    CHECK(ctl_write(0u, REG_STATUS0, ST0_RESETC) == 0);
    CHECK(irq_level() == 1u);
    CHECK(ctl_write(0u, REG_CONFIG0, CFG0_SYNC | 6u) == 0);
    CHECK(transact(buf, CHUNK) == 0);
    for (i = 0; i < CHUNK / 4u - 1u; ++i) {
        CHECK(rx_word(i) == 0u);
    }
    footer = rx_word(CHUNK / 4u - 1u);
    CHECK(odd_parity(footer));
    CHECK(footer == tc6_parity(FTR_SYNC | (31u << 1)));
    CHECK(footer == 0x2000003Fu);
    rc = 0;
out:
    teardown();
    return rc;
}

/* No cs=: SSOE = 1 and SPE off frame each transaction through `end`; a cut command is a LOFE. */
static int test_control_hw_nss(const struct part *p)
{
    int rc = 1;
    mm_u8 buf[12];
    mm_u32 v;
    if (setup(p, MM_FALSE)) goto out;
    advance_ms(10u);
    CHECK(irq_level() == 0u);
    CHECK(ctl_read(0u, 0x0000u, &v) == 0 && v == 0x00000011u);
    CHECK(ctl_read(0u, 0x0001u, &v) == 0 && v == 0x180FF411u);
    memset(buf, 0, sizeof(buf));
    put_be32(buf, 0u, ctl_hdr(MM_FALSE, 0u, REG_STATUS0, 1u));
    CHECK(transact(buf, 6u) == 0);
    CHECK(ctl_read(0u, REG_STATUS0, &v) == 0 && v == (ST0_RESETC | ST0_LOFE));
    CHECK(ctl_read(0u, 0x0002u, &v) == 0 && v == 0x000005E3u);
    rc = 0;
out:
    teardown();
    return rc;
}

int main(void)
{
    struct {
        const char *name;
        int (*fn)(const struct part *p);
    } tests[] = {
        { "control_gpio_cs", test_control_gpio_cs },
        { "data_chunk_gpio_cs", test_data_chunk_gpio_cs },
        { "control_hw_nss", test_control_hw_nss },
    };
    size_t i;
    size_t j;
    int failures = 0;
    int rc;

    for (j = 0; j < sizeof(g_parts) / sizeof(g_parts[0]); ++j) {
        for (i = 0; i < sizeof(tests) / sizeof(tests[0]); ++i) {
            rc = tests[i].fn(&g_parts[j]);
            printf("%-10s %-35s %s\n", g_parts[j].name, tests[i].name, rc == 0 ? "PASS" : "FAIL");
            if (rc != 0) failures++;
        }
    }
    return (failures == 0) ? 0 : 1;
}
