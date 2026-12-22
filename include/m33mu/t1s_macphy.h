/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_T1S_MACPHY_H
#define M33MU_T1S_MACPHY_H

#include "m33mu/types.h"
#include "m33mu/eth_backend.h"

/* onsemi T30HM1TS2500 10BASE-T1S MAC-PHY on an OPEN Alliance TC6 SPI bus. */

struct mm_t1s_macphy_cfg {
    int bus;                       /* 1-based, SPI1 == 1 */
    mm_bool cs_valid;  int cs_bank;  int cs_pin;
    mm_bool irq_valid; int irq_bank; int irq_pin;
    mm_bool rst_valid; int rst_bank; int rst_pin;
    enum mm_eth_backend_type net;  /* NONE: frames sent are discarded */
    char net_spec[128];
    mm_bool has_mac;
    mm_u8 mac[6];
};

mm_bool mm_t1s_macphy_parse_spec(const char *spec, struct mm_t1s_macphy_cfg *out);
mm_bool mm_t1s_macphy_register_cfg(const struct mm_t1s_macphy_cfg *cfg);
mm_bool mm_t1s_macphy_validate_pins(void);
void mm_t1s_macphy_reset_all(mm_bool power_on);
void mm_t1s_macphy_poll_all(mm_u64 now_cycles, mm_u64 cpu_hz);
mm_u64 mm_t1s_macphy_cycles_until_event(mm_u64 cpu_hz);
void mm_t1s_macphy_shutdown_all(void);
size_t mm_t1s_macphy_count(void);

#endif /* M33MU_T1S_MACPHY_H */
