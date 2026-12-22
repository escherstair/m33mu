/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_ETH_BACKEND_H
#define M33MU_ETH_BACKEND_H

#include "m33mu/types.h"

#define MM_ETH_HUB_QUEUE_LEN 64u
#define MM_ETH_HUB_FRAME_MAX 2048u

enum mm_eth_backend_type {
    MM_ETH_BACKEND_NONE = 0,
    MM_ETH_BACKEND_TAP,
    MM_ETH_BACKEND_VDE,
    MM_ETH_BACKEND_HUB
};

struct mm_eth_backend;

struct mm_eth_backend *mm_eth_backend_open(enum mm_eth_backend_type type, const char *spec);
void mm_eth_backend_close(struct mm_eth_backend *b);
mm_bool mm_eth_backend_send_on(struct mm_eth_backend *b, const mm_u8 *data, mm_u32 len);
int mm_eth_backend_recv_on(struct mm_eth_backend *b, mm_u8 *data, mm_u32 len); /* 0: none */
mm_bool mm_eth_backend_link_up_on(const struct mm_eth_backend *b);
enum mm_eth_backend_type mm_eth_backend_type_of(const struct mm_eth_backend *b);
const char *mm_eth_backend_spec_of(const struct mm_eth_backend *b);

mm_bool mm_eth_backend_config(enum mm_eth_backend_type type, const char *spec);
mm_bool mm_eth_backend_start(void);
void mm_eth_backend_stop(void);
mm_bool mm_eth_backend_send(const mm_u8 *data, mm_u32 len);
int mm_eth_backend_recv(mm_u8 *data, mm_u32 len);
mm_bool mm_eth_backend_is_up(void);
mm_bool mm_eth_backend_link_up(void);
enum mm_eth_backend_type mm_eth_backend_type_get(void);
const char *mm_eth_backend_spec(void);

#endif /* M33MU_ETH_BACKEND_H */
