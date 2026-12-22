/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdio.h>
#include <string.h>

#include "m33mu/eth_backend.h"

static int failures = 0;

static void check(int cond, const char *what)
{
    if (!cond) {
        printf("eth_backend_hub_test: %s\n", what);
        failures++;
    }
}

static void fill_frame(mm_u8 *buf, mm_u32 len, mm_u8 tag)
{
    mm_u32 i;
    for (i = 0; i < len; ++i) {
        buf[i] = (mm_u8)(tag + i);
    }
}

static int drain(struct mm_eth_backend *b)
{
    mm_u8 buf[MM_ETH_HUB_FRAME_MAX];
    int count = 0;
    while (mm_eth_backend_recv_on(b, buf, sizeof(buf)) > 0) {
        count++;
    }
    return count;
}

static void test_membership(void)
{
    struct mm_eth_backend *a = mm_eth_backend_open(MM_ETH_BACKEND_HUB, "seg1");
    struct mm_eth_backend *b = mm_eth_backend_open(MM_ETH_BACKEND_HUB, "seg1");
    struct mm_eth_backend *c = mm_eth_backend_open(MM_ETH_BACKEND_HUB, "seg2");
    mm_u8 tx[60];
    mm_u8 rx[MM_ETH_HUB_FRAME_MAX];
    int n;

    memset(rx, 0, sizeof(rx));
    check(a != 0 && b != 0 && c != 0, "open failed");
    if (a == 0 || b == 0 || c == 0) {
        mm_eth_backend_close(a);
        mm_eth_backend_close(b);
        mm_eth_backend_close(c);
        return;
    }
    check(mm_eth_backend_type_of(a) == MM_ETH_BACKEND_HUB, "type_of");
    check(strcmp(mm_eth_backend_spec_of(c), "seg2") == 0, "spec_of");
    check(mm_eth_backend_link_up_on(a), "hub link down");

    fill_frame(tx, sizeof(tx), 0x10u);
    check(mm_eth_backend_send_on(a, tx, sizeof(tx)), "send failed");
    n = mm_eth_backend_recv_on(b, rx, sizeof(rx));
    check(n == (int)sizeof(tx) && memcmp(rx, tx, sizeof(tx)) == 0, "member did not receive frame");
    check(mm_eth_backend_recv_on(b, rx, sizeof(rx)) == 0, "frame delivered twice");
    check(mm_eth_backend_recv_on(c, rx, sizeof(rx)) == 0, "other segment received frame");
    check(mm_eth_backend_recv_on(a, rx, sizeof(rx)) == 0, "sender received its own frame");

    fill_frame(tx, sizeof(tx), 0x40u);
    check(mm_eth_backend_send_on(c, tx, sizeof(tx)), "send on lone member failed");
    check(drain(a) == 0 && drain(b) == 0 && drain(c) == 0, "lone member frame leaked");

    check(!mm_eth_backend_send_on(a, tx, 0u), "empty frame accepted");
    check(!mm_eth_backend_send_on(a, rx, MM_ETH_HUB_FRAME_MAX + 1u), "oversized frame accepted");

    mm_eth_backend_close(a);
    mm_eth_backend_close(b);
    mm_eth_backend_close(c);
}

static void test_queue_full(void)
{
    struct mm_eth_backend *a = mm_eth_backend_open(MM_ETH_BACKEND_HUB, "full");
    struct mm_eth_backend *b = mm_eth_backend_open(MM_ETH_BACKEND_HUB, "full");
    mm_u8 tx[64];
    mm_u8 rx[MM_ETH_HUB_FRAME_MAX];
    mm_u32 i;
    int ok = 1;

    check(MM_ETH_HUB_QUEUE_LEN == 64u, "hub queue depth");
    check(a != 0 && b != 0, "open failed");
    if (a == 0 || b == 0) {
        mm_eth_backend_close(a);
        mm_eth_backend_close(b);
        return;
    }
    for (i = 0; i <= MM_ETH_HUB_QUEUE_LEN; ++i) {
        memset(tx, (int)(i & 0xffu), sizeof(tx));
        if (!mm_eth_backend_send_on(a, tx, sizeof(tx))) {
            ok = 0;
        }
    }
    check(ok, "send into full queue failed");
    for (i = 0; i < MM_ETH_HUB_QUEUE_LEN; ++i) {
        if (mm_eth_backend_recv_on(b, rx, sizeof(rx)) != (int)sizeof(tx) ||
            rx[0] != (mm_u8)(i & 0xffu)) {
            ok = 0;
        }
    }
    check(ok, "queued frames lost or reordered");
    check(mm_eth_backend_recv_on(b, rx, sizeof(rx)) == 0, "frame beyond queue depth kept");

    memset(tx, 0x5a, sizeof(tx));
    check(mm_eth_backend_send_on(a, tx, sizeof(tx)), "send after drain failed");
    check(mm_eth_backend_recv_on(b, rx, sizeof(rx)) == (int)sizeof(tx) && rx[0] == 0x5au,
          "queue not reusable after drain");

    mm_eth_backend_close(a);
    mm_eth_backend_close(b);
}

static void test_close_leaves(void)
{
    struct mm_eth_backend *a = mm_eth_backend_open(MM_ETH_BACKEND_HUB, "leave");
    struct mm_eth_backend *b = mm_eth_backend_open(MM_ETH_BACKEND_HUB, "leave");
    struct mm_eth_backend *c = mm_eth_backend_open(MM_ETH_BACKEND_HUB, "leave");
    mm_u8 tx[60];

    check(a != 0 && b != 0 && c != 0, "open failed");
    if (a == 0 || b == 0 || c == 0) {
        mm_eth_backend_close(a);
        mm_eth_backend_close(b);
        mm_eth_backend_close(c);
        return;
    }
    fill_frame(tx, sizeof(tx), 0x20u);
    mm_eth_backend_close(b);
    check(mm_eth_backend_send_on(a, tx, sizeof(tx)), "send after close failed");
    check(drain(c) == 1, "remaining member missed frame");
    mm_eth_backend_close(c);
    check(mm_eth_backend_send_on(a, tx, sizeof(tx)), "send with no members failed");
    check(drain(a) == 0, "sender received its own frame after close");
    mm_eth_backend_close(a);

    a = mm_eth_backend_open(MM_ETH_BACKEND_HUB, "leave");
    b = mm_eth_backend_open(MM_ETH_BACKEND_HUB, "leave");
    check(a != 0 && b != 0, "reopen failed");
    check(drain(b) == 0, "new member saw old frames");
    check(mm_eth_backend_send_on(a, tx, sizeof(tx)) && drain(b) == 1, "reopened segment broken");
    mm_eth_backend_close(a);
    mm_eth_backend_close(b);
}

static void test_open_errors(void)
{
    check(mm_eth_backend_open(MM_ETH_BACKEND_HUB, "") == 0, "empty hub name accepted");
    check(mm_eth_backend_open(MM_ETH_BACKEND_HUB, 0) == 0, "null hub name accepted");
    check(mm_eth_backend_open(MM_ETH_BACKEND_NONE, "x") == 0, "none type opened");
    check(mm_eth_backend_type_of(0) == MM_ETH_BACKEND_NONE, "type_of null");
    check(strcmp(mm_eth_backend_spec_of(0), "") == 0, "spec_of null");
    check(!mm_eth_backend_link_up_on(0), "null handle link up");
    mm_eth_backend_close(0);
}

static void test_default_instance(void)
{
    struct mm_eth_backend *peer = mm_eth_backend_open(MM_ETH_BACKEND_HUB, "dflt");
    mm_u8 tx[60];
    mm_u8 rx[MM_ETH_HUB_FRAME_MAX];

    check(peer != 0, "peer open failed");
    check(mm_eth_backend_type_get() == MM_ETH_BACKEND_NONE, "default not idle");
    check(!mm_eth_backend_is_up(), "default up before start");
    check(mm_eth_backend_config(MM_ETH_BACKEND_HUB, "dflt"), "default config");
    check(mm_eth_backend_type_get() == MM_ETH_BACKEND_HUB, "default type");
    check(strcmp(mm_eth_backend_spec(), "dflt") == 0, "default spec");
    check(mm_eth_backend_start(), "default start");
    check(mm_eth_backend_is_up() && mm_eth_backend_link_up(), "default not up");

    fill_frame(tx, sizeof(tx), 0x30u);
    check(mm_eth_backend_send(tx, sizeof(tx)), "default send");
    check(mm_eth_backend_recv_on(peer, rx, sizeof(rx)) == (int)sizeof(tx), "peer missed default frame");
    check(mm_eth_backend_send_on(peer, tx, sizeof(tx)), "peer send");
    check(mm_eth_backend_recv(rx, sizeof(rx)) == (int)sizeof(tx), "default missed peer frame");

    mm_eth_backend_stop();
    check(!mm_eth_backend_is_up() && !mm_eth_backend_link_up(), "default up after stop");
    check(mm_eth_backend_type_get() == MM_ETH_BACKEND_NONE, "default type after stop");
    check(strcmp(mm_eth_backend_spec(), "") == 0, "default spec after stop");
    check(!mm_eth_backend_send(tx, sizeof(tx)), "default send after stop");
    check(mm_eth_backend_send_on(peer, tx, sizeof(tx)), "peer send after stop");
    check(mm_eth_backend_recv(rx, sizeof(rx)) == 0, "default recv after stop");
    mm_eth_backend_close(peer);
}

int main(void)
{
    test_membership();
    test_queue_full();
    test_close_leaves();
    test_open_errors();
    test_default_instance();
    if (failures != 0) {
        printf("eth_backend_hub_test: %d failure(s)\n", failures);
        return 1;
    }
    printf("eth_backend_hub_test: ok\n");
    return 0;
}
