/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _GNU_SOURCE 1
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <poll.h>
#include <linux/if.h>
#include <linux/if_tun.h>
#include "m33mu/eth_backend.h"

#ifdef M33MU_HAS_VDE
#include <libvdeplug.h>
#endif

#define ETH_BACKEND_SPEC_MAX 128

struct eth_hub_frame {
    mm_u32 len;
    mm_u8 data[MM_ETH_HUB_FRAME_MAX];
};

struct mm_eth_backend {
    enum mm_eth_backend_type type;
    int fd;
    char spec[ETH_BACKEND_SPEC_MAX];
#ifdef M33MU_HAS_VDE
    VDECONN *vde;
#endif
    struct eth_hub_frame *hub_queue;
    mm_u32 hub_head;
    mm_u32 hub_count;
    struct mm_eth_backend *hub_next;
};

static struct mm_eth_backend *g_hub_members = 0;

static enum mm_eth_backend_type g_default_type = MM_ETH_BACKEND_NONE;
static char g_default_spec[ETH_BACKEND_SPEC_MAX];
static struct mm_eth_backend *g_default = 0;

static mm_bool eth_backend_open_tap(struct mm_eth_backend *b)
{
    struct ifreq ifr;
    int fd;
    size_t name_len;
    fd = open("/dev/net/tun", O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        perror("tap open");
        return MM_FALSE;
    }
    name_len = strlen(b->spec);
    if (name_len == 0 || name_len >= sizeof(ifr.ifr_name)) {
        fprintf(stderr, "tap name too long\n");
        close(fd);
        return MM_FALSE;
    }
    memset(&ifr, 0, sizeof(ifr));
    ifr.ifr_flags = IFF_TAP | IFF_NO_PI;
    memcpy(ifr.ifr_name, b->spec, name_len);
    ifr.ifr_name[name_len] = '\0';
    if (ioctl(fd, TUNSETIFF, (void *)&ifr) < 0) {
        perror("tap ioctl");
        close(fd);
        return MM_FALSE;
    }
    b->fd = fd;
    return MM_TRUE;
}

#ifdef M33MU_HAS_VDE
static mm_bool eth_backend_open_vde(struct mm_eth_backend *b)
{
    char sock_buf[ETH_BACKEND_SPEC_MAX];
    size_t sock_len;

    sock_len = strnlen(b->spec, sizeof(sock_buf) - 1);
    memcpy(sock_buf, b->spec, sock_len);
    sock_buf[sock_len] = '\0';
    b->vde = vde_open(sock_buf, "m33mu", 0);
    if (b->vde == 0) {
        fprintf(stderr, "vde_open failed for %s\n", b->spec);
        return MM_FALSE;
    }
    return MM_TRUE;
}
#endif

static mm_bool eth_backend_join_hub(struct mm_eth_backend *b)
{
    b->hub_queue = (struct eth_hub_frame *)calloc(MM_ETH_HUB_QUEUE_LEN, sizeof(struct eth_hub_frame));
    if (b->hub_queue == 0) {
        return MM_FALSE;
    }
    b->hub_head = 0u;
    b->hub_count = 0u;
    b->hub_next = g_hub_members;
    g_hub_members = b;
    return MM_TRUE;
}

static void eth_backend_leave_hub(struct mm_eth_backend *b)
{
    struct mm_eth_backend **pp = &g_hub_members;
    while (*pp != 0) {
        if (*pp == b) {
            *pp = b->hub_next;
            break;
        }
        pp = &(*pp)->hub_next;
    }
    b->hub_next = 0;
    free(b->hub_queue);
    b->hub_queue = 0;
}

static mm_bool eth_hub_send(struct mm_eth_backend *b, const mm_u8 *data, mm_u32 len)
{
    struct mm_eth_backend *m;
    if (len > MM_ETH_HUB_FRAME_MAX) {
        return MM_FALSE;
    }
    for (m = g_hub_members; m != 0; m = m->hub_next) {
        struct eth_hub_frame *slot;
        if (m == b || strcmp(m->spec, b->spec) != 0) {
            continue;
        }
        if (m->hub_count >= MM_ETH_HUB_QUEUE_LEN) {
            continue;
        }
        slot = &m->hub_queue[(m->hub_head + m->hub_count) % MM_ETH_HUB_QUEUE_LEN];
        memcpy(slot->data, data, len);
        slot->len = len;
        m->hub_count++;
    }
    return MM_TRUE;
}

static int eth_hub_recv(struct mm_eth_backend *b, mm_u8 *data, mm_u32 len)
{
    struct eth_hub_frame *slot;
    mm_u32 n;
    if (b->hub_count == 0u) {
        return 0;
    }
    slot = &b->hub_queue[b->hub_head];
    n = (slot->len < len) ? slot->len : len;
    memcpy(data, slot->data, n);
    b->hub_head = (b->hub_head + 1u) % MM_ETH_HUB_QUEUE_LEN;
    b->hub_count--;
    return (int)n;
}

struct mm_eth_backend *mm_eth_backend_open(enum mm_eth_backend_type type, const char *spec)
{
    struct mm_eth_backend *b;
    mm_bool ok = MM_FALSE;
    if (type == MM_ETH_BACKEND_NONE || spec == 0 || spec[0] == '\0') {
        return 0;
    }
    b = (struct mm_eth_backend *)calloc(1, sizeof(*b));
    if (b == 0) {
        return 0;
    }
    b->type = type;
    b->fd = -1;
    snprintf(b->spec, sizeof(b->spec), "%s", spec);
    switch (type) {
    case MM_ETH_BACKEND_TAP:
        ok = eth_backend_open_tap(b);
        break;
    case MM_ETH_BACKEND_VDE:
#ifdef M33MU_HAS_VDE
        ok = eth_backend_open_vde(b);
#else
        fprintf(stderr, "VDE backend requested but vde-2 not available at build time\n");
#endif
        break;
    case MM_ETH_BACKEND_HUB:
        ok = eth_backend_join_hub(b);
        break;
    default:
        break;
    }
    if (!ok) {
        free(b);
        return 0;
    }
    return b;
}

void mm_eth_backend_close(struct mm_eth_backend *b)
{
    if (b == 0) {
        return;
    }
    if (b->type == MM_ETH_BACKEND_TAP && b->fd >= 0) {
        close(b->fd);
        b->fd = -1;
    }
#ifdef M33MU_HAS_VDE
    if (b->type == MM_ETH_BACKEND_VDE && b->vde != 0) {
        vde_close(b->vde);
        b->vde = 0;
    }
#endif
    if (b->type == MM_ETH_BACKEND_HUB) {
        eth_backend_leave_hub(b);
    }
    free(b);
}

enum mm_eth_backend_type mm_eth_backend_type_of(const struct mm_eth_backend *b)
{
    return (b != 0) ? b->type : MM_ETH_BACKEND_NONE;
}

const char *mm_eth_backend_spec_of(const struct mm_eth_backend *b)
{
    return (b != 0) ? b->spec : "";
}

mm_bool mm_eth_backend_link_up_on(const struct mm_eth_backend *b)
{
    if (b == 0) return MM_FALSE;
    if (b->type == MM_ETH_BACKEND_HUB) return MM_TRUE;
    if (b->type == MM_ETH_BACKEND_TAP) {
        struct ifreq ifr;
        int sock;
        if (b->fd < 0) return MM_FALSE;
        sock = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
        if (sock < 0) return MM_FALSE;
        memset(&ifr, 0, sizeof(ifr));
        {
            size_t nlen = strnlen(b->spec, sizeof(ifr.ifr_name));
            if (nlen >= sizeof(ifr.ifr_name)) {
                close(sock);
                return MM_FALSE;
            }
            memcpy(ifr.ifr_name, b->spec, nlen);
            ifr.ifr_name[nlen] = '\0';
        }
        if (ioctl(sock, SIOCGIFFLAGS, &ifr) < 0) {
            close(sock);
            return MM_FALSE;
        }
        close(sock);
        if ((ifr.ifr_flags & IFF_UP) == 0) return MM_FALSE;
        if ((ifr.ifr_flags & IFF_RUNNING) == 0) return MM_FALSE;
        return MM_TRUE;
    }
#ifdef M33MU_HAS_VDE
    if (b->type == MM_ETH_BACKEND_VDE) return (b->vde != 0) ? MM_TRUE : MM_FALSE;
#endif
    return MM_FALSE;
}

mm_bool mm_eth_backend_send_on(struct mm_eth_backend *b, const mm_u8 *data, mm_u32 len)
{
    ssize_t n;
    if (b == 0 || data == 0 || len == 0) return MM_FALSE;
    if (b->type == MM_ETH_BACKEND_HUB) {
        return eth_hub_send(b, data, len);
    }
    if (b->type == MM_ETH_BACKEND_TAP) {
        if (b->fd < 0) return MM_FALSE;
        n = write(b->fd, data, len);
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            return MM_FALSE;
        }
        return (n == (ssize_t)len) ? MM_TRUE : MM_FALSE;
    }
#ifdef M33MU_HAS_VDE
    if (b->type == MM_ETH_BACKEND_VDE) {
        if (b->vde == 0) return MM_FALSE;
        n = vde_send(b->vde, data, len, 0);
        return (n == (ssize_t)len) ? MM_TRUE : MM_FALSE;
    }
#endif
    return MM_FALSE;
}

int mm_eth_backend_recv_on(struct mm_eth_backend *b, mm_u8 *data, mm_u32 len)
{
    ssize_t n;
    if (b == 0 || data == 0 || len == 0) return 0;
    if (b->type == MM_ETH_BACKEND_HUB) {
        return eth_hub_recv(b, data, len);
    }
    if (b->type == MM_ETH_BACKEND_TAP) {
        if (b->fd < 0) return 0;
        n = read(b->fd, data, len);
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            return 0;
        }
        return (n > 0) ? (int)n : 0;
    }
#ifdef M33MU_HAS_VDE
    if (b->type == MM_ETH_BACKEND_VDE) {
        if (b->vde == 0) return 0;
        {
            int fd = vde_datafd(b->vde);
            struct pollfd pfd;

            if (fd < 0) return 0;
            pfd.fd = fd;
            pfd.events = POLLIN;
            if (poll(&pfd, 1, 0) <= 0) {
                return 0;
            }
        }
        n = vde_recv(b->vde, data, len, 0);
        return (n > 0) ? (int)n : 0;
    }
#endif
    return 0;
}

enum mm_eth_backend_type mm_eth_backend_type_get(void)
{
    return g_default_type;
}

const char *mm_eth_backend_spec(void)
{
    if (g_default_type == MM_ETH_BACKEND_NONE) {
        return "";
    }
    return g_default_spec;
}

mm_bool mm_eth_backend_config(enum mm_eth_backend_type type, const char *spec)
{
    if (type == MM_ETH_BACKEND_NONE) {
        mm_eth_backend_stop();
        g_default_spec[0] = '\0';
        return MM_TRUE;
    }
    if (spec == 0 || spec[0] == '\0') {
        return MM_FALSE;
    }
    g_default_type = type;
    snprintf(g_default_spec, sizeof(g_default_spec), "%s", spec);
    return MM_TRUE;
}

mm_bool mm_eth_backend_start(void)
{
    if (g_default_type == MM_ETH_BACKEND_NONE) {
        return MM_TRUE;
    }
    mm_eth_backend_close(g_default);
    g_default = mm_eth_backend_open(g_default_type, g_default_spec);
    return (g_default != 0) ? MM_TRUE : MM_FALSE;
}

void mm_eth_backend_stop(void)
{
    mm_eth_backend_close(g_default);
    g_default = 0;
    g_default_type = MM_ETH_BACKEND_NONE;
}

mm_bool mm_eth_backend_is_up(void)
{
    return (g_default != 0) ? MM_TRUE : MM_FALSE;
}

mm_bool mm_eth_backend_link_up(void)
{
    return mm_eth_backend_link_up_on(g_default);
}

mm_bool mm_eth_backend_send(const mm_u8 *data, mm_u32 len)
{
    return mm_eth_backend_send_on(g_default, data, len);
}

int mm_eth_backend_recv(mm_u8 *data, mm_u32 len)
{
    return mm_eth_backend_recv_on(g_default, data, len);
}
