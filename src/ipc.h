/* ipc.h - tiny request/reply layer used by touchdown_mp.c.
 *
 * On QNX it is native message passing: the plant (server) owns a channel, a 1 kHz timer delivers
 * pulses to that same channel, and clients use ConnectAttach + MsgSend; the server answers with MsgReply.
 * On other systems (Linux) a socketpair-based stand-in with the same API lets the logic be tested
 * on a normal PC. The Linux stand-in is a test aid only; QNX is the real target.
 *
 * Convention: every request and reply struct starts with a uint64_t seq so that, on the stand-in,
 * stale replies left by a client that died mid-call can be recognised and dropped. */
#ifndef IPC_H
#define IPC_H
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <time.h>

#define IPC_TICK 1
#define IPC_MSG  2
#define IPC_NCLIENT 3

static inline int64_t ipc_now_ns(void) {
    struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

#ifdef __QNX__
#include <signal.h>
#include <sys/neutrino.h>
#include <sys/siginfo.h>

#define IPC_PULSE_CODE (_PULSE_CODE_MINAVAIL + 1)
static int ipc_chid = -1, ipc_coid = -1;
static timer_t ipc_timer;

static void ipc_parent_init(void) { }

/* Server: create the channel and start the 1 kHz tick pulses. tick_prio < 0 = inherit.
 * _NTO_CHF_FIXED_PRIORITY: the server thread keeps its own priority when it receives a message
 * (without it the receiver adopts the sender's priority, which silently lowered our loop to 10 earlier). */
static int ipc_server_open(int tick_prio) {
    ipc_chid = ChannelCreate(_NTO_CHF_FIXED_PRIORITY);
    if (ipc_chid < 0) return -1;
    int self = ConnectAttach(0, 0, ipc_chid, _NTO_SIDE_CHANNEL, 0);
    if (self < 0) return -1;
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, self, tick_prio >= 0 ? tick_prio : SIGEV_PULSE_PRIO_INHERIT, IPC_PULSE_CODE, 0);
    if (timer_create(CLOCK_MONOTONIC, &ev, &ipc_timer) < 0) return -1;
    struct itimerspec its = { { 0, 1000000 }, { 0, 1000000 } };
    if (timer_settime(ipc_timer, 0, &its, NULL) < 0) return -1;
    return ipc_chid;
}
/* Block until a tick pulse (IPC_TICK) or a client message (IPC_MSG, *token = reply handle). */
static int ipc_server_wait(void *buf, size_t n, int *token) {
    for (;;) {
        int rcvid = MsgReceive(ipc_chid, buf, n, NULL);
        if (rcvid == 0) {
            if (((struct _pulse *)buf)->code == IPC_PULSE_CODE) return IPC_TICK;
            continue;
        }
        if (rcvid < 0) { if (errno == EINTR) continue; return -1; }
        *token = rcvid;
        return IPC_MSG;
    }
}
static void ipc_server_reply(int token, const void *rep, size_t n) { MsgReply(token, 0, rep, n); }
static int ipc_client_open(int slot, int server_pid, int chid) {
    (void)slot;
    ipc_coid = ConnectAttach(0, server_pid, chid, _NTO_SIDE_CHANNEL, 0);
    return ipc_coid < 0 ? -1 : 0;
}
static int ipc_client_call(const void *rq, size_t nq, void *rp, size_t nr) {
    return MsgSend(ipc_coid, rq, nq, rp, nr) < 0 ? -1 : 0;
}

#else  /* ---- Linux stand-in for host testing ---- */
#include <sys/socket.h>
#include <poll.h>
#include <fcntl.h>

static int ipc_pair[IPC_NCLIENT][2];
static int ipc_slot = -1;
static int64_t ipc_next_tick;

static void ipc_parent_init(void) {
    for (int i = 0; i < IPC_NCLIENT; i++) socketpair(AF_UNIX, SOCK_DGRAM, 0, ipc_pair[i]);
}
static int ipc_server_open(int tick_prio) { (void)tick_prio; ipc_next_tick = ipc_now_ns() + 1000000; return 1; }
static int ipc_server_wait(void *buf, size_t n, int *token) {
    for (;;) {
        struct pollfd pf[IPC_NCLIENT];
        for (int i = 0; i < IPC_NCLIENT; i++) { pf[i].fd = ipc_pair[i][0]; pf[i].events = POLLIN; pf[i].revents = 0; }
        int64_t rem = ipc_next_tick - ipc_now_ns();
        int to = rem <= 0 ? 0 : (int)((rem + 999999) / 1000000);
        if (poll(pf, IPC_NCLIENT, to) > 0)
            for (int i = 0; i < IPC_NCLIENT; i++)
                if (pf[i].revents & POLLIN) {
                    ssize_t k = recv(ipc_pair[i][0], buf, n, 0);
                    if (k > 0) { *token = i; return IPC_MSG; }
                }
        if (ipc_now_ns() >= ipc_next_tick) { ipc_next_tick += 1000000; return IPC_TICK; }
    }
}
static void ipc_server_reply(int token, const void *rep, size_t n) { send(ipc_pair[token][0], rep, n, 0); }
static int ipc_client_open(int slot, int server_pid, int chid) {
    (void)server_pid; (void)chid;
    ipc_slot = slot;
    char junk[512];
    while (recv(ipc_pair[slot][1], junk, sizeof junk, MSG_DONTWAIT) > 0) { }   /* drop stale replies */
    return 0;
}
static int ipc_client_call(const void *rq, size_t nq, void *rp, size_t nr) {
    if (send(ipc_pair[ipc_slot][1], rq, nq, 0) < 0) return -1;
    uint64_t want; memcpy(&want, rq, sizeof want);
    for (;;) {
        ssize_t k = recv(ipc_pair[ipc_slot][1], rp, nr, 0);
        if (k <= 0) return -1;
        uint64_t got; memcpy(&got, rp, sizeof got);
        if (got == want) return 0;
    }
}
#endif
#endif
