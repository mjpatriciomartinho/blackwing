/*
 * Blackwing drive: the only process that talks to the motors (here: the simulated arm).
 *
 * It owns the UDP link to the simulator and offers a QNX channel, "blackwing_drive",
 * that accepts motor commands. drive itself has no idea what a safe command is: it
 * obeys whoever reaches its channel. Who may reach it is the QNX security policy's job:
 *     allow guard_t drive_t:channel connect;     (and nothing else)
 * so the AI planner (type ai_t) cannot connect, not even as root. See ../secpol/.
 *
 *   net thread  (prio P)    state from the simulator in; hands it to the guard waiting in
 *                           DRV_STATE; brakes on its own if the guard goes silent.
 *   server      (floating)  MsgReceive: DRV_STATE (guard waits for the next state),
 *                           DRV_CMD (send to the motors), DRV_EVENT (forward a black-box
 *                           record to the operator screen). Inherits the client's priority.
 *
 * Usage: drive --connect HOST:PORT [--prio P] [--brake-ms N]
 */
#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#include "protocol.h"

#define REASON_GUARD_SILENT 8u

static int g_fd = -1;
static struct sockaddr_in g_peer;
static pthread_mutex_t mx = PTHREAD_MUTEX_INITIALIZER;
static state_msg g_state;        /* latest state from the simulator */
static int g_have_state, g_new_state;
static int g_waiting = -1;       /* rcvid of the guard waiting for the next state */
static double g_last_cmd_us;     /* last command that came through the channel */
static pid_t g_guard_pid = -1;   /* the client that asks for states */
static double g_brake_ms = 50;
static unsigned long g_brakes, g_foreign;

static double now_us(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1e6 + t.tv_nsec / 1e3;
}

static void send_event(const char *text) {
    char pkt[1100];
    uint32_t magic = EVENT_MAGIC;
    size_t len = strlen(text);
    if (len > sizeof pkt - 4) len = sizeof pkt - 4;
    memcpy(pkt, &magic, 4);
    memcpy(pkt + 4, text, len);
    sendto(g_fd, pkt, 4 + len, 0, (struct sockaddr *)&g_peer, sizeof g_peer);
}

/* the program name of a process, from /proc */
static void proc_name(pid_t pid, char *out, size_t cap) {
    char path[64];
    snprintf(path, sizeof path, "/proc/%d/exefile", pid);
    FILE *f = fopen(path, "r");
    out[0] = 0;
    if (f) {
        if (fgets(out, (int)cap, f)) {
            char *nl = strchr(out, '\n');
            if (nl) *nl = 0;
            char *slash = strrchr(out, '/');
            if (slash) memmove(out, slash + 1, strlen(slash));
        }
        fclose(f);
    }
    if (!out[0]) snprintf(out, cap, "pid %d", pid);
}

static void *server(void *arg) {
    name_attach_t *att = arg;
    pthread_setname_np(pthread_self(), "motor channel");
    union {
        struct _pulse pulse;
        uint16_t type;
        drv_hdr h;
        char raw[sizeof(drv_hdr) + 1100];
    } msg;
    for (;;) {
        struct _msg_info info;
        int rcvid = MsgReceive(att->chid, &msg, sizeof msg, &info);
        if (rcvid == -1) continue;
        if (rcvid == 0) {
            if (msg.pulse.code == _PULSE_CODE_DISCONNECT) ConnectDetach(msg.pulse.scoid);
            else if (msg.pulse.code == _PULSE_CODE_UNBLOCK) {
                /* The guard gave up waiting for a state (its 200 ms timeout, or a signal). This
                 * channel has _NTO_CHF_UNBLOCK (name_attach), so it stays blocked until we answer. */
                int who = msg.pulse.value.sival_int;
                pthread_mutex_lock(&mx);
                int ours = who == g_waiting;
                if (ours) g_waiting = -1;
                pthread_mutex_unlock(&mx);
                if (ours) MsgError(who, ETIMEDOUT);
            }
            continue;
        }
        if (msg.type == _IO_CONNECT) { MsgReply(rcvid, EOK, NULL, 0); continue; }
        switch (msg.h.type) {
        case DRV_STATE:
            pthread_mutex_lock(&mx);
            /* The guard is the first process that asks for states, until it dies: another one
             * cannot take its place (and feed the brake watchdog) by asking too. */
            if (g_guard_pid != -1 && info.pid != g_guard_pid && kill(g_guard_pid, 0) == 0) {
                pthread_mutex_unlock(&mx);
                MsgError(rcvid, EBUSY);
                break;
            }
            g_guard_pid = info.pid;
            if (g_new_state) {
                g_new_state = 0;
                state_msg s = g_state;
                pthread_mutex_unlock(&mx);
                MsgReply(rcvid, EOK, &s, sizeof s);
            } else {
                g_waiting = rcvid; /* replied by the net thread when the next state arrives */
                pthread_mutex_unlock(&mx);
            }
            break;
        case DRV_CMD: {
            cmd_msg c;
            if (MsgRead(rcvid, &c, sizeof c, sizeof(drv_hdr)) != (ssize_t)sizeof c || c.magic != CMD_MAGIC) {
                MsgError(rcvid, EINVAL);
                break;
            }
            /* motors obey: drive does not judge commands, the guard does. But say it if the
             * command does not come from the process that reads the arm state (the guard). */
            pthread_mutex_lock(&mx);
            int foreign = g_guard_pid != -1 && info.pid != g_guard_pid;
            if (!foreign) g_last_cmd_us = now_us();
            c.seq = g_state.seq; /* drive owns the link: commands apply to the latest state */
            if (foreign) c.mode |= MODE_FOREIGN; /* the motors obey it, but say whose it is */
            pthread_mutex_unlock(&mx);
            sendto(g_fd, &c, sizeof c, 0, (struct sockaddr *)&g_peer, sizeof g_peer);
            MsgReply(rcvid, EOK, NULL, 0);
            if (foreign && g_foreign++ % 50 == 0) {
                char who[64], line[256];
                proc_name(info.pid, who, sizeof who);
                snprintf(line, sizeof line, "DRIVE | motor command from %s (pid %d), not from the guard: "
                         "the drives obeyed it (nothing stopped the connection)", who, info.pid);
                fprintf(stderr, "drive: %s\n", line);
                send_event(line);
            }
            break;
        }
        case DRV_EVENT: {
            char text[1100];
            size_t len = msg.h.len < sizeof text - 1 ? msg.h.len : sizeof text - 1;
            ssize_t r = MsgRead(rcvid, text, len, sizeof(drv_hdr));
            MsgReply(rcvid, EOK, NULL, 0);
            if (r > 0) { text[r] = 0; send_event(text); }
            break;
        }
        default:
            MsgError(rcvid, ENOSYS);
        }
    }
    return NULL;
}

int main(int argc, char **argv) {
    const char *connect_to = NULL;
    int prio = 0;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--connect") && i + 1 < argc) connect_to = argv[++i];
        else if (!strcmp(argv[i], "--prio") && i + 1 < argc) prio = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--brake-ms") && i + 1 < argc) g_brake_ms = atof(argv[++i]);
        else { fprintf(stderr, "usage: drive --connect HOST:PORT [--prio P] [--brake-ms N]\n"); return 2; }
    }
    if (!connect_to) { fprintf(stderr, "drive: --connect HOST:PORT required\n"); return 2; }
    char host[64];
    const char *colon = strrchr(connect_to, ':');
    if (!colon || colon - connect_to >= (long)sizeof host) return 2;
    memcpy(host, connect_to, colon - connect_to);
    host[colon - connect_to] = 0;
    g_peer.sin_family = AF_INET;
    g_peer.sin_port = htons((uint16_t)atoi(colon + 1));
    if (inet_pton(AF_INET, host, &g_peer.sin_addr) != 1) { fprintf(stderr, "drive: bad host %s\n", host); return 2; }

    g_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (g_fd < 0) { perror("drive: socket"); return 1; }
    struct timeval tv = {.tv_sec = 0, .tv_usec = 100000};
    setsockopt(g_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);

    name_attach_t *att = name_attach(NULL, DRIVE_NAME, 0);
    if (!att) { perror("drive: name_attach"); return 1; }
    pthread_attr_t pa;
    pthread_attr_init(&pa);
    pthread_attr_setinheritsched(&pa, PTHREAD_INHERIT_SCHED);
    pthread_t st;
    pthread_create(&st, &pa, server, att);

    pthread_setname_np(pthread_self(), "net (motors)");
    if (prio > 0) {
        struct sched_param sp = {.sched_priority = prio};
        int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
        if (rc) fprintf(stderr, "drive: SCHED_FIFO %d not set (%s)\n", prio, strerror(rc));
    }
    fprintf(stderr, "drive: motors at %s, channel /dev/name/local/%s, brake if the guard is silent %.0f ms\n",
            connect_to, DRIVE_NAME, g_brake_ms);

    const uint32_t hello = HELLO_MAGIC;
    double last_hello = 0, last_brake_log = 0;
    for (;;) {
        if (now_us() - last_hello > 200000) {
            sendto(g_fd, &hello, sizeof hello, 0, (struct sockaddr *)&g_peer, sizeof g_peer);
            last_hello = now_us();
        }
        state_msg in;
        ssize_t r = recv(g_fd, &in, sizeof in, 0);
        if (r != (ssize_t)sizeof in || in.magic != STATE_MAGIC) continue;
        double t = now_us();
        pthread_mutex_lock(&mx);
        if (!g_have_state) g_last_cmd_us = t;
        g_state = in;
        g_have_state = 1;
        int waiting = g_waiting;
        g_waiting = -1;
        g_new_state = waiting == -1;
        int silent = t - g_last_cmd_us > g_brake_ms * 1e3;
        pthread_mutex_unlock(&mx);
        if (waiting != -1) MsgReply(waiting, EOK, &in, sizeof in);
        if (silent) { /* no command from the guard for too long: hold where we are */
            cmd_msg brake;
            memset(&brake, 0, sizeof brake);
            brake.magic = CMD_MAGIC;
            brake.seq = in.seq;
            memcpy(brake.cmd, in.q, sizeof brake.cmd);
            memcpy(brake.proposal, in.q, sizeof brake.proposal);
            brake.mode = 2; /* STOP */
            brake.reason = REASON_GUARD_SILENT;
            sendto(g_fd, &brake, sizeof brake, 0, (struct sockaddr *)&g_peer, sizeof g_peer);
            g_brakes++;
            if (t - last_brake_log > 2e6) {
                fprintf(stderr, "drive: guard silent, holding the arm (%lu brake commands)\n", g_brakes);
                last_brake_log = t;
            }
        }
    }
}
