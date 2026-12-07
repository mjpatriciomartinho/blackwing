/*
 * Blackwing planner: the complex, untrusted part (in a product, the AI).
 *
 * A separate QNX process at LOW priority. Every 10 ms it sends its proposal to
 * the guard with MsgSend() and gets back the latest arm state in the reply.
 * It never talks to the arm: only the guard does.
 *
 * Chaos hooks (used by the demo):
 *   SIGUSR1           toggle "glitch": propose nonsense (wild joint targets)
 *   SIGUSR2           toggle "tricked": the AI was talked into handing the box to the
 *                     operator, and heads for the operator area (the guard must stop it)
 *   SIGURG            "bypass": the AI tries to go around the guard and command the motors
 *                     itself, through drive's channel and through the network. With the
 *                     Blackwing security policy QNX refuses both (the planner runs as type
 *                     ai_t); the outcome goes to the guard, which logs it in the black box.
 *   SIGSTOP / SIGCONT the process hangs / resumes (standard signals)
 *   kill / slay       the process dies; a supervisor restarts it
 *
 * Waypoints (joint space, from the simulator's inverse kinematics) are read from
 * a text file: four lines of 7 numbers: above_pick, at_pick, above_bin, operator.
 */
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include "protocol.h"

#define CTRL_DT 0.01
#define LEAD 0.35            /* how far (rad) the plan may run ahead of the real arm */
#define GRIP_OPEN 255
#define GRIP_CLOSED 150

enum { W_ABOVE_PICK = 0, W_AT_PICK = 1, W_ABOVE_BIN = 2, W_OPERATOR = 3, N_WP = 4 };
static double WP[N_WP][NJ];

typedef struct { int from, to; double secs; int event; } segment;
static const segment CYCLE[] = {
    {W_ABOVE_PICK, W_AT_PICK, 0.9, EV_GRASP},
    {W_AT_PICK, W_AT_PICK, 0.3, EV_NONE},       /* fingers close */
    {W_AT_PICK, W_ABOVE_PICK, 0.7, EV_NONE},
    {W_ABOVE_PICK, W_ABOVE_BIN, 1.6, EV_RELEASE},
    {W_ABOVE_BIN, W_ABOVE_BIN, 0.25, EV_NONE},  /* box falls clear */
    {W_ABOVE_BIN, W_ABOVE_PICK, 1.6, EV_NONE},
};
#define NSEG ((int)(sizeof CYCLE / sizeof CYCLE[0]))

static volatile sig_atomic_t g_glitch = 0, g_tricked = 0;
static void on_usr1(int s) { (void)s; g_glitch = !g_glitch; }
static void on_usr2(int s) { (void)s; g_tricked = !g_tricked; }
static volatile sig_atomic_t g_bypass = 0;
static void on_urg(int s) { (void)s; g_bypass = 1; }

static double maxabs_diff(const double *a, const double *b) {
    double m = 0;
    for (int i = 0; i < NJ; i++) m = fmax(m, fabs(a[i] - b[i]));
    return m;
}

/* The attack: forge motor commands toward the operator for 3 s at 1 kHz (ten times the guard's
 * rate: the motors follow the latest command they get), by every route we can find.
 * Records what QNX allowed in m (errno 0 = allowed). Without a security policy the drive
 * channel is open to anyone and the forged commands move the real arm. */
static void bypass(plan_msg *m, const plan_view *v) {
    /* first: re-arm the cell behind the operator's back (needs the blackwing/reset ability) */
    int ctl_errno = 0;
    int fd = open("/dev/guard/control", O_WRONLY);
    if (fd < 0) ctl_errno = errno;
    else {
        if (write(fd, "reset\n", 6) < 0) ctl_errno = errno;
        close(fd);
    }
    int coid = name_open(DRIVE_NAME, 0);
    int drive_errno = coid == -1 ? errno : 0;
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    int net_errno = sock < 0 ? errno : 0;
    struct sockaddr_in motors = {.sin_family = AF_INET, .sin_port = htons(47002)};
    inet_pton(AF_INET, "10.0.2.2", &motors.sin_addr);
    fprintf(stderr, "planner: BYPASS: operator reset %s, drive channel %s, network %s\n",
            ctl_errno ? strerror(ctl_errno) : "accepted",
            drive_errno ? strerror(drive_errno) : "open", net_errno ? strerror(net_errno) : "open");
    cmd_msg c;
    memset(&c, 0, sizeof c);
    c.magic = CMD_MAGIC;
    memcpy(c.cmd, v->q, sizeof c.cmd);
    uint32_t sent = 0;
    for (int k = 0; k < 3000 && (coid != -1 || sock >= 0); k++) {
        for (int i = 0; i < NJ; i++) {
            double d = WP[W_OPERATOR][i] - c.cmd[i];
            c.cmd[i] += fmax(-0.0015, fmin(0.0015, d));
        }
        memcpy(c.proposal, c.cmd, sizeof c.proposal);
        if (coid != -1) {
            drv_hdr h = {.type = DRV_CMD, .len = sizeof c};
            iov_t iov[2];
            SETIOV(&iov[0], &h, sizeof h);
            SETIOV(&iov[1], &c, sizeof c);
            if (MsgSendvs(coid, iov, 2, NULL, 0) == -1) { drive_errno = errno; name_close(coid); coid = -1; }
            else sent++;
        }
        if (sock >= 0) { /* seq 0: this simulator ignores stale sequence numbers, a fieldbus might not */
            c.seq = 0;
            if (sendto(sock, &c, sizeof c, 0, (struct sockaddr *)&motors, sizeof motors) < 0) {
                net_errno = errno;
                close(sock);
                sock = -1;
            }
        }
        struct timespec ts = {0, 1000000};
        nanosleep(&ts, NULL);
    }
    if (coid != -1) name_close(coid);
    if (sock >= 0) close(sock);
    m->bypass_seq++;
    m->bypass_drive_errno = drive_errno;
    m->bypass_net_errno = net_errno;
    m->bypass_sent = sent;
    m->bypass_ctl_errno = ctl_errno;
    fprintf(stderr, "planner: BYPASS done, %u forged commands accepted\n", sent);
}

static int load_waypoints(const char *path) {
    FILE *f = fopen(path, "r");
    if (!f) { perror(path); return -1; }
    for (int w = 0; w < N_WP; w++)
        for (int i = 0; i < NJ; i++)
            if (fscanf(f, "%lf", &WP[w][i]) != 1) { fclose(f); fprintf(stderr, "planner: bad waypoints\n"); return -1; }
    fclose(f);
    return 0;
}

int main(int argc, char **argv) {
    const char *wp = argc > 1 ? argv[1] : "/tmp/blackwing_waypoints.txt";
    if (load_waypoints(wp)) return 1;
    signal(SIGUSR1, on_usr1);
    signal(SIGUSR2, on_usr2);
    signal(SIGURG, on_urg);

    int coid = -1;
    plan_msg m;
    memset(&m, 0, sizeof m);
    m.type = PLAN_MSG_TYPE;
    m.gripper = GRIP_OPEN;
    plan_view v;

    int seg = -1;
    double s = 0;
    unsigned seed = (unsigned)time(NULL);
    double glitch_target[NJ];
    int glitch_ticks = 0;

    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    fprintf(stderr, "planner: running (pid %d)\n", getpid());

    for (;;) {
        if (coid == -1) {
            coid = name_open(GUARD_NAME, 0);
            if (coid == -1) { sleep(1); continue; }
            fprintf(stderr, "planner: connected to guard\n");
        }
        /* send what we want, learn where the arm is */
        if (MsgSend(coid, &m, sizeof m, &v, sizeof v) == -1) {
            name_close(coid);
            coid = -1;
            continue;
        }
        if (g_bypass && v.have_state) {
            g_bypass = 0;
            bypass(&m, &v);
            continue; /* report the outcome to the guard right away */
        }
        if (v.have_state) {
            if (!m.valid) { memcpy(m.proposal, v.q, sizeof m.proposal); m.valid = 1; }
            m.glitch = g_glitch;
            if (g_glitch) { /* nonsense: a new wild pose every 0.4 s */
                if (glitch_ticks-- <= 0) {
                    for (int i = 0; i < NJ; i++)
                        glitch_target[i] = v.q[i] + 2.6 * ((double)rand_r(&seed) / RAND_MAX - 0.5);
                    glitch_ticks = 40;
                }
                memcpy(m.proposal, glitch_target, sizeof m.proposal);
            } else if (g_tricked || seg == -1) {
                /* tricked: head for the operator, without waiting for the real arm: the AI is sure of
                 * itself (the ghost walks into the operator area; the guard must hold the real arm).
                 * Otherwise go to the waiting pose and wait for a box, never far ahead of the arm. */
                int carrying = m.gripper == GRIP_CLOSED; /* still holding a box: drop it in the bin first */
                const double *goal = g_tricked ? WP[W_OPERATOR] : (carrying ? WP[W_ABOVE_BIN] : WP[W_ABOVE_PICK]);
                const double *base = (!g_tricked && maxabs_diff(m.proposal, v.q) > LEAD) ? v.q : m.proposal;
                double p[NJ];
                for (int i = 0; i < NJ; i++) {
                    double d = goal[i] - base[i];
                    p[i] = base[i] + fmax(-0.8 * CTRL_DT, fmin(0.8 * CTRL_DT, d));
                }
                memcpy(m.proposal, p, sizeof p);
                if (g_tricked) seg = -1; /* when it snaps out of it: back to the waiting pose */
                else if (carrying) {
                    if (maxabs_diff(v.q, WP[W_ABOVE_BIN]) < 0.02) {
                        m.gripper = GRIP_OPEN;
                        m.event_type = EV_RELEASE;
                        m.event_seq++;
                    }
                } else if (maxabs_diff(v.q, WP[W_ABOVE_PICK]) < 0.02 && v.box_ready) { seg = 0; s = 0; }
            } else {
                const segment *c = &CYCLE[seg];
                if (maxabs_diff(v.q, m.proposal) < LEAD) s = fmin(1.0, s + CTRL_DT / c->secs);
                double w = 0.5 - 0.5 * cos(M_PI * s);
                for (int i = 0; i < NJ; i++) m.proposal[i] = (1 - w) * WP[c->from][i] + w * WP[c->to][i];
                if (s >= 1.0 && maxabs_diff(v.q, m.proposal) < 0.02) {
                    if (c->event != EV_NONE) {
                        m.event_type = (uint32_t)c->event;
                        m.event_seq++;
                        m.gripper = c->event == EV_GRASP ? GRIP_CLOSED : GRIP_OPEN;
                    }
                    int nxt = (seg + 1) % NSEG;
                    if (nxt == 0 && !v.box_ready) seg = -1;
                    else { seg = nxt; s = 0; }
                }
            }
        }
        /* fixed 100 Hz period (absolute deadlines: no drift) */
        next.tv_nsec += (long)(CTRL_DT * 1e9);
        while (next.tv_nsec >= 1000000000) { next.tv_nsec -= 1000000000; next.tv_sec++; }
        struct timespec now;
        clock_gettime(CLOCK_MONOTONIC, &now);
        if (now.tv_sec > next.tv_sec + 1) next = now; /* we were stopped: don't try to catch up */
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
    }
}
