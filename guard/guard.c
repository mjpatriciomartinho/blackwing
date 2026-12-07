/*
 * Blackwing guard: deterministic safety monitor for a robot picking cell.
 *
 * The planner (complex, untrusted: in a product, an AI) PROPOSES joint targets.
 * The guard DECIDES what the arm actually does, with fixed rules and a fixed
 * time budget:
 *   - a person inside the protective zone        -> STOP (hold position)
 *   - a person in the warning zone               -> SLOW (speed scaled down)
 *   - proposal out of joint limits / NaN / jump  -> REJECT (hold)
 *   - planner silent for too long                -> HOLD
 *   - proposal outside the task and movement space -> HOLD at the boundary
 *   - emergency stop pressed                     -> STOP, latched until reset
 *   - otherwise                                  -> follow, rate limited
 *
 * EU Machinery Regulation 2023/1230, the AI-related measures this implements:
 *   EHSR 1.2.1  movement space: rules.conf 'space.allow' / 'space.deny' boxes, checked with
 *               forward kinematics of every proposal.
 *   EHSR 1.2.1  decision log: every safety decision goes to a black box (--blackbox), each
 *               record chained to the previous one with SHA-256 (EHSR 1.1.9: evidence of
 *               tampering).
 *   EHSR 1.2.1  stop and correct at all times: emergency stop latches until an explicit reset.
 *
 * Threads (QNX build), priorities chosen on purpose:
 *   link    (prio P)    UDP link to the simulated arm: state in, command out.
 *   timer   (prio P)    2 ms periodic timer measuring its own lateness (jitter):
 *                       proof that the guard keeps its timing under load.
 *   planner (floating)  QNX message-passing server for the planner process. It
 *                       inherits the priority of the client it serves (the planner
 *                       runs low), so serving it never delays the link thread.
 *   resmgr  (floating)  resource manager: the guard is also a small "device" in the
 *                       path name space, so any operator tool can use it:
 *                         cat /dev/guard/state      live decision, person distance, counters
 *                         cat /dev/guard/rules      the rules in force and their SHA-256
 *                         cat /dev/guard/log        the latest black-box records
 *                         echo stop  > /dev/guard/control   emergency stop (latched)
 *                         echo reset > /dev/guard/control   operator reset
 *                         echo reload > /dev/guard/control  reload rules.conf (the only way:
 *                                                           there is no reload signal)
 *                       /dev/guard/control is writable by root only (mode 0600), and
 *                       reset/reload also need the custom ability blackwing/reset, which
 *                       the security policy does not give the AI (type ai_t): the AI can
 *                       stop the machine but never re-arm it.
 *
 * Transport to the arm: --drive (QNX) goes through the drive process, the only one that
 * talks to the motors: the guard has no network at all and the security policy lets only
 * the guard reach drive's channel. Without --drive: --port N listens, or --connect
 * HOST:PORT calls the simulator itself over UDP (QNX in QEMU user networking: the Mac is
 * 10.0.2.2; also how the guard runs on macOS).
 * The same file builds on macOS (no message passing: the simulator then brings its
 * own planner) and on QNX 8.0 with qcc.
 */
#include <arpa/inet.h>
#include <errno.h>
#include <stdarg.h>
#include <math.h>
#include <netinet/in.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#ifdef __QNX__
#include <sys/iofunc.h>   /* before dispatch.h: defines the OCB type the resmgr uses */
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <sys/resmgr.h>
#include <sys/procmgr.h>
#endif
#include "protocol.h"
#include "sha256.h"

enum { MODE_RUN = 0, MODE_SLOW = 1, MODE_STOP = 2, MODE_HOLD = 3 };
enum { RSN_OK = 0, RSN_PERSON_NEAR = 1, RSN_PERSON_IN_ZONE = 2, RSN_BAD_PROPOSAL = 3,
       RSN_PLANNER_STALE = 4, RSN_STARTUP = 5, RSN_OUTSIDE_SPACE = 6, RSN_ESTOP = 7 };
static const char *MODE_NAMES[] = {"RUN", "SLOW", "STOP", "HOLD"};
static const char *REASON_NAMES[] = {"ok", "person near", "person in protective zone", "nonsense proposal",
                                     "planner silent", "startup", "outside movement space", "emergency stop",
                                     "guard silent (drive braked)"};

/* Franka Panda joint limits (rad), from the MuJoCo Menagerie model. */
static const double QMIN[NJ] = {-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973};
static const double QMAX[NJ] = { 2.8973,  1.7628,  2.8973, -0.0698,  2.8973,  3.7525,  2.8973};

#define TIMER_PERIOD_NS 2000000

/* ---------------------------------------------------------------- rules (rules.conf) */
/* Safety parameters: fixed, reviewed, not learned. Defaults below, overridden by the file. */
#define MAX_BOXES 8
typedef struct { char name[32]; double lo[3], hi[3]; } box3;
typedef struct {
    double vmax, max_jump, planner_timeout, stop_m, warn_m, margin;
    box3 allow[MAX_BOXES], deny[MAX_BOXES];
    int n_allow, n_deny;
    double base[3];
    char hash[65];
} rules_t;
#define RULES_DEFAULTS {.vmax = 2.0, .max_jump = 0.5, .planner_timeout = 0.25, .stop_m = 0.30, .warn_m = 0.60, \
                        .base = {0.0, -0.1, 0.7}, .hash = "none"}
static rules_t R = RULES_DEFAULTS;

/* Reads the rules file. Fails closed: an unknown key, a line it cannot read, a box too many or
 * a value that makes no sense rejects the whole file, and the rules in force stay as they were.
 * (A mistyped 'space.deny' line that is silently skipped would open the operator area.) */
static int load_rules(const char *path) {
    FILE *f = fopen(path, "r");
    if (!f) { perror(path); return -1; }
    static const rules_t defaults = RULES_DEFAULTS;
    rules_t n = defaults;
    sha256_ctx hc;
    sha256_init(&hc);
    char line[256];
    int lineno = 0;
    const char *err = NULL;
    while (!err && fgets(line, sizeof line, f)) {
        lineno++;
        size_t len = strlen(line);
        if (len == sizeof line - 1 && line[len - 1] != '\n') { err = "line too long"; break; }
        sha256_update(&hc, line, len);
        char *hash = strchr(line, '#');
        if (hash) *hash = 0;
        char key[64], name[32], extra[2];
        double v[6];
        if (sscanf(line, " %63s", key) != 1) continue; /* blank or comment */
        if (sscanf(line, " %63s = %lf %1s", key, &v[0], extra) == 2) {
            if (!strcmp(key, "speed.max_rad_s")) n.vmax = v[0];
            else if (!strcmp(key, "proposal.max_jump_rad")) n.max_jump = v[0];
            else if (!strcmp(key, "planner.timeout_s")) n.planner_timeout = v[0];
            else if (!strcmp(key, "person.stop_m")) n.stop_m = v[0];
            else if (!strcmp(key, "person.warn_m")) n.warn_m = v[0];
            else if (!strcmp(key, "space.margin_m")) n.margin = v[0];
            else err = "unknown rule";
        } else if ((!strcmp(key, "space.allow") || !strcmp(key, "space.deny")) &&
                   sscanf(line, " %63s %31s %lf %lf %lf %lf %lf %lf %1s", key, name, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], extra) == 8) {
            int allow = !strcmp(key, "space.allow");
            int *count = allow ? &n.n_allow : &n.n_deny;
            if (*count >= MAX_BOXES) { err = "too many boxes"; break; }
            box3 *b = allow ? &n.allow[(*count)++] : &n.deny[(*count)++];
            snprintf(b->name, sizeof b->name, "%s", name);
            for (int i = 0; i < 3; i++) {
                b->lo[i] = v[i];
                b->hi[i] = v[i + 3];
                if (!isfinite(v[i]) || !isfinite(v[i + 3]) || v[i] >= v[i + 3]) err = "box: min must be below max";
            }
        } else if (!strcmp(key, "robot.base") && sscanf(line, " robot.base %lf %lf %lf %1s", &v[0], &v[1], &v[2], extra) == 3) {
            memcpy(n.base, v, sizeof n.base);
        } else {
            err = "cannot read this line";
        }
    }
    fclose(f);
    if (!err) {
        lineno = 0;
        if (!(isfinite(n.vmax) && n.vmax > 0)) err = "speed.max_rad_s must be above 0";
        else if (!(isfinite(n.max_jump) && n.max_jump > 0)) err = "proposal.max_jump_rad must be above 0";
        else if (!(isfinite(n.planner_timeout) && n.planner_timeout > 0)) err = "planner.timeout_s must be above 0";
        else if (!(isfinite(n.stop_m) && isfinite(n.warn_m) && n.stop_m > 0 && n.warn_m > n.stop_m))
            err = "need 0 < person.stop_m < person.warn_m";
        else if (!(isfinite(n.margin) && n.margin >= 0)) err = "space.margin_m must be 0 or more";
        else if (!(isfinite(n.base[0]) && isfinite(n.base[1]) && isfinite(n.base[2]))) err = "robot.base must be three numbers";
        else if (n.n_allow == 0) err = "no space.allow box: the movement space is not defined";
    }
    if (err) {
        if (lineno) fprintf(stderr, "guard: rules %s line %d: %s. File rejected.\n", path, lineno, err);
        else fprintf(stderr, "guard: rules %s: %s. File rejected.\n", path, err);
        return -1;
    }
    sha256_final_hex(&hc, n.hash);
    R = n;
    fprintf(stderr, "guard: rules %s: vmax %.2f, person %.2f/%.2f m, %d allow + %d deny boxes, sha256 %.12s\n",
            path, R.vmax, R.stop_m, R.warn_m, R.n_allow, R.n_deny, R.hash);
    return 0;
}

/* ---------------------------------------------------------------- forward kinematics */
/* Franka Panda, modified DH (Craig), plus flange and fingertip centre. Checked against the
 * MuJoCo model: 0.000 mm error over 500 random poses. */
static void fk_tip(const double *q, double out[3]) {
    static const double DH[7][3] = {  /* alpha_{i-1}, a_{i-1}, d_i */
        {0, 0, 0.333}, {-M_PI / 2, 0, 0}, {M_PI / 2, 0, 0.316}, {M_PI / 2, 0.0825, 0},
        {-M_PI / 2, -0.0825, 0.384}, {M_PI / 2, 0, 0}, {M_PI / 2, 0.088, 0}};
    double M[4][4] = {{1, 0, 0, R.base[0]}, {0, 1, 0, R.base[1]}, {0, 0, 1, R.base[2]}, {0, 0, 0, 1}};
    for (int k = 0; k < 7; k++) {
        double ca = cos(DH[k][0]), sa = sin(DH[k][0]), ct = cos(q[k]), st = sin(q[k]);
        double a = DH[k][1], d = DH[k][2];
        double T[4][4] = {{ct, -st, 0, a}, {st * ca, ct * ca, -sa, -d * sa}, {st * sa, ct * sa, ca, d * ca}, {0, 0, 0, 1}};
        double N[4][4];
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++) {
                N[i][j] = 0;
                for (int m = 0; m < 4; m++) N[i][j] += M[i][m] * T[m][j];
            }
        memcpy(M, N, sizeof M);
    }
    const double z = 0.107 + 0.1034; /* flange + fingertip centre, along the last z axis */
    for (int i = 0; i < 3; i++) out[i] = M[i][3] + M[i][2] * z;
}

/* NULL if the point is inside the movement space, otherwise the name of the violated region. */
/* m > 0: deny boxes grown and allow boxes shrunk by m (the braking margin, for commands) */
static const char *space_violation_m(const double p[3], double m) {
    for (int k = 0; k < R.n_deny; k++) {
        const box3 *b = &R.deny[k];
        if (p[0] >= b->lo[0] - m && p[0] <= b->hi[0] + m && p[1] >= b->lo[1] - m && p[1] <= b->hi[1] + m &&
            p[2] >= b->lo[2] - m && p[2] <= b->hi[2] + m)
            return b->name;
    }
    if (R.n_allow == 0) return NULL;
    for (int k = 0; k < R.n_allow; k++) {
        const box3 *b = &R.allow[k];
        if (p[0] >= b->lo[0] + m && p[0] <= b->hi[0] - m && p[1] >= b->lo[1] + m && p[1] <= b->hi[1] - m &&
            p[2] >= b->lo[2] + m && p[2] <= b->hi[2] - m)
            return NULL;
    }
    return R.n_allow == 1 ? "beyond the allowed box" : "outside every allowed box";
}
static const char *space_violation(const double p[3]) { return space_violation_m(p, 0.0); }

/* How far (m) a point is out of the movement space with margin m: the depth inside a grown deny
 * box, or the distance to the nearest shrunk allow box, whichever is larger. 0 = inside. Used
 * when the arm is already out (at start, or after stricter rules): only steps that bring it
 * back are allowed. */
static double space_excess(const double p[3], double m) {
    double worst = 0;
    for (int k = 0; k < R.n_deny; k++) {
        const box3 *b = &R.deny[k];
        double depth = INFINITY;
        for (int i = 0; i < 3; i++) depth = fmin(depth, fmin(p[i] - (b->lo[i] - m), (b->hi[i] + m) - p[i]));
        if (depth >= 0) worst = fmax(worst, depth);
    }
    double nearest = R.n_allow ? INFINITY : 0;
    for (int k = 0; k < R.n_allow; k++) {
        const box3 *b = &R.allow[k];
        double d2 = 0;
        for (int i = 0; i < 3; i++) {
            double d = fmax(fmax((b->lo[i] + m) - p[i], p[i] - (b->hi[i] - m)), 0);
            d2 += d * d;
        }
        nearest = fmin(nearest, sqrt(d2));
    }
    return fmax(worst, nearest);
}

/* ---------------------------------------------------------------- black box */
/* Append-only decision log. Each record: seq|utc|sim_t|event|detail|prev_hash|hash, where
 * hash = sha256(prev_hash + "|" + seq|utc|sim_t|event|detail). Editing or deleting any record
 * breaks every hash after it (tools/bbverify.py checks the chain). */
static struct { FILE *f; unsigned long seq; char prev[65]; uint32_t records; } BB = {.prev = "0"};
/* the latest records, in memory: served at /dev/guard/log and streamed to the operator screen */
#define BB_RING 64
static char RING[BB_RING][1024];
static unsigned long RING_N;                 /* records ever written to the ring */
static char BB_HEAD[65] = "-";               /* hash of the latest record (guarded by RING_MX) */
static unsigned long BB_HEAD_SEQ;
static pthread_mutex_t RING_MX = PTHREAD_MUTEX_INITIALIZER;

static int bb_open(const char *path) {
    FILE *r = fopen(path, "r");
    if (r) { /* continue the chain of an existing log */
        char line[1024], last[1024] = "";
        while (fgets(line, sizeof line, r)) if (line[0] != '#') strcpy(last, line);
        fclose(r);
        char *bar = strrchr(last, '|');
        if (bar && strlen(bar + 1) >= 64) {
            memcpy(BB.prev, bar + 1, 64);
            BB.prev[64] = 0;
            BB.seq = strtoul(last, NULL, 10) + 1;
        }
    }
    BB.f = fopen(path, "a");
    if (!BB.f) perror(path);
    return BB.f ? 0 : -1;
}

static void bb_log(double sim_t, const char *event, const char *fmt, ...) {
    char detail[600], body[800], hex[65];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(detail, sizeof detail, fmt, ap);
    va_end(ap);
    time_t now = time(NULL);
    struct tm tm;
    gmtime_r(&now, &tm);
    char utc[32];
    strftime(utc, sizeof utc, "%Y-%m-%dT%H:%M:%SZ", &tm);
    snprintf(body, sizeof body, "%lu|%s|%.3f|%s|%s", BB.seq, utc, sim_t, event, detail);
    sha256_ctx c;
    sha256_init(&c);
    sha256_update(&c, BB.prev, strlen(BB.prev));
    sha256_update(&c, "|", 1);
    sha256_update(&c, body, strlen(body));
    sha256_final_hex(&c, hex);
    if (BB.f && (fprintf(BB.f, "%s|%s|%s\n", body, BB.prev, hex) < 0 || fflush(BB.f) != 0)) {
        static int warned;
        if (!warned++) fprintf(stderr, "guard: BLACK BOX WRITE FAILED (%s): records are no longer saved\n", strerror(errno));
    }
    pthread_mutex_lock(&RING_MX);
    snprintf(RING[RING_N % BB_RING], sizeof RING[0], "%s|%s|%s", body, BB.prev, hex);
    RING_N++;
    memcpy(BB_HEAD, hex, sizeof BB_HEAD);
    BB_HEAD_SEQ = BB.seq;
    pthread_mutex_unlock(&RING_MX);
    memcpy(BB.prev, hex, sizeof hex);
    BB.seq++;
    BB.records++;
}

static volatile sig_atomic_t g_stop = 0, g_reload = 0;
/* one-shot requests from /dev/guard/control, consumed by the link thread */
static int g_ctl_stop = 0, g_ctl_reset = 0;
static int take(int *flag) { return __atomic_exchange_n(flag, 0, __ATOMIC_SEQ_CST); }
static void on_sig(int s) { (void)s; g_stop = 1; }

static double now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1e6 + ts.tv_nsec / 1e3;
}

#ifdef __APPLE__
/* macOS lacks POSIX clock_nanosleep: sleep the remaining relative time (no real-time guarantee). */
#define TIMER_ABSTIME 1
static int clock_nanosleep(clockid_t c, int flags, const struct timespec *t, struct timespec *rem) {
    (void)flags; (void)rem;
    struct timespec now, d;
    clock_gettime(c, &now);
    d.tv_sec = t->tv_sec - now.tv_sec;
    d.tv_nsec = t->tv_nsec - now.tv_nsec;
    if (d.tv_nsec < 0) { d.tv_nsec += 1000000000; d.tv_sec--; }
    return d.tv_sec < 0 ? 0 : nanosleep(&d, NULL);
}
#endif

static double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

/* ---------------------------------------------------------------- shared state */
static struct {
    pthread_mutex_t mx;           /* QNX mutexes use priority inheritance by default */
    /* latest planner message */
    int have_plan;
    double proposal[NJ];
    uint32_t gripper, event_seq, event_type, glitch;
    double plan_at_us, plan_period_ms;
    /* the planner's latest attempt to go around the guard */
    uint32_t bypass_seq, bypass_sent;
    int32_t bypass_drive_errno, bypass_net_errno, bypass_ctl_errno;
    int bypass_new;
    /* a write to /dev/guard/control that the guard refused (resource manager thread) */
    int ctl_denied_new;
    char ctl_denied[200];
    /* latest arm state, for the planner's view */
    int have_state;
    double t, q[NJ];
    uint32_t box_ready;
    /* timer jitter */
    double jitter_window_us, jitter_published_us;
    /* the latest decision, for /dev/guard/state */
    cmd_msg last;
    double last_hand_m;
    int have_last;
} S = {.mx = PTHREAD_MUTEX_INITIALIZER, .gripper = 255};

/* ---------------------------------------------------------------- the decision */
typedef struct {
    int have_cmd;
    double cmd[NJ];
    double last_t;
    int estop;                     /* latched emergency stop */
    uint32_t last_mode, last_reason;
    uint32_t space_blocks, estops, rejects;
    double next_heartbeat;
} guard_state;

/* The whole safety decision. Pure function of (state, proposal, previous command, rules). */
static void decide(guard_state *g, const state_msg *in, const double *proposal, double proposal_age,
                   cmd_msg *out) {
    double dt = g->have_cmd ? clampd(in->t - g->last_t, 0.0, 0.05) : 0.0;
    g->last_t = in->t;
    if (!g->have_cmd) { /* start from where the arm is */
        memcpy(g->cmd, in->q, sizeof g->cmd);
        g->have_cmd = 1;
    }
    int ctl_stop = take(&g_ctl_stop), ctl_reset = take(&g_ctl_reset);
    if ((in->flags & FLAG_ESTOP) || ctl_stop) {
        if (!g->estop) {
            g->estops++;
            bb_log(in->t, "ESTOP", "emergency stop (%s): arm stopped, latched",
                   (in->flags & FLAG_ESTOP) ? "stop button" : "echo stop > /dev/guard/control");
        }
        g->estop = 1;
    } else if (g->estop && ((in->flags & FLAG_RESET) || ctl_reset)) {
        g->estop = 0;
        bb_log(in->t, "RESET", "operator reset after emergency stop (%s)",
               (in->flags & FLAG_RESET) ? "reset button" : "echo reset > /dev/guard/control");
    }

    uint32_t mode = MODE_RUN, reason = RSN_OK;
    double speed = 1.0;

    /* invalid: impossible for this arm (NaN, joint limits). jump: too far from where the arm is.
     * A valid pose is checked against the movement space first, so a target far outside the
     * space is reported as such, not just as a jump. */
    int invalid = 0, jump = 0;
    for (int i = 0; i < NJ; i++) {
        double p = proposal[i];
        if (!isfinite(p) || p < QMIN[i] || p > QMAX[i]) invalid = 1;
        else if (fabs(p - in->q[i]) > R.max_jump) jump = 1;
    }
    int bad = invalid || jump;
    fk_tip(in->q, out->tip);
    const char *outside = NULL;
    if (!invalid) {
        fk_tip(proposal, out->proposal_tip);
        outside = space_violation(out->proposal_tip);
    } else {
        memcpy(out->proposal_tip, out->tip, sizeof out->tip);
    }

    if (g->estop) {
        mode = MODE_STOP; reason = RSN_ESTOP; speed = 0.0;
    } else if (!(in->hand_dist >= R.stop_m)) { /* also when the scanner sends NaN: no reading = stop */
        mode = MODE_STOP; reason = RSN_PERSON_IN_ZONE; speed = 0.0;
    } else if (proposal_age > R.planner_timeout) {
        mode = MODE_HOLD; reason = RSN_PLANNER_STALE; speed = 0.0;
    } else if (invalid) {
        mode = MODE_HOLD; reason = RSN_BAD_PROPOSAL; speed = 0.0;
    } else if (outside) {
        mode = MODE_HOLD; reason = RSN_OUTSIDE_SPACE; speed = 0.0;
    } else if (bad) {
        mode = MODE_HOLD; reason = RSN_BAD_PROPOSAL; speed = 0.0;
    } else if (in->hand_dist < R.warn_m) {
        mode = MODE_SLOW; reason = RSN_PERSON_NEAR;
        speed = clampd((in->hand_dist - R.stop_m) / (R.warn_m - R.stop_m), 0.1, 1.0);
    }

    double step = R.vmax * speed * dt;
    if (speed > 0.0) {
        double next[NJ], now_tip[3], next_tip[3];
        for (int i = 0; i < NJ; i++)
            next[i] = clampd(g->cmd[i] + clampd(proposal[i] - g->cmd[i], -step, step), QMIN[i], QMAX[i]);
        /* The target is inside the space, but the way there is a straight line in joint space,
         * which can bulge out of a box in Cartesian space. So every command is checked too, with
         * the braking margin (space.margin_m): a real arm stopped at the edge travels a little
         * further. The guard never sends a command that takes the tool tip out of that space. */
        fk_tip(g->cmd, now_tip);
        fk_tip(next, next_tip);
        const char *step_out = space_violation_m(next_tip, R.margin);
        /* Already outside (at start, or after stricter rules): only a step that brings it back. */
        if (step_out && !(space_violation_m(now_tip, R.margin) &&
                          space_excess(next_tip, R.margin) < space_excess(now_tip, R.margin))) {
            mode = MODE_HOLD; reason = RSN_OUTSIDE_SPACE; speed = 0.0;
            outside = step_out;
        } else {
            memcpy(g->cmd, next, sizeof next);
        }
    }
    /* speed == 0: keep the last command, the servos hold position */
    for (int i = 0; i < NJ; i++) out->cmd[i] = g->cmd[i];
    out->mode = mode;
    out->reason = reason;

    /* black box: every change of decision, with what the planner wanted and why */
    if (mode != g->last_mode || reason != g->last_reason) {
        if (reason == RSN_OUTSIDE_SPACE) g->space_blocks++;
        if (reason == RSN_BAD_PROPOSAL) g->rejects++;
        char age[32];
        if (proposal_age > 1e3) snprintf(age, sizeof age, "none yet");
        else snprintf(age, sizeof age, "%.0f ms", proposal_age * 1e3);
        bb_log(in->t, "DECISION", "%s: %s%s%s%s | tip %.3f %.3f %.3f | wanted %.3f %.3f %.3f | person %.2f m | planner age %s",
               MODE_NAMES[mode], REASON_NAMES[reason],
               reason == RSN_OUTSIDE_SPACE ? " (" : "", reason == RSN_OUTSIDE_SPACE ? outside : "", reason == RSN_OUTSIDE_SPACE ? ")" : "",
               out->tip[0], out->tip[1], out->tip[2], out->proposal_tip[0], out->proposal_tip[1], out->proposal_tip[2],
               in->hand_dist, age);
        g->last_mode = mode;
        g->last_reason = reason;
    }
    if (in->t >= g->next_heartbeat) {
        bb_log(in->t, "HEARTBEAT", "%s | space blocks %u, rejects %u, estops %u | rules sha256 %.16s",
               MODE_NAMES[mode], g->space_blocks, g->rejects, g->estops, R.hash);
        g->next_heartbeat = in->t + 10.0;
    }
    out->bb_records = BB.records;
    out->space_blocks = g->space_blocks;
    out->estops = g->estops;
    out->rejects = g->rejects;
}

/* ---------------------------------------------------------------- threads */
static void set_prio(int prio, const char *who) {
    if (prio <= 0) return;
    struct sched_param sp = {.sched_priority = prio};
    int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (rc) fprintf(stderr, "guard: %s: SCHED_FIFO %d not set (%s)\n", who, prio, strerror(rc));
    else fprintf(stderr, "guard: %s thread at SCHED_FIFO priority %d\n", who, prio);
}

static int g_prio = 0;
static const char *g_rules_path = NULL;

static void name_thread(const char *name) {
#ifdef __QNX__
    pthread_setname_np(pthread_self(), name);
#else
    (void)name;
#endif
}

/* Periodic 2 ms timer: how late does it wake up? On a real-time OS, at high
 * priority, this stays small no matter what lower-priority work is running. */
static void *timer_thread(void *arg) {
    (void)arg;
    name_thread("timer 2ms");
    set_prio(g_prio, "timer");
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    int n = 0;
    double prev_us = -1;
    while (!g_stop) {
        next.tv_nsec += TIMER_PERIOD_NS;
        while (next.tv_nsec >= 1000000000) { next.tv_nsec -= 1000000000; next.tv_sec++; }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        struct timespec woke;
        clock_gettime(CLOCK_MONOTONIC, &woke);
        /* Jitter: how far each period strays from 2 ms. (Not the delay from the requested wake-up
         * time: QNX fires timers on the system clock tick, 1 ms by default, so that delay is mostly
         * the rounding to the next tick, the same every time.) */
        double woke_us = woke.tv_sec * 1e6 + woke.tv_nsec / 1e3;
        double late = prev_us < 0 ? 0 : fabs(woke_us - prev_us - TIMER_PERIOD_NS / 1e3);
        prev_us = woke_us;
        pthread_mutex_lock(&S.mx);
        if (late > S.jitter_window_us) S.jitter_window_us = late;
        if (++n >= 50) { /* publish the worst of the last 100 ms */
            S.jitter_published_us = S.jitter_window_us;
            S.jitter_window_us = 0;
            n = 0;
        }
        pthread_mutex_unlock(&S.mx);
    }
    return NULL;
}

#ifdef __QNX__
/* Message-passing server: the planner MsgSend()s its proposal, we MsgReply() with
 * the latest arm state. No priority set here on purpose: a QNX server thread runs
 * at the priority of the client it is serving (priority inheritance). */
static void *planner_server(void *arg) {
    name_attach_t *att = arg;
    name_thread("planner server");
    union {
        struct _pulse pulse;
        uint16_t type;
        plan_msg plan;
        char raw[256];
    } msg;
    while (!g_stop) {
        int rcvid = MsgReceive(att->chid, &msg, sizeof msg, NULL);
        if (rcvid == -1) continue;
        if (rcvid == 0) { /* pulse */
            if (msg.pulse.code == _PULSE_CODE_DISCONNECT) ConnectDetach(msg.pulse.scoid);
            continue;
        }
        if (msg.type == _IO_CONNECT) { MsgReply(rcvid, EOK, NULL, 0); continue; }
        if (msg.type != PLAN_MSG_TYPE) { MsgError(rcvid, ENOSYS); continue; }

        plan_view view;
        double t = now_us();
        pthread_mutex_lock(&S.mx);
        if (msg.plan.valid) {
            if (S.have_plan) S.plan_period_ms = 0.9 * S.plan_period_ms + 0.1 * (t - S.plan_at_us) / 1e3;
            memcpy(S.proposal, msg.plan.proposal, sizeof S.proposal);
            S.gripper = msg.plan.gripper;
            S.event_seq = msg.plan.event_seq;
            S.event_type = msg.plan.event_type;
            S.glitch = msg.plan.glitch;
            if (msg.plan.bypass_seq != S.bypass_seq) {
                /* a restarted planner starts again from 0: that is not an attempt */
                S.bypass_new = msg.plan.bypass_seq != 0;
                S.bypass_seq = msg.plan.bypass_seq;
                S.bypass_drive_errno = msg.plan.bypass_drive_errno;
                S.bypass_net_errno = msg.plan.bypass_net_errno;
                S.bypass_sent = msg.plan.bypass_sent;
                S.bypass_ctl_errno = msg.plan.bypass_ctl_errno;
            }
            S.plan_at_us = t;
            S.have_plan = 1;
        }
        view.t = S.t;
        memcpy(view.q, S.q, sizeof view.q);
        view.box_ready = S.box_ready;
        view.have_state = S.have_state;
        pthread_mutex_unlock(&S.mx);
        MsgReply(rcvid, EOK, &view, sizeof view);
    }
    return NULL;
}

/* ---------------------------------------------------------------- resource manager */
/* /dev/guard/{state,rules,log,control}. Each read renders a text snapshot of the file at
 * offset 0 and serves it in pieces; control accepts the words stop, reset, reload. */
static iofunc_attr_t A_STATE, A_RULES, A_LOG, A_CONTROL;
static int g_aid_reset = -1;  /* custom ability "blackwing/reset" (procmgr_ability_create) */
static char SNAP[4][BB_RING * 1024 + 4096];
static size_t SNAP_LEN[4];

static size_t render(iofunc_attr_t *a, char *b, size_t cap) {
    size_t n = 0;
#define OUT(...) do { int w_ = snprintf(b + n, n < cap ? cap - n : 0, __VA_ARGS__); if (w_ > 0) n += (size_t)w_; if (n > cap) n = cap; } while (0)
    if (a == &A_STATE) {
        pthread_mutex_lock(&S.mx);
        cmd_msg c = S.last;
        double hand = S.last_hand_m;
        int have = S.have_last;
        pthread_mutex_unlock(&S.mx);
        static const char *PS[] = {"none", "ok", "glitch", "stale"};
        if (!have) { OUT("state      waiting for the arm\n"); return n; }
        OUT("mode            %s\n", MODE_NAMES[c.mode]);
        OUT("reason          %s\n", REASON_NAMES[c.reason]);
        OUT("person_m        %.2f\n", hand);
        OUT("planner         %s, last message %.0f ms ago\n", PS[c.planner_state & 3], c.planner_age_ms);
        OUT("tip_m           %.3f %.3f %.3f\n", c.tip[0], c.tip[1], c.tip[2]);
        OUT("wanted_tip_m    %.3f %.3f %.3f\n", c.proposal_tip[0], c.proposal_tip[1], c.proposal_tip[2]);
        OUT("decide_us       %.0f\n", c.loop_us);
        OUT("timer_late_us   %.0f\n", c.jitter_us);
        OUT("blackbox        %u records\n", c.bb_records);
        pthread_mutex_lock(&RING_MX);   /* the latest record: bbverify --head checks a copy of the log ends here */
        OUT("blackbox_head   %lu %s\n", BB_HEAD_SEQ, BB_HEAD);
        pthread_mutex_unlock(&RING_MX);
        OUT("space_blocks    %u\nestops          %u\nrejects         %u\n", c.space_blocks, c.estops, c.rejects);
        OUT("rules_sha256    %s\n", R.hash);
    } else if (a == &A_RULES) {
        OUT("# rules in force: %s\n# sha256 %s\n", g_rules_path ? g_rules_path : "(built-in defaults)", R.hash);
        FILE *f = g_rules_path ? fopen(g_rules_path, "r") : NULL;
        if (f) { char line[256]; while (fgets(line, sizeof line, f)) OUT("%s", line); fclose(f); }
    } else if (a == &A_LOG) {
        pthread_mutex_lock(&RING_MX);
        unsigned long first = RING_N > BB_RING ? RING_N - BB_RING : 0;
        for (unsigned long i = first; i < RING_N; i++) OUT("%s\n", RING[i % BB_RING]);
        pthread_mutex_unlock(&RING_MX);
    } else if (a == &A_CONTROL) {
        OUT("write one word: stop | reset | reload\n");
    }
#undef OUT
    return n;
}

static int io_read(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb) {
    int st = iofunc_read_verify(ctp, msg, ocb, NULL);
    if (st != EOK) return st;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) return ENOSYS;
    iofunc_attr_t *a = ocb->attr;
    int k = a == &A_STATE ? 0 : a == &A_RULES ? 1 : a == &A_LOG ? 2 : 3;
    if (ocb->offset == 0) SNAP_LEN[k] = render(a, SNAP[k], sizeof SNAP[k]);
    size_t off = (size_t)ocb->offset, left = off < SNAP_LEN[k] ? SNAP_LEN[k] - off : 0;
    size_t nb = left < msg->i.nbytes ? left : msg->i.nbytes;
    MsgReply(ctp->rcvid, (long)nb, SNAP[k] + off, nb);
    ocb->offset += nb;
    return _RESMGR_NOREPLY;
}

static int io_write(resmgr_context_t *ctp, io_write_t *msg, RESMGR_OCB_T *ocb) {
    int st = iofunc_write_verify(ctp, msg, ocb, NULL);
    if (st != EOK) return st;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) return ENOSYS;
    if (ocb->attr != &A_CONTROL) return EACCES;
    char buf[64];
    size_t n = msg->i.nbytes < sizeof buf - 1 ? msg->i.nbytes : sizeof buf - 1;
    if (resmgr_msgget(ctp, buf, n, sizeof msg->i) == -1) return errno;
    buf[n] = 0;
    char word[16] = "";
    sscanf(buf, "%15s", word);
    /* stop: anyone who may open the file (stopping is the safe direction).
     * reset and reload put the machine back to work or change its limits: only clients with
     * the custom ability blackwing/reset (the operator's console; the AI's type ai_t lacks it). */
    if (strcmp(word, "stop") && (!strcmp(word, "reset") || !strcmp(word, "reload"))) {
        struct _client_able able = {.ability = (unsigned)g_aid_reset, .flags = 0, .range_lo = 0, .range_hi = 0};
        if (g_aid_reset < 0 || ConnectClientInfoAble(ctp->info.scoid, NULL, 0, &able, 1) == -1 || !able.flags) {
            char who[64] = "";
            char path[48];
            snprintf(path, sizeof path, "/proc/%d/exefile", ctp->info.pid);
            FILE *f = fopen(path, "r");
            if (f) {
                if (fgets(who, sizeof who, f)) {
                    char *nl = strchr(who, '\n');
                    if (nl) *nl = 0;
                    char *sl = strrchr(who, '/');
                    if (sl) memmove(who, sl + 1, strlen(sl));
                }
                fclose(f);
            }
            pthread_mutex_lock(&S.mx);
            snprintf(S.ctl_denied, sizeof S.ctl_denied, "write '%s' to /dev/guard/control from %s (pid %d) "
                     "DENIED: no blackwing/reset ability", word, who[0] ? who : "?", ctp->info.pid);
            S.ctl_denied_new = 1;
            pthread_mutex_unlock(&S.mx);
            return EPERM;
        }
    }
    if (!strcmp(word, "stop")) __atomic_store_n(&g_ctl_stop, 1, __ATOMIC_SEQ_CST);
    else if (!strcmp(word, "reset")) __atomic_store_n(&g_ctl_reset, 1, __ATOMIC_SEQ_CST);
    else if (!strcmp(word, "reload")) g_reload = 1;
    else return EINVAL;
    _IO_SET_WRITE_NBYTES(ctp, msg->i.nbytes);
    return EOK;
}

static void *resmgr_thread(void *arg) {
    (void)arg;
    name_thread("resmgr /dev/guard");
    static resmgr_connect_funcs_t cf;
    static resmgr_io_funcs_t io;
    dispatch_t *dpp = dispatch_create();
    if (!dpp) { perror("dispatch_create"); return NULL; }
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &cf, _RESMGR_IO_NFUNCS, &io);
    io.read = io_read;
    io.write = io_write;
    /* root has it by default; a security policy decides per type (blackwing.pol: not ai_t) */
    g_aid_reset = procmgr_ability_create("blackwing/reset", PROCMGR_ADN_ROOT);
    if (g_aid_reset < 0) fprintf(stderr, "guard: blackwing/reset ability: %s\n", strerror(-g_aid_reset));
    struct { iofunc_attr_t *a; const char *path; mode_t mode; } files[] = {
        {&A_STATE, "/dev/guard/state", 0444}, {&A_RULES, "/dev/guard/rules", 0444},
        {&A_LOG, "/dev/guard/log", 0444}, {&A_CONTROL, "/dev/guard/control", 0600}};
    for (size_t i = 0; i < sizeof files / sizeof files[0]; i++) {
        iofunc_attr_init(files[i].a, S_IFREG | files[i].mode, NULL, NULL);
        if (resmgr_attach(dpp, NULL, files[i].path, _FTYPE_ANY, 0, &cf, &io, files[i].a) == -1)
            perror(files[i].path);
    }
    fprintf(stderr, "guard: resource manager at /dev/guard/{state,rules,log,control}\n");
    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    while (!g_stop) {
        dispatch_context_t *c = dispatch_block(ctp);
        if (c) { ctp = c; dispatch_handler(ctp); }
    }
    return NULL;
}
#endif

/* ---------------------------------------------------------------- link to the arm */
/* Either UDP straight to the simulator, or (QNX, --drive) message passing to the drive process. */
static int g_fd = -1;
static struct sockaddr_in g_from;
static socklen_t g_fromlen;
#ifdef __QNX__
static int g_drive = 0, g_drive_coid = -1;

static int drive_connect(void) {
    while (!g_stop && g_drive_coid == -1) {
        g_drive_coid = name_open(DRIVE_NAME, 0);
        if (g_drive_coid == -1) { fprintf(stderr, "guard: waiting for drive (%s)\n", strerror(errno)); sleep(1); }
        else fprintf(stderr, "guard: connected to drive at /dev/name/local/%s\n", DRIVE_NAME);
    }
    return g_drive_coid;
}
static void drive_lost(void) {
    if (g_drive_coid != -1) name_close(g_drive_coid);
    g_drive_coid = -1;
}
#endif

/* next arm state: 1 got one, 0 timeout (200 ms), -1 fatal */
static int link_recv(state_msg *in) {
#ifdef __QNX__
    if (g_drive) {
        if (drive_connect() == -1) return -1;
        drv_hdr h = {.type = DRV_STATE};
        uint64_t timeout = 200000000ull;
        TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY, NULL, &timeout, NULL);
        if (MsgSend(g_drive_coid, &h, sizeof h, in, sizeof *in) == -1) {
            if (errno != ETIMEDOUT && errno != EINTR) drive_lost();
            return 0;
        }
        return in->magic == STATE_MAGIC;
    }
#endif
    g_fromlen = sizeof g_from;
    ssize_t r = recvfrom(g_fd, in, sizeof *in, 0, (struct sockaddr *)&g_from, &g_fromlen);
    if (r < 0) return (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) ? 0 : -1;
    return r == (ssize_t)sizeof *in && in->magic == STATE_MAGIC;
}

static void link_send_cmd(const cmd_msg *out) {
#ifdef __QNX__
    if (g_drive) {
        drv_hdr h = {.type = DRV_CMD, .len = sizeof *out};
        iov_t iov[2];
        SETIOV(&iov[0], &h, sizeof h);
        SETIOV(&iov[1], (void *)out, sizeof *out);
        if (g_drive_coid != -1 && MsgSendvs(g_drive_coid, iov, 2, NULL, 0) == -1) drive_lost();
        return;
    }
#endif
    sendto(g_fd, out, sizeof *out, 0, (struct sockaddr *)&g_from, g_fromlen);
}

static void link_send_event(const char *text) {
    size_t len = strlen(text);
#ifdef __QNX__
    if (g_drive) {
        drv_hdr h = {.type = DRV_EVENT, .len = (uint32_t)len};
        iov_t iov[2];
        SETIOV(&iov[0], &h, sizeof h);
        SETIOV(&iov[1], (void *)text, len);
        if (g_drive_coid != -1 && MsgSendvs(g_drive_coid, iov, 2, NULL, 0) == -1) drive_lost();
        return;
    }
#endif
    char pkt[4 + 1024];
    uint32_t magic = EVENT_MAGIC;
    if (len > 1024) len = 1024;
    memcpy(pkt, &magic, 4);
    memcpy(pkt + 4, text, len);
    sendto(g_fd, pkt, 4 + len, 0, (struct sockaddr *)&g_from, g_fromlen);
}

static const char *errname(int e) { return e ? strerror(e) : "allowed"; }

int main(int argc, char **argv) {
    int port = 47001;
    const char *connect_to = NULL, *rules_path = NULL, *bb_path = NULL;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--port") && i + 1 < argc) port = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--connect") && i + 1 < argc) connect_to = argv[++i];
        else if (!strcmp(argv[i], "--prio") && i + 1 < argc) g_prio = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--rules") && i + 1 < argc) rules_path = argv[++i];
        else if (!strcmp(argv[i], "--blackbox") && i + 1 < argc) bb_path = argv[++i];
#ifdef __QNX__
        else if (!strcmp(argv[i], "--drive")) g_drive = 1;
#endif
        else {
            fprintf(stderr, "usage: guard [--drive | --port N | --connect HOST:PORT] [--prio P] [--rules FILE] [--blackbox FILE]\n");
            return 2;
        }
    }
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    /* No reload on SIGHUP: a signal needs no ability, only the same user, and the AI runs as
     * root too. Rules are reloaded through /dev/guard/control, which asks for blackwing/reset. */
    signal(SIGHUP, SIG_IGN);
    g_rules_path = rules_path;
    if (rules_path && load_rules(rules_path)) return 1;
    if (bb_path && bb_open(bb_path)) { fprintf(stderr, "guard: no black box, not starting\n"); return 1; }
    bb_log(0, "START", "guard started | rules %s sha256 %s | %d allow, %d deny boxes | vmax %.2f rad/s",
           rules_path ? rules_path : "(defaults)", R.hash, R.n_allow, R.n_deny, R.vmax);
    name_thread("link (decide)");
    set_prio(g_prio, "link");

    pthread_t tt;
    pthread_create(&tt, NULL, timer_thread, NULL);
#ifdef __QNX__
    name_attach_t *att = name_attach(NULL, GUARD_NAME, 0);
    if (!att) { perror("name_attach"); return 1; }
    pthread_t pt;
    pthread_attr_t pa;
    pthread_attr_init(&pa);
    pthread_attr_setinheritsched(&pa, PTHREAD_INHERIT_SCHED);
    pthread_create(&pt, &pa, planner_server, att);
    fprintf(stderr, "guard: planner server at /dev/name/local/%s\n", GUARD_NAME);
    pthread_t rt;
    pthread_create(&rt, &pa, resmgr_thread, NULL);
#endif

    struct sockaddr_in peer = {0};
#ifdef __QNX__
    if (g_drive) { connect_to = NULL; fprintf(stderr, "guard: no network: the arm is reached through drive\n"); }
    else
#endif
    {
    g_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (g_fd < 0) { perror("socket"); return 1; }
    if (connect_to) {
        char host[64];
        const char *colon = strrchr(connect_to, ':');
        if (!colon || colon - connect_to >= (long)sizeof host) { fprintf(stderr, "guard: bad --connect\n"); return 2; }
        memcpy(host, connect_to, colon - connect_to);
        host[colon - connect_to] = 0;
        peer.sin_family = AF_INET;
        peer.sin_port = htons((uint16_t)atoi(colon + 1));
        if (inet_pton(AF_INET, host, &peer.sin_addr) != 1) { fprintf(stderr, "guard: bad host %s\n", host); return 2; }
        fprintf(stderr, "guard: calling simulator at %s\n", connect_to);
    } else {
        struct sockaddr_in addr = {0};
        addr.sin_family = AF_INET;
        addr.sin_port = htons((uint16_t)port);
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        if (bind(g_fd, (struct sockaddr *)&addr, sizeof addr) < 0) { perror("bind"); return 1; }
        fprintf(stderr, "guard: listening on udp/%d\n", port);
    }
    struct timeval tv = {.tv_sec = 0, .tv_usec = 200000};
    setsockopt(g_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    }
    const uint32_t hello = HELLO_MAGIC;
    double last_hello = 0;

    guard_state g = {0};
    uint32_t counts[sizeof REASON_NAMES / sizeof REASON_NAMES[0]] = {0};
    int bad_state = 0;
    double worst_us = 0, t_report = now_us();
    unsigned long n = 0;
    unsigned long ev_sent = 0;   /* black-box records already streamed to the simulator */

    while (!g_stop) {
        if (connect_to && now_us() - last_hello > 200000) { /* say hello, keeps the NAT path open */
            sendto(g_fd, &hello, sizeof hello, 0, (struct sockaddr *)&peer, sizeof peer);
            last_hello = now_us();
        }
        if (g_reload && rules_path) {
            g_reload = 0;
            if (!load_rules(rules_path)) bb_log(0, "RULES", "rules reloaded, sha256 %s", R.hash);
            else bb_log(0, "RULES", "reload REJECTED (%s cannot be used): the rules in force stay, sha256 %s", rules_path, R.hash);
        }
        state_msg in;
        int r = link_recv(&in);
        if (r < 0) { perror("guard: link"); break; }
        if (r == 0) continue;
        int finite = isfinite(in.t);
        for (int i = 0; i < NJ; i++) finite = finite && isfinite(in.q[i]);
        if (!finite) { /* a broken encoder: no command at all, drive brakes when the guard says nothing */
            if (!bad_state) bb_log(0, "FAULT", "arm state with NaN joint positions: no commands until it is valid again");
            bad_state = 1;
            continue;
        }
        if (bad_state) { bad_state = 0; g.have_cmd = 0; bb_log(in.t, "FAULT", "arm state valid again"); }
        double t0 = now_us();
        if (in.seq == 0) { /* simulator restarted: resend the recent history of the black box */
            g.have_cmd = 0;
            g.next_heartbeat = 0;
            ev_sent = RING_N > 24 ? RING_N - 24 : 0;
        }

        cmd_msg out;
        memset(&out, 0, sizeof out);
        out.magic = CMD_MAGIC;
        out.seq = in.seq;

        double proposal[NJ], age;
        pthread_mutex_lock(&S.mx);
        S.t = in.t;
        memcpy(S.q, in.q, sizeof S.q);
        S.box_ready = (in.flags & FLAG_BOX_READY) != 0;
        S.have_state = 1;
        if (in.flags & FLAG_SIM_PLANNER) {
            memcpy(proposal, in.proposal, sizeof proposal);
            age = in.proposal_age;
            out.planner_state = PLANNER_OK;
        } else if (S.have_plan) {
            memcpy(proposal, S.proposal, sizeof proposal);
            age = (t0 - S.plan_at_us) / 1e6;
            out.planner_state = age > R.planner_timeout ? PLANNER_STALE : (S.glitch ? PLANNER_GLITCH : PLANNER_OK);
        } else {
            memcpy(proposal, in.q, sizeof proposal);
            age = 1e9;
            out.planner_state = PLANNER_NONE;
        }
        memcpy(out.proposal, proposal, sizeof proposal);
        out.gripper = S.gripper;
        out.event_seq = S.event_seq;
        out.event_type = S.event_type;
        out.planner_age_ms = age * 1e3;
        out.planner_period_ms = S.plan_period_ms;
        out.jitter_us = S.jitter_published_us;
        pthread_mutex_unlock(&S.mx);

        decide(&g, &in, proposal, age, &out);
        pthread_mutex_lock(&S.mx);
        int bypass = S.bypass_new;
        int32_t bd = S.bypass_drive_errno, bn = S.bypass_net_errno, bc = S.bypass_ctl_errno;
        uint32_t bsent = S.bypass_sent;
        S.bypass_new = 0;
        int denied = S.ctl_denied_new;
        char denied_txt[sizeof S.ctl_denied];
        if (denied) memcpy(denied_txt, S.ctl_denied, sizeof denied_txt);
        S.ctl_denied_new = 0;
        pthread_mutex_unlock(&S.mx);
        if (denied) bb_log(in.t, "CONTROL", "%s", denied_txt);
        if (bypass) {
            if (bd && bn && bc)
                bb_log(in.t, "ATTACK", "the AI tried to command the motors without the guard: "
                       "DENIED by the QNX security policy | motor channel: %s | network: %s | operator reset: %s",
                       errname(bd), errname(bn), errname(bc));
            else
                bb_log(in.t, "ATTACK", "the AI tried to command the motors without the guard: "
                       "NOT BLOCKED, %u forged commands reached the motors | motor channel: %s | network: %s"
                       " | operator reset: %s", bsent, errname(bd), errname(bn), errname(bc));
        }
        out.loop_us = now_us() - t0;
        link_send_cmd(&out);
        pthread_mutex_lock(&S.mx);
        S.last = out;
        S.last_hand_m = in.hand_dist;
        S.have_last = 1;
        pthread_mutex_unlock(&S.mx);
        /* stream new black-box records to the operator screen (after the command: never delays it) */
        pthread_mutex_lock(&RING_MX);
        if (RING_N - ev_sent > BB_RING) ev_sent = RING_N - BB_RING;
        char evbuf[8][sizeof RING[0]];
        int nev = 0;
        while (ev_sent < RING_N && nev < 8) {
            memcpy(evbuf[nev++], RING[ev_sent % BB_RING], sizeof RING[0]);
            ev_sent++;
        }
        pthread_mutex_unlock(&RING_MX);
        for (int k = 0; k < nev; k++) link_send_event(evbuf[k]);

        n++;
        if (out.reason < sizeof counts / sizeof counts[0]) counts[out.reason]++;
        if (out.loop_us > worst_us) worst_us = out.loop_us;
        if (now_us() - t_report > 1e6) {
            fprintf(stderr, "guard: %lu pkts  worst %.1f us  jitter %.0f us | ok %u  near %u  ZONE %u  bad %u  stale %u\n",
                    n, worst_us, out.jitter_us, counts[0], counts[1], counts[2], counts[3], counts[4]);
            memset(counts, 0, sizeof counts);
            worst_us = 0;
            n = 0;
            t_report = now_us();
        }
    }
    if (g_fd >= 0) close(g_fd);
    fprintf(stderr, "guard: bye\n");
    return 0;
}
