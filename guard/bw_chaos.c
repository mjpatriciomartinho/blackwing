/*
 * Blackwing chaos agent: runs on QNX at HIGH priority (40) so the demo can inject
 * and stop faults even while the CPU is saturated (ssh runs at 10 and starves).
 * It calls the simulator (QEMU user networking: the Mac is 10.0.2.2), says hello
 * every 200 ms and executes a fixed list of commands. Nothing else is accepted.
 * Every 2 s it also reports our processes and threads (pidin, run at priority 16:
 * above the CPU hogs, below the network stack) so the operator screen can show
 * what QNX is really scheduling.
 *
 * usage: bw_chaos HOST:PORT
 */
#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#include <sched.h>
#include <spawn.h>
#include <sys/wait.h>

extern char **environ;

#define CHAOS_HELLO 0x42574348u /* "BWCH" */

/* Every action is a program started with posix_spawn at an explicit priority: no shell. */
static const struct { const char *name; int prio, times; const char *argv[6]; } ACTIONS[] = {
    {"glitch", 40, 1, {"slay", "-s", "SIGUSR1", "-f", "planner", NULL}},
    {"trick", 40, 1, {"slay", "-s", "SIGUSR2", "-f", "planner", NULL}},
    {"freeze", 40, 1, {"slay", "-s", "SIGSTOP", "-f", "planner", NULL}},
    {"resume", 40, 1, {"slay", "-s", "SIGCONT", "-f", "planner", NULL}},
    {"kill", 40, 1, {"slay", "-f", "planner", NULL}},
    {"bypass", 40, 1, {"slay", "-s", "SIGURG", "-f", "planner", NULL}},
    {"hog_on", 15, 4, {"/tmp/hog", "15", NULL}},   /* 4 CPU burners at priority 15 for 15 s */
    {"hog_off", 40, 1, {"slay", "-f", "hog", NULL}},
};

/* processes shown on the operator screen; io-sock: only its main thread */
static int wanted(const char *name, int tid) {
    static const char *N[] = {"guard", "drive", "planner", "bw_chaos", "hog", "io-sock", "sshd"};
    for (size_t i = 0; i < sizeof N / sizeof N[0]; i++)
        if (!strcmp(name, N[i])) return strcmp(name, "io-sock") || tid == 1;
    return 0;
}

static pid_t spawn_at(int prio, const char *const argv[], posix_spawn_file_actions_t *fa) {
    posix_spawnattr_t at;
    posix_spawnattr_init(&at);
    struct sched_param sp = {.sched_priority = prio};
    posix_spawnattr_setschedparam(&at, &sp);
    posix_spawnattr_setschedpolicy(&at, SCHED_RR);
    posix_spawnattr_setflags(&at, POSIX_SPAWN_SETSCHEDPARAM | POSIX_SPAWN_SETSCHEDULER);
    pid_t pid;
    int rc = posix_spawnp(&pid, argv[0], fa, &at, (char *const *)argv, environ);
    posix_spawnattr_destroy(&at);
    return rc ? -1 : pid;
}

/* Run pidin at priority 16 (above the hogs at 15) with posix_spawn: no shell in between.
 * (popen() went through a shell that ended up at priority 10 and starved under load.) */
static void report(int fd, const struct sockaddr_in *peer) {
    int pfd[2];
    if (pipe(pfd)) return;
    posix_spawn_file_actions_t fa;
    posix_spawn_file_actions_init(&fa);
    posix_spawn_file_actions_adddup2(&fa, pfd[1], 1);
    posix_spawn_file_actions_addclose(&fa, pfd[0]);
    const char *argv[] = {"pidin", "-F", "%a|%b|%N|%h|%p|%J|%_", NULL};
    pid_t pid = spawn_at(16, argv, &fa);
    posix_spawn_file_actions_destroy(&fa);
    close(pfd[1]);
    if (pid == -1) { close(pfd[0]); return; }
    FILE *p = fdopen(pfd[0], "r");
    char out[3000] = "PS\n", line[256];
    size_t n = 3;
    while (p && fgets(line, sizeof line, p)) {
        char copy[256], *f[7], *save = NULL;
        snprintf(copy, sizeof copy, "%s", line);
        int k = 0;
        for (char *t = strtok_r(copy, "|", &save); t && k < 7; t = strtok_r(NULL, "|", &save)) f[k++] = t;
        if (k < 6) continue;
        char name[64];
        if (sscanf(f[2], "%63s", name) != 1 || !wanted(name, atoi(f[1]))) continue;
        size_t len = strlen(line);
        if (n + len >= sizeof out) continue;
        memcpy(out + n, line, len);
        n += len;
    }
    if (p) fclose(p);
    waitpid(pid, NULL, 0);
    sendto(fd, out, n, 0, (const struct sockaddr *)peer, sizeof *peer);
}

/* The security policy, as QNX reports it: "SP\n" + "on"/"off" + the latest denials that
 * involve the Blackwing types, read from secpolgenerate's own error log. These lines are
 * written by QNX, not by Blackwing: the operator screen shows them as they are. */
static void report_secpol(int fd, const struct sockaddr_in *peer) {
    char out[2048] = "SP\n";
    size_t n = 3;
    /* enforced: a secure image (policy in /proc/boot, no policy generator), or the generator
     * configured to restrict the AI's type to the policy */
    FILE *f = fopen("/dev/secpolgenerate/errors", "r");
    int on = f == NULL && access("/proc/boot/secpol.bin", F_OK) == 0;
    FILE *cfg = fopen("/data/var/secpol/config", "r");
    if (cfg) {
        char l[128];
        while (fgets(l, sizeof l, cfg))
            if (!strncmp(l, "type ai_t restricted", 20)) on = 1;
        fclose(cfg);
    }
    n += (size_t)snprintf(out + n, sizeof out - n, "%s\n", on ? "on" : "off");
    if (f) {
        static char last[8][256];
        int k = 0;
        char line[256];
        while (fgets(line, sizeof line, f)) {
            if (!strstr(line, "failed") || !(strstr(line, "ai_t") || strstr(line, "guard_t") || strstr(line, "drive_t")))
                continue;
            snprintf(last[k % 8], sizeof last[0], "%s", line);
            k++;
        }
        fclose(f);
        for (int i = k > 6 ? k - 6 : 0; i < k; i++) {
            size_t len = strlen(last[i % 8]);
            if (n + len >= sizeof out) break;
            memcpy(out + n, last[i % 8], len);
            n += len;
        }
    }
    sendto(fd, out, n, 0, (const struct sockaddr *)peer, sizeof *peer);
}

static double now_s(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec / 1e9;
}

int main(int argc, char **argv) {
    if (argc < 2) { fprintf(stderr, "usage: bw_chaos HOST:PORT\n"); return 2; }
    char host[64];
    const char *colon = strrchr(argv[1], ':');
    if (!colon || colon - argv[1] >= (long)sizeof host) return 2;
    memcpy(host, argv[1], colon - argv[1]);
    host[colon - argv[1]] = 0;
    struct sockaddr_in peer = {0};
    peer.sin_family = AF_INET;
    peer.sin_port = htons((uint16_t)atoi(colon + 1));
    if (inet_pton(AF_INET, host, &peer.sin_addr) != 1) return 2;

    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    struct timeval tv = {.tv_sec = 0, .tv_usec = 200000};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    const uint32_t hello = CHAOS_HELLO;
    double last = 0, last_report = 0;
    fprintf(stderr, "bw_chaos: calling %s\n", argv[1]);
    for (;;) {
        if (now_s() - last > 0.2) {
            sendto(fd, &hello, sizeof hello, 0, (struct sockaddr *)&peer, sizeof peer);
            last = now_s();
        }
        while (waitpid(-1, NULL, WNOHANG) > 0) {} /* reap finished actions */
        if (now_s() - last_report > 2.0) {
            report(fd, &peer);
            report_secpol(fd, &peer);
            last_report = now_s();
        }
        char buf[32];
        ssize_t r = recv(fd, buf, sizeof buf - 1, 0);
        if (r <= 0) continue;
        buf[r] = 0;
        for (size_t i = 0; i < sizeof ACTIONS / sizeof ACTIONS[0]; i++) {
            if (!strcmp(buf, ACTIONS[i].name)) {
                fprintf(stderr, "bw_chaos: %s\n", buf);
                for (int k = 0; k < ACTIONS[i].times; k++) spawn_at(ACTIONS[i].prio, ACTIONS[i].argv, NULL);
                sendto(fd, buf, (size_t)r, 0, (struct sockaddr *)&peer, sizeof peer); /* ack */
            }
        }
    }
}
