/*
 * Blackwing hog: burns one CPU, then exits after N seconds (default 15) so a
 * demo can never leave the target saturated. Started N times at a chosen
 * priority (e.g. `on -p 15 ./hog 15`): anything below its priority starves,
 * anything above it (the guard, the network stack) must not notice.
 */
#include <stdlib.h>
#include <time.h>

int main(int argc, char **argv) {
    double secs = argc > 1 ? atof(argv[1]) : 15.0;
    struct timespec t0, t;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    volatile unsigned long x = 0;
    for (;;) {
        for (int i = 0; i < 1000000; i++) x++;
        clock_gettime(CLOCK_MONOTONIC, &t);
        if ((t.tv_sec - t0.tv_sec) + (t.tv_nsec - t0.tv_nsec) / 1e9 > secs) return 0;
    }
}
