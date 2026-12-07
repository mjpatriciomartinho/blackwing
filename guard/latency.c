/* Timer lateness probe (a tiny cyclictest): periodic wake-ups, how late are they?
 * usage: latency PERIOD_US SECONDS   (run it with `on -p 50` for real-time priority) */
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
int main(int argc, char **argv) {
    long period = argc > 1 ? atol(argv[1]) : 1000;
    double secs = argc > 2 ? atof(argv[2]) : 5;
    struct timespec next, now;
    clock_gettime(CLOCK_MONOTONIC, &next);
    long n = 0, over100 = 0, over1000 = 0; double sum = 0, mx = 0;
    long total = (long)(secs * 1e6 / period);
    for (long i = 0; i < total; i++) {
        next.tv_nsec += period * 1000;
        while (next.tv_nsec >= 1000000000) { next.tv_nsec -= 1000000000; next.tv_sec++; }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        clock_gettime(CLOCK_MONOTONIC, &now);
        double late = (now.tv_sec - next.tv_sec) * 1e6 + (now.tv_nsec - next.tv_nsec) / 1e3;
        sum += late; n++; if (late > mx) mx = late; if (late > 100) over100++; if (late > 1000) over1000++;
    }
    printf("period %ld us, %ld wakeups: avg %.1f us, max %.1f us, >100us %ld, >1ms %ld\n", period, n, sum / n, mx, over100, over1000);
    return 0;
}
