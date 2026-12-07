// Stage 4 Test 3B: 20 Hz (50 ms) Real-Time Control Loop Jitter Benchmark on Linux ARM64
// Measures absolute timer wakeup latency using clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)
// comparing default CFS (SCHED_OTHER) vs tuned SCHED_FIFO + CPU core pinning + mlockall under stress-ng.

#define _GNU_SOURCE
#include <errno.h>
#include <math.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>

static inline int64_t ts_to_ns(const struct timespec *ts) {
    return (int64_t)ts->tv_sec * 1000000000LL + (int64_t)ts->tv_nsec;
}

static inline void ns_to_ts(int64_t ns, struct timespec *ts) {
    ts->tv_sec = (time_t)(ns / 1000000000LL);
    ts->tv_nsec = (long)(ns % 1000000000LL);
}

static int cmp_double(const void *a, const void *b) {
    double da = *(const double *)a;
    double db = *(const double *)b;
    return (da > db) - (da < db);
}

static double percentile(double *sorted, int n, double p) {
    if (n <= 0) return 0.0;
    double idx = (double)(n - 1) * (p / 100.0);
    int lo = (int)floor(idx);
    int hi = (int)ceil(idx);
    if (lo == hi) return sorted[lo];
    return sorted[lo] + (sorted[hi] - sorted[lo]) * (idx - (double)lo);
}

int main(int argc, char **argv) {
    if (argc < 4) {
        fprintf(stderr, "Usage: %s <out_csv> <ticks> <use_mlock:0|1>\n", argv[0]);
        return 1;
    }
    const char *out_csv = argv[1];
    int ticks = atoi(argv[2]);
    int use_mlock = atoi(argv[3]);
    if (ticks <= 10) ticks = 600;

    int mlock_ok = 0;
    if (use_mlock) {
        if (mlockall(MCL_CURRENT | MCL_FUTURE) == 0) {
            mlock_ok = 1;
        } else {
            fprintf(stderr, "WARN: mlockall failed: %s\n", strerror(errno));
        }
    }

    int policy = sched_getscheduler(0);
    struct sched_param sp;
    sched_getparam(0, &sp);

    double *wakeup_us = (double *)calloc((size_t)ticks, sizeof(double));
    double *dt_err_us = (double *)calloc((size_t)ticks, sizeof(double));
    if (!wakeup_us || !dt_err_us) {
        perror("calloc");
        return 1;
    }

    FILE *fp = fopen(out_csv, "w");
    if (!fp) {
        perror("fopen");
        return 1;
    }
    fprintf(fp, "tick,t_s,wakeup_jitter_us,period_dt_ms,abs_period_err_us\n");

    const int64_t period_ns = 50000000LL; // 50 ms = 20 Hz (matches gateway control loop!)
    struct timespec now_ts, target_ts;
    clock_gettime(CLOCK_MONOTONIC, &now_ts);
    int64_t start_ns = ts_to_ns(&now_ts);
    int64_t next_ns = start_ns + period_ns;
    int64_t prev_actual_ns = start_ns;

    // Lightweight simulated gateway safety check work (~100 us deterministic touch)
    volatile double sink = 0.0;

    for (int i = 0; i < ticks; ++i) {
        ns_to_ts(next_ns, &target_ts);
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &target_ts, NULL) == EINTR) {}
        clock_gettime(CLOCK_MONOTONIC, &now_ts);
        int64_t actual_ns = ts_to_ns(&now_ts);

        double wake_us = (double)(actual_ns - next_ns) / 1000.0;
        double dt_ms = (double)(actual_ns - prev_actual_ns) / 1e6;
        double perr_us = fabs((double)(actual_ns - prev_actual_ns) - (double)period_ns) / 1000.0;
        double t_s = (double)(actual_ns - start_ns) / 1e9;

        wakeup_us[i] = wake_us;
        dt_err_us[i] = perr_us;
        fprintf(fp, "%d,%.4f,%.2f,%.4f,%.2f\n", i + 1, t_s, wake_us, dt_ms, perr_us);

        // ~50us lightweight math simulating FSM tick
        double acc = 0.0;
        for (int k = 0; k < 500; ++k) acc += (double)k * 0.001;
        sink = acc;

        prev_actual_ns = actual_ns;
        next_ns += period_ns;
    }
    (void)sink;
    fclose(fp);

    double *w_sorted = (double *)malloc((size_t)ticks * sizeof(double));
    double *p_sorted = (double *)malloc((size_t)ticks * sizeof(double));
    memcpy(w_sorted, wakeup_us, (size_t)ticks * sizeof(double));
    memcpy(p_sorted, dt_err_us, (size_t)ticks * sizeof(double));
    qsort(w_sorted, (size_t)ticks, sizeof(double), cmp_double);
    qsort(p_sorted, (size_t)ticks, sizeof(double), cmp_double);

    int gt_1ms = 0, gt_5ms = 0;
    double w_sum = 0.0;
    for (int i = 0; i < ticks; ++i) {
        w_sum += wakeup_us[i];
        if (wakeup_us[i] > 1000.0) gt_1ms++;
        if (wakeup_us[i] > 5000.0) gt_5ms++;
    }

    const char *pol_name = (policy == SCHED_FIFO) ? "SCHED_FIFO" :
                           (policy == SCHED_RR) ? "SCHED_RR" : "SCHED_OTHER";

    printf("{\"policy\":\"%s\",\"prio\":%d,\"mlock\":%d,\"ticks\":%d,"
           "\"wakeup_us_min\":%.2f,\"wakeup_us_p50\":%.2f,\"wakeup_us_p95\":%.2f,"
           "\"wakeup_us_p99\":%.2f,\"wakeup_us_max\":%.2f,\"wakeup_us_mean\":%.2f,"
           "\"period_err_us_p50\":%.2f,\"period_err_us_p95\":%.2f,\"period_err_us_p99\":%.2f,"
           "\"period_err_us_max\":%.2f,\"gt_1ms\":%d,\"gt_5ms\":%d}\n",
           pol_name, sp.sched_priority, mlock_ok, ticks,
           w_sorted[0], percentile(w_sorted, ticks, 50), percentile(w_sorted, ticks, 95),
           percentile(w_sorted, ticks, 99), w_sorted[ticks - 1], w_sum / ticks,
           percentile(p_sorted, ticks, 50), percentile(p_sorted, ticks, 95),
           percentile(p_sorted, ticks, 99), p_sorted[ticks - 1], gt_1ms, gt_5ms);

    free(wakeup_us);
    free(dt_err_us);
    free(w_sorted);
    free(p_sorted);
    return 0;
}
