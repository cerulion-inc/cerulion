#define _GNU_SOURCE
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

static volatile size_t sink;

static long long now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

static double bench(size_t size, int pairs) {
    long long start = now_ns();
    for (int i = 0; i < pairs; i++) {
        void *p = malloc(size);
        sink = (size_t)p;
        free(p);
    }
    long long end = now_ns();
    return (double)(end - start) / (double)pairs;
}

struct work {
    size_t size;
    int pairs;
    double ns;
};

static void *worker(void *arg) {
    struct work *w = arg;
    w->ns = bench(w->size, w->pairs);
    return NULL;
}

int main(int argc, char **argv) {
    const char *mode = argc > 1 ? argv[1] : "main";
    size_t size = argc > 2 ? (size_t)strtoull(argv[2], NULL, 10) : 64;
    int pairs = argc > 3 ? atoi(argv[3]) : 200000;
    double ns;
    if (mode[0] == 'w') {
        pthread_t th;
        struct work w = {size, pairs, 0};
        pthread_create(&th, NULL, worker, &w);
        pthread_join(th, NULL);
        ns = w.ns;
    } else {
        ns = bench(size, pairs);
    }
    printf("ns_per_pair=%.2f\n", ns);
    return 0;
}
