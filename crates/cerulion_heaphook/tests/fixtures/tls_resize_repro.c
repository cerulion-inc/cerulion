// SPDX-License-Identifier: AGPL-3.0-only
// Regression fixture for dynamic-TLS DTV resize recursion across all interposed
// malloc-family entry points, plus late dlopen of libcerulion_heaphook.so.
#define _GNU_SOURCE
#include <dlfcn.h>
#include <malloc.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t cv_ready = PTHREAD_COND_INITIALIZER;
static pthread_cond_t cv_go = PTHREAD_COND_INITIALIZER;
static int worker_ready = 0;
static int worker_go = 0;

static const char *g_entry = NULL;
static void *g_pre = NULL;
static volatile size_t g_sink = 0;

static void invoke_entry(const char *entry, void *pre) {
    if (strcmp(entry, "malloc") == 0) {
        void *(*volatile fn)(size_t) = malloc;
        void *p = fn(64);
        g_sink = (size_t)p;
    } else if (strcmp(entry, "calloc") == 0) {
        void *(*volatile fn)(size_t, size_t) = calloc;
        void *p = fn(8, 16);
        g_sink = (size_t)p;
    } else if (strcmp(entry, "realloc") == 0) {
        void *(*volatile fn)(void *, size_t) = realloc;
        void *p = fn(pre, 128);
        g_sink = (size_t)p;
    } else if (strcmp(entry, "free") == 0) {
        void (*volatile fn)(void *) = free;
        fn(pre);
        g_sink = 1;
    } else if (strcmp(entry, "memalign") == 0) {
        void *(*volatile fn)(size_t, size_t) = memalign;
        void *p = fn(64, 128);
        g_sink = (size_t)p;
    } else if (strcmp(entry, "aligned_alloc") == 0) {
        void *(*volatile fn)(size_t, size_t) = aligned_alloc;
        void *p = fn(64, 128);
        g_sink = (size_t)p;
    } else if (strcmp(entry, "posix_memalign") == 0) {
        int (*volatile fn)(void **, size_t, size_t) = posix_memalign;
        void *p = NULL;
        int rc = fn(&p, 64, 128);
        g_sink = (size_t)rc ^ (size_t)p;
    } else if (strcmp(entry, "reallocarray") == 0) {
        void *(*volatile fn)(void *, size_t, size_t) = reallocarray;
        void *p = fn(pre, 4, 32);
        g_sink = (size_t)p;
    } else if (strcmp(entry, "malloc_usable_size") == 0) {
        size_t (*volatile fn)(void *) = malloc_usable_size;
        size_t n = fn(pre);
        g_sink = n;
    } else {
        fprintf(stderr, "unknown entry: %s\n", entry);
        _exit(3);
    }
}

static void *worker_fn(void *arg) {
    (void)arg;
    pthread_mutex_lock(&mu);
    worker_ready = 1;
    pthread_cond_signal(&cv_ready);
    while (!worker_go) {
        pthread_cond_wait(&cv_go, &mu);
    }
    pthread_mutex_unlock(&mu);
    invoke_entry(g_entry, g_pre);
    return NULL;
}

static int run_late_dlopen(const char *hook_path) {
    void *h = dlopen(hook_path, RTLD_NOW);
    if (h != NULL) {
        printf("dlopen_ok=1\nPROBE_DONE\n");
        fflush(stdout);
        return 0;
    }
    const char *err = dlerror();
    printf("dlopen_ok=0\ndlopen_err=%s\nPROBE_DONE\n", err ? err : "");
    fflush(stdout);
    return 0;
}

int main(int argc, char **argv) {
    if (argc >= 3 && strcmp(argv[1], "late_dlopen") == 0) {
        return run_late_dlopen(argv[2]);
    }
    if (argc < 6 || strcmp(argv[1], "resize") != 0) {
        fprintf(
            stderr,
            "usage: %s resize <main|worker> <entry> <num_dsos> <dso_dir>\n"
            "       %s late_dlopen <hook_so_path>\n",
            argv[0],
            argv[0]
        );
        return 2;
    }
    const char *mode = argv[2];
    g_entry = argv[3];
    int n = atoi(argv[4]);
    const char *dir = argv[5];

    g_pre = malloc(64);
    if (!g_pre) {
        return 4;
    }
    memset(g_pre, 0x5a, 64);

    pthread_t th;
    int is_worker = (strcmp(mode, "worker") == 0);
    if (is_worker) {
        if (pthread_create(&th, NULL, worker_fn, NULL) != 0) {
            return 5;
        }
        pthread_mutex_lock(&mu);
        while (!worker_ready) {
            pthread_cond_wait(&cv_ready, &mu);
        }
        pthread_mutex_unlock(&mu);
    }

    for (int i = 1; i <= n; i++) {
        char path[512];
        snprintf(path, sizeof(path), "%s/libtls_repro_%d.so", dir, i);
        void *h = dlopen(path, RTLD_NOW);
        if (!h) {
            fprintf(stderr, "dlopen %s failed: %s\n", path, dlerror());
            return 6;
        }
    }

    if (is_worker) {
        pthread_mutex_lock(&mu);
        worker_go = 1;
        pthread_cond_broadcast(&cv_go);
        pthread_mutex_unlock(&mu);
        pthread_join(th, NULL);
    } else {
        invoke_entry(g_entry, g_pre);
    }

    printf("tls_resize_ok=1\nPROBE_DONE\n");
    fflush(stdout);
    return 0;
}
