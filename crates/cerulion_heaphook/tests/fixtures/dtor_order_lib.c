#define _GNU_SOURCE
#include <dlfcn.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>

typedef int (*arm_fn)(void *, void *);
typedef int (*range_fn)(const void *, size_t);

static pthread_key_t early_key;
static int early_key_ok = 0;
static arm_fn g_arm_window = NULL;
static range_fn g_range_test = NULL;

static int g_early_ran = 0;
static int g_early_saw_armed = 0;
static int g_early_rearm_rc = 0;
static char g_early_scratch[4096];

static void early_dtor(void *pre_alloc) {
    void *p = malloc(128);
    if (p) {
        memset(p, 0x5a, 128);
        if (g_range_test) {
            g_early_saw_armed = (g_range_test(p, 128) == 1) ? 1 : 0;
        }
        free(p);
    }
    free(pre_alloc);
    if (!g_early_saw_armed && g_arm_window) {
        g_early_rearm_rc = g_arm_window(g_early_scratch, g_early_scratch + sizeof(g_early_scratch));
    }
    g_early_ran = 1;
}

__attribute__((constructor))
static void dtor_order_init(void) {
    if (pthread_key_create(&early_key, early_dtor) == 0) {
        early_key_ok = 1;
    }
}

int dtor_order_arm_early(void *pre_alloc) {
    if (!early_key_ok) return -1;
    g_arm_window = (arm_fn)dlsym(RTLD_DEFAULT, "cerulion_heaphook_arm_window");
    g_range_test = (range_fn)dlsym(RTLD_DEFAULT, "cerulion_heaphook_window_range_test");
    if (!g_arm_window || !g_range_test) return -2;
    return pthread_setspecific(early_key, pre_alloc);
}

int dtor_order_early_ran(void) { return g_early_ran; }
int dtor_order_early_saw_armed(void) { return g_early_saw_armed; }
int dtor_order_early_rearm_rc(void) { return g_early_rearm_rc; }
