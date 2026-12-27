#define _GNU_SOURCE
#include <dlfcn.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

typedef int (*arm_fn)(void *, void *);
typedef int (*disarm_fn)(void);
typedef int (*escape_fn)(void);
typedef int (*range_fn)(const void *, size_t);
typedef int (*register_fn)(void *, size_t, size_t);
typedef int (*unregister_fn)(void *);
typedef int (*retire_fn)(void *);

static arm_fn arm_window;
static disarm_fn disarm_window;
static escape_fn window_escape;
static range_fn range_test;
static register_fn register_segment;
static unregister_fn unregister_segment;
static retire_fn retire_slot;

static int load_api(void) {
    arm_window = (arm_fn)dlsym(RTLD_DEFAULT, "cerulion_heaphook_arm_window");
    disarm_window = (disarm_fn)dlsym(RTLD_DEFAULT, "cerulion_heaphook_disarm_window");
    window_escape = (escape_fn)dlsym(RTLD_DEFAULT, "cerulion_heaphook_window_escape");
    range_test = (range_fn)dlsym(RTLD_DEFAULT, "cerulion_heaphook_window_range_test");
    register_segment = (register_fn)dlsym(RTLD_DEFAULT, "cerulion_heaphook_register_segment");
    unregister_segment = (unregister_fn)dlsym(RTLD_DEFAULT, "cerulion_heaphook_unregister_segment");
    retire_slot = (retire_fn)dlsym(RTLD_DEFAULT, "cerulion_heaphook_retire_slot");
    return arm_window && disarm_window && window_escape && range_test && register_segment
        && unregister_segment && retire_slot;
}

static void *never_armed(void *arg) {
    (void)arg;
    void *p = malloc(32);
    free(p);
    return NULL;
}

static void *arm_and_exit(void *arg) {
    void *slot = arg;
    if (arm_window(slot, (char *)slot + 4096) != 0) return (void *)1;
    void *p = malloc(64);
    if (!p || range_test(p, 64) != 1) return (void *)2;
    /* Exit while armed. The pthread destructor must drop the ledger. */
    return NULL;
}

static int worker_disarm_rc = -99;
static void *disarm_other(void *arg) {
    (void)arg;
    worker_disarm_rc = disarm_window();
    return NULL;
}

static int mode_never_armed(void) {
    pthread_t th;
    if (pthread_create(&th, NULL, never_armed, NULL) != 0) return 3;
    pthread_join(th, NULL);
    void *p = malloc(48);
    free(p);
    printf("never_armed_ok=1\nPROBE_DONE\n");
    return 0;
}

static int mode_thread_exit(void) {
    void *slot = malloc(4096);
    pthread_t th;
    void *ret = NULL;
    if (pthread_create(&th, NULL, arm_and_exit, slot) != 0) return 3;
    pthread_join(th, &ret);
    if (ret != NULL) {
        printf("thread_exit_armed_ok=0\n");
        return 4;
    }
    void *p = malloc(48);
    free(p);
    free(slot);
    printf("thread_exit_armed_ok=1\nPROBE_DONE\n");
    return 0;
}

static int mode_cross_thread(void) {
    void *slot = malloc(4096);
    if (arm_window(slot, (char *)slot + 4096) != 0) return 3;
    void *p = malloc(64);
    int main_in = p && range_test(p, 64) == 1;
    pthread_t th;
    if (pthread_create(&th, NULL, disarm_other, NULL) != 0) return 3;
    pthread_join(th, NULL);
    void *p2 = malloc(64);
    int still_in = p2 && range_test(p2, 64) == 1;
    int disarm_rc = disarm_window();
    free(slot);
    printf("cross_main_in=%d\n", main_in);
    printf("cross_worker_disarm_rc=%d\n", worker_disarm_rc);
    printf("cross_main_still_armed=%d\n", still_in);
    printf("cross_main_disarm_rc=%d\nPROBE_DONE\n", disarm_rc);
    return 0;
}

static int mode_fork(void) {
    void *slot = malloc(4096);
    if (arm_window(slot, (char *)slot + 4096) != 0) return 3;
    for (int i = 0; i < 8; i++) {
        void *p = malloc(32);
        (void)p;
    }
    pid_t pid = fork();
    if (pid < 0) return 3;
    if (pid == 0) {
        pthread_t th;
        if (pthread_create(&th, NULL, never_armed, NULL) != 0) _exit(5);
        pthread_join(th, NULL);
        void *fresh = malloc(64);
        int cleared = fresh < slot || fresh >= (void *)((char *)slot + 4096);
        _exit(cleared ? 0 : 2);
    }
    int status = 0;
    if (waitpid(pid, &status, 0) != pid) return 3;
    int ok = WIFEXITED(status) && WEXITSTATUS(status) == 0;
    disarm_window();
    free(slot);
    printf("fork_child_ok=%d\nPROBE_DONE\n", ok);
    return ok ? 0 : 4;
}


typedef int (*early_arm_fn)(void *);
typedef int (*early_query_fn)(void);

static pthread_key_t late_key;
static int g_late_ran = 0;
static int g_late_saw_armed = 0;
static int g_late_rearm_rc = 0;
static char g_late_scratch[4096];

static void late_dtor(void *pre_alloc) {
    void *p = malloc(128);
    if (p) {
        memset(p, 0xa5, 128);
        g_late_saw_armed = (range_test(p, 128) == 1) ? 1 : 0;
        free(p);
    }
    free(pre_alloc);
    if (!g_late_saw_armed) {
        g_late_rearm_rc = arm_window(g_late_scratch, g_late_scratch + sizeof(g_late_scratch));
    }
    g_late_ran = 1;
}

struct dtor_order_ctx {
    void *slot;
    early_arm_fn arm_early;
};

static void *dtor_order_worker(void *arg) {
    struct dtor_order_ctx *ctx = (struct dtor_order_ctx *)arg;
    void *pre_early = malloc(96);
    void *pre_late = malloc(96);
    if (!pre_early || !pre_late) return (void *)1;
    memset(pre_early, 0x11, 96);
    memset(pre_late, 0x22, 96);
    if (arm_window(ctx->slot, (char *)ctx->slot + 4096) != 0) return (void *)2;
    void *in_win = malloc(64);
    if (!in_win || range_test(in_win, 64) != 1) return (void *)3;
    if (ctx->arm_early(pre_early) != 0) return (void *)4;
    if (pthread_setspecific(late_key, pre_late) != 0) return (void *)5;
    /* Exit while armed with both early and late pthread destructors armed. */
    return NULL;
}

static int mode_dtor_order(void) {
    early_arm_fn arm_early = (early_arm_fn)dlsym(RTLD_DEFAULT, "dtor_order_arm_early");
    early_query_fn early_ran = (early_query_fn)dlsym(RTLD_DEFAULT, "dtor_order_early_ran");
    early_query_fn early_saw = (early_query_fn)dlsym(RTLD_DEFAULT, "dtor_order_early_saw_armed");
    early_query_fn early_rearm = (early_query_fn)dlsym(RTLD_DEFAULT, "dtor_order_early_rearm_rc");
    if (!arm_early || !early_ran || !early_saw || !early_rearm) {
        fprintf(stderr, "dtor_order helper exports missing\n");
        return 7;
    }
    if (pthread_key_create(&late_key, late_dtor) != 0) return 3;
    void *slot = malloc(4096);
    if (!slot) return 3;
    struct dtor_order_ctx ctx = { slot, arm_early };
    pthread_t th;
    void *ret = NULL;
    if (pthread_create(&th, NULL, dtor_order_worker, &ctx) != 0) return 3;
    pthread_join(th, &ret);
    if (ret != NULL) {
        fprintf(stderr, "dtor_order_worker failed step=%ld\n", (long)ret);
        return 4;
    }
    int er = early_ran();
    int lr = g_late_ran;
    int es = early_saw();
    int ls = g_late_saw_armed;
    int before_count = es + ls;
    int after_count = (1 - es) + (1 - ls);
    int after_rearm_blocked = (!es ? (early_rearm() != 0) : 1) && (!ls ? (g_late_rearm_rc != 0) : 1);
    void *post = malloc(64);
    free(post);
    free(slot);
    printf("early_ran=%d\n", er);
    printf("late_ran=%d\n", lr);
    printf("before_count=%d\n", before_count);
    printf("after_count=%d\n", after_count);
    printf("after_rearm_blocked=%d\nPROBE_DONE\n", after_rearm_blocked);
    return (er && lr && before_count == 1 && after_count == 1 && after_rearm_blocked) ? 0 : 4;
}

static pthread_key_t late_reg_key;
static int g_late_reg_ran = 0;
static int g_late_reg_rearm_blocked = 0;
static int g_late_reg_ok = 0;
static char g_late_reg_scratch[4096];

static void late_register_dtor(void *val) {
    (void)val;
    g_late_reg_rearm_blocked =
        (arm_window(g_late_reg_scratch, g_late_reg_scratch + sizeof(g_late_reg_scratch)) != 0);
    const size_t count = 256;
    size_t ok = 0;
    for (size_t i = 0; i < count; i++) {
        void *addr = (void *)((uintptr_t)0x500000000000ULL + (uintptr_t)i * 0x2000U);
        if (register_segment(addr, 4096, i + 1) == 0) {
            ok++;
        }
    }
    for (size_t i = 0; i < count; i++) {
        void *addr = (void *)((uintptr_t)0x500000000000ULL + (uintptr_t)i * 0x2000U);
        (void)unregister_segment(addr);
    }
    g_late_reg_ok = (ok == count);
    g_late_reg_ran = 1;
}

static void *late_register_worker(void *arg) {
    void *slot = arg;
    /* Arm and disarm a window so heaphook's exit destructor runs on this thread. */
    if (arm_window(slot, (char *)slot + 4096) != 0) return (void *)1;
    if (disarm_window() != 0) return (void *)2;
    if (pthread_setspecific(late_reg_key, (void *)1) != 0) return (void *)3;
    return NULL;
}

static int mode_late_register(void) {
    if (pthread_key_create(&late_reg_key, late_register_dtor) != 0) return 3;
    void *slot = malloc(4096);
    if (!slot) return 3;
    pthread_t th;
    void *ret = NULL;
    if (pthread_create(&th, NULL, late_register_worker, slot) != 0) return 3;
    pthread_join(th, &ret);
    free(slot);
    if (ret != NULL) {
        fprintf(stderr, "late_register_worker failed step=%ld\n", (long)ret);
        return 4;
    }
    printf("late_reg_ran=%d\n", g_late_reg_ran);
    printf("late_reg_rearm_blocked=%d\n", g_late_reg_rearm_blocked);
    printf("late_reg_ok=%d\nPROBE_DONE\n", g_late_reg_ok);
    return (g_late_reg_ran && g_late_reg_rearm_blocked && g_late_reg_ok) ? 0 : 4;
}

static int mode_zero_capacity_escape(void) {
    void *slot = malloc(64);
    if (!slot) return 3;
    int arm_rc = arm_window(slot, slot);
    if (arm_rc != 0) {
        free(slot);
        printf("zero_cap_arm_rc=%d\n", arm_rc);
        return 4;
    }
    void *p_zero = malloc(0);
    int zero_adopted = (p_zero != NULL) ? range_test(p_zero, 1) : -1;
    int esc_after_zero = window_escape();
    void *p_fill = malloc(64);
    int fill_adopted = (p_fill != NULL) ? range_test(p_fill, 64) : -1;
    int esc_after_fill = window_escape();
    int disarm_rc = disarm_window();
    int retire_rc = retire_slot(slot);
    int zero_nonnull = p_zero != NULL;
    int fill_nonnull = p_fill != NULL;
    free(p_zero);
    free(p_fill);
    free(slot);
    printf("zero_cap_arm_rc=%d\n", arm_rc);
    printf("zero_cap_p_zero_nonnull=%d\n", zero_nonnull);
    printf("zero_cap_zero_adopted=%d\n", zero_adopted);
    printf("zero_cap_esc_after_zero=%d\n", esc_after_zero);
    printf("zero_cap_p_fill_nonnull=%d\n", fill_nonnull);
    printf("zero_cap_fill_adopted=%d\n", fill_adopted);
    printf("zero_cap_esc_after_fill=%d\n", esc_after_fill);
    printf("zero_cap_disarm_rc=%d\n", disarm_rc);
    printf("zero_cap_retire_rc=%d\nPROBE_DONE\n", retire_rc);
    return 0;
}

static pthread_key_t late_fork_key;
static int g_late_fork_ran = 0;
static int g_late_fork_rearm_blocked = 0;
static int g_late_fork_child_ok = 0;
static char g_late_fork_scratch[4096];
static void *g_late_fork_seg = NULL;

static void *child_fresh_thread(void *arg) {
    (void)arg;
    void *slot = malloc(4096);
    if (!slot) return (void *)1;
    if (arm_window(slot, (char *)slot + 4096) != 0) {
        free(slot);
        return (void *)2;
    }
    void *p = malloc(64);
    if (!p || range_test(p, 64) != 1) {
        (void)disarm_window();
        (void)retire_slot(slot);
        free(slot);
        return (void *)3;
    }
    if (disarm_window() != 0) {
        (void)retire_slot(slot);
        free(slot);
        return (void *)4;
    }
    if (retire_slot(slot) != 0) {
        free(slot);
        return (void *)5;
    }
    free(slot);
    return NULL;
}

static void late_fork_dtor(void *val) {
    (void)val;
    g_late_fork_rearm_blocked =
        (arm_window(g_late_fork_scratch, g_late_fork_scratch + sizeof(g_late_fork_scratch)) != 0);
    pid_t pid = fork();
    if (pid < 0) {
        g_late_fork_ran = 1;
        return;
    }
    if (pid == 0) {
        /* Bound any deadlock so a wedged child never holds stdout/stderr open. */
        alarm(15);
        if (arm_window(g_late_fork_scratch, g_late_fork_scratch + sizeof(g_late_fork_scratch)) == 0) {
            _exit(10);
        }
        /* Registry was cleared in the child and folded into quarantine. */
        if (register_segment(g_late_fork_seg, 32, 2) != 0) {
            _exit(11);
        }
        /* Interior pointer outside [seg, seg+32) but inside folded [seg, seg+64). */
        volatile uintptr_t interior = (uintptr_t)g_late_fork_seg + 48;
        free((void *)interior);
        if (unregister_segment(g_late_fork_seg) != 0) {
            _exit(12);
        }
        /* Force table growth and frees under with_control_guard on the exiting thread. */
        const size_t count = 256;
        for (size_t i = 0; i < count; i++) {
            void *addr = (void *)((uintptr_t)0x510000000000ULL + (uintptr_t)i * 0x2000U);
            if (register_segment(addr, 4096, i + 1) != 0) {
                _exit(13);
            }
        }
        for (size_t i = 0; i < count; i++) {
            void *addr = (void *)((uintptr_t)0x510000000000ULL + (uintptr_t)i * 0x2000U);
            if (unregister_segment(addr) != 0) {
                _exit(14);
            }
        }
        void *heap = malloc(128);
        if (!heap) {
            _exit(15);
        }
        memset(heap, 0x3c, 128);
        free(heap);
        /* A fresh thread in the child has clean TLS and can arm/disarm normally. */
        pthread_t th;
        void *ret = NULL;
        if (pthread_create(&th, NULL, child_fresh_thread, NULL) != 0) {
            _exit(16);
        }
        if (pthread_join(th, &ret) != 0 || ret != NULL) {
            _exit(17);
        }
        _exit(0);
    }
    int status = 0;
    if (waitpid(pid, &status, 0) == pid && WIFEXITED(status) && WEXITSTATUS(status) == 0) {
        g_late_fork_child_ok = 1;
    }
    g_late_fork_ran = 1;
}

static void *late_fork_worker(void *arg) {
    void *slot = arg;
    /* Arm and disarm a window so heaphook's exit destructor runs on this thread. */
    if (arm_window(slot, (char *)slot + 4096) != 0) return (void *)1;
    if (disarm_window() != 0) return (void *)2;
    if (pthread_setspecific(late_fork_key, (void *)1) != 0) return (void *)3;
    return NULL;
}

static int mode_late_fork(void) {
    if (pthread_key_create(&late_fork_key, late_fork_dtor) != 0) return 3;
    void *slot = malloc(4096);
    void *seg = malloc(64);
    if (!slot || !seg) {
        free(slot);
        free(seg);
        return 3;
    }
    if (register_segment(seg, 64, 1) != 0) {
        free(slot);
        free(seg);
        return 3;
    }
    g_late_fork_seg = seg;
    pthread_t th;
    void *ret = NULL;
    if (pthread_create(&th, NULL, late_fork_worker, slot) != 0) {
        (void)unregister_segment(seg);
        free(slot);
        free(seg);
        return 3;
    }
    pthread_join(th, &ret);
    (void)unregister_segment(seg);
    (void)retire_slot(slot);
    free(slot);
    free(seg);
    if (ret != NULL) {
        fprintf(stderr, "late_fork_worker failed step=%ld\n", (long)ret);
        return 4;
    }
    printf("late_fork_ran=%d\n", g_late_fork_ran);
    printf("late_fork_rearm_blocked=%d\n", g_late_fork_rearm_blocked);
    printf("late_fork_child_ok=%d\nPROBE_DONE\n", g_late_fork_child_ok);
    return (g_late_fork_ran && g_late_fork_rearm_blocked && g_late_fork_child_ok) ? 0 : 4;
}

int main(int argc, char **argv) {
    if (argc != 2) return 2;
    if (!load_api()) {
        fprintf(stderr, "hook exports missing\n");
        return 6;
    }
    if (strcmp(argv[1], "never_armed") == 0) return mode_never_armed();
    if (strcmp(argv[1], "thread_exit") == 0) return mode_thread_exit();
    if (strcmp(argv[1], "cross_thread") == 0) return mode_cross_thread();
    if (strcmp(argv[1], "fork") == 0) return mode_fork();
    if (strcmp(argv[1], "dtor_order") == 0) return mode_dtor_order();
    if (strcmp(argv[1], "late_register") == 0) return mode_late_register();
    if (strcmp(argv[1], "zero_capacity_escape") == 0) return mode_zero_capacity_escape();
    if (strcmp(argv[1], "late_fork") == 0) return mode_late_fork();
    return 2;
}
