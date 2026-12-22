#define _GNU_SOURCE
#include <dlfcn.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

typedef int (*arm_fn)(void *, void *);
typedef int (*disarm_fn)(void);
typedef int (*range_fn)(const void *, size_t);

static arm_fn arm_window;
static disarm_fn disarm_window;
static range_fn range_test;

static int load_api(void) {
    arm_window = (arm_fn)dlsym(RTLD_DEFAULT, "cerulion_heaphook_arm_window");
    disarm_window = (disarm_fn)dlsym(RTLD_DEFAULT, "cerulion_heaphook_disarm_window");
    range_test = (range_fn)dlsym(RTLD_DEFAULT, "cerulion_heaphook_window_range_test");
    return arm_window && disarm_window && range_test;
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
    return 2;
}
