#define _GNU_SOURCE
#include <stdio.h>
#include <unistd.h>

static volatile unsigned long long g_fsync_calls = 0;
static volatile unsigned long long g_fdatasync_calls = 0;

int fsync(int fd) {
  (void)fd;
  __atomic_fetch_add(&g_fsync_calls, 1, __ATOMIC_RELAXED);
  return 0;
}

int fdatasync(int fd) {
  (void)fd;
  __atomic_fetch_add(&g_fdatasync_calls, 1, __ATOMIC_RELAXED);
  return 0;
}

__attribute__((destructor))
static void nofsync_report(void) {
  fprintf(stderr, "[NOFSYNC_STATS] fsync=%llu fdatasync=%llu\n",
          g_fsync_calls, g_fdatasync_calls);
}
