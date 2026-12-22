#define _GNU_SOURCE
#include <dlfcn.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#define MAX_EVENTS 65536

typedef struct {
  int tid;
  int kind; // 0=fsync, 1=fdatasync
  uint64_t start_ns;
  uint64_t dur_us;
  char path[160];
} fsync_ev_t;

static fsync_ev_t g_events[MAX_EVENTS];
static volatile uint32_t g_count = 0;
static volatile uint64_t g_total = 0;
static volatile uint64_t g_gt1ms = 0;
static volatile uint64_t g_gt5ms = 0;
static volatile uint64_t g_gt20ms = 0;

static int (*real_fsync_fn)(int) = NULL;
static int (*real_fdatasync_fn)(int) = NULL;

static uint64_t mono_ns(void) {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static void record_call(int fd, int kind, uint64_t t0, uint64_t dur_us) {
  __atomic_fetch_add(&g_total, 1, __ATOMIC_RELAXED);
  if (dur_us >= 1000) __atomic_fetch_add(&g_gt1ms, 1, __ATOMIC_RELAXED);
  if (dur_us >= 5000) __atomic_fetch_add(&g_gt5ms, 1, __ATOMIC_RELAXED);
  if (dur_us >= 20000) __atomic_fetch_add(&g_gt20ms, 1, __ATOMIC_RELAXED);

  char fdlink[64];
  char pathbuf[160];
  snprintf(fdlink, sizeof(fdlink), "/proc/self/fd/%d", fd);
  ssize_t n = readlink(fdlink, pathbuf, sizeof(pathbuf) - 1);
  if (n > 0) {
    pathbuf[n] = '\0';
  } else {
    snprintf(pathbuf, sizeof(pathbuf), "fd:%d", fd);
  }

  // Record all calls >= 200 us OR any .port_tag call so replying-thread port tags are always matched
  if (dur_us >= 200 || strstr(pathbuf, ".port_tag") != NULL) {
    uint32_t idx = __atomic_fetch_add(&g_count, 1, __ATOMIC_RELAXED);
    if (idx < MAX_EVENTS) {
      g_events[idx].tid = (int)syscall(SYS_gettid);
      g_events[idx].kind = kind;
      g_events[idx].start_ns = t0;
      g_events[idx].dur_us = dur_us;
      strncpy(g_events[idx].path, pathbuf, sizeof(g_events[idx].path) - 1);
      g_events[idx].path[sizeof(g_events[idx].path) - 1] = '\0';
    }
  }
}

int fsync(int fd) {
  if (!real_fsync_fn) {
    real_fsync_fn = (int (*)(int))dlsym(RTLD_NEXT, "fsync");
  }
  uint64_t t0 = mono_ns();
  int ret = real_fsync_fn(fd);
  uint64_t t1 = mono_ns();
  record_call(fd, 0, t0, (t1 - t0) / 1000ULL);
  return ret;
}

int fdatasync(int fd) {
  if (!real_fdatasync_fn) {
    real_fdatasync_fn = (int (*)(int))dlsym(RTLD_NEXT, "fdatasync");
  }
  uint64_t t0 = mono_ns();
  int ret = real_fdatasync_fn(fd);
  uint64_t t1 = mono_ns();
  record_call(fd, 1, t0, (t1 - t0) / 1000ULL);
  return ret;
}

__attribute__((destructor))
static void fsync_trace_dump(void) {
  uint32_t n = __atomic_load_n(&g_count, __ATOMIC_ACQUIRE);
  if (n > MAX_EVENTS) n = MAX_EVENTS;
  fprintf(stderr, "[FSYNC_TRACE_SUMMARY] total=%llu recorded=%u gt1ms=%llu gt5ms=%llu gt20ms=%llu\n",
          (unsigned long long)g_total, n,
          (unsigned long long)g_gt1ms, (unsigned long long)g_gt5ms, (unsigned long long)g_gt20ms);
  for (uint32_t i = 0; i < n; ++i) {
    fprintf(stderr, "[FSYNC_EVENT] tid=%d kind=%s start_ns=%llu dur_us=%llu path=%s\n",
            g_events[i].tid,
            g_events[i].kind == 0 ? "fsync" : "fdatasync",
            (unsigned long long)g_events[i].start_ns,
            (unsigned long long)g_events[i].dur_us,
            g_events[i].path);
  }
  fflush(stderr);
}
