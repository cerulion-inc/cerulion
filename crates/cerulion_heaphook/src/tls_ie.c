/* SPDX-License-Identifier: AGPL-3.0-only */
/* Initial-exec per-thread block for the hook's non-test thread state. */
#include <stddef.h>

#define HOOK_TLS_BYTES 256
#define HOOK_TLS_ALIGN 16

struct cerulion_heaphook_hook_tls {
    unsigned char bytes[HOOK_TLS_BYTES] __attribute__((aligned(HOOK_TLS_ALIGN)));
};

_Static_assert(sizeof(struct cerulion_heaphook_hook_tls) == HOOK_TLS_BYTES,
               "hook TLS block size");
_Static_assert(_Alignof(struct cerulion_heaphook_hook_tls) == HOOK_TLS_ALIGN,
               "hook TLS block alignment");

static __thread struct cerulion_heaphook_hook_tls cerulion_heaphook_hook_tls
    __attribute__((tls_model("initial-exec")));

__attribute__((visibility("hidden")))
void *cerulion_heaphook_tls_ptr(void) {
    return &cerulion_heaphook_hook_tls;
}

