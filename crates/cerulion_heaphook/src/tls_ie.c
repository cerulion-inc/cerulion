/* Initial-exec per-thread block for the hook. Prototype, local only. */
#include <stddef.h>

struct cerulion_heaphook_hook_tls {
    unsigned char bytes[256] __attribute__((aligned(16)));
};

static __thread struct cerulion_heaphook_hook_tls cerulion_heaphook_hook_tls
    __attribute__((tls_model("initial-exec")));

void *cerulion_heaphook_tls_ptr(void) {
    return &cerulion_heaphook_hook_tls;
}
