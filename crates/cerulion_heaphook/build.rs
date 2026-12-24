// SPDX-License-Identifier: AGPL-3.0-only
//! Compile the initial-exec TLS block.

fn main() {
    println!("cargo:rerun-if-changed=src/tls_ie.c");
    let target = std::env::var("TARGET").unwrap_or_default();
    if !(target.contains("linux") && target.contains("gnu")) {
        return;
    }
    let mut build = cc::Build::new();
    build
        .file("src/tls_ie.c")
        .pic(true)
        .flag_if_supported("-fvisibility=hidden")
        .warnings(true);
    build.compile("cerulion_heaphook_tls_ie");
}
