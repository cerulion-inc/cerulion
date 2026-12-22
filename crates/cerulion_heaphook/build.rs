// Prototype build script: compile tls_ie.c with the target C compiler.
// Local only. Does not add the cc crate.
use std::env;
use std::path::PathBuf;
use std::process::Command;

fn main() {
    println!("cargo:rerun-if-changed=src/tls_ie.c");
    let target = env::var("TARGET").unwrap_or_default();
    if !target.contains("linux") {
        return;
    }
    let out = PathBuf::from(env::var("OUT_DIR").unwrap());
    let obj = out.join("tls_ie.o");
    let cc = env::var("CC").unwrap_or_else(|_| "cc".to_string());
    let status = Command::new(&cc)
        .args(["-fPIC", "-O2", "-c", "src/tls_ie.c", "-o"])
        .arg(&obj)
        .status()
        .expect("run cc");
    if !status.success() {
        panic!("cc failed for src/tls_ie.c");
    }
    let lib = out.join("libtls_ie.a");
    let ar = env::var("AR").unwrap_or_else(|_| "ar".to_string());
    let status = Command::new(&ar)
        .arg("crs")
        .arg(&lib)
        .arg(&obj)
        .status()
        .expect("run ar");
    if !status.success() {
        panic!("ar failed");
    }
    println!("cargo:rustc-link-search=native={}", out.display());
    println!("cargo:rustc-link-lib=static=tls_ie");
}
