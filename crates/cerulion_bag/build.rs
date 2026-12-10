// SPDX-License-Identifier: AGPL-3.0-only
//! Stamp compile-time git provenance into `cerulion_bag` for the
//! `cerulion.provenance` MCAP metadata record.
//!
//! Never panics when `.git` or `git` is absent (for example in a crates.io
//! source archive or clean build container): both variables fall back to
//! `"unknown"`. Callers can also override them explicitly via environment
//! variables (`CERULION_GIT_COMMIT`, `CERULION_GIT_DIRTY`) for reproducible
//! builds outside a git checkout.

use std::path::Path;
use std::process::Command;

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-env-changed=CERULION_GIT_COMMIT");
    println!("cargo:rerun-if-env-changed=CERULION_GIT_DIRTY");

    // Watch git HEAD (and the current branch ref when HEAD is symbolic) if we
    // are inside a git worktree so new commits refresh the stamped revision
    // without triggering rebuilds on unrelated source edits.
    if let Some(head_path) = git_stdout(&["rev-parse", "--git-path", "HEAD"]) {
        if Path::new(&head_path).exists() {
            println!("cargo:rerun-if-changed={head_path}");
        }
        if let Some(symref) = git_stdout(&["symbolic-ref", "-q", "HEAD"]) {
            if let Some(ref_path) = git_stdout(&["rev-parse", "--git-path", &symref]) {
                if Path::new(&ref_path).exists() {
                    println!("cargo:rerun-if-changed={ref_path}");
                }
            }
        }
    }

    let commit = std::env::var("CERULION_GIT_COMMIT")
        .ok()
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .or_else(|| git_stdout(&["rev-parse", "HEAD"]))
        .unwrap_or_else(|| "unknown".to_string());

    let dirty = std::env::var("CERULION_GIT_DIRTY")
        .ok()
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| {
            if commit == "unknown" {
                "unknown".to_string()
            } else {
                match git_status_dirty() {
                    Some(true) => "true".to_string(),
                    Some(false) => "false".to_string(),
                    None => "unknown".to_string(),
                }
            }
        });

    println!("cargo:rustc-env=CERULION_GIT_COMMIT={commit}");
    println!("cargo:rustc-env=CERULION_GIT_DIRTY={dirty}");
}

fn git_stdout(args: &[&str]) -> Option<String> {
    let out = Command::new("git").args(args).output().ok()?;
    if !out.status.success() {
        return None;
    }
    let s = String::from_utf8(out.stdout).ok()?;
    let trimmed = s.trim();
    if trimmed.is_empty() {
        None
    } else {
        Some(trimmed.to_string())
    }
}

fn git_status_dirty() -> Option<bool> {
    let out = Command::new("git")
        .args(["status", "--porcelain", "--untracked-files=no"])
        .output()
        .ok()?;
    if !out.status.success() {
        return None;
    }
    Some(!out.stdout.is_empty())
}
