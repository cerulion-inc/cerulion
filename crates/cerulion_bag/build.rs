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

    let env_commit = std::env::var("CERULION_GIT_COMMIT")
        .ok()
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty());
    let env_dirty = std::env::var("CERULION_GIT_DIRTY")
        .ok()
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty());

    // Watch git HEAD (and the current branch ref when HEAD is symbolic) so new
    // commits or branch switches refresh the stamped revision.
    if env_commit.is_none() || env_dirty.is_none() {
        watch_git_path("HEAD");
        if let Some(symref) = git_stdout(&["symbolic-ref", "-q", "HEAD"]) {
            watch_git_path(&symref);
        }
    }

    // When `git_dirty` is computed from the working tree (not overridden via
    // `CERULION_GIT_DIRTY`), align Cargo invalidation with every input to
    // `git status --porcelain --untracked-files=no`: the git index plus every
    // tracked file in the repository. Incremental clean->dirty and
    // dirty->clean edits therefore refresh `CERULION_GIT_DIRTY` without
    // rerunning the script when nothing changed.
    if env_dirty.is_none() {
        watch_git_path("index");
        watch_tracked_files();
    }

    let commit = env_commit
        .or_else(|| git_stdout(&["rev-parse", "HEAD"]))
        .unwrap_or_else(|| "unknown".to_string());

    let dirty = env_dirty.unwrap_or_else(|| {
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

fn watch_git_path(rel: &str) {
    if let Some(path) = git_stdout(&["rev-parse", "--git-path", rel]) {
        if Path::new(&path).exists() {
            println!("cargo:rerun-if-changed={path}");
        }
    }
}

fn watch_tracked_files() {
    let Some(toplevel) = git_stdout(&["rev-parse", "--show-toplevel"]) else {
        return;
    };
    let Ok(out) = Command::new("git")
        .args(["-C", &toplevel, "ls-files", "-z"])
        .output()
    else {
        return;
    };
    if !out.status.success() {
        return;
    }
    let root = Path::new(&toplevel);
    for entry in out.stdout.split(|&b| b == 0) {
        if entry.is_empty() {
            continue;
        }
        let Ok(rel) = std::str::from_utf8(entry) else {
            continue;
        };
        if rel.contains('\n') || rel.contains('\r') {
            continue;
        }
        let full = root.join(rel);
        if let Some(full_str) = full.to_str() {
            println!("cargo:rerun-if-changed={full_str}");
        }
    }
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
