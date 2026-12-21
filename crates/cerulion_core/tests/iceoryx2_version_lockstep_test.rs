// SPDX-License-Identifier: AGPL-3.0-only
//! Version-lockstep guard: the iceoryx2 dependency family must be exact-pinned AND
//! resolve to a SINGLE version across the workspace.
//!
//! The cdylib node architecture statically links `cerulion_core` (hence
//! iceoryx2) into every node `.so`. If the host runtime and a node cdylib
//! resolve different iceoryx2 sub-crate versions, the per-version
//! `iceoryx2_bb_elementary::PackageVersion` they stamp into every
//! shared-memory zero-copy connection disagrees, producing a
//! `ZeroCopyCreationError::VersionMismatch` on EVERY publisher→subscriber
//! connection — a silent data-plane death (no node fires, no copy, no
//! actionable error). Pinning `iceoryx2 = "=0.9.1"` alone is NOT enough:
//! iceoryx2's deps on its own sub-crates are loose (`0.9`), so a freshly
//! generated lock floats them to a newer 0.9.x. These tests pin the contract.
//!
//! On an intentional family bump, update `PIN` below in lockstep with
//! `cerulion_core/Cargo.toml`.

use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;

const PIN: &str = "0.10.0";

/// Extract the version string from an inline dependency line — both the bare
/// `name = "X"` and the inline-table `name = { version = "X", .. }` forms —
/// rather than substring-matching the whole line (which a trailing comment or
/// another key carrying the literal could mask).
fn dep_version(line: &str) -> Option<&str> {
    let rest = if let Some(i) = line.find("version = \"") {
        &line[i + "version = \"".len()..]
    } else {
        &line[line.find('"')? + 1..]
    };
    rest.split('"').next()
}

/// Every `iceoryx2*` dependency declared by ANY workspace crate is an exact
/// `=PIN` pin (so a sub-crate cannot float independently of the top-level
/// crate). This is the mechanism that propagates the constraint to every
/// dependent. That is the binary, the benches, and a user's scaffolded node
/// workspace.
///
/// Workspace-rooted on purpose. `cerulion_cli_engine`, `cerulion_cli` and
/// `rmw_cerulion` each declare `iceoryx2` themselves, and a loose `"0.10"` in
/// one of those resolves identically today and stays invisible until a 0.10.1
/// floats it, at which point the lockfile arms below catch it one patch release
/// late. The pin is the thing that must be checked where it is written.
#[test]
fn all_iceoryx2_deps_are_exact_pinned() {
    let crates_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("crates/ is the parent of this manifest")
        .to_path_buf();
    let mut manifests = Vec::new();
    collect_manifests(&crates_dir, 0, &mut manifests);
    manifests.sort();
    // NESTED, not just the direct children. `crates/cerulion_core/fuzz` and the
    // thirty-eight crates under `crates/test_fixtures/` each carry their own
    // manifest, and a direct-child scan sees none of them: one loose
    // `iceoryx2 = "0.10"` there would resolve to the pinned version today and
    // stay invisible until a 0.10.1 floated it. None of them declares iceoryx2
    // right now, which is exactly when a guard should be widened.
    //
    // A walk that stops finding manifests would pass every assert below
    // vacuously; the workspace carries well over fifty.
    assert!(
        manifests.len() >= 50,
        "the manifest walk found only {} Cargo.toml files under {}, so this guard \
         would pass without checking anything",
        manifests.len(),
        crates_dir.display()
    );

    let want = format!("={PIN}");
    let mut per_crate: BTreeMap<String, usize> = BTreeMap::new();
    for manifest in &manifests {
        // Nested members share a leaf directory name with nothing, but the path
        // relative to `crates/` is unique and is what a reader needs to find it.
        let name = manifest
            .parent()
            .and_then(|d| d.strip_prefix(&crates_dir).ok())
            .map(|d| d.to_string_lossy().into_owned())
            .unwrap_or_else(|| manifest.display().to_string());
        let toml = std::fs::read_to_string(manifest)
            .unwrap_or_else(|e| panic!("read {}: {e}", manifest.display()));
        // Force inline form: a `[...dependencies.iceoryx2-*]` TABLE header would
        // declare the dep outside any line the scanner reads and escape the
        // exact-pin check (silently unpinned). Reject it so every iceoryx2 dep
        // stays visible.
        assert!(
            !toml.contains("dependencies.iceoryx2"),
            "{name}: iceoryx2 deps must be declared inline, not via a \
             `[...dependencies.iceoryx2*]` table (it escapes the exact-pin scanner)"
        );
        // Every dependency table counts, including `dev-dependencies`,
        // `build-dependencies` and the target-gated forms: each of them pulls a
        // version into the same lock.
        let mut in_deps = false;
        let mut count = 0usize;
        for line in toml.lines() {
            let line = line.trim();
            if line.starts_with('[') {
                in_deps = line.ends_with("dependencies]");
                continue;
            }
            if !in_deps || line.is_empty() || line.starts_with('#') {
                continue;
            }
            let dep = line.split([' ', '=']).next().unwrap_or("");
            if dep.starts_with("iceoryx2") {
                count += 1;
                assert_eq!(
                    dep_version(line),
                    Some(want.as_str()),
                    "{name}: iceoryx2 dep `{dep}` must be exact-pinned `{want}` \
                     (version skew): `{line}`"
                );
            }
        }
        if count > 0 {
            per_crate.insert(name, count);
        }
    }

    // iceoryx2 + iceoryx2-log + the 20-crate sub-family = 22
    // (`iceoryx2-bb-flatbuffers` joined the family in 0.10.0). `cerulion_core`
    // is the crate that carries the whole family; the others declare the top
    // level crate only.
    let core = per_crate
        .get("cerulion_core")
        .copied()
        .unwrap_or_else(|| panic!("cerulion_core declares no iceoryx2 dep; found {per_crate:?}"));
    assert!(
        core >= 22,
        "expected the full iceoryx2 family exact-pinned in cerulion_core (>=22), found {core}"
    );
    // The other declaring crates are the reason this walk exists; losing them
    // would quietly narrow the guard back to one manifest.
    assert!(
        per_crate.len() >= 2,
        "only cerulion_core declares iceoryx2, which contradicts the workspace layout \
         this guard was widened for; found {per_crate:?}"
    );
}

/// Every `iceoryx2*` package in the workspace lockfile resolves to ONE
/// version. A split here IS the host-vs-cdylib skew that kills data flow.
#[test]
fn iceoryx2_family_resolves_to_single_version() {
    let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    // In-workspace builds MUST have a resolvable workspace lock; an out-of-repo
    // (vendored/published-crate) build legitimately has none — there, the
    // manifest `=` pins (test 1) still govern downstream resolution.
    let in_workspace = std::fs::read_to_string(manifest.join("../../Cargo.toml"))
        .map(|t| t.contains("[workspace]"))
        .unwrap_or(false);
    let lock = manifest.join("../../Cargo.lock");
    let text = match std::fs::read_to_string(&lock) {
        Ok(t) => t,
        Err(_) if !in_workspace => {
            eprintln!("skip: out-of-workspace build, no lock to guard");
            return;
        }
        // In-repo but the lock is missing/unreadable: the skew guard would be
        // INERT — fail loudly rather than silently self-disable.
        Err(e) => {
            panic!("workspace Cargo.lock unreadable in-repo (skew guard would be inert): {e}")
        }
    };
    let versions = iceoryx2_versions(&text);
    assert!(
        !versions.is_empty(),
        "no iceoryx2 packages found in lockfile"
    );
    let distinct: BTreeSet<&str> = versions.iter().map(|(_, v)| v.as_str()).collect();
    assert_eq!(
        distinct.len(),
        1,
        "iceoryx2 family must resolve to ONE version (skew guard); got {versions:?}"
    );
    assert_eq!(
        *distinct.iter().next().unwrap(),
        PIN,
        "iceoryx2 family must be pinned at {PIN}"
    );
}

/// EVERY committed lockfile in the repository resolves the iceoryx2 family to
/// `PIN`, not just the workspace one.
///
/// The workspace lock is the one the test above guards, and it is not the only
/// one that governs a build. The latency benches and every shipped example are
/// their OWN workspaces with their OWN committed locks, and each path-depends
/// on `cerulion_core`. A lock left behind on the previous family resolves a
/// DIFFERENT iceoryx2 into a binary that then meets a host built from this one,
/// and since 0.9.3 the two do not collide, they PARTITION: the package version
/// is part of the global management segment's name, so each side keeps its own
/// node registry, neither sees the other's services, and nothing reports an
/// error. The symptom is a demo that builds, runs, and moves no data.
///
/// Re-resolve a stale one with `cargo metadata` in its directory, which rewrites
/// the lock without building anything.
#[test]
fn every_committed_lockfile_resolves_the_family_to_the_pin() {
    let repo = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let Ok(workspace_manifest) = std::fs::read_to_string(repo.join("Cargo.toml")) else {
        eprintln!("skip: out-of-workspace build, no repository to walk");
        return;
    };
    assert!(
        workspace_manifest.contains("[workspace]"),
        "the path two levels above this crate is not the repository root"
    );

    let mut locks = Vec::new();
    collect_lockfiles(&repo, 0, &mut locks);
    assert!(
        locks.len() >= 10,
        "expected at least the workspace lock, the two bench locks and the seven \
         example locks (>=10), found {} ({locks:?}), a walk that stops finding them \
         is an inert guard",
        locks.len()
    );

    let mut offenders = Vec::new();
    for lock in &locks {
        let text = std::fs::read_to_string(lock).expect("a committed lockfile is readable");
        let versions = iceoryx2_versions(&text);
        if versions.is_empty() {
            // A lockfile with no iceoryx2 at all is not a skew risk.
            continue;
        }
        let distinct: BTreeSet<&str> = versions.iter().map(|(_, v)| v.as_str()).collect();
        if distinct.len() != 1 || distinct.iter().next().copied() != Some(PIN) {
            offenders.push(format!("{}: {versions:?}", lock.display()));
        }
    }
    assert!(
        offenders.is_empty(),
        "these lockfiles do not resolve the iceoryx2 family to exactly {PIN}: {offenders:#?}"
    );
}

/// Every `[patch.crates-io]` redirect of an iceoryx2 family member, in ANY
/// committed manifest, names the root manifest's git URL and rev, and every
/// committed lockfile that resolves the family from a git source resolves ALL
/// of it from that one source.
///
/// The version arms above cannot see this skew: the patched fork and crates.io
/// both say `0.10.0`. A `[patch]` table applies from its own workspace root
/// only, so a standalone workspace that path-depends on `cerulion_core`
/// (`crates/cerulion_py`) carries a COPY of the root block, and a copy drifts:
/// a rev bumped in one place resolves two forks of one version into two
/// processes that then meet over shared memory. A lockfile that mixes a git
/// source with crates.io for one family is the same fault one step later, the
/// duplicate-types build failure the root comment describes.
///
/// Scoped to manifests that patch and lockfiles that resolve from git: the
/// bench workspaces and the examples other than `aspire_arm` and `basic_timer`
/// resolve the family from crates.io today and are governed by the version arm,
/// not this one. If the root carries no iceoryx2 patch (every change the fork
/// adds landed upstream), no other manifest may carry one.
#[test]
fn every_iceoryx2_patch_tracks_the_root_fork_rev() {
    let repo = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let Ok(root_manifest) = std::fs::read_to_string(repo.join("Cargo.toml")) else {
        eprintln!("skip: out-of-workspace build, no repository to walk");
        return;
    };
    assert!(
        root_manifest.contains("[workspace]"),
        "the path two levels above this crate is not the repository root"
    );

    let mut manifests = Vec::new();
    collect_manifests(&repo, 0, &mut manifests);
    manifests.sort();
    let mut patched: BTreeMap<String, BTreeMap<String, (String, String)>> = BTreeMap::new();
    for manifest in &manifests {
        let text = std::fs::read_to_string(manifest).expect("a committed manifest is readable");
        let entries = iceoryx2_patch_entries(&text);
        if !entries.is_empty() {
            let rel = manifest
                .strip_prefix(&repo)
                .map(|p| p.to_string_lossy().replace('\\', "/"))
                .unwrap_or_else(|_| manifest.display().to_string());
            patched.insert(rel, entries);
        }
    }

    let Some(root) = patched.get("Cargo.toml").cloned() else {
        assert!(
            patched.is_empty(),
            "the root manifest carries no iceoryx2 `[patch.crates-io]` entry, yet these \
             manifests do: {:?}",
            patched.keys().collect::<Vec<_>>()
        );
        return;
    };
    // A walk that stops short of the deepest patched manifests passes every
    // assert below without reading them. Five workspace manifests patch: the
    // root block and its copies in `crates/cerulion_py`, the Android runtime,
    // `examples/aspire_arm`, and `examples/basic_timer` (the Python node
    // fixtures under `crates/cerulion_py/fixtures/pynodes` are members of
    // `crates/cerulion_py` and inherit its patch and lockfile).
    assert!(
        patched.len() >= 5,
        "the manifest walk found only {} manifests that patch iceoryx2, so a stale copy \
         of the root block could pass unread: {:?}",
        patched.len(),
        patched.keys().collect::<Vec<_>>()
    );
    let root_source = root
        .get("iceoryx2")
        .unwrap_or_else(|| {
            panic!("the root patch block redirects members but not `iceoryx2` itself: {root:?}")
        })
        .clone();
    for (manifest, entries) in &patched {
        assert!(
            entries.len() >= 22,
            "{manifest}: a `[patch.crates-io]` block that redirects iceoryx2 must carry the \
             WHOLE family (>=22 members, see the root block's comment), found {}: {:?}",
            entries.len(),
            entries.keys().collect::<Vec<_>>()
        );
        for (member, source) in entries {
            assert_eq!(
                source, &root_source,
                "{manifest}: `{member}` is patched to a different fork or rev than the root \
                 manifest's `iceoryx2` (the two workspaces would meet over shared memory \
                 running two forks of one version)"
            );
        }
    }

    let (url, rev) = root_source;
    let expected_lock_source = format!("git+{url}?rev={rev}#{rev}");
    // Whether a lockfile resolves the whole family from the root patch's
    // source: `Some(true)` yes, `Some(false)` a different or mixed source,
    // `None` no git source at all (a crates.io workspace, the version arm's).
    let resolves_from_root_fork = |text: &str| -> Option<bool> {
        let sources = iceoryx2_sources(text);
        if !sources.iter().any(|(_, s)| s.starts_with("git+")) {
            return None;
        }
        let distinct: BTreeSet<&str> = sources.iter().map(|(_, s)| s.as_str()).collect();
        Some(
            distinct.len() == 1
                && distinct.iter().next().copied() == Some(expected_lock_source.as_str()),
        )
    };

    // PAIRED, not counted: a patched manifest's OWN sibling lockfile is the
    // one its workspace builds from, so that is the lock that must carry the
    // fork. A count of git-resolving locks would be satisfied by an unrelated
    // workspace's lock while this one was never re-resolved.
    for manifest in patched.keys() {
        if UNLOCKED_FIXTURE_ROOTS
            .iter()
            .any(|prefix| manifest.starts_with(prefix))
        {
            continue;
        }
        let lock = repo.join(manifest).with_file_name("Cargo.lock");
        let text = std::fs::read_to_string(&lock).unwrap_or_else(|e| {
            panic!(
                "{manifest} patches iceoryx2 but its workspace lockfile {} is unreadable ({e}): \
                 the patch is not committed with the resolution it produces",
                lock.display()
            )
        });
        assert_eq!(
            resolves_from_root_fork(&text),
            Some(true),
            "{manifest} patches iceoryx2 to `{expected_lock_source}` but its own lockfile {} does \
             not resolve the whole family from that source: re-resolve it (`cargo update \
             --workspace --offline` in that directory)",
            lock.display()
        );
    }

    // And every git-resolving lockfile anywhere in the tree, paired or not,
    // names that one source: a stale copy of a patched workspace's lock is a
    // second fork in the same repository.
    let mut locks = Vec::new();
    collect_lockfiles(&repo, 0, &mut locks);
    let offenders: Vec<String> = locks
        .iter()
        .filter_map(|lock| {
            let text = std::fs::read_to_string(lock).expect("a committed lockfile is readable");
            (resolves_from_root_fork(&text) == Some(false))
                .then(|| format!("{}: {:?}", lock.display(), iceoryx2_sources(&text)))
        })
        .collect();
    assert!(
        offenders.is_empty(),
        "these lockfiles resolve the iceoryx2 family from a git source other than the root \
         patch's `{expected_lock_source}`, or from a mix of sources: {offenders:#?}"
    );
}

/// Every `iceoryx2*` entry of a manifest's `[patch.crates-io]` table, as
/// `member -> (git url, rev)`. A member patched without both keys is reported
/// with the key missing, so the equality against the root fails loudly.
fn iceoryx2_patch_entries(text: &str) -> BTreeMap<String, (String, String)> {
    fn quoted_value(line: &str, key: &str) -> String {
        let marker = format!("{key} = \"");
        line.find(&marker)
            .and_then(|i| line[i + marker.len()..].split('"').next())
            .unwrap_or("<missing>")
            .to_string()
    }
    let mut entries = BTreeMap::new();
    let mut in_patch = false;
    for line in text.lines() {
        let line = line.trim();
        if line.starts_with('[') {
            in_patch = line == "[patch.crates-io]";
            continue;
        }
        if !in_patch || line.is_empty() || line.starts_with('#') {
            continue;
        }
        let dep = line.split([' ', '=']).next().unwrap_or("");
        if dep.starts_with("iceoryx2") {
            entries.insert(
                dep.to_string(),
                (quoted_value(line, "git"), quoted_value(line, "rev")),
            );
        }
    }
    entries
}

/// Every `iceoryx2*` package in a lockfile that carries a `source`, as
/// `(name, source)` pairs. Path dependencies have no source line and are not
/// the family.
fn iceoryx2_sources(text: &str) -> BTreeSet<(String, String)> {
    let mut sources = BTreeSet::new();
    let mut current: Option<String> = None;
    for line in text.lines() {
        let l = line.trim();
        if l == "[[package]]" {
            current = None;
        } else if let Some(n) = l.strip_prefix("name = \"") {
            current = Some(n.trim_end_matches('"').to_string());
        } else if let Some(s) = l.strip_prefix("source = \"") {
            if let Some(n) = current.as_ref().filter(|n| n.starts_with("iceoryx2")) {
                sources.insert((n.clone(), s.trim_end_matches('"').to_string()));
            }
        }
    }
    sources
}

/// Fixture workspaces that CI builds from their manifest alone: no `Cargo.lock`
/// is committed under these roots, and the root `.gitignore` ignores one a local
/// build leaves there. A build of one resolves the rev its manifest names, which
/// the equality arm checks, so the lockfile pairing skips them.
const UNLOCKED_FIXTURE_ROOTS: &[&str] = &["crates/cerulion_py/fixtures/pynodes/"];

/// How deep the manifest walk descends below the directory it starts from: the
/// deepest committed manifest that patches iceoryx2 sits seven directories
/// below the repository root
/// (`crates/cerulion_py/fixtures/pynodes/shared/nodes/<name>/`), and the walk
/// reads one level deeper than that.
const MANIFEST_WALK_DEPTH: usize = 8;

/// Every `Cargo.toml` under `dir`, nested members included, skipping build
/// output and version control. Depth-bounded so a symlink loop cannot hang.
fn collect_manifests(dir: &PathBuf, depth: usize, out: &mut Vec<PathBuf>) {
    if depth > MANIFEST_WALK_DEPTH {
        return;
    }
    let Ok(entries) = std::fs::read_dir(dir) else {
        return;
    };
    for entry in entries.flatten() {
        let path = entry.path();
        let name = entry.file_name();
        let name = name.to_string_lossy();
        if path.is_dir() {
            // Every dot directory, not just `.git`, which is what the waiver
            // walk in `upstream_waivers_test` already does. A manifest under
            // `.cargo`, `.claude` or a tool's cache is not a workspace member,
            // and the two walks disagreeing about that is how one of them
            // quietly starts reading something the other never sees.
            if name == "target" || name == "node_modules" || name.starts_with('.') {
                continue;
            }
            collect_manifests(&path, depth + 1, out);
        } else if name == "Cargo.toml" {
            out.push(path);
        }
    }
}

/// Every `Cargo.lock` under `dir`, skipping build output and version control.
/// Depth-bounded so a symlink loop cannot turn this into a hang. It stops four
/// directories below the root, shallower than the manifest walk: the only
/// lockfiles under `crates/cerulion_py/fixtures/pynodes` (five and seven below)
/// are ones a local build leaves, which can name an earlier fork rev (see
/// [`UNLOCKED_FIXTURE_ROOTS`]).
fn collect_lockfiles(dir: &PathBuf, depth: usize, out: &mut Vec<PathBuf>) {
    if depth > 4 {
        return;
    }
    let Ok(entries) = std::fs::read_dir(dir) else {
        return;
    };
    for entry in entries.flatten() {
        let path = entry.path();
        let name = entry.file_name();
        let name = name.to_string_lossy();
        if path.is_dir() {
            // Same rule as the manifest walk above: any dot directory is tooling.
            if name == "target" || name == "node_modules" || name.starts_with('.') {
                continue;
            }
            collect_lockfiles(&path, depth + 1, out);
        } else if name == "Cargo.lock" {
            out.push(path);
        }
    }
}

/// Every `iceoryx2*` package in a lockfile, as `(name, version)` PAIRS.
///
/// A set of pairs rather than a map keyed by name, because a lockfile can carry
/// the same package at two versions and that is exactly the skew this file
/// guards: keyed by name, the second row overwrites the first and the split
/// disappears from the very data the guard reads.
fn iceoryx2_versions(text: &str) -> BTreeSet<(String, String)> {
    let mut versions = BTreeSet::new();
    let mut pending: Option<String> = None;
    for line in text.lines() {
        let l = line.trim();
        if let Some(n) = l.strip_prefix("name = \"") {
            pending = Some(n.trim_end_matches('"').to_string());
        } else if let Some(v) = l.strip_prefix("version = \"") {
            if let Some(n) = pending.take() {
                if n.starts_with("iceoryx2") {
                    versions.insert((n, v.trim_end_matches('"').to_string()));
                }
            }
        }
    }
    versions
}
