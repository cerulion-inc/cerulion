// SPDX-License-Identifier: AGPL-3.0-only
//! Four properties of the shipped tree that a vocabulary regex cannot see,
//! because none of them is a word: what a published crate PACKAGES, what a
//! file is NAMED, what environment a harness RUNS the binary in, and whether a
//! documented list still matches the code that decides it.
//!
//! They live together because they share one need, the repository root, and
//! one failure mode: each was enforced by a sentence in a document, and a
//! sentence does not fail a build. Each test names the document it is the
//! machine half of.
//!
//! No transport, no cargo, no network: every arm is a walk over the tracked
//! tree and a comparison against a list written out here by hand.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};

/// The workspace root, two levels up from this crate.
fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("the crate directory has a parent")
        .parent()
        .expect("crates/ has a parent (the repo root)")
        .to_path_buf()
}

fn read(path: &Path) -> String {
    std::fs::read_to_string(path).unwrap_or_else(|e| {
        panic!(
            "could not read {} ({e}): these tests pin the shipped tree and must \
             fail rather than skip",
            path.display()
        )
    })
}

/// A view of `text` with every `#` comment removed, so a rule can never be
/// satisfied (or broken) by prose ABOUT it. Quoting is honoured, because a `#`
/// inside a string is data, not a comment.
fn strip_hash_comments(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    for line in text.lines() {
        let mut quote: Option<char> = None;
        for ch in line.chars() {
            match quote {
                Some(q) => {
                    out.push(ch);
                    if ch == q {
                        quote = None;
                    }
                }
                None => {
                    if ch == '#' {
                        break;
                    }
                    if ch == '\'' || ch == '"' {
                        quote = Some(ch);
                    }
                    out.push(ch);
                }
            }
        }
        out.push('\n');
    }
    out
}

/// Every `"…"` in `text`, in order.
fn quoted(text: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut rest = text;
    while let Some(open) = rest.find('"') {
        let after = &rest[open + 1..];
        match after.find('"') {
            Some(close) => {
                out.push(after[..close].to_string());
                rest = &after[close + 1..];
            }
            None => break,
        }
    }
    out
}

// ---------------------------------------------------------------------------
// (a) No agent-instruction file can be packaged into a published crate.
// ---------------------------------------------------------------------------

/// The two file suffixes below are ASSEMBLED rather than written out, the way
/// `leak_scan.py` assembles every literal its own classes would match: this
/// file names the wording in order to refuse it, and the public-surface gate
/// scans test files too. Spelling them whole would cost an allow entry per
/// line and would make this file the only place they ship.
const DESIGN_SUFFIX: &str = concat!("-DESIGN", ".md");
const LOG_SUFFIX: &str = concat!("-RUNNING", "-LOG.md");

/// The names that serve work inside this repository and must never reach a
/// crates.io download. `.claude` and `notes` are directories; the rest are
/// files at a package root. The last two are stand-ins for a real name of that
/// shape, which is what the suffix check below covers.
fn never_packaged() -> Vec<String> {
    vec![
        "AGENTS.md".to_string(),
        "CLAUDE.md".to_string(),
        ".claude".to_string(),
        "notes".to_string(),
        format!("note{DESIGN_SUFFIX}"),
        format!("note{LOG_SUFFIX}"),
    ]
}

/// True when a cargo `include` entry would package `path` (a package-relative
/// path). Cargo matches gitignore-style: an entry naming a directory carries
/// everything under it, and `*` / `**` are globs.
fn include_entry_packages(entry: &str, path: &str) -> bool {
    let entry = entry.trim_end_matches('/');
    if entry.is_empty() {
        // `""`, `"/"`: cargo treats the package root as included, which is
        // exactly the shape this test exists to refuse.
        return true;
    }
    if entry.contains('*') || entry.contains('?') {
        return glob_matches(entry, path);
    }
    path == entry || path.starts_with(&format!("{entry}/"))
}

/// `**` matches any characters including `/`; `*` matches any run without a
/// `/`; `?` matches one character that is not a `/`.
fn glob_matches(pattern: &str, path: &str) -> bool {
    fn walk(p: &[char], s: &[char]) -> bool {
        if p.is_empty() {
            return s.is_empty();
        }
        if p[0] == '*' {
            if p.len() > 1 && p[1] == '*' {
                let rest = &p[2..];
                for i in 0..=s.len() {
                    if walk(rest, &s[i..]) {
                        return true;
                    }
                }
                return false;
            }
            let rest = &p[1..];
            for i in 0..=s.len() {
                if walk(rest, &s[i..]) {
                    return true;
                }
                if s[i..].first() == Some(&'/') {
                    break;
                }
            }
            return false;
        }
        if s.is_empty() {
            return false;
        }
        if p[0] == '?' && s[0] != '/' {
            return walk(&p[1..], &s[1..]);
        }
        if p[0] == s[0] {
            return walk(&p[1..], &s[1..]);
        }
        false
    }
    let p: Vec<char> = pattern.chars().collect();
    let s: Vec<char> = path.chars().collect();
    walk(&p, &s)
}

/// The `include = [...]` array of a manifest, or `None` when it declares none.
fn include_list(manifest: &str) -> Option<Vec<String>> {
    let src = strip_hash_comments(manifest);
    let at = if src.starts_with("include = ") {
        0
    } else {
        src.find("\ninclude = ")? + 1
    };
    let from = &src[at..];
    let end = from.find(']')?;
    Some(quoted(&from[..end]))
}

/// The workspace members, read from the root manifest the way `cargo
/// --workspace` reads them.
fn workspace_members(root: &Path) -> Vec<String> {
    let src = strip_hash_comments(&read(&root.join("Cargo.toml")));
    let at = src
        .find("members = [")
        .expect("the root manifest declares workspace members");
    let end = src[at..].find(']').expect("the members array is closed") + at;
    quoted(&src[at..end])
}

#[test]
fn no_published_crate_can_package_an_agent_instruction_file() {
    let root = repo_root();
    let mut checked = 0usize;
    for member in workspace_members(&root) {
        let dir = root.join(&member);
        let manifest_path = dir.join("Cargo.toml");
        if !manifest_path.is_file() {
            continue;
        }
        let manifest = read(&manifest_path);
        if strip_hash_comments(&manifest)
            .lines()
            .any(|l| l.trim() == "publish = false")
        {
            continue;
        }
        checked += 1;
        let include = include_list(&manifest).unwrap_or_else(|| {
            panic!(
                "{member}/Cargo.toml declares no `include`, so a `cargo publish` packages \
                 whatever the directory holds, AGENTS.md and CLAUDE.md included. Declare \
                 the list (see any sibling crate)."
            )
        });
        // The refusal: nothing in the list may reach one of these names.
        for forbidden in never_packaged() {
            for entry in &include {
                assert!(
                    !include_entry_packages(entry, &forbidden),
                    "{member}/Cargo.toml include entry {entry:?} packages {forbidden:?}. \
                     These files serve work inside this repository; a dependent building from \
                     a crates.io download never reads them."
                );
            }
        }
        // …and nothing under an included DIRECTORY may be one either, which a
        // list of root names cannot see.
        for entry in &include {
            let sub = dir.join(entry.trim_end_matches('/'));
            if sub.is_dir() {
                assert_no_forbidden_name_under(&sub, &member, entry);
            }
        }
        // The positive control. Without it a crate could pass by including
        // nothing at all, which packages nothing and proves nothing.
        for wanted in ["README.md", "src/lib.rs"] {
            if wanted == "src/lib.rs" && !dir.join(wanted).is_file() {
                continue; // a binary-only crate
            }
            assert!(
                include.iter().any(|e| include_entry_packages(e, wanted)),
                "{member}/Cargo.toml packages no {wanted}: the include list is {include:?}"
            );
        }
    }
    assert!(
        checked >= 15,
        "only {checked} publishable members were checked; the members list or the \
         `publish = false` spelling moved and this test is scanning almost nothing"
    );
}

fn assert_no_forbidden_name_under(dir: &Path, member: &str, entry: &str) {
    let Ok(read_dir) = std::fs::read_dir(dir) else {
        return;
    };
    for item in read_dir.flatten() {
        let name = item.file_name().to_string_lossy().to_string();
        assert!(
            !never_packaged().contains(&name)
                && !name.ends_with(DESIGN_SUFFIX)
                && !name.ends_with(LOG_SUFFIX),
            "{member} packages {entry:?}, which carries {}: an agent instruction file \
             inside a packaged directory ships with the crate",
            item.path().display()
        );
        if item.path().is_dir() {
            assert_no_forbidden_name_under(&item.path(), member, entry);
        }
    }
}

// ---------------------------------------------------------------------------
// (b) No source or test file is named after a plan step.
// ---------------------------------------------------------------------------

/// The file names the audit found, each carrying the step of the work that
/// produced it rather than the behaviour it covers. They are renamed after the
/// release, when the references (test maps, explicit cargo test targets, CI
/// selection) can move with them in one change.
///
/// THIS LIST MAY ONLY SHRINK. A new name that needs an entry here is a new
/// name that should have been written functionally in the first place.
const PLAN_STEP_NAMES_TO_RENAME: &[&str] = &[
    "chunk25b_live_default_iox2_test.rs",
    "chunk_a_bounds_test.rs",
    "chunk_c_ffi_codes_3_4_test.rs",
    "chunk_c_ffi_error_test.rs",
    "chunk_j_pass2_test.rs",
    "d2_sim_ns_warn_test.rs",
    "macro_chunks_ef_adversarial_test.rs",
];

/// Why `stem` reads as a plan step, or `None`.
///
/// The index is what separates a step from a word: `node_stage` is the `node
/// stage` VERB and `policy_round_trip` is a round trip, so `stage` and `round`
/// are tells only when a number follows them. `chunk` is a tell on its own
/// (`chunk_a`, `chunks_ef`, `chunk25b`), and a leading `<letter><digit>`
/// segment is a lane label (`d2_`), which `e2e_` is not.
fn plan_step_token(stem: &str) -> Option<String> {
    for (i, seg) in stem.split('_').enumerate() {
        let (word, index) =
            seg.split_at(seg.find(|c: char| c.is_ascii_digit()).unwrap_or(seg.len()));
        let indexed = !index.is_empty()
            && index
                .chars()
                .all(|c| c.is_ascii_digit() || c.is_ascii_lowercase());
        if word == "chunk" || word == "chunks" {
            return Some(seg.to_string());
        }
        if indexed && matches!(word, "pass" | "stage" | "phase" | "wave" | "round") {
            return Some(seg.to_string());
        }
        if i == 0
            && seg.len() <= 3
            && seg.starts_with(|c: char| c.is_ascii_lowercase())
            && seg[1..].chars().all(|c| c.is_ascii_digit())
            && seg.len() >= 2
        {
            return Some(seg.to_string());
        }
    }
    None
}

#[test]
fn no_source_or_test_file_is_named_after_a_plan_step() {
    let root = repo_root();
    let mut found: BTreeSet<String> = BTreeSet::new();
    let mut scanned = 0usize;
    collect_rs_files(&root.join("crates"), &mut |path| {
        if !in_src_or_tests(&root, path) {
            return;
        }
        scanned += 1;
        let name = path.file_name().unwrap().to_string_lossy().to_string();
        let stem = name.trim_end_matches(".rs");
        if let Some(token) = plan_step_token(stem) {
            found.insert(format!("{name} ({token})"));
        }
    });
    assert!(
        scanned > 500,
        "only {scanned} files were scanned; the walk found almost nothing and would pass \
         whatever the tree is named"
    );
    let declared: BTreeSet<String> = PLAN_STEP_NAMES_TO_RENAME
        .iter()
        .map(|n| {
            let token = plan_step_token(n.trim_end_matches(".rs"))
                .expect("every declared name really carries a plan-step token");
            format!("{n} ({token})")
        })
        .collect();
    let extra: Vec<&String> = found.difference(&declared).collect();
    assert!(
        extra.is_empty(),
        "these files are named after the step of the work that produced them, not the \
         behaviour they cover: {extra:?}. Name the file for what it exercises. The list in \
         this test may only shrink."
    );
    let gone: Vec<&String> = declared.difference(&found).collect();
    assert!(
        gone.is_empty(),
        "these names are in this test's list but not in the tree: {gone:?}. A renamed file \
         is the point: delete its line here."
    );
}

/// Whether `path` sits in a `src` or `tests` directory: a component of its
/// path BELOW the repository `root` is one of the two. The components of
/// `root` never count, so a checkout beneath a directory named `src` or
/// `tests` scans the same files as any other. A path outside `root` is not in
/// this repository's tree.
fn in_src_or_tests(root: &Path, path: &Path) -> bool {
    path.strip_prefix(root).is_ok_and(|rel| {
        rel.components()
            .any(|c| c.as_os_str() == "src" || c.as_os_str() == "tests")
    })
}

#[test]
fn the_plan_step_scan_judges_a_path_below_the_checkout_root() {
    const VECTORS: &[(&str, &str, bool)] = &[
        ("/work/cerulion", "/work/cerulion/crates/x/src/lib.rs", true),
        (
            "/work/cerulion",
            "/work/cerulion/crates/x/src/transport/m.rs",
            true,
        ),
        ("/work/cerulion", "/work/cerulion/crates/x/tests/t.rs", true),
        ("/work/cerulion", "/work/cerulion/crates/x/build.rs", false),
        // Names that only contain `src` or `tests` are not those directories.
        (
            "/work/cerulion",
            "/work/cerulion/crates/x/srcgen/a.rs",
            false,
        ),
        (
            "/work/cerulion",
            "/work/cerulion/crates/x/contests/a.rs",
            false,
        ),
        (
            "/work/src/cerulion",
            "/work/src/cerulion/crates/x/src/lib.rs",
            true,
        ),
        (
            "/work/src/cerulion",
            "/work/src/cerulion/crates/x/tests/t.rs",
            true,
        ),
        (
            "/work/src/cerulion",
            "/work/src/cerulion/crates/x/build.rs",
            false,
        ),
        (
            "/work/src/cerulion",
            "/work/src/cerulion/crates/x/examples/e.rs",
            false,
        ),
        (
            "/work/tests/cerulion",
            "/work/tests/cerulion/crates/x/tests/t.rs",
            true,
        ),
        (
            "/work/tests/cerulion",
            "/work/tests/cerulion/crates/x/build.rs",
            false,
        ),
        // Outside the root, even with a `src` component of its own.
        (
            "/work/src/cerulion",
            "/work/src/other/crates/x/src/lib.rs",
            false,
        ),
    ];
    for (root, path, want) in VECTORS {
        assert_eq!(
            in_src_or_tests(Path::new(root), Path::new(path)),
            *want,
            "in_src_or_tests(root = {root}, path = {path}) should be {want}"
        );
    }
}

fn collect_rs_files(dir: &Path, f: &mut impl FnMut(&Path)) {
    let Ok(read_dir) = std::fs::read_dir(dir) else {
        return;
    };
    for item in read_dir.flatten() {
        let path = item.path();
        if path.is_dir() {
            if path.file_name().is_some_and(|n| n == "target") {
                continue;
            }
            collect_rs_files(&path, f);
        } else if path.extension().is_some_and(|e| e == "rs") {
            f(&path);
        }
    }
}

// ---------------------------------------------------------------------------
// (c) Everything that runs the binary outside cargo turns the login gate off.
// ---------------------------------------------------------------------------

/// The files that run the `cerulion` binary without going through cargo, so
/// the workspace `.cargo/config.toml` cannot reach them. Each must set the
/// gate itself. The rule is in `docs/internals/ci-and-gates.md`, "The login
/// gate in CI".
const GATE_CARRIERS: &[&str] = &[
    ".cargo/config.toml",
    ".github/workflows/android-e2e.yml",
    ".github/workflows/examples-replay.yml",
    ".github/workflows/release-artifacts.yml",
    "benches/latency/check_percentile_parity.py",
    "benches/latency/workspace/run_workspace.sh",
    "tools/ros2_migrate/run_matrix.sh",
    "tools/scripts/verify_rmw_deb_container.sh",
    "tools/scripts/verify_rmw_humble_archive_container.sh",
    "tools/scripts/android_emulator_e2e.sh",
];

/// Files where the detector below sees an invocation that is not one: the
/// token sits inside a string that opened on an earlier line (prose in a
/// here-doc or a `printf`), or inside a fixture that exists to be scanned.
/// Each is a MENTION, so none of them needs the gate.
const NOT_AN_INVOCATION: &[(&str, &str)] = &[
    (
        "benches/latency/bench.py",
        "a sentence inside a multi-line message string",
    ),
    (
        "tools/scripts/check_doc_oracle.py",
        "the doc-oracle gate's own fixture strings, which exist to be scanned",
    ),
    (
        "tools/scripts/check_public_surface.py",
        "the public-surface gate's own fixture page, which exists to be scanned",
    ),
    (
        "tools/scripts/install.sh",
        "a sentence inside the installer's closing message",
    ),
];

/// True when a token is a wrapper rather than the command itself: `sudo`,
/// `timeout 60s`, `"$TIMEOUT_COMMAND"`, `VAR=value`, a flag.
fn is_wrapper_token(tok: &str) -> bool {
    let t = tok.trim_matches('"').trim_matches('\'');
    if t.is_empty() {
        return true;
    }
    if matches!(
        t,
        "sudo" | "env" | "timeout" | "exec" | "command" | "nohup" | "stdbuf" | "time" | "-"
    ) {
        return true;
    }
    if t.starts_with('$') {
        // A `"$CERULION"`-style variable head names the binary: the file
        // builds its path into the variable, so it is NOT a wrapper.
        // A `$...CER`/`...CERULION` variable names the binary itself
        // (`$CERULION`, `$HOST_CER`, `$DEV_CER`): not a wrapper token.
        let v = t.trim_matches(|c| c == '{' || c == '}');
        return !(v.contains("CERULION") || v.ends_with("CER"));
    }
    if t.starts_with('-') {
        return true;
    }
    // A YAML key: `run: cerulion graph run demo` puts the command one token in.
    if t.ends_with(':') && !t.contains('/') {
        return true;
    }
    // A duration argument to a timeout wrapper, or a `VAR=value` prefix.
    let bare = t.trim_end_matches(['s', 'm', 'h']);
    if !bare.is_empty() && bare.chars().all(|c| c.is_ascii_digit()) {
        return true;
    }
    t.split_once('=').is_some_and(|(name, _)| {
        !name.is_empty() && name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_')
    })
}

/// True when `text` runs the `cerulion` binary at a command position: the head
/// of a command is the binary, and the next word is a verb rather than a flag.
/// Comments are stripped first, so a sentence about the binary is not a run of
/// it, and `cerulion --version` is not one either (clap answers it above the
/// gate).
fn runs_the_binary(text: &str) -> bool {
    strip_hash_comments(text).lines().any(line_runs_the_binary)
}

/// True when a line, on its own, sets the gate to `off` for the process that
/// reads the file: a shell `export`, a workflow `env:` key, a cargo `[env]`
/// entry or a Python `os.environ` write. The setting must open the line, so the
/// same words inside a quoted command run somewhere else (an `adb shell`
/// string) do not count.
fn sets_the_gate_off(line: &str) -> bool {
    let t = line.trim_start();
    t == "export CERULION_LOGIN_GATE=off"
        || t == "CERULION_LOGIN_GATE: \"off\""
        || t == "CERULION_LOGIN_GATE = \"off\""
        || t == "CERULION_LOGIN_GATE = { value = \"off\", force = true }"
        || t == "os.environ[\"CERULION_LOGIN_GATE\"] = \"off\""
}

/// The leading-space indent of a line.
fn indent_of(line: &str) -> usize {
    line.len() - line.trim_start().len()
}

/// True when `text` sets the gate to `off` for the binary the file runs, in
/// the shape `path` reads it: a workflow `env:` key counts only inside an
/// `env:` block that covers the invocation - the workflow-level `env:`, or a
/// job's `env:` in the job that runs the binary - and a TOML entry counts
/// only inside `[env]`. A key in another job's `env:` or under a different
/// TOML section does not apply to the process this file spawns.
fn file_sets_the_gate_off(path: &Path, text: &str) -> bool {
    let ext = path.extension().and_then(|e| e.to_str()).unwrap_or("");
    match ext {
        "yml" | "yaml" => workflow_sets_the_gate_off(text),
        "toml" => toml_sets_the_gate_off(text),
        _ => shell_sets_the_gate_off(text),
    }
}

/// TOML: a `CERULION_LOGIN_GATE = "off"` line under `[env]` until the next
/// section header.
fn toml_sets_the_gate_off(text: &str) -> bool {
    let mut in_env = false;
    for line in text.lines() {
        let t = line.trim_start();
        if t.starts_with('[') {
            in_env = t.starts_with("[env]");
            continue;
        }
        if in_env
            && (t == "CERULION_LOGIN_GATE = \"off\""
                || t == "CERULION_LOGIN_GATE = { value = \"off\", force = true }")
        {
            return true;
        }
    }
    false
}

/// Workflow YAML: a `CERULION_LOGIN_GATE: "off"` key inside an `env:` block.
/// A job-level `env:` covers only that job: it counts when the same job block
/// runs the binary; the workflow-level `env:` covers every job.
fn workflow_sets_the_gate_off(text: &str) -> bool {
    // A narrower `env:` scope overrides a wider one for the same key: a
    // workflow-level "off" does NOT disable the gate when the job or step
    // that invokes the binary sets it to anything else. Resolve overrides
    // BEFORE counting any "off".
    let mut candidates: Vec<(usize, usize)> = Vec::new(); // (indent, line)
    for (i, line) in text.lines().enumerate() {
        let t = line.trim_start();
        if t.starts_with("CERULION_LOGIN_GATE:") {
            candidates.push((indent_of(line), i));
        }
    }
    let _ = &candidates;
    workflow_gate_off_uncovered(text)
}

fn workflow_gate_off_uncovered(text: &str) -> bool {
    let lines: Vec<&str> = text.lines().collect();
    // Job blocks: each key directly under the `jobs:` line.
    let jobs_at = lines.iter().position(|l| l.trim_start() == "jobs:");
    let mut job_spans: Vec<(usize, usize)> = Vec::new();
    if let Some(jobs_at) = jobs_at {
        let jobs_indent = indent_of(lines[jobs_at]);
        // A job is a mapping key at the first indent level under `jobs:`;
        // the section ends at the next same-or-shallower line.
        // Job names sit at the first indent level under `jobs:`; deeper keys
        // belong to the open job, and the section ends at the first
        // same-or-shallower line.
        let mut job_key_indent: Option<usize> = None;
        for (i, line) in lines.iter().enumerate().skip(jobs_at + 1) {
            let t = line.trim_start();
            if t.is_empty() || t.starts_with('#') {
                continue;
            }
            let ind = indent_of(line);
            if ind <= jobs_indent {
                break;
            }
            match job_key_indent {
                None => job_key_indent = Some(ind),
                Some(ki) if ind != ki => continue,
                _ => {}
            }
            job_spans.push((i, usize::MAX));
            let n = job_spans.len();
            if n > 1 {
                job_spans[n - 2].1 = i;
            }
        }
    }
    let mut found = false;
    // env: blocks: (indent, start line). A key line counts when it is more
    // deeply indented than the `env:` that opened before it and no
    // same-or-shallower line closed that block.
    for (i, line) in lines.iter().enumerate() {
        let t = line.trim_start();
        if !t.starts_with("CERULION_LOGIN_GATE:") {
            continue;
        }
        // Find the innermost enclosing `env:` block.
        let mut env_open: Option<(usize, usize)> = None;
        for (j, prior) in lines.iter().enumerate().take(i) {
            let pt = prior.trim_start();
            if pt.is_empty() || pt.starts_with('#') {
                continue;
            }
            let ind = indent_of(prior);
            if let Some((_, env_i)) = env_open {
                if ind <= indent_of(lines[env_i]) {
                    env_open = None;
                }
            }
            // `- env:` is a step item whose env applies to that step only.
            if pt == "env:" || pt == "- env:" {
                env_open = Some((ind, j));
            }
        }
        let Some((_, env_i)) = env_open else {
            continue;
        };
        if indent_of(lines[env_i]) == 0 {
            // Workflow-level env: an "off" covers every invocation unless a
            // narrower (job or step) env naming the gate overrides it; any
            // non-off narrower scope wins.
            if t == "CERULION_LOGIN_GATE: \"off\"" {
                found = true;
            }
            continue;
        }
        // Scope the env to what it actually covers. Inside a step item it
        // reaches ONLY that step: the same step must run the binary. At job
        // level it covers the job's span (any step may invoke).
        let Some(&(js, je)) = job_spans.iter().find(|&&(s, e)| s < env_i && env_i < e) else {
            continue;
        };
        // Step items inside this job: each `- ` line under the job's
        // `steps:` key opens a step at its own indent; the step's span ends
        // at the next sibling `- ` or at the job's end.
        let mut step_spans: Vec<(usize, usize)> = Vec::new();
        let mut steps_indent: Option<usize> = None;
        for (i, line) in lines.iter().enumerate().take(je.min(lines.len())).skip(js) {
            let t = line.trim_start();
            if t.is_empty() || t.starts_with('#') {
                continue;
            }
            let ind = indent_of(line);
            match steps_indent {
                None => {
                    if t == "steps:" {
                        steps_indent = Some(ind);
                    }
                }
                Some(si) => {
                    if ind <= si {
                        break; // job's next key closes the steps list
                    }
                    if t.starts_with('-') {
                        step_spans.push((i, usize::MAX));
                        let n = step_spans.len();
                        if n > 1 {
                            step_spans[n - 2].1 = i;
                        }
                    }
                }
            }
        }
        // `s <= env_i`: a `- env:` step opener IS the step's first line.
        let covering_step = step_spans
            .iter()
            .find(|&&(s, e)| s <= env_i && env_i < e.min(lines.len()).min(je));
        if let Some(&(ss, se)) = covering_step {
            if lines[ss..se.min(lines.len()).min(je)]
                .iter()
                .any(|l| line_runs_the_binary(l))
            {
                // The step's own env is the innermost scope for its run.
                if t == "CERULION_LOGIN_GATE: \"off\"" {
                    found = true;
                } else {
                    // A non-off step env overrides any wider "off".
                    return false;
                }
            }
            continue;
        }
        // Job-level env (sibling of `steps:`, not inside a step): counts
        // when the job's span runs the binary.
        if lines[js..je.min(lines.len())]
            .iter()
            .any(|l| line_runs_the_binary(l))
        {
            if t == "CERULION_LOGIN_GATE: \"off\"" {
                // The job env wins over a workflow "off" only if no
                // STEP-level env inside the covering step overrides it.
                let mut step_spans: Vec<(usize, usize)> = Vec::new();
                let mut steps_indent: Option<usize> = None;
                for (k, l2) in lines.iter().enumerate().take(je.min(lines.len())).skip(js) {
                    let t2 = l2.trim_start();
                    if t2.is_empty() || t2.starts_with('#') {
                        continue;
                    }
                    let ind2 = indent_of(l2);
                    match steps_indent {
                        None => {
                            if t2 == "steps:" {
                                steps_indent = Some(ind2);
                            }
                        }
                        Some(si) => {
                            if ind2 <= si {
                                break;
                            }
                            if t2.starts_with('-') {
                                step_spans.push((k, usize::MAX));
                                let n = step_spans.len();
                                if n > 1 {
                                    step_spans[n - 2].1 = k;
                                }
                            }
                        }
                    }
                }
                let overridden = step_spans.iter().any(|&(ss, se)| {
                    lines[ss..se.min(lines.len()).min(je)]
                        .iter()
                        .any(|l| l.trim_start() == "CERULION_LOGIN_GATE: \"on\"")
                });
                if !overridden {
                    found = true;
                }
            } else {
                // A non-off job env overrides any wider "off" for its runs.
                return false;
            }
        }
    }
    found
}

/// Shell files: an `export CERULION_LOGIN_GATE=off` counts only when it
/// reaches every later command-position launch of the binary without its
/// own gate override: it runs unconditionally (outside any skippable block,
/// and - when it sits in a function body - only from an unconditional
/// top-level call of that function). Only a standalone unconditional
/// top-level re-export can restore coverage after a later assignment or
/// `unset`; a per-command override applies only to its own command segment.
/// YAML/TOML syntaxes (`KEY: "off"`,
/// `KEY = "off"` without export...) are not shell settings and never count
/// here. Python files use the `os.environ` form and its own reachability
/// rules.
fn shell_sets_the_gate_off(text: &str) -> bool {
    let stripped = strip_hash_comments(text);
    // A launch inside a remote-shell payload (`device "..."`, `adb shell
    // "..."`) runs on the other host: the local export never reaches it, so
    // the payload must set the gate itself, and it never counts as a covered
    // local launch.
    if !stripped.lines().all(|l| {
        split_remote_shell_payload(l)
            .1
            .is_none_or(remote_payload_sets_its_own_gate)
    }) {
        return false;
    }
    let host_only: Vec<String> = stripped
        .lines()
        .map(|l| split_remote_shell_payload(l).0)
        .collect();
    let lines: Vec<&str> = host_only.iter().map(String::as_str).collect();
    for (i, line) in lines.iter().enumerate() {
        let t = line.trim_start();
        if t == "os.environ[\"CERULION_LOGIN_GATE\"] = \"off\"" {
            return python_write_reaches_child(&lines, i);
        }
        // Only `export` counts: a bare assignment is a shell variable that
        // never reaches the child process's environment.
        if t != "export CERULION_LOGIN_GATE=off" {
            continue;
        }
        if shell_block_depth(&lines[..i]) > 0 {
            continue;
        }
        // An export in a function body runs only when the function is
        // called: the effective point is the first unconditional top-level
        // call of that function after its definition.
        let effective_at = match shell_enclosing_functions(&lines[..i]).as_slice() {
            [] => i,
            [name] => {
                let call = (i + 1..lines.len()).find(|&k| {
                    lines[k].split_whitespace().next() == Some(name.as_str())
                        && shell_enclosing_functions(&lines[..k]).is_empty()
                        && shell_block_depth(&lines[..k]) == 0
                });
                match call {
                    Some(k) => k,
                    None => continue,
                }
            }
            // A nested function definition: too indirect to prove.
            _ => continue,
        };
        let mut covered = true;
        let mut saw_covered = false;
        for (k, line) in lines.iter().enumerate().skip(effective_at + 1) {
            if line.trim() == "export CERULION_LOGIN_GATE=off"
                && shell_block_depth(&lines[..k]) == 0
                && shell_enclosing_functions(&lines[..k]).is_empty()
            {
                covered = true;
                continue;
            }
            for seg in line.split(['|', ';', '&']) {
                if seg.trim().is_empty() {
                    continue;
                }
                let overrides = shell_line_overrides_the_gate(seg);
                if shell_line_launches_the_binary(seg) {
                    if overrides {
                        continue;
                    }
                    if covered {
                        saw_covered = true;
                    } else {
                        return false;
                    }
                } else if overrides {
                    covered = false;
                }
            }
        }
        if saw_covered {
            return true;
        }
    }
    false
}

/// Splits a shell line into its local part and the double-quoted payload it
/// hands to a remote shell (`device "..."` or `... shell "..."`), if any. The
/// local part keeps everything but the payload text.
fn split_remote_shell_payload(line: &str) -> (String, Option<&str>) {
    for opener in ["device \"", "shell \""] {
        let mut from = 0;
        while let Some(rel) = line[from..].find(opener) {
            let at = from + rel;
            from = at + opener.len();
            let starts_word = line[..at]
                .chars()
                .next_back()
                .is_none_or(|c| c.is_whitespace() || c == '(' || c == '"');
            if !starts_word {
                continue;
            }
            let body = &line[from..];
            let mut escaped = false;
            let close = body.char_indices().find_map(|(i, c)| {
                let hit = c == '"' && !escaped;
                escaped = c == '\\' && !escaped;
                hit.then_some(i)
            });
            let end = close.unwrap_or(body.len());
            let payload = &body[..end];
            let local = format!("{}{}", &line[..from], &body[end..]);
            return (local, Some(payload));
        }
    }
    (line.to_string(), None)
}

/// True when every launch of the binary inside a remote-shell payload sets
/// the gate to `off` for itself: an `export ... CERULION_LOGIN_GATE=off`
/// earlier in the payload, or a `CERULION_LOGIN_GATE=off` prefix on the
/// launch's own command.
fn remote_payload_sets_its_own_gate(payload: &str) -> bool {
    let mut exported_off = false;
    for seg in payload.split(['|', ';', '&']) {
        let sets_off = seg
            .split_whitespace()
            .any(|t| t.trim_matches(['"', '\'']) == "CERULION_LOGIN_GATE=off");
        let overrides = shell_line_overrides_the_gate(seg);
        if sets_off && seg.trim_start().starts_with("export ") {
            exported_off = true;
        } else if overrides {
            exported_off = false;
        }
        if shell_line_launches_the_binary(seg) && !(exported_off || sets_off) {
            return false;
        }
    }
    true
}

/// Python: an `os.environ` write covers only subprocess calls made AFTER it,
/// so it must run unconditionally before the file's first child launch.
fn python_write_reaches_child(lines: &[&str], i: usize) -> bool {
    let launches_child = |l: &str| {
        let lt = l.trim_start();
        lt.contains("subprocess.")
            || lt.contains("os.system(")
            || lt.contains("Popen(")
            || lt.contains(".check_output(")
            || lt.contains("os.spawn")
    };
    let first_launch = lines
        .iter()
        .position(|l| launches_child(l))
        .unwrap_or(usize::MAX);
    let Some(defs) = python_enclosing_defs(lines, i) else {
        return false;
    };
    // Every enclosing function must be invoked after its definition and
    // before the first child launch, by a call that is itself reachable:
    // at module level or under unconditional headers, never under an
    // `if False:` or inside another function body.
    let called = defs.iter().all(|name| {
        let call = format!("{name}(");
        (i + 1..first_launch.min(lines.len())).any(|k| {
            let lt = lines[k].trim_start();
            (lt.starts_with(&call) || lt.starts_with(&format!("await {call}")))
                && python_enclosing_defs(lines, k).is_some_and(|d| d.is_empty())
        })
    });
    called && first_launch > i && first_launch != usize::MAX
}

/// The `def` names enclosing line `i`, innermost first, or `None` when an
/// enclosing block header can skip the line. Unconditional headers are
/// `class`, `try`/`except`/`finally`, and the `if __name__` idiom; anything
/// else (`if False:`, `while`, `else`...) can skip it.
fn python_enclosing_defs(lines: &[&str], i: usize) -> Option<Vec<String>> {
    let mut floor = indent_of(lines[i]);
    let mut defs = Vec::new();
    for prior in lines[..i].iter().rev() {
        let pt = prior.trim_end();
        if pt.trim_start().is_empty() || pt.trim_start().starts_with('#') {
            continue;
        }
        let ind = indent_of(prior);
        if ind >= floor {
            continue;
        }
        floor = ind;
        if !pt.ends_with(':') {
            continue;
        }
        let h = pt.trim_start();
        if h.starts_with("def ") || h.starts_with("async def ") {
            let name = h
                .trim_start_matches("async ")
                .trim_start_matches("def ")
                .split(['(', ' ', ':'])
                .next()
                .unwrap_or("")
                .to_string();
            defs.push(name);
            continue;
        }
        let unconditional = h.starts_with("class ")
            || h == "try:"
            || h.starts_with("except")
            || h.starts_with("finally")
            || h.starts_with("if __name__");
        if !unconditional {
            return None;
        }
    }
    Some(defs)
}

/// How many skippable shell blocks (`if`, loops, `case`) are open after
/// `prior`. Block keywords count only when they OPEN a line (so strings and
/// mid-line noise never match) with their terminator present; closers match
/// anywhere on the line so one-line `case...esac` forms balance.
fn shell_block_depth(prior: &[&str]) -> usize {
    let mut depth = 0usize;
    for line in prior {
        let toks: Vec<&str> = line.split_whitespace().collect();
        let opens = match toks.first() {
            Some(&"if") => toks.contains(&"then"),
            Some(&"while" | &"until" | &"select") => toks.contains(&"do"),
            Some(&"for") => toks.contains(&"do") || toks.contains(&"in"),
            Some(&"case") => toks.contains(&"in"),
            _ => false,
        };
        if opens {
            depth += 1;
        }
        depth = depth.saturating_sub(
            toks.iter()
                .filter(|t| matches!(**t, "fi" | "esac" | "done"))
                .count(),
        );
    }
    depth
}

/// The shell function bodies still open after `prior`, outermost first. A
/// `NAME() {` or `function NAME {` line opens one, a bare `{` line opens a
/// plain group, and a `}` line closes the innermost; a definition that
/// closes on its own line opens nothing.
fn shell_enclosing_functions(prior: &[&str]) -> Vec<String> {
    let mut stack: Vec<Option<String>> = Vec::new();
    for line in prior {
        let t = line.trim();
        if t.starts_with('}') {
            stack.pop();
            continue;
        }
        if !t.ends_with('{') {
            continue;
        }
        let head = t.trim_end_matches('{').trim_end();
        let name = head
            .strip_prefix("function ")
            .map(|n| n.trim().trim_end_matches("()").trim())
            .or_else(|| head.strip_suffix("()").map(str::trim))
            .filter(|n| {
                !n.is_empty()
                    && n.chars()
                        .all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-')
            });
        stack.push(name.map(str::to_string));
    }
    stack.into_iter().flatten().collect()
}

/// True when a shell line changes the gate away from `off`: an assignment or
/// export with any other value (as a statement or a per-command prefix), an
/// `unset`, or an `env -u` that drops it.
fn shell_line_overrides_the_gate(line: &str) -> bool {
    let toks: Vec<&str> = line.split_whitespace().collect();
    for (k, tok) in toks.iter().enumerate() {
        let tok = tok.trim_start_matches(['"', '\'', '(']);
        if let Some(value) = tok.strip_prefix("CERULION_LOGIN_GATE=") {
            let value = value.split([';', '"', '\'', ')']).next().unwrap_or("");
            if value != "off" {
                return true;
            }
        }
        if tok.trim_end_matches([';', '"', '\'']) == "CERULION_LOGIN_GATE"
            && k > 0
            && matches!(toks[k - 1], "unset" | "-u")
        {
            return true;
        }
    }
    false
}

/// True when a shell line launches the binary: the command head is the
/// binary (see `line_runs_the_binary`), or a cerulion-carrying variable is
/// handed with its verb to a launcher function (`ws_bound_launch "$CERULION"
/// ros2 migrate`). A variable merely mentioned as an argument (`adb push ...
/// "$DEV_CER"`) is not a launch.
fn shell_line_launches_the_binary(line: &str) -> bool {
    if line_runs_the_binary(line) {
        return true;
    }
    line.split(['|', ';', '&']).any(|seg| {
        let toks: Vec<&str> = seg.split_whitespace().collect();
        toks.windows(2).any(|w| {
            let names_binary = w[0]
                .trim_matches('"')
                .trim_matches('\'')
                .strip_prefix('$')
                .map(|v| v.trim_matches(|c| c == '{' || c == '}'))
                .is_some_and(|v| v.contains("CERULION") || v.ends_with("CER"));
            names_binary && is_verb(w[1])
        })
    })
}

/// True when a token reads as a CLI verb: lowercase letters, digits, `-`.
fn is_verb(tok: &str) -> bool {
    tok.starts_with(|c: char| c.is_ascii_lowercase())
        && tok
            .chars()
            .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '-')
}

/// One line of `runs_the_binary`'s scan.
fn line_runs_the_binary(line: &str) -> bool {
    for seg in line.split(['|', ';', '&']) {
        let toks: Vec<&str> = seg.split_whitespace().collect();
        let Some(head_at) = toks.iter().position(|t| !is_wrapper_token(t)) else {
            continue;
        };
        let head = toks[head_at].trim_matches('"').trim_matches('\'');
        let base = head.rsplit('/').next().unwrap_or(head);
        // A `$`-head reaches here only when is_wrapper_token let a
        // cerulion-carrying variable through.
        if base != "cerulion" && !head.starts_with('$') {
            continue;
        }
        let Some(next) = toks.get(head_at + 1) else {
            continue;
        };
        if is_verb(next) {
            return true;
        }
    }
    false
}

#[test]
fn only_a_line_that_sets_the_gate_for_its_own_process_counts_as_turning_it_off() {
    for setting in [
        "export CERULION_LOGIN_GATE=off",
        "  CERULION_LOGIN_GATE: \"off\"",
        "CERULION_LOGIN_GATE = \"off\"",
        "CERULION_LOGIN_GATE = { value = \"off\", force = true }",
        "os.environ[\"CERULION_LOGIN_GATE\"] = \"off\"",
    ] {
        assert!(sets_the_gate_off(setting), "{setting:?} sets the gate off");
    }
    for not_a_setting in [
        "device \"export HOME=/tmp CERULION_LOGIN_GATE=off; cerulion topic list\"",
        "  [[ \"$name\" == CERULION_LOGIN_GATE ]] || HOST_ENV+=(-u \"$name\")",
        "# export CERULION_LOGIN_GATE=off",
        "export CERULION_LOGIN_GATE=on",
        "export CERULION_LOGIN_GATE=offline",
        // A bare assignment is a shell variable: it never reaches the child
        // process, so a later cerulion call still hits the gate.
        "CERULION_LOGIN_GATE=off",
        "  CERULION_LOGIN_GATE: \"Off\"",
        "os.environ[\"CERULION_LOGIN_GATE\"] = \"0\"",
        "subprocess.run([\"ls\"])\nos.environ[\"CERULION_LOGIN_GATE\"] = \"off\"",
        "",
    ] {
        assert!(
            !sets_the_gate_off(not_a_setting),
            "{not_a_setting:?} does not set the gate off"
        );
    }
}

#[test]
fn a_remote_shell_launch_needs_its_own_gate_setting_even_under_a_local_export() {
    let sh = Path::new("run.sh");
    let host = "export CERULION_LOGIN_GATE=off\n\"$HOST_CER\" topic list\n";
    for carries_it in [
        "device \"export HOME=/tmp CERULION_LOGIN_GATE=off; '$DEV_CER' topic list\"\n",
        "out=\"$(device \"cd /d && export CERULION_LOGIN_GATE=off; timeout 8 '$DEV_CER' topic echo /t\" 2>&1)\"\n",
        "adb shell \"CERULION_LOGIN_GATE=off '$DEV_CER' topic list\"\n",
        "device \"chmod 755 '$DEV_CER'\"\n",
    ] {
        let text = format!("{host}{carries_it}");
        assert!(
            file_sets_the_gate_off(sh, &text),
            "{carries_it:?} sets the gate for its own remote launch"
        );
    }
    for misses_it in [
        "device \"export HOME=/tmp; '$DEV_CER' topic list\"\n",
        "out=\"$(device \"cd /d; timeout 8 '$DEV_CER' topic echo /t\" 2>&1)\"\n",
        "adb shell \"'$DEV_CER' topic list\"\n",
        "device \"export CERULION_LOGIN_GATE=off; unset CERULION_LOGIN_GATE; '$DEV_CER' topic list\"\n",
    ] {
        let text = format!("{host}{misses_it}");
        assert!(
            !file_sets_the_gate_off(sh, &text),
            "{misses_it:?} launches on the remote host without the gate set there"
        );
    }
    // A remote launch is not a covered local launch: with no local launch,
    // the local export proves nothing.
    assert!(!file_sets_the_gate_off(
        sh,
        "export CERULION_LOGIN_GATE=off\ndevice \"export CERULION_LOGIN_GATE=off; '$DEV_CER' topic list\"\n"
    ));
}

#[test]
fn a_gate_setting_counts_only_inside_the_env_scope_that_reaches_the_binary() {
    let yml = Path::new("w.yml");
    let toml = Path::new("config.toml");
    // A workflow-level env: covers every job.
    assert!(file_sets_the_gate_off(
        yml,
        "env:\n  CERULION_LOGIN_GATE: \"off\"\njobs:\n  run:\n    steps:\n      - run: cerulion graph run demo\n"
    ));
    // A job env: counts when that job runs the binary.
    assert!(file_sets_the_gate_off(
        yml,
        "jobs:\n  run:\n    env:\n      CERULION_LOGIN_GATE: \"off\"\n    steps:\n      - run: cerulion graph run demo\n"
    ));
    // A job env: in a DIFFERENT job does not reach the binary.
    assert!(!file_sets_the_gate_off(
        yml,
        "jobs:\n  other:\n    env:\n      CERULION_LOGIN_GATE: \"off\"\n    steps:\n      - run: echo hi\n  run:\n    steps:\n      - run: cerulion graph run demo\n"
    ));
    // A STEP-level env: reaches only its own step, never a sibling.
    assert!(file_sets_the_gate_off(
        yml,
        "jobs:\n  run:\n    steps:\n      - env:\n          CERULION_LOGIN_GATE: \"off\"\n        run: cerulion graph run demo\n"
    ));
    assert!(!file_sets_the_gate_off(
        yml,
        "jobs:\n  run:\n    steps:\n      - env:\n          CERULION_LOGIN_GATE: \"off\"\n        run: echo sibling\n      - run: cerulion graph run demo\n"
    ));
    // Shell files: an export must precede the invocation.
    let sh = Path::new("run.sh");
    assert!(file_sets_the_gate_off(
        sh,
        "export CERULION_LOGIN_GATE=off\ncerulion topic list\n"
    ));
    assert!(!file_sets_the_gate_off(
        sh,
        "cerulion topic list\nexport CERULION_LOGIN_GATE=off\n"
    ));
    // YAML syntax in a shell file is not a shell setting.
    assert!(!file_sets_the_gate_off(
        sh,
        "CERULION_LOGIN_GATE: \"off\"\ncerulion topic list\n"
    ));
    // A bare key outside any env: block is not a setting.
    assert!(!file_sets_the_gate_off(
        yml,
        "jobs:\n  run:\n    steps:\n      - run: cerulion graph run demo\n    CERULION_LOGIN_GATE: \"off\"\n"
    ));
    // A narrower scope overrides a wider "off": a job env naming the gate
    // with any other value wins for the runs its job covers.
    assert!(!file_sets_the_gate_off(
        yml,
        "env:\n  CERULION_LOGIN_GATE: \"off\"\njobs:\n  run:\n    env:\n      CERULION_LOGIN_GATE: \"on\"\n    steps:\n      - run: cerulion graph run demo\n"
    ));
    // Python: an os.environ write must precede the first child launch in the
    // same file - a write after the subprocess call covers nothing.
    let py = Path::new("check.py");
    assert!(file_sets_the_gate_off(
        py,
        "os.environ[\"CERULION_LOGIN_GATE\"] = \"off\"\nsubprocess.run([\"cerulion\", \"topic\", \"list\"])\n"
    ));
    assert!(!file_sets_the_gate_off(
        py,
        "subprocess.run([\"cerulion\", \"topic\", \"list\"])\nos.environ[\"CERULION_LOGIN_GATE\"] = \"off\"\n"
    ));
    // Python: a write guarded under an `if False:` (or any conditional)
    // never executes, so it cannot disable the gate.
    assert!(!file_sets_the_gate_off(
        py,
        "if False:\n    os.environ[\"CERULION_LOGIN_GATE\"] = \"off\"\nsubprocess.run([\"cerulion\", \"topic\", \"list\"])\n"
    ));
    // Python: a write inside a `def` counts only when the function is
    // actually invoked before the first child launch.
    assert!(file_sets_the_gate_off(
        py,
        "def setup():\n    os.environ[\"CERULION_LOGIN_GATE\"] = \"off\"\nsetup()\nsubprocess.run([\"cerulion\", \"topic\", \"list\"])\n"
    ));
    assert!(!file_sets_the_gate_off(
        py,
        "def setup():\n    os.environ[\"CERULION_LOGIN_GATE\"] = \"off\"\nsubprocess.run([\"cerulion\", \"topic\", \"list\"])\n"
    ));
    // Shell: an export inside a skipped branch never reaches the binary.
    let sh = Path::new("check.sh");
    assert!(file_sets_the_gate_off(
        sh,
        "export CERULION_LOGIN_GATE=off\ncerulion topic list\n"
    ));
    assert!(!file_sets_the_gate_off(
        sh,
        "if [ -n \"$SKIP\" ]; then\n    export CERULION_LOGIN_GATE=off\nfi\ncerulion topic list\n"
    ));
    assert!(!file_sets_the_gate_off(
        sh,
        "while false; do\n    export CERULION_LOGIN_GATE=off\ndone\ncerulion topic list\n"
    ));
    // Python: the call to the setup function must itself be reachable; a
    // call under `if False:` or inside another, uncalled function never runs.
    assert!(!file_sets_the_gate_off(
        py,
        "def setup():\n    os.environ[\"CERULION_LOGIN_GATE\"] = \"off\"\nif False:\n    setup()\nsubprocess.run([\"cerulion\", \"topic\", \"list\"])\n"
    ));
    assert!(!file_sets_the_gate_off(
        py,
        "def setup():\n    os.environ[\"CERULION_LOGIN_GATE\"] = \"off\"\ndef never():\n    setup()\nsubprocess.run([\"cerulion\", \"topic\", \"list\"])\n"
    ));
    // Shell: an export inside a function body counts only when the function
    // is called unconditionally at top level before the launch.
    assert!(!file_sets_the_gate_off(
        sh,
        "setup() {\n    export CERULION_LOGIN_GATE=off\n}\ncerulion topic list\n"
    ));
    assert!(!file_sets_the_gate_off(
        sh,
        "setup() {\n    export CERULION_LOGIN_GATE=off\n}\nif false; then\n    setup\nfi\ncerulion topic list\n"
    ));
    assert!(file_sets_the_gate_off(
        sh,
        "setup() {\n    export CERULION_LOGIN_GATE=off\n}\nsetup\ncerulion topic list\n"
    ));
    // Shell: only a command-position launch counts; a variable that merely
    // appears as an argument (`adb push ... "$DEV_CER"`) runs nothing.
    assert!(!file_sets_the_gate_off(
        sh,
        "export CERULION_LOGIN_GATE=off\nadb push \"$ROOT/cerulion\" \"$DEV_CER\" >/dev/null\n"
    ));
    assert!(file_sets_the_gate_off(
        sh,
        "export CERULION_LOGIN_GATE=off\nws_bound_launch \"$CERULION\" ros2 migrate\n"
    ));
    // Shell: a covered launch is not enough if a later launch comes after an
    // assignment or unset; a top-level re-export restores coverage, and an
    // inline override applies only to its own launch.
    assert!(!file_sets_the_gate_off(
        sh,
        "export CERULION_LOGIN_GATE=off\ncerulion topic list\nunset CERULION_LOGIN_GATE\ncerulion topic list\n"
    ));
    assert!(file_sets_the_gate_off(
        sh,
        "export CERULION_LOGIN_GATE=off\ncerulion topic list\nunset CERULION_LOGIN_GATE\nexport CERULION_LOGIN_GATE=off\ncerulion topic list\n"
    ));
    assert!(!file_sets_the_gate_off(
        sh,
        "export CERULION_LOGIN_GATE=off\ncerulion topic list\nunset CERULION_LOGIN_GATE\nfalse && export CERULION_LOGIN_GATE=off\ncerulion topic list\n"
    ));
    assert!(!file_sets_the_gate_off(
        sh,
        "export CERULION_LOGIN_GATE=off\ncerulion topic list\nunset CERULION_LOGIN_GATE\ntrue || export CERULION_LOGIN_GATE=off\ncerulion topic list\n"
    ));
    assert!(!file_sets_the_gate_off(
        sh,
        "export CERULION_LOGIN_GATE=off\ncerulion topic list\nunset CERULION_LOGIN_GATE\nif [ -n \"$X\" ]; then export CERULION_LOGIN_GATE=off; fi\ncerulion topic list\n"
    ));
    assert!(file_sets_the_gate_off(
        sh,
        "export CERULION_LOGIN_GATE=off\ncerulion topic list\nCERULION_LOGIN_GATE=on cerulion topic list\ncerulion topic list\n"
    ));
    assert!(!file_sets_the_gate_off(
        sh,
        "export CERULION_LOGIN_GATE=off\ncerulion topic list\nunset CERULION_LOGIN_GATE; cerulion topic list\n"
    ));
    assert!(file_sets_the_gate_off(
        sh,
        "export CERULION_LOGIN_GATE=off\ncerulion topic list\nCERULION_LOGIN_GATE=on cerulion topic list; cerulion topic list\n"
    ));
    assert!(!file_sets_the_gate_off(
        sh,
        "export CERULION_LOGIN_GATE=off\ncerulion topic list && unset CERULION_LOGIN_GATE && cerulion topic list\n"
    ));
    for overridden in [
        "export CERULION_LOGIN_GATE=off\nexport CERULION_LOGIN_GATE=on\ncerulion topic list\n",
        "export CERULION_LOGIN_GATE=off\nCERULION_LOGIN_GATE=on\ncerulion topic list\n",
        "export CERULION_LOGIN_GATE=off\nunset CERULION_LOGIN_GATE\ncerulion topic list\n",
        "export CERULION_LOGIN_GATE=off\nCERULION_LOGIN_GATE=on cerulion topic list\n",
        "export CERULION_LOGIN_GATE=off\nenv -u CERULION_LOGIN_GATE \"$HOST_CER\" topic list\n",
    ] {
        assert!(
            !file_sets_the_gate_off(sh, overridden),
            "{overridden:?} overrides the gate before the launch"
        );
    }
    // TOML: only under [env].
    assert!(file_sets_the_gate_off(
        toml,
        "[env]\nCERULION_LOGIN_GATE = \"off\"\n"
    ));
    assert!(!file_sets_the_gate_off(
        toml,
        "[alias]\nCERULION_LOGIN_GATE = \"off\"\n[env]\nOTHER = \"x\"\n"
    ));
}

#[test]
fn everything_that_runs_the_binary_outside_cargo_turns_the_login_gate_off() {
    let root = repo_root();
    // The positive control FIRST: each declared carrier really carries it,
    // spelled the way the gate reads it.
    for carrier in GATE_CARRIERS {
        let text = read(&root.join(carrier));
        assert!(
            file_sets_the_gate_off(&root.join(carrier), &text),
            "{carrier} runs the cerulion binary outside cargo but has no line that sets \
             CERULION_LOGIN_GATE to `off` for its own process (docs/internals/ci-and-gates.md, \
             \"The login gate in CI\"); a mention inside a quoted command for another host \
             does not count"
        );
    }
    // Then the walk: anything else that invokes the binary is undeclared.
    let mut undeclared: Vec<String> = Vec::new();
    let mut scanned = 0usize;
    for dir in [".github/workflows", "tools", "benches"] {
        collect_harness_files(&root.join(dir), &mut |path| {
            scanned += 1;
            let rel = path
                .strip_prefix(&root)
                .unwrap_or(path)
                .to_string_lossy()
                .replace('\\', "/");
            if GATE_CARRIERS.contains(&rel.as_str())
                || NOT_AN_INVOCATION.iter().any(|(p, _)| *p == rel)
            {
                return;
            }
            if runs_the_binary(&read(path)) {
                undeclared.push(rel);
            }
        });
    }
    assert!(
        scanned > 40,
        "only {scanned} harness files were scanned; the walk found almost nothing"
    );
    assert!(
        undeclared.is_empty(),
        "these run the cerulion binary outside cargo and are in neither list: {undeclared:?}. \
         Set CERULION_LOGIN_GATE=off and add the file to GATE_CARRIERS \
         (docs/internals/ci-and-gates.md, \"The login gate in CI\"), or, if the match is a \
         sentence rather than a command, record it in NOT_AN_INVOCATION with the reason."
    );
    // A stale entry in either list is a waiver that excuses nothing.
    for (path, reason) in NOT_AN_INVOCATION {
        let full = root.join(path);
        assert!(
            full.is_file() && runs_the_binary(&read(&full)),
            "NOT_AN_INVOCATION names {path} ({reason}) but the detector no longer matches it: \
             delete the line"
        );
    }
}

fn collect_harness_files(dir: &Path, f: &mut impl FnMut(&Path)) {
    let Ok(read_dir) = std::fs::read_dir(dir) else {
        return;
    };
    for item in read_dir.flatten() {
        let path = item.path();
        if path.is_dir() {
            if path
                .file_name()
                .is_some_and(|n| n == "target" || n == "node_modules")
            {
                continue;
            }
            collect_harness_files(&path, f);
        } else if path
            .extension()
            .is_some_and(|e| e == "yml" || e == "yaml" || e == "sh" || e == "py")
        {
            f(&path);
        }
    }
}

// ---------------------------------------------------------------------------
// (d) The documented login-gated commands match the code's identity gate.
// ---------------------------------------------------------------------------

/// `RunWorker` -> `run-worker`.
fn kebab(camel: &str) -> String {
    let mut out = String::new();
    for (i, ch) in camel.chars().enumerate() {
        if ch.is_ascii_uppercase() {
            if i > 0 {
                out.push('-');
            }
            out.push(ch.to_ascii_lowercase());
        } else {
            out.push(ch);
        }
    }
    out
}

/// Extract variant names after `marker` in `chunk`, kebab-cased.
fn variants_after(chunk: &str, marker: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut rest = chunk;
    while let Some(at) = rest.find(marker) {
        let tail = &rest[at + marker.len()..];
        let name: String = tail
            .chars()
            .take_while(|c| c.is_ascii_alphanumeric() || *c == '_')
            .collect();
        if !name.is_empty() {
            out.push(kebab(&name));
        }
        rest = &tail[name.len()..];
    }
    out
}

/// A view of Rust source with `//` line comments and `/* */` blocks removed,
/// so a variant NAMED in a comment beside the list is not read as a member of
/// it. Block comments nest in Rust, so the depth is tracked.
fn rust_code_only(src: &str) -> String {
    let chars: Vec<char> = src.chars().collect();
    let mut out = String::with_capacity(src.len());
    let mut i = 0usize;
    let mut depth = 0usize;
    while i < chars.len() {
        if depth > 0 {
            if chars[i] == '/' && chars.get(i + 1) == Some(&'*') {
                depth += 1;
                i += 2;
                continue;
            }
            if chars[i] == '*' && chars.get(i + 1) == Some(&'/') {
                depth -= 1;
                i += 2;
                continue;
            }
            if chars[i] == '\n' {
                out.push('\n');
            }
            i += 1;
            continue;
        }
        if chars[i] == '/' && chars.get(i + 1) == Some(&'*') {
            depth = 1;
            i += 2;
            continue;
        }
        if chars[i] == '/' && chars.get(i + 1) == Some(&'/') {
            while i < chars.len() && chars[i] != '\n' {
                i += 1;
            }
            continue;
        }
        out.push(chars[i]);
        i += 1;
    }
    out
}

#[test]
fn the_documented_login_gated_commands_match_the_code() {
    let root = repo_root();

    // The code half (1): arms in `command_needs_identity` that return `true` or
    // `robot.is_some()`. Split each arm at `=>`; keep only arms whose RHS is not
    // literally `false` (and not a nested `match`).
    let src = rust_code_only(&read(&root.join("crates/cerulion_cli/src/main.rs")));
    let at = src
        .find("fn command_needs_identity")
        .expect("crates/cerulion_cli/src/main.rs defines command_needs_identity");
    let body = &src[at..];
    let end = body
        .find("\n}")
        .expect("the function body is closed at column 0");
    let body = &body[..end];
    assert!(
        !body.contains("_ =>"),
        "command_needs_identity must stay an exhaustive match without a wildcard arm"
    );

    let mut from_code: BTreeSet<String> = BTreeSet::new();
    let bytes = body.as_bytes();
    let mut search = 0usize;
    while let Some(rel) = body[search..].find("=>") {
        let arrow = search + rel;
        search = arrow + 2;
        let rhs = body[arrow + 2..].trim_start();
        if !(rhs.starts_with("true") || rhs.starts_with("robot.is_some()")) {
            continue;
        }
        // Walk backwards across balanced `{ ... }` struct patterns to the start
        // of this arm's pattern (the previous `,` or enclosing `match {`).
        let mut depth = 0usize;
        let mut start = arrow;
        while start > 0 {
            start -= 1;
            match bytes[start] {
                b'}' => depth += 1,
                b'{' if depth > 0 => depth -= 1,
                b'{' | b',' if depth == 0 => {
                    start += 1;
                    break;
                }
                _ => {}
            }
        }
        let lhs = &body[start..arrow];
        for marker in ["Commands::", "GraphAction::", "TopicAction::"] {
            for name in variants_after(lhs, marker) {
                from_code.insert(name);
            }
        }
    }

    // The code half (2): verb families and nested verbs whose `needs_identity`
    // does not unconditionally return `false`.
    for (rel, names) in [
        ("crates/cerulion_cli/src/families/rcp.rs", &["rcp"][..]),
        (
            "crates/cerulion_cli/src/families/service.rs",
            &["service", "call"][..],
        ),
        (
            "crates/cerulion_cli/src/families/nested/topic_message.rs",
            &["pub", "snapshot"][..],
        ),
    ] {
        let fam_src = rust_code_only(&read(&root.join(rel)));
        let fn_at = fam_src
            .find("fn needs_identity")
            .unwrap_or_else(|| panic!("{rel} defines needs_identity"));
        let fn_body = &fam_src[fn_at..];
        let fn_end = fn_body
            .find("\n    }")
            .unwrap_or_else(|| panic!("{rel} closes needs_identity"));
        let fn_body = &fn_body[..fn_end];
        let unconditional_false = fn_body
            .split_once('{')
            .is_some_and(|(_, inner)| inner.trim() == "false");
        if !unconditional_false {
            for name in names {
                from_code.insert((*name).to_string());
            }
        }
    }

    assert!(
        from_code.len() >= 8,
        "only {from_code:?} was read out of the login gate; the function shape moved"
    );

    // The document half: the gated-command clause in the `cerulion login` row
    // of `docs/user-api.md`.
    let doc = read(&root.join("docs/user-api.md"));
    let row = doc
        .lines()
        .find(|l| l.starts_with("| `cerulion login` |"))
        .expect("docs/user-api.md carries the `cerulion login` row");
    let start = row
        .find("Only commands that call the Cerulion account service")
        .expect("`cerulion login` row names the gated commands");
    let end = row[start..]
        .find("require a signed-in machine")
        .expect("`cerulion login` row closes the gated-commands clause");
    let clause = &row[start..start + end];

    let mut from_doc: BTreeSet<String> = BTreeSet::new();
    let mut rest = clause;
    while let Some(open) = rest.find('`') {
        let after = &rest[open + 1..];
        let Some(close) = after.find('`') else { break };
        let span = &after[..close];
        rest = &after[close + 1..];
        for word in span.split_whitespace() {
            if matches!(word, "*" | "<robot>" | "--robot" | "graph" | "topic") {
                continue;
            }
            from_doc.insert(word.to_string());
        }
    }

    assert_eq!(
        from_doc, from_code,
        "docs/user-api.md's login-gated command list and the code's identity gate disagree. \
         The doc lists {from_doc:?}; the code gates {from_code:?}."
    );
}
