// SPDX-License-Identifier: AGPL-3.0-only
//! Release-listed simulation workspaces.

use std::collections::BTreeSet;
use std::fs::{self, File};
use std::io::Read;
use std::path::{Component, Path};

use cerud::hash::sha256_hex;
use serde::Deserialize;

use super::BodyView;
use crate::manifest::DeclaredNode;

const RELEASE_FIXTURES: &str = include_str!("release_fixtures.txt");
const MANIFEST: &str = "rcp.yaml";
const CARD: &str = "body/robot-card.yaml";
const URDF: &str = "body/robot.urdf";
const ASSETS: &str = "assets.lock";
const MAX_ENTRIES: usize = 4096;
const MAX_BYTES: usize = 16 * 1024 * 1024;

#[derive(Debug, PartialEq, Eq)]
pub(super) enum Plan {
    Real,
    Simulation,
}

impl Plan {
    pub(super) fn confirmation(&self) -> &'static str {
        match self {
            Self::Real => "unconfirmed",
            Self::Simulation => "confirmed_by_release",
        }
    }
}

pub(crate) fn confirm(
    body: &mut BodyView,
    manifest: &Path,
    manifest_text: &str,
    graph: &Path,
    graph_text: &str,
    nodes: &[DeclaredNode],
) {
    if manifest.file_name().and_then(|p| p.to_str()) != Some(MANIFEST)
        || body.sources[0].path != CARD
        || body.sources[1].path != URDF
    {
        return;
    }
    let Some((base, graph)) = manifest.parent().zip(graph.to_str()) else {
        return;
    };
    if let Some(fixture) = fingerprint(base, graph, nodes) {
        // Confirm the same content the daemon parsed, not a later replacement.
        if fixture.manifest == sha256_hex(manifest_text.as_bytes())
            && fixture.graph == sha256_hex(graph_text.as_bytes())
            && fixture.card == body.sources[0].sha256
            && safe_entry(base, URDF).is_some_and(|entry| entry.is_file())
        {
            body.plan = fixture.classify(RELEASE_FIXTURES, &body.sources[1].sha256);
        }
    }
}

struct Fixture {
    digest: String,
    manifest: String,
    graph: String,
    card: String,
    urdf_pin: String,
}

impl Fixture {
    fn classify(&self, list: &str, urdf_digest: &str) -> Plan {
        if self.urdf_pin == urdf_digest
            && list.lines().any(|line| {
                line.split_once(' ')
                    .is_some_and(|(name, digest)| !name.is_empty() && digest == self.digest)
            })
        {
            Plan::Simulation
        } else {
            Plan::Real
        }
    }
}

fn fingerprint(base: &Path, graph: &str, nodes: &[DeclaredNode]) -> Option<Fixture> {
    let mut files = BTreeSet::from_iter(
        [
            MANIFEST,
            graph,
            CARD,
            ASSETS,
            "sim/pyproject.toml",
            "sim/uv.lock",
        ]
        .map(str::to_owned),
    );
    let types: BTreeSet<_> = nodes.iter().map(|node| node.node_type.as_str()).collect();
    if types.is_empty() || types.iter().any(|kind| !component(kind)) {
        return None;
    }
    for kind in types {
        let root = format!("nodes/{kind}");
        if !safe_entry(base, &format!("{root}/Cargo.toml"))?.is_file() {
            return None;
        }
        collect(base, root, true, &mut files)?;
    }
    collect(base, "scene".to_owned(), false, &mut files)?;

    // Domain, big-endian u32 version and file count, then pairs of path and
    // bytes, each prefixed with its big-endian u64 length.
    let mut record = b"cerulion.rcp.release-fixture\0".to_vec();
    record.extend(1u32.to_be_bytes());
    record.extend(u32::try_from(files.len()).ok()?.to_be_bytes());
    let mut hashes = [None, None, None, None];
    for path in files {
        if !safe_entry(base, &path)?.is_file() {
            return None;
        }
        let room = MAX_BYTES.checked_sub(record.len().checked_add(path.len() + 16)?)?;
        let mut bytes = Vec::new();
        File::open(base.join(&path))
            .ok()?
            .take(room as u64 + 1)
            .read_to_end(&mut bytes)
            .ok()?;
        if bytes.len() > room {
            return None;
        }
        for (i, source) in [MANIFEST, graph, CARD].into_iter().enumerate() {
            if path == source {
                hashes[i] = Some(sha256_hex(&bytes));
            }
        }
        if path == ASSETS {
            hashes[3] = pinned_urdf(&bytes);
        }
        for field in [path.as_bytes(), &bytes] {
            record.extend((field.len() as u64).to_be_bytes());
            record.extend(field);
        }
    }
    let [Some(manifest), Some(graph), Some(card), Some(urdf_pin)] = hashes else {
        return None;
    };
    Some(Fixture {
        digest: sha256_hex(&record),
        manifest,
        graph,
        card,
        urdf_pin,
    })
}

fn component(name: &str) -> bool {
    !name.is_empty()
        && matches!(Path::new(name).components().next(), Some(Component::Normal(part)) if part == name)
}

fn safe_entry(base: &Path, path: &str) -> Option<fs::Metadata> {
    let mut full = base.to_owned();
    let mut metadata = None;
    for part in path.split('/') {
        if !component(part) {
            return None;
        }
        full.push(part);
        let entry = fs::symlink_metadata(&full).ok()?;
        if entry.is_symlink() {
            return None;
        }
        metadata = Some(entry);
    }
    metadata
}

fn collect(
    base: &Path,
    root: String,
    skip_target: bool,
    files: &mut BTreeSet<String>,
) -> Option<()> {
    let mut todo = vec![root];
    let mut visited = 0;
    while let Some(path) = todo.pop() {
        let entry = safe_entry(base, &path)?;
        if entry.is_file() {
            files.insert(path);
        } else if entry.is_dir() {
            for item in fs::read_dir(base.join(&path)).ok()? {
                let item = item.ok()?;
                let name = item.file_name().into_string().ok()?;
                if skip_target && name == "target" && item.file_type().ok()?.is_dir() {
                    continue;
                }
                visited += 1;
                if visited + files.len() > MAX_ENTRIES {
                    return None;
                }
                todo.push(format!("{path}/{name}"));
            }
        } else {
            return None;
        }
    }
    Some(())
}

fn pinned_urdf(bytes: &[u8]) -> Option<String> {
    #[derive(Deserialize)]
    struct Lock {
        schema: u32,
        copies: Vec<Copy>,
        sources: Vec<Source>,
    }
    #[derive(Deserialize)]
    struct Copy {
        from: String,
        to: String,
    }
    #[derive(Deserialize)]
    struct Source {
        dest: String,
        files: Vec<Pin>,
    }
    #[derive(Deserialize)]
    struct Pin {
        path: String,
        sha256: String,
    }

    let lock: Lock = serde_json::from_slice(bytes).ok()?;
    if lock.schema != 1 {
        return None;
    }
    let mut copies = lock.copies.iter().filter(|copy| copy.to == URDF);
    let copy = copies.next()?;
    if copies.next().is_some() {
        return None;
    }
    let mut pins = lock.sources.into_iter().flat_map(|source| {
        source.files.into_iter().filter_map(move |pin| {
            (format!("{}/{}", source.dest, pin.path) == copy.from).then_some(pin.sha256)
        })
    });
    let pin = pins.next()?;
    (pins.next().is_none() && pin.len() == 64 && pin.bytes().all(|b| b.is_ascii_hexdigit()))
        .then_some(pin)
}

#[cfg(test)]
mod tests;
