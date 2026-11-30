// SPDX-License-Identifier: AGPL-3.0-only
//! Release-listed simulation workspaces.

use std::collections::{BTreeMap, BTreeSet};
use std::fs::{self, File};
use std::io::Read;
use std::path::{Component, Path};

use cerud::hash::sha256_hex;
use serde::de::{MapAccess, Visitor};
use serde::{Deserialize, Deserializer};

use super::BodyView;
use crate::manifest::DeclaredNode;

pub(crate) const RELEASE_FIXTURES: &str = include_str!("release_fixtures.txt");
const WORKSPACE: &str = "Cargo.toml";
const MANIFEST: &str = "rcp.yaml";
const DEPTH_MANIFEST: &str = "rcp-depth.yaml";
const CARD: &str = "body/robot-card.yaml";
const URDF: &str = "body/robot.urdf";
const ASSETS: &str = "assets.lock";
const MAX_ENTRIES: usize = 4096;
const MAX_BYTES: usize = 16 * 1024 * 1024;
const MAX_ASSET_BYTES: u64 = 256 * 1024 * 1024;

#[derive(Debug, PartialEq, Eq)]
pub(super) enum Plan {
    Real(&'static str),
    Simulation,
}

impl Plan {
    pub(super) fn confirmation(&self) -> &'static str {
        match self {
            Self::Real(_) => "unconfirmed",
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
    list: &str,
) {
    body.plan = (|| {
        let manifest_name = match manifest.file_name().and_then(|p| p.to_str()) {
            Some(name @ (MANIFEST | DEPTH_MANIFEST)) => name,
            _ => return Err("manifest_name"),
        };
        if body.sources[0].path != CARD || body.sources[1].path != URDF {
            return Err("body_source_paths");
        }
        let (base, graph) = manifest.parent().zip(graph.to_str()).ok_or("graph_path")?;
        let fixture = fingerprint(base, manifest_name, graph, nodes)?;
        // Confirm the same content the daemon parsed, not a later replacement.
        if fixture.manifest != sha256_hex(manifest_text.as_bytes()) {
            return Err("manifest_changed");
        }
        if fixture.graph != sha256_hex(graph_text.as_bytes()) {
            return Err("graph_changed");
        }
        if fixture.card != body.sources[0].sha256 {
            return Err("robot_card_changed");
        }
        if !safe_entry(base, URDF).is_some_and(|entry| entry.is_file()) {
            return Err("urdf_unavailable");
        }
        match fixture.classify(list, &body.sources[1].sha256) {
            Plan::Simulation => fixture.check_assets(base).map(|()| Plan::Simulation),
            real => Ok(real),
        }
    })()
    .unwrap_or_else(Plan::Real);
}

struct Fixture {
    digest: String,
    manifest: String,
    graph: String,
    card: String,
    urdf_pin: String,
    // Each fetched file's path under the workspace, with its pin.
    assets: BTreeMap<String, String>,
}

impl Fixture {
    fn classify(&self, list: &str, urdf_digest: &str) -> Plan {
        if self.urdf_pin != urdf_digest {
            Plan::Real("urdf_pin_mismatch")
        } else if list.lines().any(|line| {
            line.split_once(' ')
                .is_some_and(|(name, digest)| !name.is_empty() && digest == self.digest)
        }) {
            Plan::Simulation
        } else {
            Plan::Real("fixture_not_listed")
        }
    }

    // The digest covers `assets.lock`, not the files it pins, which the sim
    // loads from `assets/`: each must still hold its pinned bytes.
    fn check_assets(&self, base: &Path) -> Result<(), &'static str> {
        if self.assets.len() > MAX_ENTRIES {
            return Err("asset_entry_limit");
        }
        let mut room = MAX_ASSET_BYTES;
        for (path, pin) in &self.assets {
            let entry = safe_entry(base, path)
                .filter(fs::Metadata::is_file)
                .ok_or("asset_unavailable")?;
            room = room.checked_sub(entry.len()).ok_or("asset_size_limit")?;
            let mut bytes = Vec::new();
            File::open(base.join(path))
                .and_then(|file| file.take(entry.len() + 1).read_to_end(&mut bytes))
                .map_err(|_| "asset_unavailable")?;
            if bytes.len() as u64 != entry.len() || !sha256_hex(&bytes).eq_ignore_ascii_case(pin) {
                return Err("asset_changed");
            }
        }
        Ok(())
    }
}

fn fingerprint(
    base: &Path,
    manifest: &str,
    graph: &str,
    nodes: &[DeclaredNode],
) -> Result<Fixture, &'static str> {
    let mut files = BTreeSet::from_iter(
        [
            WORKSPACE,
            manifest,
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
        return Err("node_types");
    }
    let mut remaining = MAX_ENTRIES - files.len();
    for kind in types {
        let root = format!("nodes/{kind}");
        if !safe_entry(base, &format!("{root}/Cargo.toml")).is_some_and(|entry| entry.is_file()) {
            return Err("node_manifest_unavailable");
        }
        collect(base, root, &mut remaining, &mut files)?;
    }
    collect(base, "scene".to_owned(), &mut remaining, &mut files)?;

    // Domain, big-endian u32 version and file count, then pairs of path and
    // bytes, each prefixed with its big-endian u64 length.
    let mut record = b"cerulion.rcp.release-fixture\0".to_vec();
    record.extend(1u32.to_be_bytes());
    record.extend((files.len() as u32).to_be_bytes());
    let mut hashes = [None, None, None, None];
    let mut assets = None;
    for path in files {
        if !safe_entry(base, &path).is_some_and(|entry| entry.is_file()) {
            return Err("fixture_entry_unavailable");
        }
        let room = MAX_BYTES
            .checked_sub(record.len() + path.len() + 16)
            .ok_or("fixture_size_limit")?;
        let mut bytes = Vec::new();
        File::open(base.join(&path))
            .and_then(|file| file.take(room as u64 + 1).read_to_end(&mut bytes))
            .map_err(|_| "fixture_entry_unavailable")?;
        if bytes.len() > room {
            return Err("fixture_size_limit");
        }
        for (i, source) in [manifest, graph, CARD].into_iter().enumerate() {
            if path == source {
                hashes[i] = Some(sha256_hex(&bytes));
            }
        }
        if path == ASSETS {
            let lock: AssetLock =
                serde_json::from_slice(&bytes).map_err(|_| "assets_lock_urdf_pin")?;
            let (urdf_pin, pins) = pinned_assets(&lock)?;
            hashes[3] = Some(urdf_pin);
            assets = Some(pins);
        }
        for field in [path.as_bytes(), &bytes] {
            record.extend((field.len() as u64).to_be_bytes());
            record.extend(field);
        }
    }
    let ([Some(manifest), Some(graph), Some(card), Some(urdf_pin)], Some(assets)) =
        (hashes, assets)
    else {
        return Err("fixture_witness_missing");
    };
    Ok(Fixture {
        digest: sha256_hex(&record),
        manifest,
        graph,
        card,
        urdf_pin,
        assets,
    })
}

fn component(name: &str) -> bool {
    !name.is_empty()
        && !name.contains('\\')
        && matches!(Path::new(name).components().next(), Some(Component::Normal(part)) if part == name)
}

fn relative_path(path: &str) -> bool {
    path.split('/').all(component)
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
    remaining: &mut usize,
    files: &mut BTreeSet<String>,
) -> Result<(), &'static str> {
    // Cargo writes its build output only directly under a node crate.
    let build_dir = root.starts_with("nodes/").then(|| format!("{root}/target"));
    let mut todo = vec![root];
    while let Some(path) = todo.pop() {
        *remaining = remaining.checked_sub(1).ok_or("fixture_entry_limit")?;
        let entry = safe_entry(base, &path).ok_or("fixture_entry_unavailable")?;
        if entry.is_file() {
            files.insert(path);
        } else if entry.is_dir() {
            for item in fs::read_dir(base.join(&path)).map_err(|_| "fixture_entry_unavailable")? {
                let item = item.map_err(|_| "fixture_entry_unavailable")?;
                let name = item
                    .file_name()
                    .into_string()
                    .map_err(|_| "fixture_entry_name")?;
                let kind = item.file_type().map_err(|_| "fixture_entry_unavailable")?;
                let child = format!("{path}/{name}");
                if kind.is_dir() && name == "__pycache__" {
                    // Python can load a cached `.pyc` in place of its hashed source.
                    return Err("python_bytecode");
                }
                if (kind.is_dir() && build_dir.as_deref() == Some(child.as_str()))
                    || (kind.is_file() && name == ".DS_Store")
                {
                    continue;
                }
                if todo.len() == *remaining {
                    return Err("fixture_entry_limit");
                }
                todo.push(child);
            }
        } else {
            return Err("fixture_entry_type");
        }
    }
    Ok(())
}

struct AssetLock {
    urdf: String,
    sources: Vec<AssetSource>,
}

impl<'de> Deserialize<'de> for AssetLock {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct LockVisitor;

        impl<'de> Visitor<'de> for LockVisitor {
            type Value = AssetLock;

            fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                formatter.write_str("an assets.lock JSON object")
            }

            fn visit_map<M: MapAccess<'de>>(self, mut map: M) -> Result<Self::Value, M::Error> {
                let mut urdf = None;
                let mut sources = None;
                while let Some(key) = map.next_key::<String>()? {
                    match key.as_str() {
                        "urdf" => {
                            if urdf.replace(map.next_value()?).is_some() {
                                return Err(serde::de::Error::duplicate_field("urdf"));
                            }
                        }
                        "sources" => {
                            if sources.replace(map.next_value()?).is_some() {
                                return Err(serde::de::Error::duplicate_field("sources"));
                            }
                        }
                        _ => {
                            let _ = map.next_value::<serde::de::IgnoredAny>()?;
                        }
                    }
                }
                Ok(AssetLock {
                    urdf: urdf.ok_or_else(|| serde::de::Error::missing_field("urdf"))?,
                    sources: sources.ok_or_else(|| serde::de::Error::missing_field("sources"))?,
                })
            }
        }

        deserializer.deserialize_map(LockVisitor)
    }
}

struct AssetSource {
    dest: String,
    files: Vec<(String, serde_json::Value)>,
}

impl<'de> Deserialize<'de> for AssetSource {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct SourceVisitor;

        impl<'de> Visitor<'de> for SourceVisitor {
            type Value = AssetSource;

            fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                formatter.write_str("an asset source JSON object")
            }

            fn visit_map<M: MapAccess<'de>>(self, mut map: M) -> Result<Self::Value, M::Error> {
                let mut dest = None;
                let mut files = None;
                while let Some(key) = map.next_key::<String>()? {
                    match key.as_str() {
                        "dest" => {
                            if dest.replace(map.next_value()?).is_some() {
                                return Err(serde::de::Error::duplicate_field("dest"));
                            }
                        }
                        "files" => {
                            struct FilePins(Vec<(String, serde_json::Value)>);
                            impl<'de> Deserialize<'de> for FilePins {
                                fn deserialize<D: Deserializer<'de>>(
                                    deserializer: D,
                                ) -> Result<Self, D::Error> {
                                    read_file_pins(deserializer).map(Self)
                                }
                            }
                            if files.replace(map.next_value::<FilePins>()?.0).is_some() {
                                return Err(serde::de::Error::duplicate_field("files"));
                            }
                        }
                        _ => {
                            let _ = map.next_value::<serde::de::IgnoredAny>()?;
                        }
                    }
                }
                Ok(AssetSource {
                    dest: dest.ok_or_else(|| serde::de::Error::missing_field("dest"))?,
                    files: files.ok_or_else(|| serde::de::Error::missing_field("files"))?,
                })
            }
        }

        deserializer.deserialize_map(SourceVisitor)
    }
}

// Keep repeated JSON keys so that a second pin cannot replace the first.
fn read_file_pins<'de, D: Deserializer<'de>>(
    deserializer: D,
) -> Result<Vec<(String, serde_json::Value)>, D::Error> {
    struct Pins;

    impl<'de> Visitor<'de> for Pins {
        type Value = Vec<(String, serde_json::Value)>;

        fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            formatter.write_str("an object of asset pins")
        }

        fn visit_map<M: MapAccess<'de>>(self, mut map: M) -> Result<Self::Value, M::Error> {
            let mut pins = Vec::new();
            while let Some(pin) = map.next_entry()? {
                pins.push(pin);
            }
            Ok(pins)
        }
    }

    deserializer.deserialize_map(Pins)
}

// Every file the lock pins, at `assets/<dest>/<path>` where the fetcher
// writes it, along with the unique pin for the declared URDF.
fn pinned_assets(lock: &AssetLock) -> Result<(String, BTreeMap<String, String>), &'static str> {
    if !relative_path(&lock.urdf) {
        return Err("assets_lock_urdf_pin");
    }
    let urdf = format!("assets/{}", lock.urdf);
    let mut pins = BTreeMap::new();
    for AssetSource { dest, files } in &lock.sources {
        if !relative_path(dest) {
            return Err("assets_lock_pins");
        }
        for (path, pin) in files {
            let key = format!("assets/{dest}/{path}");
            let reason = if key == urdf {
                "assets_lock_urdf_pin"
            } else {
                "assets_lock_pins"
            };
            if !relative_path(path) || pins.contains_key(&key) {
                return Err(reason);
            }
            let pin = pin
                .as_str()
                .filter(|pin| pin.len() == 64 && pin.bytes().all(|b| b.is_ascii_hexdigit()))
                .ok_or(reason)?;
            pins.insert(key, pin.to_ascii_lowercase());
        }
    }
    let urdf_pin = pins.get(&urdf).cloned().ok_or("assets_lock_urdf_pin")?;
    Ok((urdf_pin, pins))
}

#[cfg(test)]
mod tests;
