// SPDX-License-Identifier: AGPL-3.0-only
//! Shared validation for saved local v2 runs.

use super::{build_id, evaluate, identifier, Evidence, Inventory, Object, Report};
use crate::error::{CliError::Validation, CliResult};
use rustix::fs::{open, openat, statat, AtFlags, FileType, Mode, OFlags};
use rustix::io::Errno;
use serde::de::{DeserializeOwned, MapAccess, Visitor};
use serde::{Deserialize, Deserializer};
use sha2::{Digest, Sha256};
use std::collections::BTreeMap;
use std::fmt::{self, Write};
use std::fs::File;
use std::io::Read;
use std::os::unix::fs::MetadataExt;
use std::path::Path;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Run {
    version: u8,
    run_id: String,
    build_id: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Inputs {
    collector: String,
    command: String,
    #[serde(deserialize_with = "file_hashes")]
    pub(super) files: BTreeMap<String, String>,
    pub(super) inventory: String,
    runtime: String,
}

pub(super) fn file_hashes<'de, D: Deserializer<'de>>(
    d: D,
) -> Result<BTreeMap<String, String>, D::Error> {
    struct Files;
    impl<'de> Visitor<'de> for Files {
        type Value = BTreeMap<String, String>;
        fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            f.write_str("a map of unique public file names to SHA256 digests")
        }
        fn visit_map<M: MapAccess<'de>>(self, mut map: M) -> Result<Self::Value, M::Error> {
            let mut files = BTreeMap::new();
            while let Some((name, hash)) = map.next_entry::<String, String>()? {
                if files.insert(name, hash).is_some() {
                    return Err(serde::de::Error::custom("duplicate file name"));
                }
            }
            Ok(files)
        }
    }
    d.deserialize_map(Files)
}

pub(super) fn sha256(bytes: &[u8]) -> String {
    hex::encode(Sha256::digest(bytes))
}

impl Inputs {
    pub(super) fn components(&self) -> [(&'static str, &str); 4] {
        [
            ("inventory", &self.inventory),
            ("runtime", &self.runtime),
            ("command", &self.command),
            ("collector", &self.collector),
        ]
    }

    // The collector hashes json.dumps(identity, sort_keys=True), including
    // spaces after separators and ASCII escapes for non-ASCII file names.
    pub(super) fn digest(&self) -> CliResult<String> {
        for (_, hash) in self.components() {
            build_id(hash)?;
        }
        if self.files.is_empty() {
            return Err(Validation("No declared input files".into()));
        }
        // Match Python str.isprintable(): no Other or Separator characters
        // except ASCII space. Combining accents in public names are valid.
        let nonprinting = regex::Regex::new(r"[\p{C}\p{Z}&&[^ ]]").expect("valid Unicode classes");
        let mut names = Vec::new();
        for (name, hash) in &self.files {
            build_id(hash)?;
            if name.trim().is_empty()
                || name
                    .split('/')
                    .any(|p| p.is_empty() || p.starts_with(['.', '~']))
                || name.contains(['*', '?', '[', ']', '\\'])
                || nonprinting.is_match(name)
            {
                return Err(Validation("Invalid declared file name".into()));
            }
            let mut quoted = String::new();
            for code in name.encode_utf16() {
                match code {
                    34 => quoted.push_str("\\\""),
                    32..=126 => quoted.push(code as u8 as char),
                    _ => write!(quoted, "\\u{code:04x}").expect("writing to a String"),
                }
            }
            names.push(format!("\"{quoted}\": \"{hash}\""));
        }
        let value = format!(
            "{{\"collector\": \"{}\", \"command\": \"{}\", \"files\": {{{}}}, \"inventory\": \"{}\", \"runtime\": \"{}\"}}",
            self.collector, self.command, names.join(", "), self.inventory, self.runtime
        );
        Ok(sha256(value.as_bytes()))
    }
}

pub(super) const FLAGS: OFlags = OFlags::RDONLY
    .union(OFlags::CLOEXEC)
    .union(OFlags::NOFOLLOW)
    .union(OFlags::NONBLOCK);

pub(super) fn committed(dir: &File) -> CliResult<()> {
    match statat(dir, ".in-progress", AtFlags::SYMLINK_NOFOLLOW) {
        Err(Errno::NOENT) => Ok(()),
        _ => Err(Validation(
            "Unresolved .in-progress marker. Inspect the original job logs.".into(),
        )),
    }
}

// Call with a single validated component. Hash and parse the same opened bytes.
pub(super) fn regular(dir: &File, name: impl AsRef<std::ffi::OsStr>) -> CliResult<File> {
    let name = name.as_ref();
    let invalid = || {
        Validation(format!(
            "Expected a regular snapshot file without links: {name:?}"
        ))
    };
    let info = statat(dir, name, AtFlags::SYMLINK_NOFOLLOW).map_err(|_| invalid())?;
    if FileType::from_raw_mode(info.st_mode) != FileType::RegularFile || info.st_nlink != 1 {
        return Err(invalid());
    }
    let file = File::from(openat(dir, name, FLAGS, Mode::empty()).map_err(|_| invalid())?);
    let metadata = file.metadata()?;
    if !metadata.is_file() || metadata.nlink() != 1 {
        return Err(invalid());
    }
    Ok(file)
}

pub(super) fn member(dir: &File, name: impl AsRef<std::ffi::OsStr>) -> CliResult<Vec<u8>> {
    let mut file = regular(dir, name)?;
    let mut bytes = Vec::new();
    file.read_to_end(&mut bytes)?;
    Ok(bytes)
}

fn parse<T: DeserializeOwned>(bytes: &[u8], name: &str) -> CliResult<T> {
    serde_json::from_slice::<Object<T>>(bytes)
        .map(|Object(value)| value)
        .map_err(|_| {
            Validation(format!(
                "Invalid {name}. Use a saved local v2 --inputs run."
            ))
        })
}

pub(super) struct Snapshot {
    pub(super) inputs: Inputs,
    pub(super) report: Report,
    pub(super) evidence: Evidence,
}

pub(super) fn snapshot(dir: &File) -> CliResult<Snapshot> {
    committed(dir)?;
    let run: Run = parse(&member(dir, "fleet-run.json")?, "fleet-run.json")?;
    let inputs: Inputs = parse(&member(dir, "command.json")?, "command.json")?;
    let bytes = member(dir, "fleet.json")?;
    let inventory: Inventory = parse(&bytes, "fleet.json")?;
    let evidence: Evidence = parse(&member(dir, "fleet-results.json")?, "fleet-results.json")?;
    if run.version != 2 || inventory.version != 2 || evidence.version != 2 {
        return Err(Validation("Comparison requires version 2 snapshots".into()));
    }
    identifier("run ID", &run.run_id)?;
    build_id(&run.build_id)?;
    if inputs.inventory != sha256(&bytes) || inputs.digest()? != run.build_id {
        return Err(Validation(
            "Saved inventory or input hashes disagree with the build ID".into(),
        ));
    }
    if evidence
        .receipts
        .iter()
        .any(|Object(r)| r.run_id != run.run_id || r.build_id != run.build_id)
    {
        return Err(Validation(
            "Receipt run or build does not match the snapshot".into(),
        ));
    }
    let report = evaluate(inventory, &evidence, &run.run_id, &run.build_id)?;
    if !report.errors.is_empty() {
        return Err(Validation(
            "Unknown case or repeated job in snapshot".into(),
        ));
    }
    Ok(Snapshot {
        inputs,
        report,
        evidence,
    })
}

pub(super) fn directory(path: &Path) -> CliResult<File> {
    open(
        path.components().as_path(),
        FLAGS | OFlags::DIRECTORY,
        Mode::empty(),
    )
    .map(File::from)
    .map_err(|_| Validation("Expected a readable snapshot directory without links".into()))
}
