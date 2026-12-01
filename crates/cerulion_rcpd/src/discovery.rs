// SPDX-License-Identifier: AGPL-3.0-only
//! Observation, admission, and reconstruction for body discovery.

mod cage;
mod evidence;
mod report;
mod screw;

pub use cage::{
    Admission, Breach, BreachKind, DiscoveryRefusal, DiscoverySettings, JointCage, ProbeCage,
    ProbeRequest, ProbeUnit, DEFAULT_MAX_PROBES, DEFAULT_SETTLE_MS, MAX_PROBES_CEILING,
    MAX_SETTLE_MS, OBS_PERIOD_MS, STALE_AFTER_NS,
};
pub use evidence::{
    CoupledMotion, Discovery, EvidenceView, JointFrame, JointReading, Layer, Phase, PoseSnapshot,
    ProbeOutcome, ProbeRecord, Rigid3,
};
pub use report::{
    CoverageDelta, CoverageMetrics, DeclaredJointSpec, DeclaredReference, DeclaredScrewSpec,
    Difference,
};
pub use screw::{
    emit_drafts, fit_screw_from_excursions, infer_chain, ChainInference, DraftArtifacts,
    FittedScrew, PoseExcursion, ScrewKind,
};

#[cfg(test)]
mod tests {
    #[test]
    fn production_domain_uses_only_ordered_collections_and_supplied_observations() {
        let src = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
        let mut files = vec![src.join("discovery.rs")];
        files.extend(
            std::fs::read_dir(src.join("discovery"))
                .unwrap()
                .map(|entry| entry.unwrap().path())
                .filter(|path| path.extension().is_some_and(|ext| ext == "rs")),
        );
        assert_eq!(files.len(), 5);
        for path in files {
            let source = std::fs::read_to_string(&path).unwrap();
            let production = source
                .split_once("#[cfg(test)]")
                .map_or(source.as_str(), |(s, _)| s);
            for token in production.split(|c: char| !c.is_ascii_alphanumeric() && c != '_') {
                assert!(
                    ![
                        "Instant",
                        "SystemTime",
                        "HashMap",
                        "HashSet",
                        "cerulion_rcp",
                        "rmcp",
                        "cerulion_core",
                        "transport",
                        "MCP"
                    ]
                    .contains(&token),
                    "{}: {token}",
                    path.display()
                );
            }
        }
    }
}
