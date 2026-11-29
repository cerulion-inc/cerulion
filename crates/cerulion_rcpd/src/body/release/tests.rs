// SPDX-License-Identifier: AGPL-3.0-only

use super::*;

const GRAPH: &str = "graphs/sim.yaml";
const PIN: &str = "5dec5319cd484d06f1952c87afcfb16d52ebfa58a011eff5a17cca55235f09fa";
// Independently derived with Python hashlib and struct.pack from these file bytes.
const DIGEST: &str = "033d9c9abb6d9fad3911c365f1c5f9408021e925a3b40e58f533afeadd4085e5";
const FILES: &[(&str, &str)] = &[
    (MANIFEST, "robot: arm\ngraph: graphs/sim.yaml\n"),
    (GRAPH, "prefix: arm\nnodes:\n  - {id: arm, type: arm}\n"),
    (CARD, "schema: rcp.card/1\n"),
    ("nodes/arm/Cargo.toml", "[package]\nname = \"arm\"\n"),
    ("nodes/arm/src/lib.rs", "pub struct Arm;\n"),
    ("scene/kitchen.xml", "<mujoco/>\n"),
    ("sim/pyproject.toml", "[project]\nname = \"arm\"\n"),
    ("sim/uv.lock", "version = 1\n"),
];

fn put(base: &Path, path: &str, contents: &str) {
    let path = base.join(path);
    fs::create_dir_all(path.parent().unwrap()).unwrap();
    fs::write(path, contents).unwrap();
}

fn node(name: &str) -> DeclaredNode {
    DeclaredNode {
        node_id: name.to_owned(),
        node_type: name.to_owned(),
    }
}

#[test]
fn every_fixture_byte_and_the_urdf_pin_fence_release_confirmation() {
    // docs/rcp.md:681-692.
    let lock = format!("{{\"schema\":1,\"copies\":[{{\"from\":\"assets/upstream/arm.urdf\",\"to\":\"body/robot.urdf\"}}],\"sources\":[{{\"dest\":\"assets/upstream\",\"files\":[{{\"path\":\"arm.urdf\",\"sha256\":\"{PIN}\"}}]}}]}}\n");
    let files = FILES.iter().copied().chain([(ASSETS, lock.as_str())]);
    let dir = tempfile::tempdir().unwrap();
    let base = dir.path();
    for (path, contents) in files.clone() {
        put(base, path, contents);
    }
    let list = format!("arm {DIGEST}\n");
    let read = || fingerprint(base, GRAPH, &[node("arm")]).unwrap();
    for _ in 0..2 {
        assert_eq!(read().digest, DIGEST);
        assert_eq!(read().classify(&list, PIN), Plan::Simulation);
    }
    put(
        base,
        "nodes/arm/target/debug/artifact",
        "added build output",
    );
    assert_eq!(read().classify(&list, PIN), Plan::Simulation);
    for (path, contents) in files {
        put(base, path, &format!("{contents} "));
        assert_eq!(read().classify(&list, PIN), Plan::Real, "changed {path}");
        put(base, path, contents);
    }
    assert!(fingerprint(base, GRAPH, &[node("arm"), node("new")]).is_none());
    put(base, "nodes/new/Cargo.toml", "[package]\nname = \"new\"\n");
    assert_eq!(
        fingerprint(base, GRAPH, &[node("arm"), node("new")])
            .unwrap()
            .classify(&list, PIN),
        Plan::Real,
    );
    assert_eq!(
        read().classify(&list, &sha256_hex(b"<robot name=\"arm\"/> ")),
        Plan::Real
    );
    assert_eq!(read().classify("", PIN), Plan::Real);
    assert!(fingerprint(base, "graphs/../graphs/sim.yaml", &[node("arm")]).is_none());
    #[cfg(unix)]
    {
        std::os::unix::fs::symlink("kitchen.xml", base.join("scene/alias.xml")).unwrap();
        assert!(fingerprint(base, GRAPH, &[node("arm")]).is_none());
    }
}

#[test]
fn so101_release_list_matches_workspace() {
    // docs/rcp.md:681-692.
    let crate_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let base = crate_dir.join("../../examples/rcp_so101");
    let manifest: serde_yaml::Value =
        serde_yaml::from_slice(&fs::read(base.join(MANIFEST)).unwrap()).unwrap();
    let graph = manifest["graph"].as_str().unwrap();
    let config =
        cerulion_core::graph::parse_graph(&fs::read_to_string(base.join(graph)).unwrap()).unwrap();
    let nodes: Vec<_> = config
        .nodes
        .into_iter()
        .map(|n| node(&n.node_type))
        .collect();
    let fixture = fingerprint(&base, graph, &nodes).expect("read SO-101 fixture inputs");
    let expected = format!("rcp_so101 {}\n", fixture.digest);
    if std::env::var("UPDATE_RELEASE_FIXTURES").as_deref() == Ok("1") {
        fs::write(crate_dir.join("src/body/release_fixtures.txt"), expected).unwrap();
    } else {
        assert_eq!(
            RELEASE_FIXTURES, expected,
            "run the test with UPDATE_RELEASE_FIXTURES=1 to update the release list"
        );
    }
}
