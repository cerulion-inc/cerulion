// SPDX-License-Identifier: AGPL-3.0-only

use super::*;

const GRAPH: &str = "graphs/sim.yaml";
const ROBOT: &str = r#"<robot name="arm"/>"#;
const PIN: &str = "d16cc6f0dcfa316016f58c136e97481eab0244486a4b2cb0b666ca985d563fb7";
// Independently derived with Python hashlib and struct.pack from these file bytes.
const DIGEST: &str = "30191488ea0dc76ae9202082a0c82767254fc013bd18d4788bfac5602e9aaa2a";
const FILES: &[(&str, &str)] = &[
    (MANIFEST, "robot: arm\ngraph: graphs/sim.yaml\n"),
    (GRAPH, "prefix: arm\nnodes:\n  - {id: arm, type: arm}\n"),
    (CARD, "schema: rcp.card/1\nidentity: {make: Example, model: Arm, serial: unknown, hardware_revision: unknown, firmware: unknown}\nembodiment: arm\ngroups: {}\nsensors: []\n"),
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

fn fixture() -> tempfile::TempDir {
    let dir = tempfile::tempdir().unwrap();
    let lock = format!(
        r#"{{"sources":[{{"dest":"so_arm100","files":{{"Simulation/SO101/so101_new_calib.urdf":"{PIN}"}}}}]}}"#
    );
    for (path, contents) in FILES.iter().copied() {
        put(dir.path(), path, contents);
    }
    put(dir.path(), ASSETS, &format!("{lock}\n"));
    put(dir.path(), URDF, ROBOT);
    dir
}

fn load(base: &Path, name: &str, list: &str) -> std::sync::Arc<BodyView> {
    crate::manifest::RcpManifest::load_with_release_list(&base.join(name), crate::Rcp::V2, list)
        .unwrap()
        .body
        .unwrap()
}

fn assert_plan(body: &BodyView, reason: Option<&str>) {
    let status = if reason.is_none() {
        "confirmed_by_release"
    } else {
        "unconfirmed"
    };
    assert_eq!(body.body_json()["confirmation"]["status"], status);
    assert_eq!(body.is_release_simulation(), reason.is_none());
    assert_eq!(body.simulation_refusal(), reason);
}

#[test]
fn only_a_listed_workspace_with_matching_sources_confirms_the_body() {
    // docs/rcp.md: Release-listed simulations.
    let dir = fixture();
    let base = dir.path();
    let list = format!("arm {DIGEST}\n");
    for _ in 0..2 {
        assert_plan(&load(base, MANIFEST, &list), None);
    }
    assert_plan(&load(base, MANIFEST, ""), Some("fixture_not_listed"));
    put(base, URDF, &format!("{ROBOT} "));
    assert_plan(&load(base, MANIFEST, &list), Some("urdf_pin_mismatch"));
    fs::rename(base.join(MANIFEST), base.join("other.yaml")).unwrap();
    assert_plan(&load(base, "other.yaml", &list), Some("manifest_name"));
}

#[test]
fn confirmation_binds_the_bytes_already_parsed() {
    // docs/rcp.md: Release-listed simulations. Another listed digest cannot
    // confirm a workspace whose manifest, graph or card was replaced after load.
    for (file, digest, reason) in [
        (
            MANIFEST,
            "188843b7c8512157a071f8471549c27fb82f530f6180f7d8afbb0e5adbb76eb1",
            "manifest_changed",
        ),
        (
            GRAPH,
            "8f03b76688bcad1924f5a599aa7e2ae74a4dafcb04aec1069ff63fad9aa23e26",
            "graph_changed",
        ),
        (
            CARD,
            "b019821a29100f91f5caf995ed84bc5ef6c242bc65a9a5d139b954edf111057c",
            "robot_card_changed",
        ),
        (URDF, DIGEST, "urdf_unavailable"),
    ] {
        let dir = fixture();
        let base = dir.path();
        let manifest = base.join(MANIFEST);
        let text = fs::read_to_string(&manifest).unwrap();
        let graph = fs::read_to_string(base.join(GRAPH)).unwrap();
        let mut body = load(base, MANIFEST, "");
        if file == URDF {
            fs::remove_file(base.join(file)).unwrap();
        } else {
            let original = fs::read_to_string(base.join(file)).unwrap();
            put(base, file, &format!("{original} "));
        }
        assert_eq!(
            fingerprint(base, GRAPH, &[node("arm")]).unwrap().digest,
            digest
        );
        confirm(
            std::sync::Arc::get_mut(&mut body).unwrap(),
            &manifest,
            &text,
            Path::new(GRAPH),
            &graph,
            &[node("arm")],
            &format!("arm {digest}"),
        );
        assert_plan(&body, Some(reason));
    }
}

#[test]
fn generated_entries_at_any_depth_do_not_unlist_a_simulation() {
    // docs/rcp.md: Release-listed simulations.
    let dir = fixture();
    let base = dir.path();
    let list = format!("arm {DIGEST}");
    for path in [
        "nodes/arm/worker/__pycache__/wire.pyc",
        "scene/meshes/__pycache__/x.pyc",
        "nodes/arm/target/debug/native",
        "scene/.DS_Store",
    ] {
        put(base, path, "generated bytes");
        // Empty parent directories have no record.
        assert_plan(&load(base, MANIFEST, &list), None);
    }
    // Only a node crate's own build folder is skipped; a `target` folder
    // anywhere else can hold files the sim loads.
    for path in [
        "nodes/arm/src/target",
        "nodes/arm/src/target/mod.rs",
        "scene/generated/target/mesh.stl",
    ] {
        let base = fixture();
        put(base.path(), path, "bytes the sim may load");
        assert_plan(
            &load(base.path(), MANIFEST, &list),
            Some("fixture_not_listed"),
        );
    }
}

#[test]
fn changing_any_hashed_file_unlists_the_workspace() {
    // docs/rcp.md: Release-listed simulations.
    let dir = fixture();
    let base = dir.path();
    let list = format!("arm {DIGEST}");
    let read = || fingerprint(base, GRAPH, &[node("arm")]).unwrap();
    assert_eq!(read().digest, DIGEST);
    for path in FILES.iter().map(|(path, _)| *path).chain([ASSETS]) {
        let contents = fs::read_to_string(base.join(path)).unwrap();
        put(base, path, &format!("{contents} "));
        assert_eq!(
            read().classify(&list, PIN),
            Plan::Real("fixture_not_listed"),
            "changed {path}"
        );
        put(base, path, &contents);
    }
    assert!(matches!(
        fingerprint(base, GRAPH, &[node("arm"), node("new")]),
        Err("node_manifest_unavailable")
    ));
    put(base, "nodes/new/Cargo.toml", "[package]\nname = \"new\"\n");
    assert_eq!(
        fingerprint(base, GRAPH, &[node("arm"), node("new")])
            .unwrap()
            .classify(&list, PIN),
        Plan::Real("fixture_not_listed")
    );
}

#[test]
fn static_fixture_limits_refuse_oversize_records_and_too_many_entries() {
    // docs/rcp.md: Release-listed simulations.
    let oversized = fixture();
    File::create(oversized.path().join("scene/oversize.xml"))
        .unwrap()
        .set_len((MAX_BYTES + 1) as u64)
        .unwrap();
    assert!(matches!(
        fingerprint(oversized.path(), GRAPH, &[node("arm")]),
        Err("fixture_size_limit")
    ));

    let too_many = fixture();
    // The total exceeds the limit across both walks; neither subtree does so on its own.
    for i in 0..(MAX_ENTRIES / 2) {
        fs::write(too_many.path().join(format!("scene/{i}")), "").unwrap();
        fs::write(too_many.path().join(format!("nodes/arm/src/{i}")), "").unwrap();
    }
    assert!(matches!(
        fingerprint(too_many.path(), GRAPH, &[node("arm")]),
        Err("fixture_entry_limit")
    ));
}

#[cfg(unix)]
#[test]
fn the_fixture_walk_rejects_escaping_and_non_regular_entries() {
    // docs/rcp.md: Release-listed simulations.
    let dir = fixture();
    let base = dir.path();
    let nodes = [node("arm")];
    assert!(matches!(
        fingerprint(base, "graphs/../graphs/sim.yaml", &nodes),
        Err("fixture_entry_unavailable")
    ));
    let alias = base.join("scene/__pycache__");
    std::os::unix::fs::symlink(".", &alias).unwrap();
    assert!(matches!(
        fingerprint(base, GRAPH, &nodes),
        Err("fixture_entry_unavailable")
    ));
    fs::remove_file(alias).unwrap();
    let _socket = std::os::unix::net::UnixListener::bind(base.join("scene/socket")).unwrap();
    assert!(matches!(
        fingerprint(base, GRAPH, &nodes),
        Err("fixture_entry_type")
    ));
}

#[test]
fn assets_lock_requires_one_valid_pin_for_the_fetched_urdf() {
    // docs/rcp.md: Release-listed simulations.
    const FILE: &str = "Simulation/SO101/so101_new_calib.urdf";
    let source = |dest, fields| format!(r#"{{"dest":"{dest}","files":{{{fields}}}}}"#);
    let pin = |digest: &str| format!(r#""{FILE}":"{digest}""#);
    let matching = source("so_arm100", pin(&PIN.to_ascii_uppercase()));
    let decoy = source("other", pin(PIN));
    let lock = |sources| format!(r#"{{"sources":[{sources}]}}"#);
    for (name, text) in [
        ("syntax", "{".to_owned()),
        ("missing sources", "{}".to_owned()),
        (
            "wrong files shape",
            r#"{"sources":[{"dest":"so_arm100","files":[]}]}"#.to_owned(),
        ),
        ("missing source", lock(decoy.clone())),
        ("duplicate source", lock(format!("{matching},{matching}"))),
        ("missing pin", lock(source("so_arm100", String::new()))),
        (
            "duplicate pin",
            lock(source("so_arm100", format!("{0},{0}", pin(PIN)))),
        ),
        ("short pin", lock(source("so_arm100", pin("ab")))),
        (
            "non-hex pin",
            lock(source("so_arm100", pin(&"g".repeat(64)))),
        ),
    ] {
        assert_eq!(pinned_urdf(text.as_bytes()), None, "{name}");
    }
    assert_eq!(
        pinned_urdf(lock(format!("{decoy},{matching}")).as_bytes()).as_deref(),
        Some(PIN)
    );
}

#[test]
fn so101_release_list_matches_workspace() {
    // docs/rcp.md: Release-listed simulations.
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
