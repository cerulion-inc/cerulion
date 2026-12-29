// SPDX-License-Identifier: AGPL-3.0-only

use super::*;

const GRAPH: &str = "graphs/sim.yaml";
const ROBOT: &str = r#"<robot name="arm"/>"#;
const URDF_ASSET: &str = "assets/so_arm100/Simulation/SO101/so101_new_calib.urdf";
const PIN: &str = "d16cc6f0dcfa316016f58c136e97481eab0244486a4b2cb0b666ca985d563fb7";
// Independently derived with Python hashlib and struct.pack from these file bytes.
const DIGEST: &str = "07334a4458c5434a1e46ff70674aa3b372aec3a3e5690335ae6910f1fe10c2b5";
const FILES: &[(&str, &str)] = &[
    (MANIFEST, "robot: arm\ngraph: graphs/sim.yaml\n"),
    (GRAPH, "prefix: arm\nnodes:\n  - {id: arm, type: arm}\n"),
    (CARD, "schema: rcp.card/1\nidentity: {make: Example, model: Arm, serial: unknown, hardware_revision: unknown, firmware: unknown}\nembodiment: arm\ngroups: {}\nsensors: []\n"),
    ("nodes/arm/Cargo.toml", "[package]\nname = \"arm\"\n"),
    ("nodes/arm/src/lib.rs", "pub struct Arm;\n"),
    ("scene/kitchen.xml", "<mujoco/>\n"),
    ("sim/pyproject.toml", "[project]\nname = \"arm\"\n"),
    ("sim/uv.lock", "version = 1\n"),
    ("Cargo.toml", "[workspace]\nmembers = [\"nodes/*\"]\n"),
    ("Cargo.lock", "version = 4\n"),
    (".cargo/config.toml", "[env]\n"),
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
    put(dir.path(), URDF_ASSET, ROBOT);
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
            "deec4b44f9897ac1d45edb22de4ac982062c4bb267d94e2e306326aa30999239",
            "manifest_changed",
        ),
        (
            GRAPH,
            "6a9046e0bdbb7252e2a5d1e09c3c7950eb3158e780d6f873513edef76cbf6618",
            "graph_changed",
        ),
        (
            CARD,
            "6fbf8fbe0fa4f25ae378bb0f7fa25b06de2a37f9a630d5a48f943f372b947b0f",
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
fn generated_build_files_do_not_unlist_a_simulation_but_python_bytecode_does() {
    // docs/rcp.md: Release-listed simulations.
    let dir = fixture();
    let base = dir.path();
    let list = format!("arm {DIGEST}");
    for path in ["nodes/arm/target/debug/native", "scene/.DS_Store"] {
        put(base, path, "generated bytes");
        // Empty parent directories have no record.
        assert_plan(&load(base, MANIFEST, &list), None);
    }
    // Python could load cached bytecode in place of a hashed source, so a
    // `__pycache__` folder anywhere in the hashed tree, even an empty one,
    // unlists the workspace until it is deleted.
    for path in [
        "nodes/arm/worker/__pycache__/wire.cpython-312.pyc",
        "scene/meshes/__pycache__/x.pyc",
        "nodes/arm/__pycache__",
    ] {
        let dir = fixture();
        if path.ends_with("__pycache__") {
            fs::create_dir_all(dir.path().join(path)).unwrap();
        } else {
            put(dir.path(), path, "bytecode");
        }
        assert_plan(&load(dir.path(), MANIFEST, &list), Some("python_bytecode"));
        let cache = path.find("__pycache__").unwrap() + "__pycache__".len();
        fs::remove_dir_all(dir.path().join(&path[..cache])).unwrap();
        assert_plan(&load(dir.path(), MANIFEST, &list), None);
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
    // A link named like the skipped build folder is still refused.
    let alias = base.join("nodes/arm/target");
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

// Independently derived with Python hashlib and struct.pack: the pins of these
// bytes, and the fixture digest of `fixture()` with `ASSET_LOCK` as its lock.
const MODEL: &str = "assets/mujoco_menagerie/robotstudio_so101/so101.xml";
const MESH: &str = "assets/mujoco_menagerie/robotstudio_so101/assets/base.stl";
const MODEL_BYTES: &str = "<mujoco model=\"so101\"/>\n";
const MESH_BYTES: &str = "solid base\nendsolid base\n";
const ASSET_LOCK: &str = concat!(
    r#"{"sources":[{"dest":"mujoco_menagerie","files":{"#,
    r#""robotstudio_so101/so101.xml":"8c6c29ee6414c458fe07d06fd6565a30c0a8caf23f97895c9eded0215c409e3a","#,
    r#""robotstudio_so101/assets/base.stl":"17cdb4bc1bfec74845b5652821699965997ab8100f9061da4db0f70ceacea7fa"}},"#,
    r#"{"dest":"so_arm100","files":{"#,
    r#""Simulation/SO101/so101_new_calib.urdf":"d16cc6f0dcfa316016f58c136e97481eab0244486a4b2cb0b666ca985d563fb7"}}]}"#,
    "\n"
);
const ASSET_DIGEST: &str = "b3abb891e86b14730b377eebad5bd67dbf0be9dbf03020d458be84dbdaab0ff0";

fn asset_fixture() -> tempfile::TempDir {
    let dir = fixture();
    put(dir.path(), ASSETS, ASSET_LOCK);
    put(dir.path(), MODEL, MODEL_BYTES);
    put(dir.path(), MESH, MESH_BYTES);
    dir
}

#[test]
fn a_listed_fixture_confirms_only_while_every_pinned_asset_holds_its_pin() {
    // docs/rcp.md: Release-listed simulations.
    let dir = asset_fixture();
    let base = dir.path();
    let list = format!("arm {ASSET_DIGEST}\n");
    for _ in 0..2 {
        assert_plan(&load(base, MANIFEST, &list), None);
    }
    // A file the lock does not pin is not checked.
    put(
        base,
        "assets/mujoco_menagerie/robotstudio_so101/notes.txt",
        "x",
    );
    assert_plan(&load(base, MANIFEST, &list), None);
    // An unlisted workspace reports that first.
    put(base, MESH, "edited");
    assert_plan(&load(base, MANIFEST, ""), Some("fixture_not_listed"));
    put(base, MESH, MESH_BYTES);
    let restore = |path: &str, bytes: &str| {
        let full = base.join(path);
        if fs::symlink_metadata(&full).is_ok_and(|m| m.is_dir()) {
            fs::remove_dir(&full).unwrap();
        } else if fs::symlink_metadata(&full).is_ok() {
            fs::remove_file(&full).unwrap();
        }
        put(base, path, bytes);
        assert_plan(&load(base, MANIFEST, &list), None);
    };
    for (path, bytes) in [
        (MODEL, MODEL_BYTES),
        (MESH, MESH_BYTES),
        (URDF_ASSET, ROBOT),
    ] {
        // One byte more: an edit the sim would load.
        put(base, path, &format!("{bytes} "));
        assert_plan(&load(base, MANIFEST, &list), Some("asset_changed"));
        // The same length, other bytes.
        put(base, path, &bytes.replace('o', "0"));
        assert_plan(&load(base, MANIFEST, &list), Some("asset_changed"));
        fs::remove_file(base.join(path)).unwrap();
        assert_plan(&load(base, MANIFEST, &list), Some("asset_unavailable"));
        fs::create_dir(base.join(path)).unwrap();
        assert_plan(&load(base, MANIFEST, &list), Some("asset_unavailable"));
        restore(path, bytes);
    }
    // The Body URDF still matches its pin, so only the fetched copy fails.
    assert_eq!(fs::read_to_string(base.join(URDF)).unwrap(), ROBOT);
}

#[cfg(unix)]
#[test]
fn a_pinned_asset_behind_a_symbolic_link_is_unavailable() {
    // docs/rcp.md: Release-listed simulations.
    let dir = asset_fixture();
    let base = dir.path();
    let list = format!("arm {ASSET_DIGEST}");
    put(base, "elsewhere/base.stl", MESH_BYTES);
    fs::remove_file(base.join(MESH)).unwrap();
    std::os::unix::fs::symlink(base.join("elsewhere/base.stl"), base.join(MESH)).unwrap();
    assert_plan(&load(base, MANIFEST, &list), Some("asset_unavailable"));
    fs::remove_file(base.join(MESH)).unwrap();
    let assets = base.join("assets/mujoco_menagerie");
    fs::rename(&assets, base.join("elsewhere/menagerie")).unwrap();
    std::os::unix::fs::symlink(base.join("elsewhere/menagerie"), &assets).unwrap();
    put(
        base,
        "elsewhere/menagerie/robotstudio_so101/assets/base.stl",
        MESH_BYTES,
    );
    assert_plan(&load(base, MANIFEST, &list), Some("asset_unavailable"));
}

#[test]
fn the_asset_check_refuses_too_many_pins_and_oversize_files() {
    // docs/rcp.md: Release-listed simulations.
    let dir = asset_fixture();
    let base = dir.path();
    let mut fixture = fingerprint(base, GRAPH, &[node("arm")]).unwrap();
    assert_eq!(fixture.digest, ASSET_DIGEST);
    assert_eq!(
        fixture.assets.keys().collect::<Vec<_>>(),
        [MESH, MODEL, URDF_ASSET]
    );
    assert_eq!(fixture.check_assets(base), Ok(()));
    File::create(base.join(MESH))
        .unwrap()
        .set_len(MAX_ASSET_BYTES + 1)
        .unwrap();
    assert_eq!(fixture.check_assets(base), Err("asset_size_limit"));
    fixture.assets = (0..=MAX_ENTRIES)
        .map(|i| (format!("assets/x/{i}"), String::new()))
        .collect();
    assert_eq!(fixture.check_assets(base), Err("asset_entry_limit"));
    fixture.assets.pop_last();
    assert_eq!(fixture.check_assets(base), Err("asset_unavailable"));
}

#[test]
fn every_pin_in_the_lock_must_be_a_string() {
    // docs/rcp.md: Release-listed simulations.
    let dir = asset_fixture();
    let pin = r#""8c6c29ee6414c458fe07d06fd6565a30c0a8caf23f97895c9eded0215c409e3a""#;
    put(dir.path(), ASSETS, &ASSET_LOCK.replace(pin, "5"));
    assert!(matches!(
        fingerprint(dir.path(), GRAPH, &[node("arm")]),
        Err("assets_lock_pins")
    ));
}

#[test]
fn so101_manifest_drives_the_driver_command_and_outcome_topics() {
    // docs/rcp.md: Arm driver tools. An `estop` reaches the SO-101 driver only
    // on the topics its node reads and answers on.
    let base = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/rcp_so101");
    let manifest_path = base.join(MANIFEST);
    let text = fs::read_to_string(&manifest_path).unwrap();
    let raw: serde_yaml::Value = serde_yaml::from_str(&text).unwrap();
    assert!(raw.get("journal").is_none());
    let parsed = crate::manifest::RcpManifest::parse(&text).unwrap();
    let settings = crate::manifest::RcpManifest::load_settings(&manifest_path).unwrap();
    let (calls, results) = ("/so101/rcp/command", "/so101/rcp/outcome");
    assert_eq!(parsed.journal.calls_topic, calls);
    assert_eq!(parsed.journal.results_topic, results);
    assert!(settings
        .identity
        .nodes
        .iter()
        .any(|n| n.node_id == "so101_driver"));
    let config =
        cerulion_core::graph::parse_graph(&fs::read_to_string(base.join(GRAPH)).unwrap()).unwrap();
    let driver = config
        .nodes
        .iter()
        .find(|n| n.id == "so101_driver")
        .unwrap();
    let input = driver.inputs.iter().find(|i| i.name == "command").unwrap();
    let output = driver.outputs.iter().find(|o| o.name == "outcome").unwrap();
    assert_eq!(input.source, calls);
    assert_eq!(output.topic.as_deref(), Some(results));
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
    // assets.lock pins 20 menagerie files and 15 SO-ARM100 files.
    assert_eq!(fixture.assets.len(), 35);
    assert!(fixture
        .assets
        .keys()
        .all(|path| path.starts_with("assets/")));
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

#[test]
fn changing_a_workspace_build_input_unlists_the_workspace() {
    // docs/rcp.md: Release-listed simulations.
    let dir = fixture();
    let base = dir.path();
    let list = format!("arm {DIGEST}");
    let read = || fingerprint(base, GRAPH, &[node("arm")]).unwrap();
    assert_eq!(read().digest, DIGEST);
    for path in ["Cargo.toml", "Cargo.lock"] {
        let contents = fs::read_to_string(base.join(path)).unwrap();
        put(base, path, &format!("{contents} "));
        assert_eq!(
            read().classify(&list, PIN),
            Plan::Real("fixture_not_listed"),
            "changed {path}"
        );
        put(base, path, &contents);
        fs::remove_file(base.join(path)).unwrap();
        assert!(matches!(
            fingerprint(base, GRAPH, &[node("arm")]),
            Err("fixture_entry_unavailable")
        ));
        put(base, path, &contents);
    }
    assert_plan(&load(base, MANIFEST, &format!("{list}\n")), None);
}

const BODY_MESH: &str = "body/assets/base.stl";
const BODY_URDF_MESH: &str = "assets/so_arm100/Simulation/SO101/assets/base.stl";
// Independently derived with Python hashlib: the pin of `MESH_BYTES`.
const BODY_MESH_PIN: &str = "17cdb4bc1bfec74845b5652821699965997ab8100f9061da4db0f70ceacea7fa";

fn body_copy_fixture() -> tempfile::TempDir {
    let dir = asset_fixture();
    let lock = ASSET_LOCK.replace(
        r#""Simulation/SO101/so101_new_calib.urdf""#,
        &format!(
            r#""Simulation/SO101/assets/base.stl":"{BODY_MESH_PIN}","Simulation/SO101/so101_new_calib.urdf""#
        ),
    );
    assert_ne!(lock, ASSET_LOCK);
    put(dir.path(), ASSETS, &lock);
    put(dir.path(), BODY_URDF_MESH, MESH_BYTES);
    put(dir.path(), BODY_MESH, MESH_BYTES);
    // The pinned URDF names the mesh, so the fetcher copies it to `body/assets/`.
    let lock = fs::read_to_string(dir.path().join(ASSETS))
        .unwrap()
        .replace(PIN, URDF_WITH_MESH_PIN);
    put(dir.path(), ASSETS, &lock);
    put(dir.path(), URDF_ASSET, URDF_WITH_MESH);
    put(dir.path(), URDF, URDF_WITH_MESH);
    dir
}

const URDF_WITH_MESH: &str = r#"<robot name="arm"><link name="base"><visual><geometry><mesh filename="assets/base.stl"/></geometry></visual></link></robot>
"#;
// Independently derived with Python hashlib: the pin of `URDF_WITH_MESH`.
const URDF_WITH_MESH_PIN: &str = "6f65a213028deee4500bff4d1ac9745a99c2803a8f259ab9e80218e57dea9363";

#[test]
fn a_listed_fixture_confirms_only_while_each_copied_body_mesh_holds_its_pin() {
    // docs/rcp.md: Release-listed simulations.
    let dir = body_copy_fixture();
    let base = dir.path();
    let digest = fingerprint(base, GRAPH, &[node("arm")]).unwrap().digest;
    let list = format!("arm {digest}\n");
    assert_plan(&load(base, MANIFEST, &list), None);
    // One byte more, then the same length with other bytes.
    put(base, BODY_MESH, &format!("{MESH_BYTES} "));
    assert_plan(&load(base, MANIFEST, &list), Some("asset_changed"));
    put(base, BODY_MESH, &MESH_BYTES.replace('b', "d"));
    assert_plan(&load(base, MANIFEST, &list), Some("asset_changed"));
    fs::remove_file(base.join(BODY_MESH)).unwrap();
    fs::create_dir(base.join(BODY_MESH)).unwrap();
    assert_plan(&load(base, MANIFEST, &list), Some("asset_unavailable"));
    fs::remove_dir(base.join(BODY_MESH)).unwrap();
    // The fetcher makes the copy, so a missing copy keeps the Body unconfirmed.
    assert_plan(&load(base, MANIFEST, &list), Some("asset_unavailable"));
    put(base, BODY_MESH, MESH_BYTES);
    assert_plan(&load(base, MANIFEST, &list), None);
    // The fetched original still decides too.
    put(base, BODY_URDF_MESH, "edited");
    assert_plan(&load(base, MANIFEST, &list), Some("asset_changed"));
}

#[test]
fn only_the_meshes_the_pinned_urdf_names_need_a_body_copy() {
    // docs/rcp.md: Release-listed simulations.
    let dir = body_copy_fixture();
    let base = dir.path();
    let digest = fingerprint(base, GRAPH, &[node("arm")]).unwrap().digest;
    let list = format!("arm {digest}\n");
    assert_plan(&load(base, MANIFEST, &list), None);
    // A URDF that names no mesh needs no copy.
    let plain = asset_fixture();
    let digest = fingerprint(plain.path(), GRAPH, &[node("arm")])
        .unwrap()
        .digest;
    assert_plan(
        &load(plain.path(), MANIFEST, &format!("arm {digest}\n")),
        None,
    );
    // A mesh the lock does not pin cannot be checked.
    put(
        base,
        URDF_ASSET,
        &URDF_WITH_MESH.replace("assets/base.stl", "assets/other.stl"),
    );
    let fixture = fingerprint(base, GRAPH, &[node("arm")]).unwrap();
    let urdf = fs::read(base.join(URDF_ASSET)).unwrap();
    assert_eq!(fixture.body_copies(&urdf), Err("asset_unavailable"));
}

#[test]
fn cargo_configuration_and_the_python_version_are_hashed_when_present() {
    // docs/rcp.md: Release-listed simulations.
    let dir = fixture();
    let base = dir.path();
    let read = || fingerprint(base, GRAPH, &[node("arm")]).unwrap().digest;
    let listed = read();
    assert_eq!(listed, DIGEST);
    // The fixture has `.cargo/config.toml`; editing it changes the digest.
    put(base, ".cargo/config.toml", "[env]\nX = 1\n");
    let edited = read();
    assert_ne!(edited, listed);
    // An added legacy `.cargo/config` counts too.
    put(base, ".cargo/config", "");
    assert_ne!(read(), edited);
    fs::remove_file(base.join(".cargo/config")).unwrap();
    fs::remove_file(base.join(".cargo/config.toml")).unwrap();
    fs::remove_dir(base.join(".cargo")).unwrap();
    // A workspace without `.cargo/` still gets a digest.
    let without = read();
    assert_ne!(without, listed);
    put(base, "sim/.python-version", "3.12\n");
    assert_ne!(read(), without);
}

#[cfg(unix)]
#[test]
fn a_copied_body_mesh_behind_a_symbolic_link_is_unavailable() {
    // docs/rcp.md: Release-listed simulations.
    let dir = body_copy_fixture();
    let base = dir.path();
    let digest = fingerprint(base, GRAPH, &[node("arm")]).unwrap().digest;
    let list = format!("arm {digest}\n");
    fs::remove_file(base.join(BODY_MESH)).unwrap();
    std::os::unix::fs::symlink(base.join(BODY_URDF_MESH), base.join(BODY_MESH)).unwrap();
    assert_plan(&load(base, MANIFEST, &list), Some("asset_unavailable"));
    fs::remove_file(base.join(BODY_MESH)).unwrap();
    put(base, BODY_MESH, MESH_BYTES);
    fs::rename(base.join("body/assets"), base.join("elsewhere-assets")).unwrap();
    std::os::unix::fs::symlink(base.join("elsewhere-assets"), base.join("body/assets")).unwrap();
    assert_plan(&load(base, MANIFEST, &list), Some("asset_unavailable"));
}

#[test]
fn mesh_names_map_to_the_copies_each_fetcher_makes() {
    // SO-101: relative to the URDF's folder, copied to `body/<same path>`.
    assert_eq!(
        mesh_paths(
            "assets/so_arm100/Simulation/SO101",
            "assets/base_motor_holder_so101_v1.stl"
        ),
        Some((
            "assets/so_arm100/Simulation/SO101/assets/base_motor_holder_so101_v1.stl".to_owned(),
            "body/assets/base_motor_holder_so101_v1.stl".to_owned()
        ))
    );
    // Panda: `package://` relative to the package folder, copied to `body/<path>`.
    assert_eq!(
        mesh_paths(
            "assets/example_robot_data/robots/panda_description/urdf",
            "package://example-robot-data/robots/panda_description/meshes/visual/link0.dae"
        ),
        Some((
            "assets/example_robot_data/robots/panda_description/meshes/visual/link0.dae".to_owned(),
            "body/meshes/visual/link0.dae".to_owned()
        ))
    );
    // A name that leaves `assets/` is refused.
    assert_eq!(
        mesh_paths("assets/so_arm100/Simulation/SO101", "../../../../x.stl"),
        None
    );
}

#[test]
fn the_mesh_list_comes_from_the_verified_urdf_and_lock_bytes() {
    // docs/rcp.md: Release-listed simulations. Replacing the fetched URDF or
    // `assets.lock` after they were read must not change which body mesh
    // copies are required.
    let dir = body_copy_fixture();
    let base = dir.path();
    let fixture = fingerprint(base, GRAPH, &[node("arm")]).unwrap();
    let verified = fs::read(base.join(URDF_ASSET)).unwrap();
    let copies = fixture.body_copies(&verified).unwrap();
    assert_eq!(
        copies.get(BODY_MESH).map(String::as_str),
        Some(BODY_MESH_PIN)
    );

    // A mesh-free URDF on disk names no copy, but the verified bytes still do.
    put(base, URDF_ASSET, ROBOT);
    assert_eq!(fixture.body_copies(&verified).unwrap(), copies);
    let mut room = MAX_ASSET_BYTES;
    assert_eq!(
        fixture.check_body_copies(base, &mut room, &verified),
        Ok(())
    );
    fs::remove_file(base.join(BODY_MESH)).unwrap();
    let mut room = MAX_ASSET_BYTES;
    assert_eq!(
        fixture.check_body_copies(base, &mut room, &verified),
        Err("asset_unavailable")
    );

    // The fingerprint locates the URDF from the lock bytes it hashed.
    assert_eq!(fixture.urdf_source, URDF_ASSET);
}
