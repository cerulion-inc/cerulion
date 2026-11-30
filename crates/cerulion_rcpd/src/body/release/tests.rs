// SPDX-License-Identifier: AGPL-3.0-only

use super::*;

const GRAPH: &str = "graphs/sim.yaml";
const ROBOT: &str = r#"<robot name="arm"/>"#;
const URDF_ASSET: &str = "assets/so_arm100/Simulation/SO101/so101_new_calib.urdf";
const PIN: &str = "d16cc6f0dcfa316016f58c136e97481eab0244486a4b2cb0b666ca985d563fb7";
const DEPTH_TEXT: &str = "robot: arm\ngraph: graphs/sim.yaml\n# RGB-D\n";
// Independently derived with Python hashlib and struct.pack from these file bytes.
const DIGEST: &str = "fc7b8531e887fb4cfc794352f227157d9b6601209b0bdaba9aebde6e6ce71fdf";
const DEPTH_DIGEST: &str = "0872eaea92c5a839ffff5f5e2df36c76fa97b09729833d5178aad9308050931e";
const PANDA_DIGEST: &str = "20aa06a5e07e86643fcbac3c5c43331b21c6b3b10d42187c5cdec39582869680";
const FILES: &[(&str, &str)] = &[
    (WORKSPACE, "[workspace]\nmembers = [\"nodes/*\"]\n"),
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
        r#"{{"urdf":"so_arm100/Simulation/SO101/so101_new_calib.urdf","sources":[{{"dest":"so_arm100","files":{{"Simulation/SO101/so101_new_calib.urdf":"{PIN}"}}}}]}}"#
    );
    for (path, contents) in FILES.iter().copied() {
        put(dir.path(), path, contents);
    }
    put(dir.path(), ASSETS, &format!("{lock}\n"));
    put(dir.path(), DEPTH_MANIFEST, DEPTH_TEXT);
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
fn one_release_list_confirms_simulations_with_different_urdf_pins() {
    // docs/rcp.md: Release-listed simulations.
    const DEST: &str = "vendor/franka";
    const FILE: &str = "description/panda_hand.urdf";
    const PANDA: &str = r#"<robot name="panda"/>"#;
    const PANDA_PIN: &str = "c1c09b8514de9e389279c833ea2ef4382348f1558dc5cf045251ebbb9b6e60d3";
    let arm = fixture();
    let panda = fixture();
    let list = format!("arm {DIGEST}\npanda {PANDA_DIGEST}\n");
    let lock = format!(
        "{{\"urdf\":\"{DEST}/{FILE}\",\"sources\":[{{\"dest\":\"{DEST}\",\"files\":{{\"{FILE}\":\"{PANDA_PIN}\"}}}}]}}\n"
    );
    put(panda.path(), ASSETS, &lock);
    put(panda.path(), URDF, PANDA);
    put(panda.path(), &format!("assets/{DEST}/{FILE}"), PANDA);
    fs::remove_file(panda.path().join(URDF_ASSET)).unwrap();
    assert_plan(&load(arm.path(), MANIFEST, &list), None);
    assert_plan(&load(panda.path(), MANIFEST, &list), None);
    assert_plan(
        &load(panda.path(), MANIFEST, &format!("arm {DIGEST}")),
        Some("fixture_not_listed"),
    );
}

#[test]
fn the_depth_manifest_needs_its_own_release_entry() {
    // docs/rcp.md: Release-listed simulations.
    let dir = fixture();
    let base = dir.path();
    let depth = format!("arm-depth {DEPTH_DIGEST}\n");
    let rgb = format!("arm {DIGEST}\n");
    for _ in 0..2 {
        assert_plan(&load(base, DEPTH_MANIFEST, &depth), None);
    }
    assert_plan(
        &load(base, DEPTH_MANIFEST, &rgb),
        Some("fixture_not_listed"),
    );
    assert_plan(&load(base, MANIFEST, &depth), Some("fixture_not_listed"));
    let list = format!("{rgb}{depth}");
    assert_plan(&load(base, MANIFEST, &list), None);
    assert_plan(&load(base, DEPTH_MANIFEST, &list), None);
    let workspace = fs::read_to_string(base.join(WORKSPACE)).unwrap();
    put(base, WORKSPACE, &format!("{workspace} "));
    assert_plan(&load(base, MANIFEST, &list), Some("fixture_not_listed"));
    assert_plan(
        &load(base, DEPTH_MANIFEST, &list),
        Some("fixture_not_listed"),
    );
    put(base, WORKSPACE, &workspace);
    fs::remove_file(base.join(MANIFEST)).unwrap();
    assert_plan(&load(base, DEPTH_MANIFEST, &list), None);
    put(base, "other.yaml", DEPTH_TEXT);
    assert_plan(&load(base, "other.yaml", &list), Some("manifest_name"));
    #[cfg(unix)]
    {
        put(base, "elsewhere/depth.yaml", DEPTH_TEXT);
        fs::remove_file(base.join(DEPTH_MANIFEST)).unwrap();
        std::os::unix::fs::symlink(base.join("elsewhere/depth.yaml"), base.join(DEPTH_MANIFEST))
            .unwrap();
        assert_plan(
            &load(base, DEPTH_MANIFEST, &list),
            Some("fixture_entry_unavailable"),
        );
    }
}

#[test]
fn confirmation_binds_the_bytes_already_parsed() {
    // docs/rcp.md: Release-listed simulations. Another listed digest cannot
    // confirm a workspace whose manifest, graph or card was replaced after load.
    for (file, digest, reason) in [
        (
            MANIFEST,
            "594e64d18ecbb0aa5f534099e23c4aa5253049bf12042ab9bd8d45f041d0ecd9",
            "manifest_changed",
        ),
        (
            DEPTH_MANIFEST,
            "98b9999c6dc517582ff1d8d0dbcba8406e75114bd5e1c84bc17086867ad6c914",
            "manifest_changed",
        ),
        (
            GRAPH,
            "3f9e63c854e52d49edfa45b53bc577ef4585d3cd8172206b0c8e61e4bfaff867",
            "graph_changed",
        ),
        (
            CARD,
            "86cb63ee0626877a90e44368665c03e5212dedafe59bc4c6eb2fbeb3f34626a8",
            "robot_card_changed",
        ),
        (URDF, DIGEST, "urdf_unavailable"),
    ] {
        let dir = fixture();
        let base = dir.path();
        let manifest_name = if file == DEPTH_MANIFEST {
            DEPTH_MANIFEST
        } else {
            MANIFEST
        };
        let manifest = base.join(manifest_name);
        let text = fs::read_to_string(&manifest).unwrap();
        let graph = fs::read_to_string(base.join(GRAPH)).unwrap();
        let mut body = load(base, manifest_name, "");
        if file == URDF {
            fs::remove_file(base.join(file)).unwrap();
        } else {
            let original = fs::read_to_string(base.join(file)).unwrap();
            put(base, file, &format!("{original} "));
        }
        assert_eq!(
            fingerprint(base, manifest_name, GRAPH, &[node("arm")])
                .unwrap()
                .digest,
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
    let read = || fingerprint(base, MANIFEST, GRAPH, &[node("arm")]).unwrap();
    assert_eq!(read().digest, DIGEST);
    for path in FILES.iter().map(|(path, _)| *path).chain([ASSETS]) {
        let contents = fs::read_to_string(base.join(path)).unwrap();
        put(base, path, &format!("{contents} "));
        assert_eq!(
            load(base, MANIFEST, &list).simulation_refusal(),
            Some("fixture_not_listed"),
            "changed {path}"
        );
        put(base, path, &contents);
    }
    assert!(matches!(
        fingerprint(base, MANIFEST, GRAPH, &[node("arm"), node("new")]),
        Err("node_manifest_unavailable")
    ));
    put(base, "nodes/new/Cargo.toml", "[package]\nname = \"new\"\n");
    assert_eq!(
        fingerprint(base, MANIFEST, GRAPH, &[node("arm"), node("new")])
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
        fingerprint(oversized.path(), MANIFEST, GRAPH, &[node("arm")]),
        Err("fixture_size_limit")
    ));

    let too_many = fixture();
    // The total exceeds the limit across both walks; neither subtree does so on its own.
    for i in 0..(MAX_ENTRIES / 2) {
        fs::write(too_many.path().join(format!("scene/{i}")), "").unwrap();
        fs::write(too_many.path().join(format!("nodes/arm/src/{i}")), "").unwrap();
    }
    assert!(matches!(
        fingerprint(too_many.path(), MANIFEST, GRAPH, &[node("arm")]),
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
        fingerprint(base, MANIFEST, "graphs/../graphs/sim.yaml", &nodes),
        Err("fixture_entry_unavailable")
    ));
    // A link named like the skipped build folder is still refused.
    let alias = base.join("nodes/arm/target");
    std::os::unix::fs::symlink(".", &alias).unwrap();
    assert!(matches!(
        fingerprint(base, MANIFEST, GRAPH, &nodes),
        Err("fixture_entry_unavailable")
    ));
    fs::remove_file(alias).unwrap();
    let _socket = std::os::unix::net::UnixListener::bind(base.join("scene/socket")).unwrap();
    assert!(matches!(
        fingerprint(base, MANIFEST, GRAPH, &nodes),
        Err("fixture_entry_type")
    ));
}

#[test]
fn assets_lock_requires_one_valid_pin_for_the_fetched_urdf() {
    // docs/rcp.md: Release-listed simulations.
    const DEST: &str = "so_arm100";
    const FILE: &str = "Simulation/SO101/so101_new_calib.urdf";
    let source = |dest, fields| format!(r#"{{"dest":"{dest}","files":{{{fields}}}}}"#);
    let pin = |digest: &str| format!(r#""{FILE}":"{digest}""#);
    let matching = source(DEST, pin(&PIN.to_ascii_uppercase()));
    let decoy = source("other", pin(PIN));
    let lock = |sources| format!(r#"{{"urdf":"{DEST}/{FILE}","sources":[{sources}]}}"#);
    let dir = fixture();
    let base = dir.path();
    for (name, text) in [
        ("syntax", "{".to_owned()),
        ("missing urdf", format!(r#"{{"sources":[{matching}]}}"#)),
        ("missing sources", format!(r#"{{"urdf":"{DEST}/{FILE}"}}"#)),
        ("array lock", format!(r#"["{DEST}/{FILE}",[{matching}]]"#)),
        (
            "duplicate urdf key",
            format!(r#"{{"urdf":"{DEST}/{FILE}","urdf":"{DEST}/{FILE}","sources":[{matching}]}}"#),
        ),
        (
            "duplicate dest key",
            lock(format!(
                r#"{{"dest":"{DEST}","dest":"{DEST}","files":{{{}}}}}"#,
                pin(PIN)
            )),
        ),
        (
            "array source",
            lock(format!(r#"["{DEST}",{{{}}}]"#, pin(PIN))),
        ),
        (
            "split duplicate urdf",
            format!(
                r#"{{"urdf":"a/b/c.urdf","sources":[{{"dest":"a","files":{{"b/c.urdf":"{PIN}"}}}},{{"dest":"a/b","files":{{"c.urdf":"{PIN}"}}}}]}}"#
            ),
        ),
        (
            "wrong files shape",
            lock(format!(r#"{{"dest":"{DEST}","files":[]}}"#)),
        ),
        ("missing source", lock(decoy.clone())),
        ("duplicate source", lock(format!("{matching},{matching}"))),
        ("missing pin", lock(source(DEST, String::new()))),
        (
            "duplicate pin",
            lock(source(DEST, format!("{0},{0}", pin(PIN)))),
        ),
        ("short pin", lock(source(DEST, pin("ab")))),
        ("non-hex pin", lock(source(DEST, pin(&"g".repeat(64))))),
    ] {
        put(base, ASSETS, &text);
        assert_eq!(
            load(base, MANIFEST, "").simulation_refusal(),
            Some("assets_lock_urdf_pin"),
            "{name}"
        );
    }
    for urdf in [
        "../body/robot.urdf",
        "so_arm100/unpinned.urdf",
        "",
        "/so_arm100/robot.urdf",
        "so_arm100/robot.urdf/",
        "so_arm100//robot.urdf",
        "so_arm100/./robot.urdf",
        r"so_arm100\robot.urdf",
    ] {
        let value = serde_json::json!({"urdf": urdf, "sources": [
            {"dest": DEST, "files": {(FILE): PIN}}
        ]});
        put(base, ASSETS, &value.to_string());
        assert_eq!(
            load(base, MANIFEST, "").simulation_refusal(),
            Some("assets_lock_urdf_pin"),
            "{urdf:?}"
        );
    }
    put(base, ASSETS, &lock(format!("{decoy},{matching}")));
    assert_eq!(
        fingerprint(base, MANIFEST, GRAPH, &[node("arm")])
            .unwrap()
            .urdf_pin,
        PIN
    );
}

// Independently derived with Python hashlib and struct.pack: the pins of these
// bytes, and the fixture digest of `fixture()` with `ASSET_LOCK` as its lock.
const MODEL: &str = "assets/mujoco_menagerie/robotstudio_so101/so101.xml";
const MESH: &str = "assets/mujoco_menagerie/robotstudio_so101/assets/base.stl";
const MODEL_BYTES: &str = "<mujoco model=\"so101\"/>\n";
const MESH_BYTES: &str = "solid base\nendsolid base\n";
const ASSET_LOCK: &str = concat!(
    r#"{"urdf":"so_arm100/Simulation/SO101/so101_new_calib.urdf","sources":[{"dest":"mujoco_menagerie","files":{"#,
    r#""robotstudio_so101/so101.xml":"8c6c29ee6414c458fe07d06fd6565a30c0a8caf23f97895c9eded0215c409e3a","#,
    r#""robotstudio_so101/assets/base.stl":"17cdb4bc1bfec74845b5652821699965997ab8100f9061da4db0f70ceacea7fa"}},"#,
    r#"{"dest":"so_arm100","files":{"#,
    r#""Simulation/SO101/so101_new_calib.urdf":"d16cc6f0dcfa316016f58c136e97481eab0244486a4b2cb0b666ca985d563fb7"}}]}"#,
    "\n"
);
const ASSET_DIGEST: &str = "b58d18d465d468ec2e3e553190e8ccfc106ed23143db281617d99162e3d4dfff";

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
    // An unpinned file does not count against the pinned asset size limit.
    const CACHE: &str = "assets/unpinned_cache/large.bin";
    put(base, CACHE, "");
    File::create(base.join(CACHE))
        .unwrap()
        .set_len(MAX_ASSET_BYTES + 1)
        .unwrap();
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
        put(base, path, &bytes.replacen('o', "0", 1));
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
    let mut fixture = fingerprint(base, MANIFEST, GRAPH, &[node("arm")]).unwrap();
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
fn every_pinned_asset_requires_a_relative_path_and_a_sha256_pin() {
    // docs/rcp.md: Release-listed simulations.
    let dir = asset_fixture();
    let pin = r#""8c6c29ee6414c458fe07d06fd6565a30c0a8caf23f97895c9eded0215c409e3a""#;
    for (from, to) in [
        (pin, "5"),
        (
            pin,
            r#""8c6c29ee6414c458fe07d06fd6565a30c0a8caf23f97895c9eded0215c409e3g""#,
        ),
        ("mujoco_menagerie", "../mujoco_menagerie"),
        ("mujoco_menagerie", "mujoco_menagerie/"),
        (
            "robotstudio_so101/so101.xml",
            "/robotstudio_so101/so101.xml",
        ),
        (
            "robotstudio_so101/so101.xml",
            "robotstudio_so101//so101.xml",
        ),
        (
            "robotstudio_so101/so101.xml",
            "robotstudio_so101/./so101.xml",
        ),
        (
            "robotstudio_so101/so101.xml",
            r"robotstudio_so101\\so101.xml",
        ),
    ] {
        put(dir.path(), ASSETS, &ASSET_LOCK.replace(from, to));
        assert_eq!(
            load(dir.path(), MANIFEST, "").simulation_refusal(),
            Some("assets_lock_pins"),
            "{to}"
        );
    }
    // Repeated non-URDF pins (same key or split across dest/path) are refused too.
    for (name, extra) in [
        (
            "repeated non-urdf key",
            ASSET_LOCK.replace(
                r#""robotstudio_so101/so101.xml":"8c6c29ee6414c458fe07d06fd6565a30c0a8caf23f97895c9eded0215c409e3a","#,
                r#""robotstudio_so101/so101.xml":"8c6c29ee6414c458fe07d06fd6565a30c0a8caf23f97895c9eded0215c409e3a","robotstudio_so101/so101.xml":"17cdb4bc1bfec74845b5652821699965997ab8100f9061da4db0f70ceacea7fa","#,
            ),
        ),
        (
            "split duplicate non-urdf path",
            ASSET_LOCK.replace(
                r#"{"dest":"so_arm100""#,
                r#"{"dest":"mujoco_menagerie/robotstudio_so101","files":{"so101.xml":"8c6c29ee6414c458fe07d06fd6565a30c0a8caf23f97895c9eded0215c409e3a"}},{"dest":"so_arm100""#,
            ),
        ),
    ] {
        put(dir.path(), ASSETS, &extra);
        assert_eq!(
            load(dir.path(), MANIFEST, "").simulation_refusal(),
            Some("assets_lock_pins"),
            "{name}"
        );
    }
}

#[test]
fn so101_manifest_drives_the_driver_command_and_outcome_topics() {
    // docs/rcp.md: Arm driver tools. An `estop` reaches the SO-101 driver only
    // on the topics its node reads and answers on.
    let base = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/rcp_so101");
    let manifest: serde_yaml::Value =
        serde_yaml::from_slice(&fs::read(base.join(MANIFEST)).unwrap()).unwrap();
    let (calls, results) = ("/so101/rcp/command", "/so101/rcp/outcome");
    assert_eq!(manifest["driver"]["command_topic"].as_str(), Some(calls));
    assert_eq!(manifest["driver"]["outcome_topic"].as_str(), Some(results));
    assert!(manifest.get("journal").is_none());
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
    let fixture = fingerprint(&base, MANIFEST, graph, &nodes).expect("read SO-101 fixture inputs");
    // assets.lock pins 20 menagerie files and 15 SO-ARM100 files.
    assert_eq!(fixture.assets.len(), 35);
    assert!(fixture
        .assets
        .keys()
        .all(|path| path.starts_with("assets/")));
    let entries: Vec<_> = RELEASE_FIXTURES
        .lines()
        .filter_map(|line| line.strip_prefix("rcp_so101 "))
        .collect();
    let [current] = entries.as_slice() else {
        panic!("the release list must contain exactly one rcp_so101 entry");
    };
    if std::env::var("UPDATE_RELEASE_FIXTURES").as_deref() == Ok("1") {
        let expected = format!("rcp_so101 {}\n", fixture.digest);
        let updated: String = RELEASE_FIXTURES
            .split_inclusive('\n')
            .map(|line| {
                if line.starts_with("rcp_so101 ") {
                    expected.as_str()
                } else {
                    line
                }
            })
            .collect();
        fs::write(crate_dir.join("src/body/release_fixtures.txt"), updated).unwrap();
    } else {
        assert_eq!(
            *current, fixture.digest,
            "run the test with UPDATE_RELEASE_FIXTURES=1 to update the release list"
        );
    }
}

#[test]
fn libero_pro_manifest_drives_the_driver_command_and_outcome_topics() {
    // docs/rcp.md: Release-listed simulations. Neither manifest exposes `/world/truth`.
    let base = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/rcp_libero_pro");
    let (calls, results, obs) = (
        "/libero/rcp/command",
        "/libero/rcp/outcome",
        "/libero/rcp/observation",
    );
    for (name, has_depth) in [(MANIFEST, false), (DEPTH_MANIFEST, true)] {
        let raw = fs::read_to_string(base.join(name)).unwrap();
        assert!(!raw.contains("/world/truth"), "{name} must exclude truth");
        let manifest: serde_yaml::Value = serde_yaml::from_str(&raw).unwrap();
        assert_eq!(manifest["driver"]["command_topic"].as_str(), Some(calls));
        assert_eq!(manifest["driver"]["outcome_topic"].as_str(), Some(results));
        assert_eq!(manifest["driver"]["observation_topic"].as_str(), Some(obs));
        assert!(manifest.get("journal").is_none());
        if has_depth {
            assert_eq!(
                manifest["driver"]["depth"]["wrist"].as_str(),
                Some("/libero/cameras/wrist/depth")
            );
            assert_eq!(manifest["driver"]["depth"].as_mapping().unwrap().len(), 1);
        } else {
            assert!(manifest["driver"].get("depth").is_none());
        }
    }
    let config =
        cerulion_core::graph::parse_graph(&fs::read_to_string(base.join(GRAPH)).unwrap()).unwrap();
    let driver = config
        .nodes
        .iter()
        .find(|n| n.id == "panda_driver")
        .unwrap();
    let input = driver.inputs.iter().find(|i| i.name == "command").unwrap();
    let output = driver.outputs.iter().find(|o| o.name == "outcome").unwrap();
    assert_eq!(input.source, calls);
    assert_eq!(output.topic.as_deref(), Some(results));
}

#[test]
fn libero_pro_release_list_matches_workspace() {
    // docs/rcp.md: Release-listed simulations.
    let crate_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let base = crate_dir.join("../../examples/rcp_libero_pro");
    let mut updated = RELEASE_FIXTURES.to_owned();
    let update = std::env::var("UPDATE_RELEASE_FIXTURES").as_deref() == Ok("1");
    for (entry_name, manifest_name) in [
        ("rcp_libero_pro", MANIFEST),
        ("rcp_libero_pro_depth", DEPTH_MANIFEST),
    ] {
        let manifest: serde_yaml::Value =
            serde_yaml::from_slice(&fs::read(base.join(manifest_name)).unwrap()).unwrap();
        let graph = manifest["graph"].as_str().unwrap();
        let config =
            cerulion_core::graph::parse_graph(&fs::read_to_string(base.join(graph)).unwrap())
                .unwrap();
        let nodes: Vec<_> = config
            .nodes
            .into_iter()
            .map(|n| node(&n.node_type))
            .collect();
        let fixture = fingerprint(&base, manifest_name, graph, &nodes)
            .expect("read LIBERO-PRO fixture inputs");
        // Repeat to pin determinism.
        assert_eq!(
            fixture.digest,
            fingerprint(&base, manifest_name, graph, &nodes)
                .unwrap()
                .digest
        );
        // assets.lock pins 22 upstream files (package.xml, panda.urdf, 20 meshes).
        assert_eq!(fixture.assets.len(), 22);
        assert!(fixture
            .assets
            .keys()
            .all(|path| path.starts_with("assets/")));
        let prefix = format!("{entry_name} ");
        let entries: Vec<_> = RELEASE_FIXTURES
            .lines()
            .filter_map(|line| line.strip_prefix(&prefix))
            .collect();
        let [current] = entries.as_slice() else {
            panic!("the release list must contain exactly one {entry_name} entry");
        };
        if update {
            let expected = format!("{entry_name} {}\n", fixture.digest);
            updated = updated
                .split_inclusive('\n')
                .map(|line| {
                    if line.starts_with(&prefix) {
                        expected.as_str()
                    } else {
                        line
                    }
                })
                .collect();
        } else {
            assert_eq!(
                *current, fixture.digest,
                "run the test with UPDATE_RELEASE_FIXTURES=1 to update the release list for {entry_name}"
            );
        }
    }
    if update {
        fs::write(crate_dir.join("src/body/release_fixtures.txt"), updated).unwrap();
    }
}

#[test]
fn libero_pro_tampering_any_hashed_input_unlists_the_workspace() {
    // Copy the hashed LIBERO-PRO workspace files into a tempdir and verify a
    // 1-byte tamper of any hashed file flips classification to fixture_not_listed.
    let src = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/rcp_libero_pro");
    let tmp = tempfile::tempdir().unwrap();
    let dst = tmp.path();
    fn copy_tree(from: &Path, to: &Path) {
        fs::create_dir_all(to).unwrap();
        for entry in fs::read_dir(from).unwrap() {
            let entry = entry.unwrap();
            let name = entry.file_name();
            if name == "target" || name == "__pycache__" || name == ".venv" {
                continue;
            }
            let src_path = entry.path();
            let dst_path = to.join(&name);
            if src_path.is_dir() {
                copy_tree(&src_path, &dst_path);
            } else {
                fs::copy(&src_path, &dst_path).unwrap();
            }
        }
    }
    for rel in [
        WORKSPACE,
        MANIFEST,
        DEPTH_MANIFEST,
        GRAPH,
        CARD,
        ASSETS,
        "sim/pyproject.toml",
        "sim/uv.lock",
    ] {
        let out = dst.join(rel);
        fs::create_dir_all(out.parent().unwrap()).unwrap();
        fs::copy(src.join(rel), out).unwrap();
    }
    copy_tree(&src.join("scene"), &dst.join("scene"));
    copy_tree(
        &src.join("nodes/libero_world"),
        &dst.join("nodes/libero_world"),
    );
    copy_tree(
        &src.join("nodes/panda_driver"),
        &dst.join("nodes/panda_driver"),
    );

    let nodes = [node("libero_world"), node("panda_driver")];
    let baseline = fingerprint(dst, MANIFEST, GRAPH, &nodes).unwrap();
    let list = fs::read_to_string(
        Path::new(env!("CARGO_MANIFEST_DIR")).join("src/body/release_fixtures.txt"),
    )
    .unwrap();
    assert_eq!(
        baseline.classify(&list, &baseline.urdf_pin),
        Plan::Simulation
    );
    let depth_base = fingerprint(dst, DEPTH_MANIFEST, GRAPH, &nodes).unwrap();
    assert_eq!(
        depth_base.classify(&list, &depth_base.urdf_pin),
        Plan::Simulation
    );

    for (manifest_name, tampered) in [
        (MANIFEST, WORKSPACE),
        (MANIFEST, MANIFEST),
        (MANIFEST, CARD),
        (MANIFEST, ASSETS),
        (MANIFEST, "scene/LIBERO-PRO-data.sha256"),
        (MANIFEST, "nodes/libero_world/worker/world.py"),
        (MANIFEST, "nodes/panda_driver/src/driver.rs"),
        (DEPTH_MANIFEST, WORKSPACE),
        (DEPTH_MANIFEST, DEPTH_MANIFEST),
    ] {
        let target = dst.join(tampered);
        let original = fs::read(&target).unwrap();
        let mut edited = original.clone();
        edited.push(b' ');
        fs::write(&target, &edited).unwrap();
        let fp = fingerprint(dst, manifest_name, GRAPH, &nodes).unwrap();
        assert_eq!(
            fp.classify(&list, &fp.urdf_pin),
            Plan::Real("fixture_not_listed"),
            "tampering {tampered} must unlist {manifest_name}"
        );
        fs::write(&target, &original).unwrap();
    }
}
