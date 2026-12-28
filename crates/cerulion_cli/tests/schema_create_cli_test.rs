// SPDX-License-Identifier: AGPL-3.0-only
//! Subprocess e2e and boundary tests for `cerulion schema create` when the
//! workspace `schemas/` directory does not exist yet.

use std::path::Path;
use std::process::{Command, Output};

fn build_workspace_without_schemas(root: &Path) {
    std::fs::create_dir_all(root.join("graphs")).unwrap();
    std::fs::write(
        root.join("Cargo.toml"),
        "[workspace]\nresolver = \"2\"\nmembers = []\n",
    )
    .unwrap();
}

fn run_schema_create(root: &Path, name: &str) -> Output {
    Command::new(env!("CARGO_BIN_EXE_cerulion"))
        .args(["schema", "create", name])
        .current_dir(root)
        .env("CERULION_NETWORK", "off")
        .output()
        .expect("failed to spawn cerulion binary")
}

#[test]
fn schema_create_creates_missing_schemas_dir_and_file() {
    let tmp = tempfile::tempdir().unwrap();
    build_workspace_without_schemas(tmp.path());

    let schemas_dir = tmp.path().join("schemas");
    assert!(!schemas_dir.exists());

    let out = run_schema_create(tmp.path(), "proof_schema");
    let stdout = String::from_utf8_lossy(&out.stdout);
    let stderr = String::from_utf8_lossy(&out.stderr);

    assert_eq!(
        out.status.code(),
        Some(0),
        "expected exit 0, got {:?}; stdout: {stdout}; stderr: {stderr}",
        out.status.code()
    );
    assert!(
        stdout.contains("Created schema 'proof_schema'"),
        "expected success line on stdout, got: {stdout}"
    );
    assert!(schemas_dir.is_dir(), "schemas/ directory should be created");

    let schema_file = schemas_dir.join("proof_schema.yaml");
    assert!(schema_file.is_file(), "schema YAML file should be created");
    let content = std::fs::read_to_string(&schema_file).unwrap();
    assert!(content.contains("schemas:"), "content: {content}");
    assert!(content.contains("ProofSchema:"), "content: {content}");
}

#[test]
fn schema_create_refuses_existing_schema() {
    let tmp = tempfile::tempdir().unwrap();
    build_workspace_without_schemas(tmp.path());

    let first = run_schema_create(tmp.path(), "proof_schema");
    assert_eq!(
        first.status.code(),
        Some(0),
        "first create failed: {}",
        String::from_utf8_lossy(&first.stderr)
    );

    let second = run_schema_create(tmp.path(), "proof_schema");
    let stderr = String::from_utf8_lossy(&second.stderr);
    assert_eq!(
        second.status.code(),
        Some(1),
        "expected exit 1 on duplicate schema, got {:?}; stderr: {stderr}",
        second.status.code()
    );
    assert!(
        stderr.contains("schema 'proof_schema' already exists"),
        "expected already-exists error on stderr, got: {stderr}"
    );
}

#[test]
fn schema_create_fails_when_workspace_root_is_missing_without_creating_parents() {
    let tmp = tempfile::tempdir().unwrap();
    let missing_root = tmp.path().join("no_such_workspace");
    let schemas_dir = missing_root.join("schemas");

    let result = cerulion_cli_engine::schema_cmd::schema_create(&schemas_dir, "proof_schema");
    assert!(
        result.is_err(),
        "expected error when workspace root does not exist"
    );
    assert!(
        !missing_root.exists(),
        "must not create missing workspace root"
    );
    assert!(
        !schemas_dir.exists(),
        "must not create schemas/ under a missing workspace root"
    );
}

#[test]
fn schema_create_refuses_schemas_path_that_is_a_regular_file() {
    let tmp = tempfile::tempdir().unwrap();
    build_workspace_without_schemas(tmp.path());

    let schemas_path = tmp.path().join("schemas");
    std::fs::write(&schemas_path, b"not a directory").unwrap();

    let out = run_schema_create(tmp.path(), "proof_schema");
    let stdout = String::from_utf8_lossy(&out.stdout);
    let stderr = String::from_utf8_lossy(&out.stderr);

    assert_eq!(
        out.status.code(),
        Some(1),
        "expected exit 1 when schemas is a regular file, got {:?}; stdout: {stdout}; stderr: {stderr}",
        out.status.code()
    );
    let canonical_schemas_path = schemas_path.canonicalize().unwrap();
    assert!(
        stderr.contains(&format!(
            "'{}' exists and is not a directory",
            canonical_schemas_path.display()
        )),
        "expected a refusal naming the schemas path on stderr, got: {stderr}"
    );
    assert!(
        !stdout.contains("Created schema"),
        "must not report success, got: {stdout}"
    );
    assert!(
        schemas_path.is_file(),
        "the existing file must be left in place"
    );
    assert_eq!(
        std::fs::read(&schemas_path).unwrap(),
        b"not a directory",
        "the existing file must not be modified"
    );
}
