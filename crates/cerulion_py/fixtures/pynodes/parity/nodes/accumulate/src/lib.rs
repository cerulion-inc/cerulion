// SPDX-License-Identifier: AGPL-3.0-only
static INFO_BYTES: &[u8] = b"{\"inputs\":[{\"name\":\"inp\",\"schema_hash\":2394649507090274483,\"depth\":8}],\"outputs\":[{\"name\":\"out\",\"schema_hash\":4899270325083684988,\"max_slice_len_default\":120,\"promise_within_ms\":null,\"wire_fixed_size\":80}],\"policy\":{\"period_ms\":30}}\0";
static HOST_SPEC: &[u8] = b"{\"class_name\":\"Gather\",\"state_fields\":[{\"name\":\"seen\",\"type\":{\"kind\":\"u32\"}},{\"name\":\"last\",\"type\":{\"kind\":\"i64\"}}],\"custom_state\":false,\"accumulate_caps\":[8],\"external\":false}\0";
// CERULION:PORT_SCHEMAS {"inputs":{"inp":"Sample"},"outputs":{"out":"GatherEcho"}}

cerulion_pynode::export_node! {
    module: "node",
    sys_path: [env!("CARGO_MANIFEST_DIR")],
    info: INFO_BYTES,
    host_spec: HOST_SPEC
}
