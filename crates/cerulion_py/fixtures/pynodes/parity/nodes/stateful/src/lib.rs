// SPDX-License-Identifier: AGPL-3.0-only
static INFO_BYTES: &[u8] = b"{\"inputs\":[{\"name\":\"inp\",\"schema_hash\":2394649507090274483}],\"outputs\":[{\"name\":\"out\",\"schema_hash\":11559263097410095412,\"max_slice_len_default\":512,\"promise_within_ms\":null,\"wire_fixed_size\":88}],\"policy\":{\"data_trigger\":{\"input_name\":\"inp\"}},\"params\":[{\"name\":\"scale\",\"type\":\"u32\",\"default\":1}]}\0";
static HOST_SPEC: &[u8] = b"{\"class_name\":\"Stateful\",\"state_fields\":[{\"name\":\"flag\",\"type\":{\"kind\":\"bool\"}},{\"name\":\"count\",\"type\":{\"kind\":\"u32\"}},{\"name\":\"total\",\"type\":{\"kind\":\"i64\"}},{\"name\":\"ratio\",\"type\":{\"kind\":\"f32\"}},{\"name\":\"gain\",\"type\":{\"kind\":\"f64\"}},{\"name\":\"label\",\"type\":{\"kind\":\"string\"}},{\"name\":\"raw\",\"type\":{\"kind\":\"bytes\"}},{\"name\":\"samples\",\"type\":{\"kind\":\"list\",\"element\":{\"kind\":\"f64\"}}},{\"name\":\"fixed\",\"type\":{\"kind\":\"array\",\"element\":{\"kind\":\"u16\"},\"len\":3}},{\"name\":\"pair\",\"type\":{\"kind\":\"tuple\",\"elements\":[{\"kind\":\"u32\"},{\"kind\":\"string\"}]}},{\"name\":\"tags\",\"type\":{\"kind\":\"map\",\"key\":{\"kind\":\"string\"},\"value\":{\"kind\":\"i64\"}}},{\"name\":\"ids\",\"type\":{\"kind\":\"set\",\"element\":{\"kind\":\"u16\"}}},{\"name\":\"maybe\",\"type\":{\"kind\":\"option\",\"inner\":{\"kind\":\"f64\"}}},{\"name\":\"grid\",\"type\":{\"kind\":\"nd_array\",\"dtype\":\"f64\",\"shape\":[2,2]}},{\"name\":\"handle\",\"type\":{\"kind\":\"reconstruct\"}}],\"custom_state\":false,\"accumulate_caps\":[null],\"external\":false}\0";
// CERULION:PORT_SCHEMAS {"inputs":{"inp":"Sample"},"outputs":{"out":"StateEcho"}}

cerulion_pynode::export_node! {
    module: "node",
    sys_path: [env!("CARGO_MANIFEST_DIR")],
    info: INFO_BYTES,
    host_spec: HOST_SPEC
}
