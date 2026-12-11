// SPDX-License-Identifier: AGPL-3.0-only
static INFO_BYTES: &[u8] = b"{\"inputs\":[{\"name\":\"inp\",\"schema_hash\":2394649507090274483}],\"outputs\":[{\"name\":\"out\",\"schema_hash\":10343460102544962655,\"max_slice_len_default\":512,\"promise_within_ms\":null,\"wire_fixed_size\":160}],\"policy\":{\"data_trigger\":{\"input_name\":\"inp\"}},\"params\":[{\"name\":\"count\",\"type\":\"u32\",\"default\":50,\"min\":1,\"max\":1000},{\"name\":\"gain\",\"type\":\"f64\",\"default\":1.5,\"min\":0.0,\"max\":20.0},{\"name\":\"ratio\",\"type\":\"f32\",\"default\":0.1},{\"name\":\"offset\",\"type\":\"i8\",\"default\":-3,\"min\":-100,\"max\":100},{\"name\":\"enabled\",\"type\":\"bool\",\"default\":true},{\"name\":\"label\",\"type\":\"String\",\"default\":\"left\",\"description\":\"the side this node serves\"}]}\0";
// CERULION:PORT_SCHEMAS {"inputs":{"inp":"Sample"},"outputs":{"out":"CoreEcho"}}

cerulion_pynode::export_node! {
    module: "node",
    sys_path: [env!("CARGO_MANIFEST_DIR")],
    info: INFO_BYTES
}
