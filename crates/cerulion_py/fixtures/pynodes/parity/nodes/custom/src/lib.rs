// SPDX-License-Identifier: AGPL-3.0-only
static INFO_BYTES: &[u8] = b"{\"inputs\":[{\"name\":\"inp\",\"schema_hash\":2394649507090274483}],\"outputs\":[{\"name\":\"out\",\"schema_hash\":4968080674501049851,\"max_slice_len_default\":56,\"promise_within_ms\":null,\"wire_fixed_size\":16}],\"policy\":{\"data_trigger\":{\"input_name\":\"inp\"}}}\0";
static HOST_SPEC: &[u8] = b"{\"class_name\":\"Custom\",\"state_fields\":[{\"name\":\"socket\",\"type\":{\"kind\":\"reconstruct\"}}],\"custom_state\":true,\"accumulate_caps\":[null],\"external\":false}\0";
// CERULION:PORT_SCHEMAS {"inputs":{"inp":"Sample"},"outputs":{"out":"Pair"}}

cerulion_pynode::export_node! {
    module: "node",
    sys_path: [env!("CARGO_MANIFEST_DIR")],
    info: INFO_BYTES,
    host_spec: HOST_SPEC
}
