// SPDX-License-Identifier: AGPL-3.0-only
static INFO_BYTES: &[u8] = b"{\"inputs\":[{\"name\":\"left\",\"schema_hash\":2394649507090274483,\"trigger\":true},{\"name\":\"right\",\"schema_hash\":2394649507090274483,\"trigger\":true}],\"outputs\":[{\"name\":\"out\",\"schema_hash\":4968080674501049851,\"max_slice_len_default\":56,\"promise_within_ms\":null,\"wire_fixed_size\":16}],\"policy\":{\"unbounded_sync\":true}}\0";
// CERULION:PORT_SCHEMAS {"inputs":{"left":"Sample","right":"Sample"},"outputs":{"out":"Pair"}}

cerulion_pynode::export_node! {
    module: "node",
    sys_path: [env!("CARGO_MANIFEST_DIR")],
    info: INFO_BYTES
}
