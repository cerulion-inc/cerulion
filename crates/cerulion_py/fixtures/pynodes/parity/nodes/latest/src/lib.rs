// SPDX-License-Identifier: AGPL-3.0-only
static INFO_BYTES: &[u8] = b"{\"inputs\":[{\"name\":\"inp\",\"schema_hash\":2394649507090274483,\"trigger\":true,\"consume\":\"latest\"}],\"outputs\":[{\"name\":\"out\",\"schema_hash\":2394649507090274483,\"max_slice_len_default\":56,\"promise_within_ms\":null,\"wire_fixed_size\":16}],\"policy\":{\"data_trigger\":{\"input_name\":\"inp\"}}}\0";
// CERULION:PORT_SCHEMAS {"inputs":{"inp":"Sample"},"outputs":{"out":"Sample"}}

cerulion_pynode::export_node! {
    module: "node",
    sys_path: [env!("CARGO_MANIFEST_DIR")],
    info: INFO_BYTES
}
