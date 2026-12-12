// SPDX-License-Identifier: AGPL-3.0-only
static INFO_BYTES: &[u8] = b"{\"inputs\":[{\"name\":\"trig\",\"schema_hash\":2394649507090274483,\"expect_within_ms\":20},{\"name\":\"samp\",\"schema_hash\":2394649507090274483,\"backpressure\":{\"sample\":150}},{\"name\":\"live\",\"schema_hash\":2394649507090274483}],\"outputs\":[{\"name\":\"out\",\"schema_hash\":9041893284837828809,\"max_slice_len_default\":96,\"promise_within_ms\":25,\"wire_fixed_size\":56}],\"policy\":{\"data_trigger\":{\"input_name\":\"trig\"}}}\0";
// CERULION:PORT_SCHEMAS {"inputs":{"trig":"Sample","samp":"Sample","live":"Sample"},"outputs":{"out":"EventLog"}}

cerulion_pynode::export_node! {
    module: "node",
    sys_path: [env!("CARGO_MANIFEST_DIR")],
    info: INFO_BYTES
}
