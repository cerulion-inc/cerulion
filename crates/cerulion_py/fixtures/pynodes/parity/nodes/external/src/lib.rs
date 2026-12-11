// SPDX-License-Identifier: AGPL-3.0-only
static INFO_BYTES: &[u8] = br#"{"inputs":[],"outputs":[{"name":"out","schema_hash":15293913555552287199,"max_slice_len_default":64,"promise_within_ms":null,"wire_fixed_size":24}],"policy":{"external":true}}"#;
static HOST_SPEC: &[u8] = b"{\"class_name\":\"External\",\"state_fields\":[],\"custom_state\":false,\"accumulate_caps\":[],\"external\":true}\0";
// CERULION:PORT_SCHEMAS {"inputs":{},"outputs":{"out":"geometry_msgs/Vector3"}}

cerulion_pynode::export_node! {
    module: "node",
    sys_path: [env!("CARGO_MANIFEST_DIR")],
    info: INFO_BYTES,
    host_spec: HOST_SPEC
}
