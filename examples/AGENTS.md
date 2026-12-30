# Example workspaces

- Keep examples on the shipped macro, graph/schema YAML, and CLI paths. Document build, validate, run, record, and replay. Any use beyond the core prelude needs a reason at the use site; the Go2 DDS bridge speaks the external protocol.
- Spawn graph runs through the CLI. In-process runtimes are for isolated node tests. Exact-pin iceoryx2 across the binary and plugins; a patch skew can hang with zero data. Build release for latency claims. Label generated inputs as synthetic.
- For Go2, keep paired discovery distinct from explicit open LAN locators. Preserve vendor DDS interface rules and hardware preconditions. Do not change `Go2FrontVideoData.msg` to match vendor prose; the firmware's actual frames use the checked-in layout.
- Keep raw DDS streams local. Use size-aware setters and count drops rather than publishing partial clouds. Build fixed TF geometry and encoder storage once and reuse them. Document copies at the codec boundary.
- Match GStreamer features to the oldest supported robot OS. Driver examples list their hardware prerequisite first; tests stay hardware-free. V4L2 requeues even on publication failure. Keep the RealSense SDK opt-in.
- Verify declared outputs at subscribers. For generated images, initialize the entire loan and keep dimensions, stride, encoding, and length consistent. Keep the perception twin's algorithm and test copies identical.

See [example run instructions](README.md).
