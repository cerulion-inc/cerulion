const PLAIN: &str = "#[input] plain: Vector3";
const ONE: &str = "#[input(trigger)] event: Vector3";
const TWO: &str = "#[input(trigger)] a: Vector3, #[input(trigger)] b: Vector3";

pub const CASES: &[(&str, &str, &str)] = &[
    ("period_ms = 1_234u64", PLAIN, "period:1234"),
    ("period_ms = 0, period_ms = 0x20", PLAIN, "period:32"),
    ("external", PLAIN, "external"),
    ("sync_window_ms = 25", ONE, "sync:25"),
    ("sync_window_ms = 25", TWO, "sync:25"),
    ("unbounded_sync", ONE, "unbounded"),
    ("unbounded_sync", TWO, "unbounded"),
    ("throttle_ms = 7", ONE, "data:event"),
    ("period_ms = 0", PLAIN, "refused"),
    ("period_ms = 5, period_ms = 0", PLAIN, "refused"),
    ("sync_window_ms = 0", ONE, "refused"),
    ("sync_window_ms = 5", PLAIN, "refused"),
    ("period_ms = 7, external", PLAIN, "refused"),
    ("external, period_ms = 7", PLAIN, "refused"),
    ("period_ms = 7", ONE, "refused"),
    ("external", ONE, "refused"),
    ("unbounded_sync, sync_window_ms = 7", TWO, "refused"),
    ("period_ms = 7, throttle_ms = 3", PLAIN, "refused"),
    ("tick_within_ms = 0", ONE, "refused"),
    ("throttle_ms = 0", ONE, "refused"),
    ("", TWO, "refused"),
];
