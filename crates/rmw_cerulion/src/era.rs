// SPDX-License-Identifier: AGPL-3.0-only
//! The baked build-era identity and the load-time distro
//! guard.
//!
//! A `librmw_cerulion.so` built for one ROS distro dlopen'd into another
//! SUCCEEDS through `rmw_init` and dies at the FIRST TYPED OPERATION —
//! measured on a Foxy robot: a Jazzy-shaped
//! introspection `MessageMember` stride walked over Foxy's smaller
//! struct SIGSEGV'd in `strlen` under `rmw_create_publisher` (the rosout
//! publisher inside `rcl_node_init`). Struct layouts (introspection
//! members, `rmw_init_options_t`, GID width) are per-distro ABI.
//!
//! This module turns that SIGSEGV class into a one-line refusal:
//! build.rs bakes a SELECTION-DERIVED distro claim plus the capability
//! fingerprint into the `.so` ([`built_for`], logged in the `rmw_init`
//! banner), and `rmw_init` refuses — loudly, naming both sides — when
//! the baked distro and the runtime `ROS_DISTRO` disagree. The claim
//! derives from the bindings the crate actually compiled against, never
//! from the raw build env: a distro NAME is baked only for bindings
//! GENERATED against installed headers whose capability fingerprint is
//! consistent with that distro's era (verified by the shared
//! `era_check` classifier; a contradiction fails the BUILD), while every
//! VENDORED build bakes the unclaimed [`VENDORED_DEV_DISTRO`] marker
//! regardless of what `ROS_DISTRO` said at build time (an
//! env-derived claim would let a headerless `ROS_DISTRO=foxy`
//! build label the pinned ROLLING vendored ABI "foxy", and the guard
//! would then VOUCH for exactly the skew it exists to refuse). A runtime
//! with no `ROS_DISTRO` passes for a Jazzy-era or earlier claim, where
//! the guard refuses only a POSITIVE contradiction, and REFUSES for a
//! generated claim of a later era ([`UnsetDistroRefusal`]: from Lyrical
//! on the introspection stride grew to 120 bytes, so an unnamed runtime
//! that is really an earlier distro crashes at the first typed
//! operation). The vendored `.so`'s unclaimed marker is NOT an
//! absence: it names the pinned ROLLING-era snapshot, so under a named
//! runtime it is admitted only for that era's layout-identical members
//! (`lyrical`/`rolling`) and refused for every other name. Where it IS
//! admitted (its own era, unverified against a real install) the
//! `rmw_init` banner announces it loudly ([`warns_unclaimed_bindings`]):
//! a dev convenience, never a deployment posture. Every guarded init
//! export (`rmw_init_options_init`/`_copy`/`_fini`, then `rmw_init` as
//! defense in depth) refuses before touching caller memory.
//!
//! Guard ladder context: compile time = bindgen layout
//! tests + `src/ffi/era_pins.rs`; load time = THIS guard; runtime = the
//! registration-time plausibility check in `type_bridge_cpp`.

use cerulion_core::transport::failure_regime_latch::{
    lock_regime_latch, FailureRegimeLatch, RegimeDecision,
};
use std::sync::Mutex;

/// The distro this `.so` was built for — SELECTION-derived by build.rs:
/// a distro name ONLY when the bindings were GENERATED against that
/// distro's installed headers; [`VENDORED_DEV_DISTRO`] for every
/// vendored build (regardless of the build env's `ROS_DISTRO`); a
/// fingerprint-derived `era:<token>` claim for a generated build whose
/// environment named no distro — or a name the era table does not know
/// (compared by era MEMBERSHIP at runtime; only `era:lyrical` is
/// ever baked, the one multi-member layout-identical era — never the
/// unclaimed marker: one distro's real ABI must not run everywhere).
pub const BUILT_FOR_DISTRO: &str = env!("CERULION_RMW_BUILT_FOR_DISTRO");

/// Which bindings the crate compiled against: `"generated"` (bindgen
/// over installed headers) or `"vendored"` (the committed rolling
/// snapshot).
pub const BINDINGS_SOURCE: &str = env!("CERULION_RMW_BINDINGS_SOURCE");

/// Comma-joined capability fingerprint (`cerulion_has_*` suffixes)
/// build.rs derived from the selected bindings; `"none"` when empty.
pub const CAPABILITY_FINGERPRINT: &str = env!("CERULION_RMW_CAPS");

/// The UNCLAIMED marker — the vendored snapshot's claim spelling: at
/// runtime it is admitted only under that snapshot's own era
/// (`lyrical`/`rolling`) or an absent `ROS_DISTRO`, and refused under
/// every other name. That absent-`ROS_DISTRO` admission is the marker's
/// alone: a GENERATED claim of the same era refuses there
/// ([`classify_unset_distro`]), because the snapshot exists for a
/// development machine with no ROS environment and a generated library
/// exists to deploy. Baked ONLY for vendored-bindings builds (even
/// when the build env set `ROS_DISTRO`: the snapshot is pinned ROLLING,
/// so honoring the env would label a rolling ABI with a real distro
/// name); a generated build ALWAYS carries a claim — exact, or
/// fingerprint-derived `era:<token>`.
/// RESERVED: a generated build whose env EXPLICITLY
/// normalizes to this marker fails at build
/// (`era_check::DistroClaimVerdict::ReservedCollision`) — baking it
/// would mark a distro-specific ABI unclaimed and bypass this guard.
pub const VENDORED_DEV_DISTRO: &str = crate::era_check::RESERVED_UNCLAIMED_MARKER;

/// The environment variable that names the distro the process runs:
/// read by the load-time guard, by the unclaimed-bindings banner and by
/// the vendored C++ arm's snapshot, so the three cannot drift onto three
/// spellings of one variable.
pub const RUNTIME_DISTRO_ENV: &str = "ROS_DISTRO";

/// One-line build identity for banners and diagnostics, e.g.
/// `distro=jazzy bindings=generated caps=fetch_function,is_key,…`.
pub fn built_for() -> &'static str {
    concat!(
        "distro=",
        env!("CERULION_RMW_BUILT_FOR_DISTRO"),
        " bindings=",
        env!("CERULION_RMW_BINDINGS_SOURCE"),
        " caps=",
        env!("CERULION_RMW_CAPS"),
    )
}

/// Verdict of [`classify_cpp_bridge`] — whether THIS build may resolve
/// the C++ introspection typesupport (the rclcpp path).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CppBridgeGate {
    /// The build's era matches the hand-mirrored C++ layout — resolve
    /// the C++ arm as always.
    Supported,
    /// A VENDORED (development) build whose running process names no
    /// distro the snapshot admits: the era of the C++ typesupport it would
    /// be handed is unknown, so the C++ arm REFUSES with
    /// [`CPP_BRIDGE_VENDORED_UNNAMED_RUNTIME_REFUSAL`] instead of walking a
    /// Jazzy or Kilted 112-byte member array at the mirror's 120-byte
    /// stride. A generated build never carries this verdict.
    RefuseVendoredUnnamedRuntime,
}

impl CppBridgeGate {
    /// The registration-time refusal TEXT this verdict carries, if any
    /// — the paragraph [`Self::emit_refusal`] renders. Kept as a pure
    /// accessor so the oracle tests can pin the text per verdict, and
    /// so the traced binary can cross-check that the EMITTED line
    /// carries exactly this text (the two cannot drift apart).
    pub fn refusal_message(self) -> Option<&'static str> {
        match self {
            CppBridgeGate::Supported => None,
            CppBridgeGate::RefuseVendoredUnnamedRuntime => {
                Some(CPP_BRIDGE_VENDORED_UNNAMED_RUNTIME_REFUSAL)
            }
        }
    }

    /// Emit this verdict's refusal — the ONE seam both resolvers call
    /// before abandoning the C++ arm. Returns `true` iff the verdict
    /// REFUSES (the caller's cue to return `None`); `Supported` logs
    /// nothing and returns `false`.
    ///
    /// One log line per refusing resolve, each with a CONSTANT message:
    /// the `{SCREAMING_CONST}` capture is the shape the repo's
    /// tracing-discipline walk accepts, whereas an
    /// `error!("{}", refusal)` is a positional pass-through it refuses.
    /// The operator still reads the whole
    /// remedy paragraph — it IS the message — and the verdict rides a
    /// structured `verdict=` field a log consumer can key on.
    ///
    /// The refusal ALSO reaches rcl's error channel, exactly as the
    /// distro guard's does:
    /// every caller of `resolve_introspection` maps `None` onto
    /// `RMW_RET_INVALID_ARGUMENT`, so without this an rclcpp/MoveIt user
    /// reads "the caller passed a bad typesupport" plus whatever rosidl's
    /// failed probe left in the channel — or "error not set". The
    /// outcome rides `rcl_error_channel=` on the same line, exactly as
    /// `refuse_on_era_mismatch` records it.
    ///
    /// FLOOD-LATCHED through the repo's ONE shared machine: this
    /// seam is NOT on a "registration cadence" — `rmw_serialize` and
    /// `rmw_deserialize` resolve the
    /// typesupport per MESSAGE, so an unlatched refusing build republishing
    /// serialized messages would emit this ~500-byte paragraph at frame
    /// rate (the disk-fill class). Loud head,
    /// `debug!` repeats, a loud re-announcement at each DECADE of the
    /// running total, and the unconditional
    /// [`cpp_bridge_refusals_fired`] counter — so a refusing build can
    /// never go silent, and never floods either. One latch: the verdict a
    /// build carries is a compile-time constant, so no SHIPPED build can
    /// interleave verdicts (the tests re-arm between arms).
    /// This verdict's rcl error text, rendered ONCE for the process.
    ///
    /// Only a REFUSING verdict has one, and one verdict refuses today, so
    /// there is ONE cell and the match names it explicitly. `Supported`
    /// never reaches here (its caller returns before asking) and gets a
    /// CONSTANT rather than a share of that cell: a catch-all arm would let
    /// one stray `Supported` cache an EMPTY paragraph in the refusing
    /// verdict's cell, and every later refusal would hand rcl that text
    /// forever. Naming each verdict makes a new refusing verdict a compile
    /// error instead, which is where its own cell belongs.
    fn rcl_error_text(self) -> &'static std::ffi::CStr {
        static VENDORED_UNNAMED: std::sync::OnceLock<std::ffi::CString> =
            std::sync::OnceLock::new();
        let cell = match self {
            CppBridgeGate::RefuseVendoredUnnamedRuntime => &VENDORED_UNNAMED,
            CppBridgeGate::Supported => {
                return c"rmw_cerulion: this verdict carries no C++ bridge refusal"
            }
        };
        cell.get_or_init(|| {
            let paragraph = self.refusal_message().unwrap_or("");
            // Through the SAME renderer the `&str` entry point uses, so
            // a NUL can never make the cached text unrenderable.
            crate::ffi::rcl_error_text(&format!(
                "{paragraph} built_for={} verdict={self:?}",
                built_for()
            ))
            .unwrap_or_else(|| c"rmw_cerulion: C++ bridge refusal text unrenderable".to_owned())
        })
    }

    #[must_use = "a refusing verdict means the caller must abandon the C++ arm"]
    pub fn emit_refusal(self) -> bool {
        // `Supported` carries no paragraph and refuses nothing.
        if self.refusal_message().is_none() {
            return false;
        }
        CPP_BRIDGE_REFUSALS_FIRED.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        // The rcl text is built ONCE per verdict, never per call:
        // this seam sits on the
        // per-MESSAGE resolve path, and a `format!` here would make a refusing
        // build allocate on every publish and every deserialize —
        // against Principle #1 and unbounded in a real-time loop. Every
        // input is a build-time constant (the paragraph, `built_for()`,
        // the verdict), so a `OnceLock<CString>` renders it on the FIRST
        // refusal and hands rcl the same bytes forever after. The
        // per-call CONTRACT is kept: rcl's thread-local error state
        // is set on EVERY refusal, including a suppressed repeat —
        // it is state the caller reads on the failed return, so
        // suppressing it would change the rmw API's behaviour rather
        // than only the log volume.
        let rcl = crate::ffi::rcutils_set_error_state_cstr(self.rcl_error_text());
        // The guard drops at the end of this statement, so the latch is
        // never held across a `tracing` macro (nor across the rcl call
        // above, which is deliberately made on EVERY refusal — including
        // a suppressed repeat: the channel is per-call state the caller
        // reads immediately on the failed return, so suppressing it would
        // change the rmw API's behaviour, not just its log volume).
        let decision = lock_regime_latch(&CPP_BRIDGE_REFUSAL_LATCH).on_failure();
        match self {
            // Unreachable: `refusal_message()` returned above.
            CppBridgeGate::Supported => {}
            CppBridgeGate::RefuseVendoredUnnamedRuntime => match decision {
                RegimeDecision::Loud => tracing::error!(
                    built_for = %built_for(),
                    verdict = ?self,
                    rcl_error_channel = %rcl,
                    "{CPP_BRIDGE_VENDORED_UNNAMED_RUNTIME_REFUSAL}"
                ),
                RegimeDecision::StillFailing { total, suppressed } => tracing::error!(
                    built_for = %built_for(),
                    verdict = ?self,
                    rcl_error_channel = %rcl,
                    total_failures = total,
                    suppressed_count = suppressed,
                    "{CPP_BRIDGE_VENDORED_UNNAMED_RUNTIME_REFUSAL}"
                ),
                RegimeDecision::Suppressed { suppressed } => tracing::debug!(
                    built_for = %built_for(),
                    verdict = ?self,
                    rcl_error_channel = %rcl,
                    suppressed_count = suppressed,
                    "{CPP_BRIDGE_VENDORED_UNNAMED_RUNTIME_REFUSAL}"
                ),
            },
        }
        true
    }
}

/// How (whether) the C++ bridge bypass applies to THIS build.
/// `test-seams` is a PUBLIC cargo feature, so `cargo build -p
/// rmw_cerulion --features test-seams` produces a DEPLOYABLE vendored
/// cdylib, and a feature-only bypass would make the "test-surface-only"
/// claim false at the build boundary. The composite: `cfg(test)`
/// proper is silently bypassed (the lib's own unit tests — not
/// reachable by any shipped artifact); a `test-seams` build without
/// `cfg(test)` (the resolver-routed e2e binaries, but ALSO a
/// hand-built `--features test-seams` cdylib) is bypassed LOUDLY — a
/// flood-latched [`CPP_BYPASS_SEAMS_WARN`] — loud on the FIRST resolve
/// and at each decade of the running total, `debug!` in between, the
/// counter unconditional — so production silence is impossible;
/// everything else takes the normal two-edged gate.
/// `test-seams` is in no default feature set
/// and no shipping recipe (docker/, docs/, CI, scripts) enables it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CppBypassMode {
    /// `cfg(test)`: the lib's own unit tests — bypass, silently.
    TestSilent,
    /// `test-seams` without `cfg(test)`: e2e test binaries (the
    /// intended surface) or a hand-built seams cdylib (misuse) —
    /// bypass, LOUDLY: a warn on the first resolve and at each decade
    /// of the running total, `debug!` in between (flood-latched because
    /// the resolvers run per MESSAGE, not per registration).
    SeamsLoud,
    /// No bypass: the two-edged gate decides.
    Off,
}

/// Classify the bypass for this build (pure; the resolver passes
/// [`bindings_source`] and [`test_surface`], each derived ONCE from its
/// cfg). Vendored bindings are a precondition — the bypass never
/// applies to generated bindings at all.
pub fn classify_cpp_bypass(source: BindingsSource, surface: TestSurface) -> CppBypassMode {
    if source != BindingsSource::Vendored {
        return CppBypassMode::Off;
    }
    match surface {
        TestSurface::CfgTest => CppBypassMode::TestSilent,
        TestSurface::SeamsFeature => CppBypassMode::SeamsLoud,
        TestSurface::None => CppBypassMode::Off,
    }
}

/// Which bindings this `.so` was compiled against — the
/// `cerulion_rmw_vendored_bindings` cfg as a type, so a classifier input
/// cannot be confused with the test-surface flags (three positional
/// `bool`s at the resolver's call site would let a swapped
/// `cfg!(test)` / `cfg!(feature = "test-seams")` compile and turn a
/// shipped seams cdylib SILENT — the exact class the bypass rule forbids).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BindingsSource {
    /// bindgen output against installed ROS headers.
    Generated,
    /// The pinned rolling-era snapshot in `ffi/vendored_bindings.rs`.
    Vendored,
}

/// The bindings source of THIS build — the ONE derivation from the cfg.
pub fn bindings_source() -> BindingsSource {
    if cfg!(cerulion_rmw_vendored_bindings) {
        BindingsSource::Vendored
    } else {
        BindingsSource::Generated
    }
}

/// Which test surface, if any, this compilation carries — derived ONCE
/// from `cfg!(test)` / `cfg!(feature = "test-seams")` so the two can never
/// be passed in the wrong order. `cfg(test)` wins: the lib's own unit
/// tests carry the feature too (the dev-dependency self-reference).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TestSurface {
    /// A shipped artifact: neither `cfg(test)` nor the feature.
    None,
    /// The crate's own unit tests (`cargo test --lib`).
    CfgTest,
    /// The `test-seams` feature WITHOUT `cfg(test)`: the resolver-routed
    /// e2e binaries — or a hand-built `--features test-seams` cdylib.
    SeamsFeature,
}

/// The test surface of THIS compilation — the ONE derivation.
pub fn test_surface() -> TestSurface {
    if cfg!(test) {
        TestSurface::CfgTest
    } else if cfg!(feature = "test-seams") {
        TestSurface::SeamsFeature
    } else {
        TestSurface::None
    }
}

/// The C introspection era the compiled bindings carry, derived ONCE
/// from three capability cfgs (`fetch_function` is absent before Humble,
/// `is_key_` arrived at Jazzy, `is_rosidl_buffer_` at Lyrical), so the bridge
/// classifier cannot receive them swapped. The hand-mirrored C++ bridge is
/// shaped by the SAME cfgs, so every era is admitted; the pre-Galactic
/// shape (96-byte member, no fetch/assign) leaves `std::vector<bool>`
/// without accessors, read and filled through the compiled shim.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CIntrospectionEra {
    /// Before `fetch_function` (Foxy, Galactic): 96-byte members, and no
    /// accessor for a `std::vector<bool>` member, which the C++ bridge
    /// reaches through the compiled shim.
    PreGalactic,
    /// `fetch_function` without `is_key_` (Humble, Iron): 112-byte members,
    /// 56-byte `MessageMembers`, 32-byte `ServiceMembers`.
    PreJazzy,
    /// `is_key_` without `is_rosidl_buffer_` (Jazzy, Kilted).
    Jazzy,
    /// `is_rosidl_buffer_` present (Lyrical, Rolling): 120-byte members.
    PostJazzy,
}

/// The introspection era of THIS build's bindings, the ONE derivation.
pub fn c_introspection_era() -> CIntrospectionEra {
    match (
        cfg!(cerulion_has_fetch_function),
        cfg!(cerulion_has_is_key),
        cfg!(cerulion_has_is_rosidl_buffer),
    ) {
        (false, _, _) => CIntrospectionEra::PreGalactic,
        (true, false, _) => CIntrospectionEra::PreJazzy,
        (true, true, false) => CIntrospectionEra::Jazzy,
        (true, true, true) => CIntrospectionEra::PostJazzy,
    }
}

/// The C++ bridge verdict for THIS build under a given bypass mode — the
/// call-site seam the resolvers use (`classify_cpp_bridge` over the
/// build's own [`c_introspection_era`]), split out so the wiring is
/// pinnable: every build classifies `Supported` under either bypass, since
/// the mirror is shaped by the same cfgs that classify the era; with the
/// bypass `Off` a vendored build also needs the runtime to name a distro
/// the snapshot admits ([`gate_vendored_cpp_arm`]), which is the only
/// refusing verdict left.
pub fn cpp_bridge_gate_for(bypass: CppBypassMode) -> CppBridgeGate {
    gate_vendored_cpp_arm(
        classify_cpp_bridge(bypass, c_introspection_era()),
        bypass,
        cfg!(cerulion_rmw_vendored_bindings),
        vendored_runtime_admits(),
    )
}

/// Whether the running process names a distro the vendored snapshot admits,
/// read from `ROS_DISTRO` ONCE per process and cached: this seam sits on the
/// per-MESSAGE resolve path (`rmw_serialize` and `rmw_deserialize` resolve
/// the typesupport per message), so it must not read the environment or
/// allocate per call. The launch environment is what rcl itself reads
/// once at init, so a process-lifetime snapshot is the right granularity.
/// The pure decision is [`runtime_admits_vendored_snapshot`].
pub fn vendored_runtime_admits() -> bool {
    static ADMITS: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ADMITS.get_or_init(|| {
        let value = std::env::var_os(RUNTIME_DISTRO_ENV);
        runtime_admits_vendored_snapshot(value.as_deref().and_then(|v| v.to_str()))
    })
}

/// Pure: does a runtime `ROS_DISTRO` value name a distro the vendored
/// snapshot's era admits (`lyrical`, `rolling`, case-insensitive, trimmed)?
/// Unset, empty, blank, or any other name: no.
pub fn runtime_admits_vendored_snapshot(runtime: Option<&str>) -> bool {
    let Some(raw) = runtime else { return false };
    let named = crate::era_check::normalize_distro_claim(raw);
    !named.is_empty()
        && crate::era_check::era_claim_admits(crate::era_check::VENDORED_SNAPSHOT_ERA_TOKEN, &named)
}

/// A VENDORED build's C++ arm needs a POSITIVE runtime claim (pure, oracle
/// tested; `cpp_bridge_gate_for` feeds it the env). The init-time era guard
/// lets an unnamed runtime (`ROS_DISTRO` unset or empty) pass for a
/// Jazzy-era or earlier claim, because the environment makes no claim to
/// contradict; that is right for such a generated build, whose bindings
/// came from the headers the process runs against (a generated claim of a
/// LATER era refuses there, see [`classify_unset_distro`]), and wrong for the
/// vendored snapshot, whose C++ mirror is
/// the Lyrical 120-byte shape by compile-time cfg alone. Handed a Jazzy or
/// Kilted typesupport (112-byte members) by a process that never said which
/// distro it is, the arm would walk the member array at the wrong stride,
/// silently. So with the bypass `Off` and a `Supported` verdict, a vendored
/// build admits the C++ arm only when the runtime names a distro the
/// snapshot's era admits (`lyrical`, `rolling`; the pure decision is
/// [`runtime_admits_vendored_snapshot`], read once per process by
/// [`vendored_runtime_admits`]); anything else, including no name at all,
/// refuses with its own paragraph. A generated build and every bypass mode
/// pass through untouched, as does any other verdict.
pub fn gate_vendored_cpp_arm(
    gate: CppBridgeGate,
    bypass: CppBypassMode,
    vendored: bool,
    runtime_admits: bool,
) -> CppBridgeGate {
    if gate != CppBridgeGate::Supported || bypass != CppBypassMode::Off || !vendored {
        return gate;
    }
    if runtime_admits {
        CppBridgeGate::Supported
    } else {
        CppBridgeGate::RefuseVendoredUnnamedRuntime
    }
}

/// The warning a [`CppBypassMode::SeamsLoud`] build emits from the
/// per-resolve path.
///
/// FLOOD-LATCHED. This is NOT a
/// "registration cadence, not per-frame" site:
/// `rmw_serialize` and `rmw_deserialize` resolve the
/// typesupport per MESSAGE, so an unlatched seams build republishing serialized
/// messages would emit this ~340-byte paragraph at frame rate (~3 GB/day
/// at 100 Hz — the disk-fill class the latch
/// exists to prevent). The design intent survives the latch intact: the
/// FIRST use is loud, every DECADE of the running total re-announces
/// loudly, and [`cpp_bypass_warns_fired`] counts unconditionally — so a
/// shipped `--features test-seams` cdylib can still never go silent.
pub const CPP_BYPASS_SEAMS_WARN: &str = concat!(
    "rmw_cerulion: test-seams C++ bypass active — the hand-mirrored C++ bridge is ",
    "accepted on VENDORED bindings only because this build carries the test-seams ",
    "feature (the e2e test surface). This build must never deploy: a deployed ",
    "vendored .so misreads live rclcpp introspection. Build without ",
    "--features test-seams for anything that ships."
);

/// Emit [`CPP_BYPASS_SEAMS_WARN`] — the one seam both resolvers call on
/// the [`CppBypassMode::SeamsLoud`] arm, split out so the level and
/// message are pinnable by `#[traced_test]` (own binary: the
/// global-subscriber-slot precedent). Loud head, `debug!` repeats, a
/// loud re-announcement at each DECADE of the running total.
pub fn emit_cpp_bypass_warn() {
    CPP_BYPASS_WARNS_FIRED.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    // A `{CONST}` capture, not `"{}", CONST`: the message stays a
    // compile-time constant the tracing-discipline walk can see.
    // The guard is dropped BEFORE the emission (a `match` scrutinee's
    // temporaries live for the whole match, which would hold the latch
    // across a `tracing` macro and any subscriber it calls).
    let decision = lock_regime_latch(&CPP_BYPASS_WARN_LATCH).on_failure();
    match decision {
        RegimeDecision::Loud => {
            tracing::warn!(built_for = %built_for(), "{CPP_BYPASS_SEAMS_WARN}")
        }
        RegimeDecision::StillFailing { total, suppressed } => tracing::warn!(
            built_for = %built_for(),
            total_failures = total,
            suppressed_count = suppressed,
            "{CPP_BYPASS_SEAMS_WARN}"
        ),
        RegimeDecision::Suppressed { suppressed } => tracing::debug!(
            built_for = %built_for(),
            suppressed_count = suppressed,
            "{CPP_BYPASS_SEAMS_WARN}"
        ),
    }
}

static CPP_BYPASS_WARNS_FIRED: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// Flood latch for [`emit_cpp_bypass_warn`]. A seams build's bypass is a
/// build-time constant, so the regime opens on the first resolve and
/// never recovers: nothing in PRODUCTION calls `on_success` (only the
/// `test-seams` re-arm below does, so the traced arms each get a head).
static CPP_BYPASS_WARN_LATCH: Mutex<FailureRegimeLatch> = Mutex::new(FailureRegimeLatch::new());

/// Flood latch for [`CppBridgeGate::emit_refusal`]. Which refusing
/// verdict a build carries is a compile-time constant, so ONE latch
/// serves both: no SHIPPED build can interleave them, and the regime
/// never recovers in production either (the tests drive both verdicts
/// and re-arm between arms).
static CPP_BRIDGE_REFUSAL_LATCH: Mutex<FailureRegimeLatch> = Mutex::new(FailureRegimeLatch::new());

static CPP_BRIDGE_REFUSALS_FIRED: std::sync::atomic::AtomicU64 =
    std::sync::atomic::AtomicU64::new(0);

/// How many times [`CppBridgeGate::emit_refusal`] has REFUSED in this
/// process — unconditional and never reset (Principle #3), read by the
/// tests that pin the latch cadence. NOT an operator surface: the
/// shipped artifact is a cdylib loaded through the standardized rmw C
/// ABI, which exposes no Rust symbol, so a ROS user cannot read it —
/// which is exactly why the DECADE re-announcement exists, and why
/// suppressing repeats is safe only WITH it.
pub fn cpp_bridge_refusals_fired() -> u64 {
    CPP_BRIDGE_REFUSALS_FIRED.load(std::sync::atomic::Ordering::Relaxed)
}

/// Re-arm the two C++-gate flood latches so the NEXT emission is loud
/// again — the test seam that stops an arm inheriting a sibling's OPEN
/// regime. Both latches are process-global (the
/// verdict and the bypass mode are build-time constants, so production
/// never recovers), which without this would give whichever test ran
/// first the only loud head. It re-arms the REGIME only: `total_failures`
/// and the decade ladder are deliberately untouched, so a re-arm cannot
/// buy a still-refusing build a fresh quota of silence — which also means
/// an arm that cares WHERE a decade falls must derive it from the running
/// counter rather than assume it runs first.
#[cfg(feature = "test-seams")]
pub fn rearm_cpp_gate_latches_for_test() {
    let _ = lock_regime_latch(&CPP_BRIDGE_REFUSAL_LATCH).on_success();
    let _ = lock_regime_latch(&CPP_BYPASS_WARN_LATCH).on_success();
}

/// How many times [`emit_cpp_bypass_warn`] has fired in this process —
/// the observable (Principle #3) that lets a resolver-routed e2e test
/// pin that the RESOLVER calls the seam on a C++ typesupport resolve
/// (pinning the seam itself does not pin the resolver's call of
/// it).
pub fn cpp_bypass_warns_fired() -> u64 {
    CPP_BYPASS_WARNS_FIRED.load(std::sync::atomic::Ordering::Relaxed)
}

/// The registration-time refusal a VENDORED (development) build emits
/// when the running process names no distro the snapshot admits. Shipped
/// text: no typographic dash.
pub const CPP_BRIDGE_VENDORED_UNNAMED_RUNTIME_REFUSAL: &str = concat!(
    "rmw_cerulion: this library was built from the vendored bindings snapshot (a development ",
    "fallback, never a deployment posture) and the running process names no ROS distro the ",
    "snapshot admits (ROS_DISTRO is unset, empty, or not lyrical or rolling), so the era of the ",
    "rclcpp typesupport it would be handed is unknown and its 120-byte C++ member mirror could ",
    "walk a Jazzy or Kilted 112-byte member array at the wrong stride; refusing the rclcpp ",
    "(C++ typesupport) path at registration rather than misreading it. Set ROS_DISTRO to the ",
    "running distro, or build the library inside the target ROS distro. rclpy and C-typesupport ",
    "consumers are unaffected."
);

/// Gate the hand-mirrored C++ introspection bridge on the build's era.
/// UNBOUNDED NOW, because every era has a mirror.
/// `ffi/introspection_cpp.rs` takes its shape from the same capability
/// cfgs that select the era: `fetch_function` / `assign_function` arrived
/// at Humble (before them the C++ `MessageMember` is 96 bytes and a
/// `std::vector<bool>` member has no accessor at all, which the bridge
/// serves through the compiled shim rather than refusing the build), `is_key_` /
/// `has_any_key_member_` at Jazzy and `is_rosidl_buffer_` at Lyrical,
/// each widening the mirror under its own cfg. Every one of those fields
/// was added to the C AND C++ introspection structs by the same rosidl
/// release, so the C capability tokens (`cerulion_has_fetch_function`,
/// `cerulion_has_is_key`, `cerulion_has_is_rosidl_buffer`) are the
/// build-time proxies for the C++ mirror's era, folded ONCE into
/// [`c_introspection_era`], a compile-time constant; [`cpp_bridge_gate_for`]
/// is the resolver's seam over it. The mirror and the classifier read the
/// same cfgs, so they cannot disagree.
///
/// The VENDORED-TEST BYPASS (see [`classify_cpp_bypass`] — by design
/// the bypass rides `cfg(test)` silently or `test-seams` LOUDLY, with
/// a flood-latched [`CPP_BYPASS_SEAMS_WARN`] on the feature path, since
/// `test-seams` is a public feature a deployable build can enable).
/// Either bypass mode admits: the crate's own unit tests and — via the
/// dev-dependency self-reference that unifies
/// `test-seams` ON for every command building a test target — the
/// resolver-routed C++ e2e binaries (rmw_e2e / shadow-take /
/// slice-ceiling register `rosidl_typesupport_introspection_cpp`
/// typesupports through the C ABI), whose fixtures are hand-built
/// against the COMPILED `CppMessageMember` and therefore
/// layout-self-consistent by construction. The SHIPPED vendored cdylib
/// (`cargo build`, no test features) takes the normal gate: its
/// ROLLING-pinned bits classify `Supported`, because the mirror is
/// compiled with the Lyrical tail field under the same capability cfg,
/// and a vendored `.so` under any OTHER named runtime is already refused
/// at init by the era guard. SELECTION of the correct gate, nothing
/// more: the Foxy, Humble, Jazzy and Lyrical container lanes each
/// compile their own mirror shape and execute the `Supported` arm, and
/// this classifier's oracle covers every input because one build can only
/// ever exercise one.
pub fn classify_cpp_bridge(bypass: CppBypassMode, era: CIntrospectionEra) -> CppBridgeGate {
    if bypass != CppBypassMode::Off {
        return CppBridgeGate::Supported;
    }
    match era {
        // Every era the bindings can carry has a mirror, and the mirror is
        // shaped by the same capability cfgs that name the era, so no era
        // refuses on layout grounds. The match stays exhaustive so a NEW
        // era variant is a deliberate decision rather than a silent
        // `Supported`.
        CIntrospectionEra::PreGalactic
        | CIntrospectionEra::PreJazzy
        | CIntrospectionEra::Jazzy
        | CIntrospectionEra::PostJazzy => CppBridgeGate::Supported,
    }
}

/// The baked distro every guarded init export compares against the
/// runtime env — [`BUILT_FOR_DISTRO`], overridable through a
/// `test-seams` RAII guard so a test can pick a SPECIFIC pair
/// (`jazzy` vs `kilted`/`foxy`) in-process; a vendored dev build bakes
/// [`VENDORED_DEV_DISTRO`] and refuses on its own under any named
/// runtime outside the snapshot's era.
pub fn baked_distro() -> &'static str {
    #[cfg(feature = "test-seams")]
    if let Some(overridden) = crate::test_seams::baked_distro_override() {
        return overridden;
    }
    BUILT_FOR_DISTRO
}

/// Pure mismatch classifier (oracle-testable, no env access).
///
/// Returns `Some((baked, runtime))` — the NORMALIZED pair to refuse on,
/// both named — exactly when BOTH sides make a positive claim and the
/// claims differ. An absent/empty runtime `ROS_DISTRO` is not this
/// verdict's business (the environment makes no claim to contradict); it
/// goes to [`classify_unset_distro`], which refuses it for a generated
/// post-Jazzy claim and admits it for every earlier one. An EMPTY baked
/// value passes both (a build that made no claim at all, and build.rs never
/// bakes one). The unclaimed
/// [`VENDORED_DEV_DISTRO`] marker is NOT an absence:
/// the vendored snapshot is the pinned ROLLING-era ABI, so under
/// a NAMED runtime it admits exactly that era's layout-identical members
/// (`lyrical`/`rolling`, via [`crate::era_check::VENDORED_SNAPSHOT_ERA_TOKEN`]
/// and the one membership table) and refuses every other name — a
/// vendored `.so` ADMITTED under `ROS_DISTRO=jazzy` would
/// write `allocator`/`impl_` at rolling offsets into Jazzy's struct and
/// die at the first typed operation, the exact class this guard exists
/// to refuse. BOTH operands go through
/// the ONE normalization ([`crate::era_check::normalize_distro_claim`],
/// trim + ASCII lowercase, belt and braces): build.rs already
/// bakes the checker's normalized claim, and normalizing the runtime
/// side too means an odd env spelling (`ROS_DISTRO=JAZZY`, trailing
/// whitespace) can never manufacture a refusal of a COMPATIBLE library
/// — nor mask a genuine mismatch.
///
/// A LITERAL claim admits by LAYOUT identity, not by name:
/// build.rs bakes the concrete name (`lyrical`, `rolling`)
/// for a generated build under a named `ROS_DISTRO`, and those two are
/// verified byte-identical on every pinned axis — so the literal path
/// consults the SAME [`crate::era_check::layout_identical_distros`]
/// table the `era:` path does; a `lyrical` .so under `rolling` (and vice
/// versa) is a compatible library, not a contradiction, while
/// jazzy/kilted (168 vs 160 bytes) stay separated on both paths.
pub fn classify_distro_pair(baked: &str, runtime: Option<&str>) -> Option<(String, String)> {
    let baked = crate::era_check::normalize_distro_claim(baked);
    // The environment makes no claim: nothing to contradict, whatever
    // the build claims.
    let runtime = runtime
        .map(crate::era_check::normalize_distro_claim)
        .filter(|r| !r.is_empty())?;
    // A build that made NO claim at all (the empty spelling; build.rs
    // never bakes it — it fails the build on an env normalizing to
    // empty — so this arm exists for the override seam's sake).
    if baked.is_empty() {
        return None;
    }
    // The unclaimed marker names the vendored snapshot, whose era IS
    // known: admit its layout-identical members, refuse every other
    // named runtime.
    if baked == VENDORED_DEV_DISTRO {
        if crate::era_check::era_claim_admits(
            crate::era_check::VENDORED_SNAPSHOT_ERA_TOKEN,
            &runtime,
        ) {
            return None;
        }
        return Some((baked, runtime));
    }
    // Fingerprint-derived era claim (`era:lyrical` …): compare by
    // LAYOUT-identical membership (era_check::ERA_CLAIM_ADMITTED_MEMBERS
    // — rank membership would admit kilted under
    // era:jazzy while their rmw_init_options_t layouts differ, 168 vs
    // 160). Layout-identical members admit; anything else — an unknown
    // runtime name included — refuses, naming the era claim and the
    // runtime distro.
    if let Some(era_token) = baked.strip_prefix(crate::era_check::ERA_CLAIM_PREFIX) {
        if crate::era_check::era_claim_admits(era_token, &runtime) {
            return None;
        }
        return Some((baked, runtime));
    }
    if runtime == baked || crate::era_check::layout_identical_distros(&baked, &runtime) {
        return None;
    }
    Some((baked, runtime))
}

/// Env-reading half: [`classify_distro_pair`] against the process's
/// `ROS_DISTRO`. Every guarded rmw entry point (`rmw_init_options_init`
/// / `_copy` / `_fini`, and `rmw_init` as defense in depth) calls this
/// with [`baked_distro`]; tests call it with an injected baked side
/// under a faked env. Reads the ENVIRONMENT only — never a byte of any
/// caller-supplied struct — which is what lets the guard run before an
/// entry point touches memory whose layout the runtime distro decides.
pub fn runtime_distro_mismatch(baked: &str) -> Option<(String, String)> {
    // `var_os`, not `var`: a NON-UTF-8 value is a positive claim the
    // classifier cannot recognise, so it must REFUSE (against any claim)
    // — `var(..).ok()` would fold it into "no claim" and admit.
    // The lossy rendering carries U+FFFD and therefore equals no known
    // name.
    let runtime = std::env::var_os(RUNTIME_DISTRO_ENV).map(|v| v.to_string_lossy().into_owned());
    classify_distro_pair(baked, runtime.as_deref())
}

/// The load-time distro/ABI refusal — ONE constant paragraph for every
/// guarded entry point; WHICH entry point refused rides the structured
/// `entry=` field of [`emit_distro_refusal`]. Named `rmw_init_options_t`
/// first: the guard sits at the FIRST entry points that write
/// caller memory, not only in `rmw_init`, because
/// `rmw_init_options_init` stamps `allocator`/`impl_` at
/// this build's offsets — and `rmw_init_options_copy`
/// memcpys this build's struct size — into a struct the runtime distro
/// lays out differently, before `rmw_init` ever runs (jazzy 168 B vs
/// kilted 160 B: the 8-byte `impl_` write lands PAST the caller's
/// struct).
pub const DISTRO_MISMATCH_REFUSAL: &str = concat!(
    "rmw_cerulion: this .so was built for a DIFFERENT ROS distro than this environment, ",
    "refusing at the named entry point (see entry=) BEFORE touching the caller's memory. ",
    "Per-distro ABI (rmw_init_options_t layout, introspection MessageMember stride, GID ",
    "width) means proceeding would corrupt the caller's init options or crash at the first ",
    "typed operation. On ROS 2 Humble, install the `cerulion-rmw-humble` Debian package ",
    "(apt install cerulion-rmw-humble). Otherwise rebuild rmw_cerulion inside the runtime ",
    "distro (bindgen against its installed headers), or fix ROS_DISTRO."
);

/// The exports that carry the era guard — a CLOSED set, so a call site
/// cannot name an entry that does not exist and the `entry=` field the
/// tests pin is spelled in exactly one place. It lives beside
/// [`DISTRO_MISMATCH_REFUSAL`] so
/// [`emit_distro_refusal`] can take it BY TYPE: two of its four parameters
/// would otherwise be `&'static str`s that swap silently.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GuardedEntry {
    /// `rmw_init_options_init`.
    InitOptionsInit,
    /// `rmw_init_options_copy`.
    InitOptionsCopy,
    /// `rmw_init_options_fini`.
    InitOptionsFini,
    /// `rmw_init` — defense in depth (a caller may hand it a static
    /// struct that skipped `rmw_init_options_init`).
    Init,
}

impl GuardedEntry {
    /// The exported symbol's name — the `entry=` field value.
    pub fn name(self) -> &'static str {
        match self {
            GuardedEntry::InitOptionsInit => "rmw_init_options_init",
            GuardedEntry::InitOptionsCopy => "rmw_init_options_copy",
            GuardedEntry::InitOptionsFini => "rmw_init_options_fini",
            GuardedEntry::Init => "rmw_init",
        }
    }
}

/// Emit [`DISTRO_MISMATCH_REFUSAL`] at `error!` naming the refusing entry
/// point, both sides of the contradiction and whether rcl's error
/// channel received the reason (`rcl_error_channel=set|unavailable`;
/// the value states the OUTCOME, never a cause — see
/// [`crate::ffi::RclErrorChannel`]). A `{CONST}` capture (the
/// tracing-discipline walk's accepted shape), never a `"{}"` pass-through.
///
/// Deliberately NOT flood-latched, unlike the C++ bridge refusal: these
/// four exports are called per CONTEXT at process start-up (rmw.h's
/// documented order), never per message, so there is no cadence to
/// suppress. A refusing library does reach them more than once — rcl's
/// cleanup runs `rmw_init_options_fini` after a failed
/// `rmw_init_options_init`, and a host may build several contexts — but
/// the count is bounded by context count, not by message rate.
pub fn emit_distro_refusal(
    entry: GuardedEntry,
    baked: &str,
    runtime: &str,
    rcl_error_channel: crate::ffi::RclErrorChannel,
) {
    tracing::error!(
        entry = %entry.name(),
        baked_ros_distro = %baked,
        // Env-derived: rendered with control characters
        // escaped, so a hostile ROS_DISTRO cannot forge a second record.
        runtime_ros_distro = %crate::era_check::escape_control_chars(runtime),
        rcl_error_channel = %rcl_error_channel,
        built_for = %built_for(),
        "{DISTRO_MISMATCH_REFUSAL}"
    );
}

/// The load-time refusal a GENERATED build of a post-Jazzy era raises
/// when the runtime names no distro at all. A structured value, so every
/// part of it reaches the operator in its own field and a test pins the
/// whole verdict rather than a substring.
///
/// `baked` is the normalized claim this `.so` carries. `variable` is the
/// environment variable the process left unset
/// ([`RUNTIME_DISTRO_ENV`]). `remedy_distros` are REAL distro names taken
/// from the claim itself, so the setup file the operator reads is one that
/// exists on their machine: a literal claim names ONLY itself, and an
/// `era:<token>` claim names EVERY member of that era's admitted set (the one table
/// [`crate::era_check::era_claim_members`] owns) because the label is a
/// claim, never a distro name a shell can source, and any one member's
/// setup file is present only where that member is installed. The
/// layout-identical `era:lyrical` claim therefore points a Rolling-only
/// runtime at rolling as well as lyrical, never at lyrical alone.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UnsetDistroRefusal {
    baked: String,
    variable: &'static str,
    remedy_distros: Vec<String>,
}

impl UnsetDistroRefusal {
    /// The normalized distro claim baked into this `.so`.
    pub fn baked(&self) -> &str {
        &self.baked
    }

    /// The environment variable the runtime left unset.
    pub fn variable(&self) -> &'static str {
        self.variable
    }

    /// The distros the remedy names: always real distro names, never the
    /// `era:<token>` label a shell cannot source. One name for a literal
    /// claim, every layout-identical member for an `era:<token>` claim.
    pub fn remedy_distros(&self) -> &[String] {
        &self.remedy_distros
    }

    /// What fixes this, with real distro names in it and never a placeholder.
    /// The text is chosen by how many distros the claim names, which is what the
    /// code below branches on. ONE distro: a single line the operator can paste
    /// (`source /opt/ros/<distro>/setup.bash`). TWO OR MORE: each member's setup
    /// file, guidance rather than a pasteable line, since the members are
    /// layout-identical and only one of them is installed
    /// (`source the runtime distro's setup file: /opt/ros/A/setup.bash or
    /// /opt/ros/B/setup.bash`). The count differs by claim kind: a literal claim
    /// names only itself, so it is always one distro; an `era:<token>` claim
    /// names every layout-identical member of its era, so it can be two or more.
    pub fn remedy(&self) -> String {
        match self.remedy_distros.as_slice() {
            [only] => format!("source /opt/ros/{only}/setup.bash"),
            members => {
                let files: Vec<String> = members
                    .iter()
                    .map(|distro| format!("/opt/ros/{distro}/setup.bash"))
                    .collect();
                format!(
                    "source the runtime distro's setup file: {}",
                    files.join(" or ")
                )
            }
        }
    }

    /// The whole text rcl reports for this refusal: the constant paragraph
    /// plus the structured fields this string can carry per claim
    /// (`baked_ros_distro`, `missing_env`, `remedy`). It carries NO
    /// `entry=`: that value varies per call site while this text is cached
    /// once per claim, so it rides the tracing line
    /// ([`emit_unset_distro_refusal`]) and the paragraph points there. Pure,
    /// so a test can pin it per claim.
    pub fn rcl_error_message(&self) -> String {
        format!(
            "{UNSET_DISTRO_REFUSAL} baked_ros_distro={} missing_env={} remedy={}",
            self.baked,
            self.variable,
            self.remedy()
        )
    }

    /// [`Self::rcl_error_message`] as a C string, rendered ONCE for the
    /// claim THIS library bakes.
    ///
    /// Keyed on that claim, never on the verdict alone: the `test-seams`
    /// override makes the baked side vary WITHIN one process, and a
    /// verdict-only cell would hand every later refusal the FIRST
    /// override's distro name for the rest of the run, a cached lie about
    /// which library refused. A shipped `.so` carries exactly one claim, so
    /// it renders on the first refusal and hands rcl the same bytes forever
    /// after. Only [`Self::set_rcl_error_state`] may call it, on exactly
    /// that arm.
    fn cached_rcl_error_text(&self) -> &'static std::ffi::CStr {
        debug_assert_eq!(
            self.baked,
            crate::era_check::normalize_distro_claim(BUILT_FOR_DISTRO),
            "the cached rcl text belongs to this build's OWN claim"
        );
        static OWN_CLAIM: std::sync::OnceLock<std::ffi::CString> = std::sync::OnceLock::new();
        OWN_CLAIM
            .get_or_init(|| {
                // Through the SAME renderer the `&str` entry point uses, so
                // a NUL can never make the cached text unrenderable.
                crate::ffi::rcl_error_text(&self.rcl_error_message()).unwrap_or_else(|| {
                    c"rmw_cerulion: unset distro refusal text unrenderable".to_owned()
                })
            })
            .as_c_str()
    }

    /// Hand this refusal's reason to rcl's error channel, so rclpy and
    /// rclcpp report the paragraph and the remedy instead of "error not
    /// set", and report which channel the message reached.
    ///
    /// This library's own claim takes the cached, allocation-free entry
    /// point (the text is a build constant); a `test-seams` override, whose
    /// text is not `'static`, takes the rendering one.
    pub(crate) fn set_rcl_error_state(&self) -> crate::ffi::RclErrorChannel {
        if self.baked == crate::era_check::normalize_distro_claim(BUILT_FOR_DISTRO) {
            crate::ffi::rcutils_set_error_state_cstr(self.cached_rcl_error_text())
        } else {
            crate::ffi::rcutils_set_error_state_best_effort(&self.rcl_error_message())
        }
    }
}

/// The unset-distro refusal's paragraph: ONE constant for every guarded
/// entry point, like [`DISTRO_MISMATCH_REFUSAL`]. The baked claim, the
/// missing variable and the remedy ride the structured fields
/// [`emit_unset_distro_refusal`] renders, because the message itself must
/// stay a compile-time constant a log consumer can key on and the
/// tracing-discipline walk can see.
///
/// It names no `entry=` field, unlike [`DISTRO_MISMATCH_REFUSAL`]: the rcl
/// string this paragraph heads is rendered ONCE per the build's own claim
/// (the `set_rcl_error_state` cache) while the entry point varies per call
/// site, so a baked `entry=` would cache the first caller's entry as a lie
/// for every later refusal. The refusing entry point rides the tracing
/// line ([`emit_unset_distro_refusal`]) instead, which is why the
/// paragraph says the log line names it.
///
/// The mechanism sentence states BOTH reasons the refused set carries.
/// Kilted keeps Jazzy's 112-byte introspection stride and is refused only
/// by its 160-byte `rmw_init_options_t`; Lyrical and Rolling add the
/// 120-byte member stride on top. A reader on either side finds the reason
/// that is theirs.
pub const UNSET_DISTRO_REFUSAL: &str = concat!(
    "rmw_cerulion: this .so is built for the Kilted ABI or a later one, and this environment sets ",
    "no ROS_DISTRO (see missing_env=), so nothing states which distro the process is. Refusing at a ",
    "guarded entry point BEFORE touching the caller's memory; the log line names it. Kilted and ",
    "later lay out rmw_init_options_t in 160 bytes against the 168 of Jazzy and Iron, Kilted having ",
    "dropped localhost_only, so a process that is really running Jazzy or an earlier distro would ",
    "have its init options stamped at the wrong offsets. From Lyrical on the introspection ",
    "MessageMember stride is also 120 bytes against Jazzy's 112, so that process would have its ",
    "member array walked at this build's stride and crash at the first typed operation. Source the ",
    "runtime distro's setup file (see remedy=) so ROS_DISTRO names it, or rebuild rmw_cerulion ",
    "inside the distro this process runs."
);

/// Pure unset-distro classifier (oracle-testable, no env access).
///
/// `Some(refusal)` exactly when the runtime names NO distro and the baked
/// claim is a generated one the size-aware
/// [`crate::era_check::refuses_unnamed_runtime`] predicate refuses: the
/// distros `{kilted, lyrical, rolling}`, an era past Jazzy or the Jazzy era
/// with Kilted's 160-byte init-options layout. Three claims pass
/// deliberately:
/// - the VENDORED snapshot's unclaimed marker, whose whole purpose is a
///   development machine with no ROS environment (its C++ arm already
///   refuses an unnamed runtime, and its admission rule is untouched);
/// - the EMPTY claim, which build.rs never bakes (the override seam's
///   shape);
/// - a claim whose era neither table knows, which keeps the behaviour it
///   has today rather than inventing one for a name build.rs cannot bake.
///
/// A runtime that DOES name a distro belongs to
/// [`classify_distro_pair`]; the two verdicts are disjoint by
/// construction, which is why [`classify_load_refusal`] can ask them in
/// either order.
pub fn classify_unset_distro(baked: &str, runtime: Option<&str>) -> Option<UnsetDistroRefusal> {
    // A POSITIVE runtime claim is the mismatch classifier's business.
    // Normalized on this side too, so ` ` and `` count as no claim exactly
    // as they do there.
    if runtime
        .map(crate::era_check::normalize_distro_claim)
        .is_some_and(|runtime| !runtime.is_empty())
    {
        return None;
    }
    let baked = crate::era_check::normalize_distro_claim(baked);
    if baked.is_empty() || baked == VENDORED_DEV_DISTRO {
        return None;
    }
    // Resolve the claim to the CONCRETE distro names the remedy sources: a
    // literal claim names ONLY itself, an `era:<token>` label names EVERY
    // member of its era (all layout-identical, each with its own setup file
    // present only where it is installed). An unknown literal has no era and
    // admits.
    let remedy_distros: Vec<String> = match baked.strip_prefix(crate::era_check::ERA_CLAIM_PREFIX) {
        Some(token) => crate::era_check::era_claim_members(token)?
            .iter()
            .map(|member| (*member).to_string())
            .collect(),
        None => {
            crate::era_check::distro_era_rank(&baked)?;
            vec![baked.clone()]
        }
    };
    // The product predicate reads ONE concrete distro; the era's members are
    // layout-identical, so the first represents them all. It refuses EXACTLY
    // {kilted, lyrical, rolling} (an era past Jazzy, or the Jazzy era with a
    // non-Jazzy 160-byte layout).
    let representative = remedy_distros.first()?;
    if !crate::era_check::refuses_unnamed_runtime(representative) {
        return None;
    }
    Some(UnsetDistroRefusal {
        baked,
        variable: RUNTIME_DISTRO_ENV,
        remedy_distros,
    })
}

/// Why the load-time guard refuses this build in this environment. The
/// ONE verdict every guarded entry point asks for, so a reason added here
/// reaches all four exports instead of whichever one its author
/// remembered.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LoadRefusal {
    /// Both sides name a distro and the names contradict.
    DistroMismatch {
        /// The normalized claim this `.so` carries.
        baked: String,
        /// The normalized runtime `ROS_DISTRO`.
        runtime: String,
    },
    /// A generated post-Jazzy build under a runtime that names no distro.
    UnsetDistro(UnsetDistroRefusal),
}

/// The ONE pure load-time verdict: the positive contradiction
/// ([`classify_distro_pair`]) or the unnamed runtime
/// ([`classify_unset_distro`]). At most one can apply, since the first
/// needs a named runtime and the second needs an unnamed one, so the order is
/// documentation, not precedence.
pub fn classify_load_refusal(baked: &str, runtime: Option<&str>) -> Option<LoadRefusal> {
    if let Some((baked, runtime)) = classify_distro_pair(baked, runtime) {
        return Some(LoadRefusal::DistroMismatch { baked, runtime });
    }
    classify_unset_distro(baked, runtime).map(LoadRefusal::UnsetDistro)
}

/// Env-reading half: [`classify_load_refusal`] against the process's
/// `ROS_DISTRO`. This is what every guarded rmw entry point calls.
/// Reads the ENVIRONMENT only, never a byte of any caller-supplied
/// struct, which is what lets the guard run before an entry point
/// touches memory whose layout the runtime distro decides.
pub fn runtime_load_refusal(baked: &str) -> Option<LoadRefusal> {
    // `var_os`, not `var`: a NON-UTF-8 value is a positive claim the
    // classifier cannot recognise, so it must REFUSE as a contradiction
    // rather than fold into the unnamed-runtime arm. The lossy rendering
    // carries U+FFFD and therefore equals no known name.
    let runtime = std::env::var_os(RUNTIME_DISTRO_ENV).map(|v| v.to_string_lossy().into_owned());
    classify_load_refusal(baked, runtime.as_deref())
}

/// Emit [`UNSET_DISTRO_REFUSAL`] at `error!` naming the refusing entry
/// point, the baked claim, the variable the environment did not set, the
/// remedy command with the real distro name in it, and whether rcl's
/// error channel received the reason. A `{CONST}` capture, never a
/// `"{}"` pass-through, and `built_for` renders LAST exactly as the
/// mismatch refusal does.
///
/// Not flood-latched, for the same reason the mismatch refusal is not:
/// these four exports are called per CONTEXT at process start-up, never
/// per message, so there is no cadence to suppress.
pub fn emit_unset_distro_refusal(
    entry: GuardedEntry,
    refusal: &UnsetDistroRefusal,
    rcl_error_channel: crate::ffi::RclErrorChannel,
) {
    tracing::error!(
        entry = %entry.name(),
        baked_ros_distro = %refusal.baked(),
        missing_env = %refusal.variable(),
        remedy = %refusal.remedy(),
        rcl_error_channel = %rcl_error_channel,
        built_for = %built_for(),
        "{UNSET_DISTRO_REFUSAL}"
    );
}

/// Pure banner predicate: should `rmw_init` announce, loudly, that this
/// binary carries UNCLAIMED bindings while the runtime environment
/// names a real distro?
///
/// The banner runs only where the guard ADMITTED an unclaimed build —
/// the vendored snapshot under its own era (`lyrical`/`rolling`; any
/// other named runtime is refused before this is consulted) — and
/// silently running bindings never verified against a real install of
/// that distro is a dev convenience, never a deployment posture, so the
/// admission is announced. True iff the (normalized) baked claim is
/// absent/unclaimed AND the trimmed runtime `ROS_DISTRO` is non-empty;
/// the empty spelling is kept for the override seam (build.rs never
/// bakes it — a generated build always carries a claim). An ACTIVE
/// claim (a named distro, an `era:` label, the test-seams override)
/// never triggers it: that posture belongs to the refusal guard.
pub fn warns_unclaimed_bindings(baked: &str, runtime: Option<&str>) -> bool {
    // The ONE normalization on the baked side too: the
    // classifier normalizes it, so an odd spelling of the unclaimed
    // marker must not be admitted there yet un-announced here.
    let baked = crate::era_check::normalize_distro_claim(baked);
    (baked.is_empty() || baked == VENDORED_DEV_DISTRO)
        && runtime.map(str::trim).is_some_and(|r| !r.is_empty())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_seams::EnvVarGuard;
    use serial_test::serial;
    use tracing_test::traced_test;

    #[test]
    fn the_refusal_rcl_text_is_built_once_per_verdict() {
        // A real-time allocation hazard: the C++ gate sits
        // on the per-MESSAGE resolve path, so its rcl text must be
        // rendered ONCE, not formatted per refusal. Pointer identity is
        // the oracle a `format!`-per-call cannot satisfy — it could not
        // even return `&'static`.
        let a = CppBridgeGate::RefuseVendoredUnnamedRuntime.rcl_error_text();
        let b = CppBridgeGate::RefuseVendoredUnnamedRuntime.rcl_error_text();
        assert!(
            std::ptr::eq(a, b),
            "the cached rcl text must be the SAME object on every refusal"
        );
        let a = a.to_string_lossy();
        // EXACT, not a prefix: the whole text rcl would report.
        assert_eq!(
            a.as_ref(),
            format!(
                "{CPP_BRIDGE_VENDORED_UNNAMED_RUNTIME_REFUSAL} built_for={} \
                 verdict=RefuseVendoredUnnamedRuntime",
                built_for()
            ),
            "the cached rcl text for RefuseVendoredUnnamedRuntime is wrong"
        );
    }

    #[test]
    fn the_vendored_cpp_arm_needs_a_positive_runtime_claim() {
        // Hand oracle over every input of the pure gate: a vendored build
        // with the bypass off admits the C++ arm only when the runtime
        // admits; everything else passes through.
        use CppBridgeGate::{RefuseVendoredUnnamedRuntime, Supported};
        use CppBypassMode::{Off, TestSilent};
        let cases: &[(CppBridgeGate, CppBypassMode, bool, bool, CppBridgeGate)] = &[
            (Supported, Off, true, false, RefuseVendoredUnnamedRuntime),
            (Supported, Off, true, true, Supported),
            (Supported, Off, false, false, Supported),
            (Supported, TestSilent, true, false, Supported),
            // An ALREADY-refusing verdict passes through unchanged, whatever
            // the vendored bits say.
            (
                RefuseVendoredUnnamedRuntime,
                Off,
                true,
                false,
                RefuseVendoredUnnamedRuntime,
            ),
            (
                RefuseVendoredUnnamedRuntime,
                Off,
                true,
                true,
                RefuseVendoredUnnamedRuntime,
            ),
        ];
        for (gate, bypass, vendored, admits, want) in cases {
            assert_eq!(
                gate_vendored_cpp_arm(*gate, *bypass, *vendored, *admits),
                *want,
                "gate={gate:?} bypass={bypass:?} vendored={vendored} admits={admits}"
            );
        }
        // The pure admission over the runtime names: only the snapshot's
        // era members, case-insensitively and trimmed, admit.
        for (runtime, want) in [
            (None, false),
            (Some(""), false),
            (Some("   "), false),
            (Some("jazzy"), false),
            (Some("kilted"), false),
            (Some("humble"), false),
            (Some("lyrical"), true),
            (Some("LYRICAL"), true),
            (Some(" rolling "), true),
        ] {
            assert_eq!(
                runtime_admits_vendored_snapshot(runtime),
                want,
                "runtime={runtime:?}"
            );
        }
    }

    #[test]
    fn the_vendored_unnamed_runtime_refusal_rcl_text_is_cached_and_per_verdict() {
        let a = CppBridgeGate::RefuseVendoredUnnamedRuntime.rcl_error_text();
        let b = CppBridgeGate::RefuseVendoredUnnamedRuntime.rcl_error_text();
        assert!(
            std::ptr::eq(a, b),
            "the cached rcl text must be the SAME object"
        );
        assert_eq!(
            a.to_string_lossy().as_ref(),
            format!(
                "{CPP_BRIDGE_VENDORED_UNNAMED_RUNTIME_REFUSAL} built_for={} verdict=RefuseVendoredUnnamedRuntime",
                built_for()
            )
        );
        // Every refusal paragraph carries the one marker the refusal tests
        // key on.
        assert!(CPP_BRIDGE_VENDORED_UNNAMED_RUNTIME_REFUSAL
            .contains("refusing the rclcpp (C++ typesupport) path"));
    }

    #[test]
    fn classifier_refuses_only_a_positive_contradiction() {
        // Hand oracle vectors — every arm of the rule, both verdicts.
        type Case<'a> = (&'a str, Option<&'a str>, Option<(String, String)>);
        let mismatch = |b: &str, r: &str| Some((b.to_string(), r.to_string()));
        let cases: &[Case] = &[
            // Positive contradiction: refuse, naming both.
            ("jazzy", Some("foxy"), mismatch("jazzy", "foxy")),
            ("foxy", Some("jazzy"), mismatch("foxy", "jazzy")),
            // Agreement passes.
            ("jazzy", Some("jazzy"), None),
            // Whitespace never manufactures a refusal.
            ("jazzy", Some(" jazzy "), None),
            // NEITHER does case, on either operand — an odd
            // env spelling must not refuse a COMPATIBLE library.
            ("jazzy", Some("JAZZY "), None),
            (" JAZZY", Some("jazzy"), None),
            // … and normalization never MASKS a genuine mismatch.
            ("jazzy", Some(" FOXY "), mismatch("jazzy", "foxy")),
            // Fingerprint-derived era claims compare by era MEMBERSHIP
            // (a distro-less generated build bakes
            // `era:<token>`, never the unclaimed marker): members of
            // the claimed era are admitted …
            ("era:jazzy", Some("jazzy"), None),
            ("era:lyrical", Some("rolling"), None),
            ("era:lyrical", Some("lyrical"), None),
            // … membership is LAYOUT-identity, not fingerprint-identity
            // because kilted shares jazzy's fingerprint but
            // NOT its rmw_init_options_t layout (168 vs 160), so an
            // era:jazzy label must REFUSE it — reverting the kilted handling
            // fails here …
            ("era:jazzy", Some("kilted"), mismatch("era:jazzy", "kilted")),
            (
                "Era:Jazzy",
                Some(" KILTED "),
                mismatch("era:jazzy", "kilted"),
            ),
            // … normalization applies to era claims too …
            ("Era:Lyrical", Some(" ROLLING "), None),
            // … and anything OUTSIDE the era refuses, naming the era
            // claim and the runtime distro — unknown names included.
            ("era:jazzy", Some("foxy"), mismatch("era:jazzy", "foxy")),
            (
                "era:jazzy",
                Some("lyrical"),
                mismatch("era:jazzy", "lyrical"),
            ),
            (
                "era:lyrical",
                Some("jazzy"),
                mismatch("era:lyrical", "jazzy"),
            ),
            ("era:jazzy", Some("m_next"), mismatch("era:jazzy", "m_next")),
            // A LITERAL claim admits its
            // layout-identical siblings — build.rs bakes the concrete
            // `lyrical` / `rolling` under a named ROS_DISTRO, and the two
            // are byte-identical, so neither refuses the other …
            ("lyrical", Some("rolling"), None),
            ("rolling", Some("lyrical"), None),
            ("Rolling", Some(" LYRICAL "), None),
            // … while the literal jazzy/kilted pair stays SEPARATED on
            // the literal path too (168 vs 160) …
            ("jazzy", Some("kilted"), mismatch("jazzy", "kilted")),
            ("kilted", Some("jazzy"), mismatch("kilted", "jazzy")),
            // … and layout identity never crosses eras.
            ("lyrical", Some("jazzy"), mismatch("lyrical", "jazzy")),
            ("rolling", Some("kilted"), mismatch("rolling", "kilted")),
            ("jazzy", Some("rolling"), mismatch("jazzy", "rolling")),
            // Absent / empty runtime claim passes.
            ("jazzy", None, None),
            ("jazzy", Some(""), None),
            ("jazzy", Some("   "), None),
            // The EMPTY spelling (a build that made no claim at all)
            // never refuses …
            ("", Some("foxy"), None),
            // … but the unclaimed marker names the vendored snapshot —
            // the ROLLING-era ABI — so it admits exactly that era's
            // layout-identical members and refuses every other NAMED
            // runtime (a blanket admission would
            // let a vendored .so run under jazzy and scribble rolling
            // offsets into Jazzy's rmw_init_options_t).
            (VENDORED_DEV_DISTRO, Some("rolling"), None),
            (VENDORED_DEV_DISTRO, Some("lyrical"), None),
            (VENDORED_DEV_DISTRO, Some(" Rolling "), None),
            (
                VENDORED_DEV_DISTRO,
                Some("jazzy"),
                mismatch(VENDORED_DEV_DISTRO, "jazzy"),
            ),
            (
                VENDORED_DEV_DISTRO,
                Some("kilted"),
                mismatch(VENDORED_DEV_DISTRO, "kilted"),
            ),
            (
                VENDORED_DEV_DISTRO,
                Some("foxy"),
                mismatch(VENDORED_DEV_DISTRO, "foxy"),
            ),
            (
                VENDORED_DEV_DISTRO,
                Some("m_next"),
                mismatch(VENDORED_DEV_DISTRO, "m_next"),
            ),
            // … while an ABSENT runtime still admits it (dev convenience:
            // no ROS environment at all).
            (VENDORED_DEV_DISTRO, None, None),
            (VENDORED_DEV_DISTRO, Some("  "), None),
            // An era claim under an absent/blank runtime admits too — the
            // absence check must precede the era branch.
            ("era:lyrical", None, None),
            ("era:lyrical", Some(" "), None),
            // Trimmed runtime still refuses when genuinely different.
            ("jazzy", Some(" foxy "), mismatch("jazzy", "foxy")),
        ];
        for (baked, runtime, expected) in cases {
            assert_eq!(
                classify_distro_pair(baked, *runtime),
                *expected,
                "baked={baked:?} runtime={runtime:?}"
            );
        }
    }

    #[test]
    fn the_baked_distro_is_a_normalization_fixed_point() {
        // build.rs bakes either the literal "vendored-dev" or
        // the checker's NORMALIZED claim, so the baked value is always
        // already canonical (trimmed, ASCII-lowercase). Trivially green
        // on dev builds (vendored-dev); BITES in a container lane whose
        // env spells the distro oddly — the raw-bake defect class at
        // the build.rs call site, which the pure era_check arm cannot
        // see.
        assert_eq!(
            BUILT_FOR_DISTRO,
            crate::era_check::normalize_distro_claim(BUILT_FOR_DISTRO)
        );
    }

    #[test]
    fn the_cpp_bypass_is_cfg_test_silent_or_seams_loud_never_free() {
        // test-seams is a PUBLIC feature, so the bypass must
        // never be free with it — cfg(test) proper bypasses silently
        // (unreachable by any shipped artifact), the feature path
        // bypasses LOUDLY (a latched warn: head + decades), and everything
        // else is Off. Args: (BindingsSource, TestSurface) — each derived
        // ONCE from its cfg, so they cannot be passed swapped.
        use super::BindingsSource::*;
        use super::CppBypassMode::*;
        use super::TestSurface;
        assert_eq!(
            classify_cpp_bypass(Vendored, TestSurface::CfgTest),
            TestSilent
        );
        // The ONE derivations, pinned to hand facts about THIS compilation:
        // the lib's unit tests are `cfg(test)`, and the cfg naming the
        // bindings source must agree with the env string baked beside it.
        assert_eq!(test_surface(), TestSurface::CfgTest);
        assert_eq!(bindings_source() == Vendored, BINDINGS_SOURCE == "vendored");
        assert_eq!(
            classify_cpp_bypass(Vendored, TestSurface::SeamsFeature),
            SeamsLoud,
            "a seams build without cfg(test) — e2e binaries AND a \
             hand-built seams cdylib — must be the LOUD mode"
        );
        assert_eq!(classify_cpp_bypass(Vendored, TestSurface::None), Off);
        // Generated bindings never bypass, whatever the test bits say.
        for surface in [
            TestSurface::None,
            TestSurface::CfgTest,
            TestSurface::SeamsFeature,
        ] {
            assert_eq!(classify_cpp_bypass(Generated, surface), Off);
        }
        // The bypass warn names the three facts an operator needs.
        for phrase in [
            "test-seams C++ bypass active",
            "must never deploy",
            "Build without ",
        ] {
            assert!(
                CPP_BYPASS_SEAMS_WARN.contains(phrase),
                "seams warn must contain {phrase:?}"
            );
        }
    }

    #[test]
    fn the_cpp_bridge_gate_admits_every_era_the_mirror_is_shaped_for() {
        // One build can only exercise one input combination (the cfgs
        // are fixed at compile time), so the classifier is pinned on
        // ALL of them — the Jazzy container lane executes the Supported
        // arm; a lane for another era executes the same arm with its own
        // mirror shape. Args: (CppBypassMode, CIntrospectionEra).
        // Jazzy and Kilted, the shape the mirror was first written for:
        assert_eq!(
            classify_cpp_bridge(CppBypassMode::Off, CIntrospectionEra::Jazzy),
            CppBridgeGate::Supported
        );
        // Humble/Iron: the message mirrors drop `is_key_` and
        // `has_any_key_member_` under the same cfg that classifies this
        // era; the service mirror's `event_members_` hangs on its own
        // capability (Iron has it, Humble does not).
        assert_eq!(
            classify_cpp_bridge(CppBypassMode::Off, CIntrospectionEra::PreJazzy),
            CppBridgeGate::Supported,
            "a Humble/Iron build compiles the pre-Iron-shaped C++ mirror"
        );
        // Foxy/Galactic: the mirror drops `fetch_function` and
        // `assign_function` under the same cfg that classifies this era and
        // closes at 96 bytes, so the build is admitted; the one member kind
        // with no accessor there, a `std::vector<bool>`, is read and filled
        // by the bridge through the compiled shim, not refused per build.
        assert_eq!(
            classify_cpp_bridge(CppBypassMode::Off, CIntrospectionEra::PreGalactic),
            CppBridgeGate::Supported,
            "a Foxy/Galactic build compiles the 96-byte C++ mirror"
        );
        // Post-Jazzy (Lyrical/Rolling): the mirror carries the appended
        // `is_rosidl_buffer_` under the same capability cfg that classifies
        // this era, so its stride is the distro's 120 bytes and the arm is
        // Supported; the compile-time size pins in `ffi/introspection_cpp.rs`
        // hold the two in lockstep.
        assert_eq!(
            classify_cpp_bridge(CppBypassMode::Off, CIntrospectionEra::PostJazzy),
            CppBridgeGate::Supported,
            "a Lyrical/Rolling build compiles the Lyrical-shaped C++ mirror"
        );
        // The vendored-TEST bypass (test surface only — the
        // bypass mode is TestSilent or SeamsLoud, never Off, on a
        // vendored test surface): hand-built fixtures are
        // layout-self-consistent, so every test target stays
        // Supported whatever the capability bits say …
        for bypass in [CppBypassMode::TestSilent, CppBypassMode::SeamsLoud] {
            for era in [
                CIntrospectionEra::PreGalactic,
                CIntrospectionEra::PreJazzy,
                CIntrospectionEra::Jazzy,
                CIntrospectionEra::PostJazzy,
            ] {
                assert_eq!(
                    classify_cpp_bridge(bypass, era),
                    CppBridgeGate::Supported,
                    "vendored-test bypass: {bypass:?} {era:?}"
                );
            }
        }
        // … and a SHIPPED vendored cdylib (no test features, the bypass
        // Off) classifies by its ROLLING-pinned bits as Supported too: the
        // snapshot IS the Lyrical-era layout, and the era guard refuses it
        // at init under any other named runtime.
        assert_eq!(
            classify_cpp_bridge(CppBypassMode::Off, CIntrospectionEra::PostJazzy),
            CppBridgeGate::Supported,
            "a vendored-dev .so admits the C++ arm on its own era"
        );
        // The call-site seam over THIS build (the resolver's wiring needs
        // executing coverage): a vendored build carries the
        // rolling-era C introspection shape, so it classifies PostJazzy; with
        // the bypass off the wired seam then equals the pure vendored gate
        // over the CURRENT environment (a runtime naming lyrical or rolling
        // admits, anything else refuses), so this pin holds whatever
        // `ROS_DISTRO` the process carries.
        if bindings_source() == BindingsSource::Vendored {
            assert_eq!(c_introspection_era(), CIntrospectionEra::PostJazzy);
            assert_eq!(
                cpp_bridge_gate_for(CppBypassMode::Off),
                gate_vendored_cpp_arm(
                    CppBridgeGate::Supported,
                    CppBypassMode::Off,
                    true,
                    vendored_runtime_admits()
                ),
                "the wired seam must agree with the pure vendored gate over the cached admission"
            );
        }
        assert_eq!(
            cpp_bridge_gate_for(CppBypassMode::TestSilent),
            CppBridgeGate::Supported
        );
        assert_eq!(
            cpp_bridge_gate_for(CppBypassMode::SeamsLoud),
            CppBridgeGate::Supported
        );
        // The ONE refusing verdict names the build posture, what it would
        // have misread, the remedy and the unaffected consumers, the four
        // things an operator needs, and the verdict-to-message seam agrees.
        for phrase in [
            "vendored bindings snapshot",
            "names no ROS distro the snapshot admits",
            "refusing the rclcpp (C++ typesupport) path at registration",
            "Set ROS_DISTRO to the running distro",
            "C-typesupport consumers are unaffected",
        ] {
            assert!(
                CPP_BRIDGE_VENDORED_UNNAMED_RUNTIME_REFUSAL.contains(phrase),
                "the vendored-runtime refusal must contain {phrase:?}"
            );
        }
        assert_eq!(CppBridgeGate::Supported.refusal_message(), None);
        assert_eq!(
            CppBridgeGate::RefuseVendoredUnnamedRuntime.refusal_message(),
            Some(CPP_BRIDGE_VENDORED_UNNAMED_RUNTIME_REFUSAL)
        );
    }

    #[test]
    fn a_generated_bindings_binary_never_bakes_the_unclaimed_marker() {
        // A distro-less GENERATED build must not bake
        // the unclaimed marker and run under every distro despite
        // carrying one distro's real ABI. build.rs derives an era
        // claim from the fingerprint (or fails the build), so a
        // generated binary is NEVER unclaimed. Trivially green on the
        // vendored dev path; BITES in the container lanes (generated
        // bindings) — a bake-the-marker call-site defect class a
        // vendored-only build cannot see (the pure-seam
        // case is caught by the era_claim_for_observed oracles).
        assert!(
            BINDINGS_SOURCE == "vendored" || BUILT_FOR_DISTRO != VENDORED_DEV_DISTRO,
            "generated bindings must never bake the unclaimed marker:              bindings_source={BINDINGS_SOURCE} built_for_distro={BUILT_FOR_DISTRO}"
        );
    }

    #[test]
    fn a_vendored_bindings_binary_never_carries_a_distro_claim() {
        // Arm (a) catches baking the raw build
        // env: the claim derives from the SELECTED bindings source, and
        // rolling-shaped vendored bindings labeled with a real distro
        // name would make the load-time guard VOUCH for exactly the
        // skew it exists to refuse. Trivially green when ROS_DISTRO was
        // unset at build time; the discriminating run is
        // `ROS_DISTRO=foxy cargo test -p rmw_cerulion --lib` — build.rs
        // re-runs (rerun-if-env-changed=ROS_DISTRO) and a variant that
        // bakes the env fails here with "foxy". A generated lane (the
        // Jazzy container) passes via the first disjunct.
        //
        // That recipe WORKS only because the two
        // fixtures it drives name an admitted runtime for the duration
        // of their own setup call (`rmw_init_refuses_a_baked_runtime_-
        // distro_mismatch` unsets `ROS_DISTRO`; the era-guard binary's
        // `initialized_options` sets an admitted one). It is a
        // DISCRIMINATOR for this assertion, not a general invocation:
        // running the rest of the crate's suite under a contradicting
        // `ROS_DISTRO` is refused BY DESIGN — see the "Consequence for
        // the test suite" paragraph in docs/internals/rmw.md.
        assert!(
            BINDINGS_SOURCE == "generated" || BUILT_FOR_DISTRO == VENDORED_DEV_DISTRO,
            "vendored bindings must bake the unclaimed marker, got a distro claim: \
             bindings_source={BINDINGS_SOURCE} built_for_distro={BUILT_FOR_DISTRO}"
        );
    }

    #[test]
    fn unclaimed_bindings_admit_only_the_snapshots_era_and_are_announced() {
        // The unclaimed marker is the vendored
        // ROLLING-era snapshot, so it is ADMITTED under that era's
        // layout-identical members only …
        assert_eq!(
            classify_distro_pair(VENDORED_DEV_DISTRO, Some("rolling")),
            None
        );
        // … and REFUSED under any other named distro — a
        // blanket admission would let it scribble rolling offsets into a Jazzy
        // host's init options before dying at the first typed operation.
        assert_eq!(
            classify_distro_pair(VENDORED_DEV_DISTRO, Some("foxy")),
            Some((VENDORED_DEV_DISTRO.to_string(), "foxy".to_string()))
        );
        // … and where it IS admitted the admission is ANNOUNCED: an
        // unclaimed bake + a named runtime trips the banner predicate
        // (the predicate itself is claim-shape-only — it also fires for
        // the empty spelling, which only the override seam can produce).
        assert!(warns_unclaimed_bindings(VENDORED_DEV_DISTRO, Some("foxy")));
        assert!(warns_unclaimed_bindings("", Some("foxy")));
        // The baked side is normalized here exactly as the
        // classifier normalizes it — an odd spelling of the marker is
        // announced, never admitted-yet-silent.
        assert!(warns_unclaimed_bindings(" Vendored-Dev ", Some("rolling")));
        // No announcement without a runtime distro claim …
        assert!(!warns_unclaimed_bindings(VENDORED_DEV_DISTRO, None));
        assert!(!warns_unclaimed_bindings(VENDORED_DEV_DISTRO, Some("   ")));
        // … nor while an ACTIVE claim is in force (a claimed build, or
        // the test-seams override shape): that posture belongs to the
        // refusal guard.
        assert!(!warns_unclaimed_bindings("jazzy", Some("jazzy")));
        assert!(!warns_unclaimed_bindings("jazzy", Some("foxy")));
    }

    #[test]
    #[serial]
    fn env_wrapper_reads_ros_distro_through_the_classifier() {
        {
            let _g = EnvVarGuard::set("ROS_DISTRO", "foxy");
            assert_eq!(
                runtime_distro_mismatch("jazzy"),
                Some(("jazzy".to_string(), "foxy".to_string()))
            );
            assert_eq!(runtime_distro_mismatch("foxy"), None);
            // The unclaimed marker under a NAMED non-rolling
            // runtime is a positive contradiction.
            assert_eq!(
                runtime_distro_mismatch(VENDORED_DEV_DISTRO),
                Some((VENDORED_DEV_DISTRO.to_string(), "foxy".to_string()))
            );
        }
        {
            let _g = EnvVarGuard::set("ROS_DISTRO", "rolling");
            assert_eq!(runtime_distro_mismatch(VENDORED_DEV_DISTRO), None);
        }
        {
            let _g = EnvVarGuard::unset(RUNTIME_DISTRO_ENV);
            // The MISMATCH classifier still admits an unnamed runtime for
            // every claim: it refuses only a positive contradiction.
            assert_eq!(runtime_distro_mismatch("jazzy"), None);
            assert_eq!(runtime_distro_mismatch(VENDORED_DEV_DISTRO), None);
            assert_eq!(runtime_distro_mismatch("lyrical"), None);
            // The combined verdict the guarded exports actually ask is the
            // one that refuses there, and only for a generated post-Jazzy
            // claim.
            assert_eq!(
                runtime_load_refusal("lyrical"),
                Some(LoadRefusal::UnsetDistro(UnsetDistroRefusal {
                    baked: "lyrical".to_string(),
                    variable: "ROS_DISTRO",
                    remedy_distros: vec!["lyrical".to_string()],
                }))
            );
            assert_eq!(runtime_load_refusal("jazzy"), None);
            assert_eq!(runtime_load_refusal(VENDORED_DEV_DISTRO), None);
        }
    }

    /// The unset-distro refusal paragraph a user reads, TYPED HERE, word for
    /// word, so the arms below judge the emitted text against something the
    /// code under test cannot move. A deliberate rewrite updates this literal
    /// and its twin in `tests/rmw_era_guard_test.rs` in the same commit.
    const TYPED_UNSET_PARAGRAPH: &str = concat!(
    "rmw_cerulion: this .so is built for the Kilted ABI or a later one, and this environment sets no ",
    "ROS_DISTRO (see missing_env=), so nothing states which distro the process is. Refusing at a guarded ",
    "entry point BEFORE touching the caller's memory; the log line names it. Kilted and later lay out ",
    "rmw_init_options_t in 160 bytes against the 168 of Jazzy and Iron, Kilted having dropped ",
    "localhost_only, so a process that is really running Jazzy or an earlier distro would have its init ",
    "options stamped at the wrong offsets. From Lyrical on the introspection MessageMember stride is also ",
    "120 bytes against Jazzy's 112, so that process would have its member array walked at this build's ",
    "stride and crash at the first typed operation. Source the runtime distro's setup file (see remedy=) ",
    "so ROS_DISTRO names it, or rebuild rmw_cerulion inside the distro this process runs.",
    );

    #[test]
    fn an_unnamed_runtime_refuses_exactly_kilted_lyrical_rolling() {
        // The refused set, EXACTLY: a generated build baked for kilted,
        // lyrical or rolling refuses an unnamed runtime; jazzy and every
        // earlier distro (iron, humble, galactic, foxy) admit. The set is
        // READ from the product predicate over every distro the era table
        // knows, never typed here.
        use std::collections::BTreeSet;
        let want = BTreeSet::from(["kilted", "lyrical", "rolling"]);
        let refusing: BTreeSet<&str> = crate::era_check::DISTRO_ERAS
            .iter()
            .map(|(name, _)| *name)
            .filter(|name| crate::era_check::refuses_unnamed_runtime(name))
            .collect();
        assert_eq!(
            refusing, want,
            "the unset-distro refusing set must be exactly kilted, lyrical, rolling"
        );
        // Kilted and Jazzy share an era RANK, so the set cannot be a rank
        // cut: only the init-options size (160 vs 168) separates them.
        assert_eq!(
            crate::era_check::distro_era_rank("kilted"),
            crate::era_check::distro_era_rank("jazzy"),
            "kilted and jazzy share a rank; the refusing set is not a bare rank cut"
        );
        // Through the REAL classifier, over every claim shape and every
        // spelling of an unnamed runtime.
        for runtime in [None, Some(""), Some("   ")] {
            for (distro, _) in crate::era_check::DISTRO_ERAS {
                assert_eq!(
                    classify_unset_distro(distro, runtime).is_some(),
                    refusing.contains(distro),
                    "literal `{distro}` runtime {runtime:?}"
                );
            }
            // An `era:<token>` label resolves to its representative concrete
            // distro and follows that distro's verdict.
            for (token, members) in crate::era_check::ERA_CLAIM_ADMITTED_MEMBERS {
                let claim = format!("{}{token}", crate::era_check::ERA_CLAIM_PREFIX);
                let representative = members.first().copied().expect("a token names a member");
                assert_eq!(
                    classify_unset_distro(&claim, runtime).is_some(),
                    refusing.contains(representative),
                    "`{claim}` (representative `{representative}`) runtime {runtime:?}"
                );
            }
        }
        // The WHOLE refusal for each refusing distro: baked as baked, the
        // variable unset, and a remedy naming a real distro (Kilted included).
        for distro in ["kilted", "lyrical", "rolling"] {
            let refusal = classify_unset_distro(distro, None)
                .unwrap_or_else(|| panic!("`{distro}` must refuse an unnamed runtime"));
            assert_eq!(refusal.baked(), distro, "{distro}");
            assert_eq!(refusal.variable(), RUNTIME_DISTRO_ENV, "{distro}");
            assert_eq!(
                refusal.remedy(),
                format!("source /opt/ros/{distro}/setup.bash"),
                "{distro}"
            );
        }
    }

    /// The `rmw_init_options_t` size each distro lays out, in bytes, TYPED
    /// HERE from the LP64 arithmetic `ffi/era_pins.rs` pins: pre-Iron 104
    /// (Foxy, Galactic, Humble), iron-jazzy 168 (Iron, Jazzy), and the
    /// kilted-and-later 160 that dropped `localhost_only` (Kilted, Lyrical,
    /// Rolling). Indexed by distro, because the size is what separates
    /// Kilted from Jazzy at their shared era rank.
    const INIT_OPTIONS_SIZE_BY_DISTRO: [(&str, usize); 8] = [
        ("foxy", 104),
        ("galactic", 104),
        ("humble", 104),
        ("iron", 168),
        ("jazzy", 168),
        ("kilted", 160),
        ("lyrical", 160),
        ("rolling", 160),
    ];

    /// The kilted-and-later layout, the one the refusal rests on.
    const KILTED_AND_LATER_INIT_OPTIONS_SIZE: usize = 160;

    #[test]
    fn the_unset_distro_refusing_set_is_the_160_byte_init_options_layout() {
        // DERIVATION 2, independent of the product and able to disagree with
        // it. The refusing set is the distros whose `rmw_init_options_t` is
        // the kilted-and-later 160-byte layout, read from the size table
        // typed above (the `ffi/era_pins.rs` arithmetic), never from
        // era_check's rank or its `CLAIM_INIT_OPTIONS_SIZE`. Member stride is
        // NOT used: it is 112 for both Jazzy and Kilted, so it cannot carry
        // Kilted; only the init-options size does.
        use std::collections::BTreeSet;
        let want = BTreeSet::from(["kilted", "lyrical", "rolling"]);
        let by_size: BTreeSet<&str> = INIT_OPTIONS_SIZE_BY_DISTRO
            .iter()
            .filter(|(_, size)| *size == KILTED_AND_LATER_INIT_OPTIONS_SIZE)
            .map(|(name, _)| *name)
            .collect();
        // DERIVATION 1, the product predicate over the same distros.
        let by_predicate: BTreeSet<&str> = crate::era_check::DISTRO_ERAS
            .iter()
            .map(|(name, _)| *name)
            .filter(|name| crate::era_check::refuses_unnamed_runtime(name))
            .collect();
        assert_eq!(
            by_size, want,
            "the 160-byte init-options layout is not {{kilted, lyrical, rolling}}; the size table \
             here or the era_pins pins moved"
        );
        assert_eq!(
            by_predicate, want,
            "era_check::refuses_unnamed_runtime is not {{kilted, lyrical, rolling}}; DISTRO_ERAS \
             or CLAIM_INIT_OPTIONS_SIZE moved"
        );
        // The two must AGREE; on a disagreement the message names which side
        // moved so the fix is unambiguous.
        assert_eq!(
            by_size, by_predicate,
            "the two derivations disagree: the era_pins size table gives {by_size:?} and the \
             era_check predicate gives {by_predicate:?}; reconcile era_pins (this table) with \
             era_check (rank + init-options size)"
        );

        // BOTH SIDES of the byte limit: the 160-byte layout refuses, the
        // 168-byte one admits. Kilted (160) refuses and Jazzy (168) admits
        // at the SAME era rank, which is the whole point of the size split.
        for (distro, size) in INIT_OPTIONS_SIZE_BY_DISTRO {
            assert_eq!(
                crate::era_check::refuses_unnamed_runtime(distro),
                size == KILTED_AND_LATER_INIT_OPTIONS_SIZE,
                "`{distro}` lays out {size} bytes"
            );
        }
        assert!(
            crate::era_check::refuses_unnamed_runtime("kilted"),
            "kilted (160) refuses"
        );
        assert!(
            !crate::era_check::refuses_unnamed_runtime("jazzy"),
            "jazzy (168) admits at the same rank"
        );

        // The typed table is not free-floating. For the jazzy/kilted pair
        // `era_pins.rs` exposes a size, the typed size must equal it (a
        // second source than era_check's own `CLAIM_INIT_OPTIONS_SIZE`).
        let size_for = |distro: &str| {
            INIT_OPTIONS_SIZE_BY_DISTRO
                .iter()
                .find(|(d, _)| *d == distro)
                .map(|(_, size)| *size)
                .unwrap_or_else(|| panic!("the size table has no distro `{distro}`"))
        };
        for distro in ["iron", "jazzy", "kilted"] {
            assert_eq!(
                crate::ffi::era_pins::init_options_size_for_claim(distro),
                Some(size_for(distro)),
                "era_pins and the typed table disagree on `{distro}`'s init-options size"
            );
        }
        // And for the era THIS build compiles against, where a cfg makes the
        // size unambiguous, the typed size equals the real struct.
        #[cfg(cerulion_has_is_rosidl_buffer)]
        assert_eq!(
            std::mem::size_of::<crate::ffi::rmw_init_options_t>(),
            KILTED_AND_LATER_INIT_OPTIONS_SIZE,
            "a Lyrical/Rolling build must lay out the 160-byte init options"
        );
        #[cfg(not(cerulion_has_discovery_options))]
        assert_eq!(
            std::mem::size_of::<crate::ffi::rmw_init_options_t>(),
            104,
            "a pre-Iron build must lay out the 104-byte init options"
        );
    }

    #[test]
    fn the_three_claims_that_keep_admitting_an_unnamed_runtime() {
        // The exceptions, stated as a closed list: the VENDORED snapshot
        // (a development machine with no ROS environment is its whole
        // purpose, and it is a post-Jazzy era, so without this arm it would
        // refuse), the EMPTY claim build.rs never bakes, and a name no era
        // table knows (behaviour unchanged rather than invented).
        for claim in [VENDORED_DEV_DISTRO, "", "   ", "m_next", "era:m_next"] {
            assert_eq!(
                classify_unset_distro(claim, None),
                None,
                "`{claim}` must keep admitting an unnamed runtime"
            );
        }
        // The vendored marker really is of the refusing era, so the arm
        // above is an exception and not a coincidence.
        assert!(
            crate::era_check::era_claim_token_rank(crate::era_check::VENDORED_SNAPSHOT_ERA_TOKEN)
                .is_some_and(|rank| rank >= crate::era_check::UNSET_DISTRO_REFUSED_FROM_ERA),
            "the vendored snapshot's era is at or past the refusing bound"
        );
    }

    #[test]
    fn a_named_runtime_never_takes_the_unset_arm() {
        // The two verdicts are disjoint: a runtime that names ANYTHING,
        // admitted, contradicting or unknown, is the mismatch
        // classifier's business, so `classify_load_refusal` can ask them in
        // either order.
        for claim in ["kilted", "lyrical", "rolling", "era:lyrical"] {
            for runtime in [
                "lyrical",
                "rolling",
                "kilted",
                "jazzy",
                "m_next",
                " Rolling ",
            ] {
                assert_eq!(
                    classify_unset_distro(claim, Some(runtime)),
                    None,
                    "claim `{claim}` runtime `{runtime}`"
                );
            }
        }
    }

    #[test]
    fn the_one_load_verdict_carries_both_reasons() {
        // The combined classifier every guarded export asks: a named
        // contradiction is a mismatch, an unnamed runtime under a
        // post-Jazzy generated claim is the unset refusal, and an admitted
        // pair is neither.
        assert_eq!(
            classify_load_refusal("jazzy", Some("foxy")),
            Some(LoadRefusal::DistroMismatch {
                baked: "jazzy".to_string(),
                runtime: "foxy".to_string(),
            })
        );
        // The unset arm's payload is a HAND value, not whatever the sibling
        // classifier returned: comparing the combined verdict to the arm it
        // wraps would pass even if both agreed on the wrong thing.
        assert_eq!(
            classify_load_refusal("lyrical", None),
            Some(LoadRefusal::UnsetDistro(UnsetDistroRefusal {
                baked: "lyrical".to_string(),
                variable: "ROS_DISTRO",
                remedy_distros: vec!["lyrical".to_string()],
            }))
        );
        // An `era:<token>` claim reports the label and a remedy naming EVERY
        // layout-identical member, not the first alone: `era:lyrical` covers
        // both lyrical and rolling, so a Rolling-only runtime is not sent to
        // a lyrical setup file that is absent on it.
        assert_eq!(
            classify_load_refusal("era:lyrical", None),
            Some(LoadRefusal::UnsetDistro(UnsetDistroRefusal {
                baked: "era:lyrical".to_string(),
                variable: "ROS_DISTRO",
                remedy_distros: vec!["lyrical".to_string(), "rolling".to_string()],
            }))
        );
        // Kilted refuses an unnamed runtime although it shares Jazzy's era
        // rank; Jazzy at the same rank admits, the size splitting the two.
        assert_eq!(
            classify_load_refusal("kilted", None),
            Some(LoadRefusal::UnsetDistro(UnsetDistroRefusal {
                baked: "kilted".to_string(),
                variable: "ROS_DISTRO",
                remedy_distros: vec!["kilted".to_string()],
            }))
        );
        let claim = "lyrical";
        assert_eq!(classify_load_refusal(claim, Some("rolling")), None);
        assert_eq!(classify_load_refusal("jazzy", None), None);
        assert_eq!(classify_load_refusal("iron", None), None);
        assert_eq!(classify_load_refusal(VENDORED_DEV_DISTRO, None), None);
    }

    #[test]
    fn the_unset_refusal_text_is_the_paragraph_plus_every_field() {
        // The message an operator reads, as the WHOLE value, BYTE FOR BYTE
        // against the paragraph TYPED in this module plus each structured
        // field: a real distro name in the remedy and no placeholder
        // anywhere. Typed rather than read back from
        // `UNSET_DISTRO_REFUSAL`, because an expectation built from the
        // constant admits any rewrite of it.
        let refusal = classify_unset_distro("lyrical", None).expect("lyrical refuses");
        assert_eq!(
            refusal.rcl_error_message(),
            format!(
                "{TYPED_UNSET_PARAGRAPH} baked_ros_distro=lyrical missing_env=ROS_DISTRO \
                 remedy=source /opt/ros/lyrical/setup.bash"
            )
        );
        // The drift pin, stated on its own so a rewrite of the shipped
        // paragraph names ITSELF rather than only failing the body compare.
        assert_eq!(
            UNSET_DISTRO_REFUSAL, TYPED_UNSET_PARAGRAPH,
            "the shipped unset-distro paragraph changed; update the typed copy in this module \
             and in tests/rmw_era_guard_test.rs in the same commit, or restore the paragraph"
        );
        // An `era:<token>` claim reports the label it baked and a remedy a
        // shell can run: the label itself is not a distro name, and it names
        // EVERY layout-identical member of the era, not the first alone, so a
        // runtime that is only one of them still reads a setup file present on
        // it. `era:lyrical` covers both lyrical and rolling, derived from the
        // guard's own membership table rather than typed here.
        let era = classify_unset_distro("era:lyrical", None).expect("era:lyrical refuses");
        assert_eq!(era.baked(), "era:lyrical");
        let members = crate::era_check::era_claim_members("lyrical").expect("lyrical era members");
        assert_eq!(members, ["lyrical", "rolling"], "the era's members changed");
        assert_eq!(
            era.remedy_distros(),
            members
                .iter()
                .map(|m| m.to_string())
                .collect::<Vec<_>>()
                .as_slice(),
            "the era-claim remedy must carry every member"
        );
        assert_eq!(
            era.remedy(),
            "source the runtime distro's setup file: /opt/ros/lyrical/setup.bash or \
             /opt/ros/rolling/setup.bash"
        );
        for member in members {
            assert!(
                era.remedy()
                    .contains(&format!("/opt/ros/{member}/setup.bash")),
                "the era-claim remedy must name {member}: {}",
                era.remedy()
            );
        }
        assert!(
            !era.remedy().contains(crate::era_check::ERA_CLAIM_PREFIX),
            "the remedy must not carry the era label: {}",
            era.remedy()
        );
        // No placeholder reaches shipped text.
        for text in [UNSET_DISTRO_REFUSAL.to_string(), era.rcl_error_message()] {
            for placeholder in ["<distro>", "{}", "{distro}", "TODO"] {
                assert!(
                    !text.contains(placeholder),
                    "shipped text carries the placeholder {placeholder}: {text}"
                );
            }
        }
    }

    #[test]
    fn the_unset_rcl_string_promises_no_field_it_omits() {
        // The paragraph must not point the operator at a structured field the
        // rcl string does not carry. That string is cached ONCE per the
        // build's own claim while the refusing entry point varies per call
        // site, so `entry=` cannot ride it; it rides the tracing line, and the
        // paragraph says the log names the entry point. A rewrite that puts
        // "see entry=" back names ITSELF here rather than shipping a message
        // that references a field the string lacks.
        assert!(
            !UNSET_DISTRO_REFUSAL.contains("entry="),
            "the cached rcl text cannot carry a per-call entry=; the paragraph must not promise one"
        );
        let refusal = classify_unset_distro("lyrical", None).expect("lyrical refuses");
        let rcl = refusal.rcl_error_message();
        assert!(
            !rcl.contains("entry="),
            "the unset rcl string carries no entry= (the tracing line does): {rcl}"
        );
        // Every field the paragraph directs the reader to with "see <field>="
        // is one the rcl string actually carries.
        for field in ["missing_env", "remedy"] {
            assert!(
                UNSET_DISTRO_REFUSAL.contains(&format!("see {field}=")),
                "the paragraph should point the reader at {field}="
            );
            assert!(
                rcl.contains(&format!("{field}=")),
                "the rcl string must carry {field}=: {rcl}"
            );
        }
        assert!(
            rcl.contains("baked_ros_distro="),
            "the rcl string must carry baked_ros_distro=: {rcl}"
        );
    }

    #[test]
    fn the_unset_paragraph_states_both_refusal_reasons() {
        // The ONE shared paragraph is read by a Kilted binary and by a
        // Lyrical or Rolling one; each must find the reason that is theirs.
        // Kilted keeps Jazzy's 112-byte introspection stride and is refused
        // ONLY by its 160-byte `rmw_init_options_t` against Jazzy's 168;
        // Lyrical and Rolling add the 120-byte member stride against 112. The
        // oracle is the ABI itself (the byte sizes and the distro names),
        // typed here, not read back from the constant.
        let paragraph = UNSET_DISTRO_REFUSAL;
        // Kilted's reason: the 160-byte init-options layout against Jazzy's 168.
        assert!(
            paragraph.contains("Kilted"),
            "a Kilted reader must find its name: {paragraph}"
        );
        assert!(
            paragraph.contains("rmw_init_options_t")
                && paragraph.contains("160 bytes")
                && paragraph.contains("168"),
            "the paragraph must state Kilted's 160-byte init-options layout against Jazzy's 168: \
             {paragraph}"
        );
        // Lyrical and Rolling's added reason: the 120-byte member stride.
        assert!(
            paragraph.contains("Lyrical"),
            "a Lyrical or Rolling reader must find its era named: {paragraph}"
        );
        assert!(
            paragraph.contains("MessageMember")
                && paragraph.contains("120 bytes")
                && paragraph.contains("112"),
            "the paragraph must state the Lyrical-on 120-byte member stride against Jazzy's 112: \
             {paragraph}"
        );
    }

    #[test]
    fn the_unset_refusal_rcl_text_is_built_once_for_this_builds_own_claim() {
        // The cache: the claim THIS library bakes renders ONE C string and
        // hands rcl the same object forever. Pointer identity is the oracle
        // a render-per-call cannot satisfy, since it could not even return
        // `&'static`.
        //
        // The value is built from the build's own claim DIRECTLY rather than
        // through the classifier, because a dev build bakes the vendored
        // marker, which the classifier deliberately admits: routing through
        // it would leave the cache untested on every machine whose own claim
        // is not post-Jazzy, which is where a cache defect hides.
        let own = crate::era_check::normalize_distro_claim(BUILT_FOR_DISTRO);
        let refusal = UnsetDistroRefusal {
            baked: own.clone(),
            variable: RUNTIME_DISTRO_ENV,
            remedy_distros: vec![own],
        };
        let a = refusal.cached_rcl_error_text();
        let b = refusal.cached_rcl_error_text();
        assert!(
            std::ptr::eq(a, b),
            "the cached rcl text must be the SAME object on every refusal"
        );
        assert_eq!(
            a.to_string_lossy().as_ref(),
            refusal.rcl_error_message(),
            "the cached text must be this claim's whole message"
        );
        // And the cache can never go stale across claims: two different
        // claims render two different messages, so a verdict-keyed cell
        // that handed the second claim the first one's text would be caught
        // here.
        let lyrical = classify_unset_distro("lyrical", None).expect("lyrical refuses");
        let rolling = classify_unset_distro("rolling", None).expect("rolling refuses");
        assert_ne!(lyrical.rcl_error_message(), rolling.rcl_error_message());
        for (refusal, claim) in [(&lyrical, "lyrical"), (&rolling, "rolling")] {
            assert!(
                refusal
                    .rcl_error_message()
                    .contains(&format!("baked_ros_distro={claim}")),
                "{claim}"
            );
        }
    }

    #[test]
    #[serial]
    fn a_non_utf8_ros_distro_is_a_claim_that_matches_nothing() {
        // `var(..).ok()` would fold a NotUnicode value into "no
        // claim" and ADMIT; `var_os` keeps it as a positive claim the
        // classifier cannot recognise, so every claiming build refuses.
        use std::os::unix::ffi::OsStringExt as _;
        let _g = EnvVarGuard::set(
            "ROS_DISTRO",
            std::ffi::OsString::from_vec(vec![b'j', 0xff, b'z']),
        );
        assert!(
            runtime_distro_mismatch("jazzy").is_some(),
            "a claiming build must refuse an unreadable runtime claim"
        );
        assert!(
            runtime_distro_mismatch(VENDORED_DEV_DISTRO).is_some(),
            "so must the vendored snapshot"
        );
    }

    #[test]
    fn the_capability_fingerprint_names_exactly_the_cfgs_this_build_carries() {
        // `built_for()` is pinned here against the cfgs, not
        // against itself. Each capability token is present in the fingerprint iff
        // its cfg is set on THIS compilation, and the banner is the three
        // baked strings in the documented shape.
        let caps: Vec<&str> = CAPABILITY_FINGERPRINT
            .split(',')
            .filter(|c| !c.is_empty())
            .collect();
        let mut any_present = false;
        for (token, present) in [
            ("fetch_function", cfg!(cerulion_has_fetch_function)),
            ("is_key", cfg!(cerulion_has_is_key)),
            ("any_key_member", cfg!(cerulion_has_any_key_member)),
            ("event_members", cfg!(cerulion_has_event_members)),
            ("is_rosidl_buffer", cfg!(cerulion_has_is_rosidl_buffer)),
            (
                "content_filter_options",
                cfg!(cerulion_has_content_filter_options),
            ),
            ("event_callback", cfg!(cerulion_has_event_callback)),
            ("qos_compatibility", cfg!(cerulion_has_qos_compatibility)),
            (
                "message_info_sequence_numbers",
                cfg!(cerulion_has_message_info_sequence_numbers),
            ),
            ("discovery_options", cfg!(cerulion_has_discovery_options)),
            ("matched_events", cfg!(cerulion_has_matched_events)),
            (
                "durability_best_available",
                cfg!(cerulion_has_durability_best_available),
            ),
            ("message_lost_event", cfg!(cerulion_has_message_lost_event)),
            ("event_type_max", cfg!(cerulion_has_event_type_max)),
            ("type_hash", cfg!(cerulion_has_type_hash)),
            ("features", cfg!(cerulion_has_features)),
            ("network_flow", cfg!(cerulion_has_network_flow)),
            ("actual_domain_id", cfg!(cerulion_has_actual_domain_id)),
            (
                "service_endpoint_info",
                cfg!(cerulion_has_service_endpoint_info),
            ),
        ] {
            any_present |= present;
            assert_eq!(caps.contains(&token), present, "capability token {token}");
        }
        // The token set is CLOSED: a new capability
        // added to build.rs must land here too, and the `"none"` spelling
        // is correct only when every cfg is really off.
        const KNOWN: [&str; 19] = [
            "fetch_function",
            "is_key",
            "any_key_member",
            "event_members",
            "is_rosidl_buffer",
            "content_filter_options",
            "event_callback",
            "qos_compatibility",
            "message_info_sequence_numbers",
            "discovery_options",
            "matched_events",
            "durability_best_available",
            "message_lost_event",
            "event_type_max",
            "type_hash",
            "features",
            "network_flow",
            "actual_domain_id",
            "service_endpoint_info",
        ];
        if caps == ["none"] {
            assert!(
                !any_present,
                "\"none\" is correct only when every cfg is off"
            );
        } else {
            for token in &caps {
                assert!(KNOWN.contains(token), "unknown capability token {token}");
            }
        }
        // The bridge era and the resolver's gate, derived from the
        // fingerprint — an INDEPENDENT build.rs output — so this pin
        // executes in every lane, not only on the vendored build (a
        // vendored-only arm would be vacuous in a generated
        // lane, where a swapped cfg pair would refuse PreJazzy
        // unnoticed).
        let expected_era = match (
            caps.contains(&"fetch_function"),
            caps.contains(&"is_key"),
            caps.contains(&"is_rosidl_buffer"),
        ) {
            (false, _, _) => CIntrospectionEra::PreGalactic,
            (true, false, _) => CIntrospectionEra::PreJazzy,
            (true, true, false) => CIntrospectionEra::Jazzy,
            (true, true, true) => CIntrospectionEra::PostJazzy,
        };
        assert_eq!(c_introspection_era(), expected_era);
        // The wired seam is the pure classification plus the vendored
        // runtime gate over the once-per-process admission (a no-op on a
        // generated build).
        assert_eq!(
            cpp_bridge_gate_for(CppBypassMode::Off),
            gate_vendored_cpp_arm(
                classify_cpp_bridge(CppBypassMode::Off, expected_era),
                CppBypassMode::Off,
                bindings_source() == BindingsSource::Vendored,
                vendored_runtime_admits()
            )
        );
        // The vendored snapshot's era token is pinned to the snapshot's
        // OWN fingerprint (pinning it to a hand-written
        // set would let a re-snapshot move the era while the token
        // stayed "lyrical").
        if bindings_source() == BindingsSource::Vendored {
            let derived = crate::era_check::era_claim_for_observed(&caps, None);
            let crate::era_check::GeneratedClaim::Bake(claim) = &derived else {
                panic!("the vendored snapshot's fingerprint must derive a bakeable claim, got {derived:?}");
            };
            assert_eq!(
                claim.to_string(),
                format!(
                    "{}{}",
                    crate::era_check::ERA_CLAIM_PREFIX,
                    crate::era_check::VENDORED_SNAPSHOT_ERA_TOKEN
                )
            );
        }
        assert_eq!(
            built_for(),
            format!("distro={BUILT_FOR_DISTRO} bindings={BINDINGS_SOURCE} caps={CAPABILITY_FINGERPRINT}")
        );
        assert!(
            !BUILT_FOR_DISTRO.is_empty(),
            "build.rs always bakes a claim spelling"
        );
    }

    /// The lane's opt-in expectation (`CERULION_RMW_EXPECT_BINDINGS`),
    /// or `None` when unset. A SET value the pin cannot read is a broken
    /// lane, not an absent one: `var(..).ok()` would fold it into "no
    /// expectation" and the pin would go vacuous (the
    /// same fold `runtime_distro_mismatch` refuses on `ROS_DISTRO`).
    fn lane_expected_bindings_source() -> Option<String> {
        std::env::var_os(EXPECT_BINDINGS_ENV).map(|raw| {
            raw.into_string().unwrap_or_else(|raw| {
                panic!(
                    "{EXPECT_BINDINGS_ENV} is set but not UTF-8 ({raw:?}) — it cannot name a \
                     bindings source; fix it or unset it"
                )
            })
        })
    }

    const EXPECT_BINDINGS_ENV: &str = "CERULION_RMW_EXPECT_BINDINGS";

    #[test]
    #[serial]
    fn a_lane_can_pin_the_bindings_source_it_expects() {
        // A lane that silently falls back to the
        // vendored bindings cannot tell — every claim test is a
        // disjunction over both sources. An opt-in expectation makes the
        // fallback loud: `CERULION_RMW_EXPECT_BINDINGS=generated|vendored`.
        //
        // OPT-IN means VACUOUS where it is unset, which
        // is every local `--lib` run and every container lane. It fires
        // in exactly one place: CI's `rmw_cerulion tests (serial)`
        // step on both OS matrices, which exports `vendored`. Read that
        // way it is a CI pin, not local coverage — which is also why the
        // unreadable-value fold below is loud rather than
        // silently disabling it.
        if let Some(expected) = lane_expected_bindings_source() {
            assert_eq!(
                BINDINGS_SOURCE, expected,
                "this lane expected {expected} bindings but built {BINDINGS_SOURCE}"
            );
        }
    }

    #[test]
    #[serial]
    #[should_panic(expected = "CERULION_RMW_EXPECT_BINDINGS is set but not UTF-8")]
    fn an_expectation_the_lane_pin_cannot_read_is_refused_not_ignored() {
        // A set-but-unreadable expectation must
        // fail the lane loudly, never silently disable its pin.
        use std::os::unix::ffi::OsStringExt as _;
        let _g = EnvVarGuard::set(
            EXPECT_BINDINGS_ENV,
            std::ffi::OsString::from_vec(vec![b'v', 0xff]),
        );
        let _ = lane_expected_bindings_source();
    }

    #[test]
    fn a_literal_claim_admits_exactly_what_its_era_label_admits() {
        // Drift tripwire: the literal path and the `era:` path
        // must never diverge — for every layout-identical group, each
        // member as a LITERAL baked claim admits precisely the runtimes
        // its era label admits, over a candidate set spanning every
        // group plus the separated and unknown names. Both are ALSO
        // pinned to the table itself, so a table edit moves both paths.
        let candidates = [
            "foxy", "humble", "iron", "jazzy", "kilted", "lyrical", "rolling", "m_next",
        ];
        for (token, members) in crate::era_check::ERA_CLAIM_ADMITTED_MEMBERS {
            let label = format!("{}{token}", crate::era_check::ERA_CLAIM_PREFIX);
            for member in *members {
                for runtime in candidates {
                    let literal = classify_distro_pair(member, Some(runtime)).is_none();
                    let labelled = classify_distro_pair(&label, Some(runtime)).is_none();
                    assert_eq!(
                        literal, labelled,
                        "literal `{member}` and `{label}` disagree on runtime `{runtime}`"
                    );
                    assert_eq!(
                        literal,
                        members.contains(&runtime),
                        "`{member}` under `{runtime}` must follow the table"
                    );
                }
            }
        }
    }

    #[test]
    #[serial]
    // `#[traced_test]`: this arm drives
    // the refusal path, which calls `runtime::install_tracing()` →
    // `set_global_default`. `tracing_test`'s own installer then hits its
    // `.expect(..)` and PANICS for any later `#[traced_test]` in this
    // binary — so without this attribute the lib suite is green only
    // because `api::pubsub`'s traced test sorts before `era::` and
    // claims the slot first. Any filtered subset, any rename, or a new
    // traced test in a module sorting after `era` breaks it, and
    // `#[serial]` cannot help (serialization is not ordering). Owning the
    // slot legitimately also lets the arm ASSERT the refusal line rather
    // than discard it.
    #[traced_test]
    fn rmw_init_refuses_a_baked_runtime_distro_mismatch() {
        // The refusal arm through the REAL C ABI entry point: the baked
        // side is injected via the test-seams override (this dev build
        // bakes "vendored-dev", which would refuse `foxy` on its own —
        // the override picks the SPECIFIC jazzy/foxy pair), the runtime side
        // via the env. Refusal happens BEFORE runtime()/transport init,
        // so the test needs no iceoryx2 and must leave the context
        // untouched. The options fixture is built BEFORE the mismatch is
        // armed: `rmw_init_options_init` carries the guard
        // itself and would refuse first (its own arms live in
        // `tests/rmw_era_guard_test.rs`) — this test pins the `rmw_init`
        // defense-in-depth line.
        let mut options: crate::ffi::rmw_init_options_t = unsafe { std::mem::zeroed() };
        // Hand-built zeroed allocator: rmw_init_options_init only stores
        // it, and linking rcutils_get_default_allocator would need
        // librcutils (absent outside a ROS process).
        let allocator: crate::ffi::rcutils_allocator_t = unsafe { std::mem::zeroed() };
        // The fixture is built under a runtime the build's OWN claim
        // ADMITS, named through the one shared derivation: the guard is in
        // rmw_init_options_init too, so the documented headerless run
        // `ROS_DISTRO=foxy cargo test -p rmw_cerulion --lib` inherits a
        // Foxy env the vendored snapshot REFUSES, and a generated
        // post-Jazzy build refuses an UNSET one, so under either this call
        // would fail before the mismatch assertion below ever ran.
        let ret = {
            let _admitted = EnvVarGuard::set(
                RUNTIME_DISTRO_ENV,
                crate::test_seams::admitted_runtime_for(baked_distro()),
            );
            unsafe { crate::rmw_init_options_init(&mut options, allocator) }
        };
        assert_eq!(ret, crate::ffi::RMW_RET_OK);

        let _baked = crate::test_seams::BakedDistroOverrideGuard::set("jazzy");
        // The runtime name carries a CONTROL character (a
        // log-injection hazard): `ROS_DISTRO` reaches the refusal through
        // `to_string_lossy`, and an unknown name refuses through the same
        // arm as `foxy` — so this one arm pins both the refusal and that
        // the line renders the byte ESCAPED (`foxy\u{1}`), on one record.
        let _env = EnvVarGuard::set("ROS_DISTRO", "foxy\u{1}");

        let mut context: crate::ffi::rmw_context_t = unsafe { std::mem::zeroed() };
        let ret = unsafe { crate::rmw_init(&options, &mut context) };
        assert_eq!(
            ret,
            crate::ffi::RMW_RET_ERROR,
            "a jazzy-built .so under ROS_DISTRO=foxy must refuse rmw_init"
        );
        // Refused BEFORE any context mutation.
        assert!(
            context.implementation_identifier.is_null(),
            "a refused rmw_init must leave the context untouched"
        );

        // Attribution controls: (a) the override really is what
        // rmw_init compared (the seam plumbs), (b) an AGREEING pair
        // classifies clean under the same env — so the refusal above is
        // the guard's verdict, not some other failure. (The agreeing arm
        // is deliberately NOT driven through rmw_init: a passing guard
        // proceeds to transport init, which the lib tests stay free of.)
        // (c) dropping the override restores the build's own baked value.
        assert_eq!(super::baked_distro(), "jazzy");
        {
            // The agreeing-pair control needs a NAMEABLE runtime: the
            // control-character value above refuses against every claim
            // by design, so the control runs under a plain `foxy` (the
            // guard nests LIFO and restores the hostile value on drop).
            let _agreeing = EnvVarGuard::set("ROS_DISTRO", "foxy");
            assert_eq!(runtime_distro_mismatch("foxy"), None);
        }
        assert_eq!(
            runtime_distro_mismatch("foxy"),
            Some(("foxy".to_string(), "foxy\u{1}".to_string())),
            "the control-character runtime must refuse even against its own prefix"
        );
        drop(_baked);
        assert_eq!(super::baked_distro(), BUILT_FOR_DISTRO);

        // Because this arm owns the traced slot, the
        // refusal LINE is asserted rather than discarded: exactly one,
        // at ERROR, naming the entry point and both sides. The
        // `rcl_error_channel=unavailable` reading is provable here — a
        // cargo test process maps no librcutils.
        logs_assert(|lines: &[&str]| {
            let hits: Vec<&str> = lines
                .iter()
                .copied()
                .filter(|l| l.contains("built for a DIFFERENT ROS distro"))
                .collect();
            if hits.len() != 1 {
                return Err(format!(
                    "expected exactly 1 refusal line, got {}:\n{}",
                    hits.len(),
                    lines.join("\n")
                ));
            }
            // Whole WHITESPACE tokens: `entry=rmw_init` is a PREFIX of
            // `entry=rmw_init_options_init`, and this arm exists to pin
            // the `rmw_init` defense-in-depth line specifically.
            for field in [
                "entry=rmw_init",
                "baked_ros_distro=jazzy",
                "runtime_ros_distro=foxy\\u{1}",
                "rcl_error_channel=unavailable",
            ] {
                if !hits[0].split_whitespace().any(|token| token == field) {
                    return Err(format!("refusal missing {field}: {}", hits[0]));
                }
            }
            // The raw control byte must not reach the record.
            if hits[0].chars().any(char::is_control) {
                return Err(format!(
                    "refusal carries a raw control character: {:?}",
                    hits[0]
                ));
            }
            Ok(())
        });
    }
}
