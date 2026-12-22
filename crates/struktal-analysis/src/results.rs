//! Result contracts. All values are SI (N, m, rad) in global axes unless the
//! field name says `local`.

use serde::{Deserialize, Serialize};

use crate::status::CaseStatus;

pub const RESULTS_SCHEMA_VERSION: u32 = 9;
pub const COMPONENTS: [&str; 6] = ["UX", "UY", "UZ", "RX", "RY", "RZ"];
pub const REACTION_COMPONENTS: [&str; 6] = ["FX", "FY", "FZ", "MX", "MY", "MZ"];
pub const STATION_COMPONENTS: [&str; 6] = ["P", "V2", "V3", "T", "M2", "M3"];
pub const LINK_RELATIVE_COMPONENTS: [&str; 6] = ["UX", "UY", "UZ", "RX", "RY", "RZ"];
pub const LINK_FORCE_COMPONENTS: [&str; 6] = ["FX", "FY", "FZ", "MX", "MY", "MZ"];

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RunResult {
    pub manifest: Manifest,
    pub cases: Vec<CaseResult>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Manifest {
    pub results_schema_version: u32,
    pub engine: String,
    pub engine_version: String,
    pub git_commit: String,
    pub model_schema_version: u32,
    pub model_sha256: String,
    pub input_units: String,
    pub result_units: String,
    pub precision: String,
    pub threads: usize,
    pub backend: String,
    pub equations: usize,
    pub solver: Option<serde_json::Value>,
    /// Wall-clock seconds per stage (not part of reproducible results).
    #[serde(default)]
    pub timings: Timings,
    /// Present when the stiffness is singular: null-space analysis.
    #[serde(default)]
    pub stability: Option<StabilityReport>,
    /// Frames that the analysis subdivided (decision 0015).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub analysis_mesh: Vec<MeshedFrame>,
    pub messages: Vec<String>,
}

/// Provenance of a subdivided frame: its pieces, from end I to end J.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MeshedFrame {
    pub frame: String,
    pub pieces: Vec<String>,
    /// Joints between the pieces, generated or existing.
    pub joints: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StabilityReport {
    pub method: String,
    pub backend: String,
    pub pivot_eps: f64,
    pub residual_tol: f64,
    pub gap_factor: f64,
    pub spectral_gap_ratio: Option<f64>,
    /// First 64 flagged DOFs (ordering-dependent, indicative only).
    pub flagged_dofs: Vec<String>,
    pub flagged_count: usize,
    pub truncated: bool,
    pub min_unflagged_pivot: f64,
    /// Null vectors found by inverse iteration on K with flagged DOFs fixed.
    pub found_by_iteration: usize,
    pub iterations: usize,
    pub iteration_converged: bool,
    /// Smallest eigenvalue estimate of the fixed stiffness (scaled); the upper
    /// bound requires `spectral_gap_ratio >= gap_factor`.
    pub fixed_min_eigenvalue: Option<f64>,
    pub solve_backward_error: f64,
    pub solves: usize,
    /// Number of verified, independent null vectors.
    pub nullity_lower_bound: usize,
    pub nullity_upper_bound: Option<usize>,
    /// Set only when both bounds agree.
    pub nullity: Option<usize>,
    pub max_residual: f64,
    pub modes: Vec<MechanismMode>,
}

/// A verified null vector. Values are displacements normalized so that the
/// largest translation is 1 (largest rotation if there is no translation).
/// Any basis of the null space is valid: modes are not unique.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MechanismMode {
    pub seed_dof: String,
    pub residual: f64,
    /// Norm of the projection on the six global rigid-body motions about the
    /// centroid (scaled coordinates). 1 means the whole structure moves as a
    /// rigid body (missing supports); intermediate values are not a measure
    /// of locality, see `moving_joints`.
    pub rigid_body_share: f64,
    /// Joints with a non-negligible component (> 1e-8 of the unit scaled
    /// vector). Fewer than `total_joints` means a local mechanism.
    pub moving_joints: usize,
    pub total_joints: usize,
    pub dominant: Vec<ModeEntry>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ModeEntry {
    pub joint: String,
    pub component: String,
    pub value: f64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Timings {
    pub assembly_s: f64,
    pub factorization_s: f64,
    pub solve_s: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CaseResult {
    pub name: String,
    pub kind: String,
    pub status: CaseStatus,
    pub messages: Vec<String>,
    pub joints: Vec<JointResult>,
    pub frames: Vec<FrameResult>,
    pub checks: Option<Checks>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub areas: Vec<AreaResult>,
    /// Present in modal cases.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub modal: Option<ModalResult>,
    /// Present in envelopes, which have no `joints` or `frames` of their own.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub envelope: Option<Envelope>,
    /// Present in nonlinear static cases (decision 0028).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nonlinear: Option<NonlinearResult>,
    /// Present in pushover cases (decision 0045).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pushover: Option<PushoverResult>,
    /// Present in linear buckling cases (decision 0047).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub buckling: Option<BucklingResult>,
    /// Two-joint links in model order (decision 0050).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub links: Vec<LinkResult>,
    /// Taut cables in model order (decision 0050).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cables: Vec<CableResult>,
    /// Present in time-history cases (decision 0051).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub history: Option<TimeHistoryResult>,
}

/// Time-history response sampled at `t = 0, dt, ..., steps * dt` (decision
/// 0051). Kinematics are in global axes. With `ground_acceleration` they are
/// relative to the ground (held supports stay at zero); with `support_motions`
/// they are absolute and the prescribed support components follow their time
/// functions (velocity from the segment slope, acceleration zero between
/// knots); with only applied loads they are absolute.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TimeHistoryResult {
    pub dt: f64,
    pub steps: u32,
    pub method: String,
    pub integrator: String,
    pub joints: Vec<HistoryJoint>,
}

/// Sampled joint kinematics of one time-history case.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HistoryJoint {
    pub joint: String,
    pub displacement: Vec<[f64; 6]>,
    pub velocity: Vec<[f64; 6]>,
    pub acceleration: Vec<[f64; 6]>,
}

/// Result of one two-joint link: relative displacement of joints J minus I in
/// global components, and internal force at J in global components (force at I
/// is the opposite). Moment/rotation units apply on RX..RZ and MX..MZ.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LinkResult {
    pub link: String,
    pub relative: [f64; 6],
    pub force: [f64; 6],
}

/// Result of one taut cable: axial tension positive in tension.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CableResult {
    pub cable: String,
    pub force: f64,
}

/// Outcome of a linearized buckling case (decision 0047).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BucklingResult {
    /// Positive critical load factors on the case reference loads, increasing.
    pub modes: Vec<BucklingMode>,
    pub iterations: usize,
    pub converged: bool,
}

/// One buckling mode.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BucklingMode {
    /// Multiplier λ on the reference loads (`K φ = λ G φ`).
    pub load_factor: f64,
    /// ‖K φ − λ G φ‖ / ‖K φ‖ at the normalized shape.
    pub residual: f64,
    /// Mode shape per joint, in the order of the model joints, normalized so
    /// the largest translation (or rotation if there is no translation) is 1.
    pub shape: Vec<[f64; 6]>,
}

/// Outcome of an adaptive pushover case (decision 0045).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PushoverResult {
    /// "completed", "mechanism" or "limit_point".
    pub status: String,
    /// Fraction of the push load reached at the last accepted step.
    pub load_factor: f64,
    /// Accepted increments measured in base steps (a partial increment counts
    /// its applied fraction).
    pub push_steps: f64,
    /// Base increments requested by `steps`.
    pub requested_steps: u32,
    /// Number of member ends that are plastic at the last accepted state.
    pub active_hinges: usize,
    /// Tangent stiffness along the push pattern relative to the first step,
    /// when it was measured.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stiffness_ratio: Option<f64>,
    /// Hinges formed and unloaded during the analysis, in order.
    pub hinge_events: Vec<HingeEvent>,
    pub message: String,
}

/// One plastic hinge event of a pushover case.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HingeEvent {
    pub frame: String,
    pub end: String,
    pub event: String,
    pub load_factor: f64,
}

/// Convergence record of a nonlinear static case (decisions 0028, 0046 and 0048).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NonlinearResult {
    /// "none", "p_delta" or "corotational".
    pub geometric: String,
    /// Iterations performed, including the initial elastic solve (1 when
    /// there is no geometric nonlinearity).
    pub iterations: u32,
    /// Relative L2 change of the free displacements in the last P-Delta
    /// iteration, or relative residual of the last material iteration.
    pub relative_change: f64,
    pub converged: bool,
    /// Increments applied (1 unless material nonlinearity stepped).
    #[serde(default = "NonlinearResult::one")]
    pub steps: u32,
    /// Path control: "load", "displacement" or "arc_length".
    #[serde(default = "NonlinearResult::default_control")]
    pub control: String,
    /// Final factor multiplying the case reference load vector (1 for load
    /// control and P-Delta/tension-compression-only cases).
    #[serde(default = "NonlinearResult::one_f64")]
    pub load_factor: f64,
    /// Final prescribed displacement for displacement control.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub controlled_displacement: Option<f64>,
    /// Arc length of the next step after the last accepted one under
    /// arc-length control.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub final_step_length: Option<f64>,
}

impl NonlinearResult {
    fn one() -> u32 {
        1
    }

    fn one_f64() -> f64 {
        1.0
    }

    fn default_control() -> String {
        "load".into()
    }
}

/// Natural modes (decision 0020). Components [X, Y, Z] are the global directions.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ModalResult {
    /// Mass that moves with a unit base translation, per direction.
    pub total_mass: [f64; 3],
    pub modes: Vec<ModeResult>,
    pub iterations: usize,
    /// Rayleigh quotient of a vector kept clear of the modes found: below the
    /// highest eigenvalue, a mode would have been missed.
    pub missed_mode_probe: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ModeResult {
    pub period: f64,
    pub frequency: f64,
    pub omega: f64,
    /// Γ = φᵀ M r, with φ M-normalized.
    pub participation: [f64; 3],
    /// Γ² over the total mass.
    pub mass_ratio: [f64; 3],
    pub cumulative_mass_ratio: [f64; 3],
    pub residual: f64,
    /// M-normalized, one vector per joint, in the order of `joints`.
    pub shape: Vec<[f64; 6]>,
}

pub const AREA_COMPONENTS: [&str; 8] = ["F11", "F22", "F12", "M11", "M22", "M12", "V13", "V23"];

/// Names of the eight slots of an axisymmetric area's result: the stresses
/// `[σr, σz, τrz, σθ]` in the first four, and zeros in the four plate slots
/// that follow, which keep their names (decision 0041).
pub const AREA_AXISYM_COMPONENTS: [&str; 8] = ["S11", "S22", "S12", "S33", "M22", "M12", "V13", "V23"];

/// Section forces per unit length in the area's local axes, at its center and
/// at its corners, in the order of its joints (decision 0019).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AreaResult {
    pub area: String,
    pub center: [f64; 8],
    pub corners: Vec<[f64; 8]>,
}

/// Maximum and minimum per component, with the term that governs each one.
/// In a tie the first term in the combination governs.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Bounds {
    pub max: [f64; 6],
    pub max_case: [String; 6],
    pub min: [f64; 6],
    pub min_case: [String; 6],
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Envelope {
    pub joints: Vec<JointBounds>,
    pub frames: Vec<FrameBounds>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct JointBounds {
    pub joint: String,
    pub displacement: Bounds,
    pub reaction: Option<Bounds>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub generated: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FrameBounds {
    pub frame: String,
    pub stations: Vec<StationBounds>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StationBounds {
    pub x: f64,
    pub rel: f64,
    pub actions: Bounds,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct JointResult {
    pub joint: String,
    pub displacement: [f64; 6],
    /// Present only for joints with at least one restrained component.
    pub reaction: Option<[f64; 6]>,
    /// Created by the analysis mesh, not in the model.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub generated: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FrameResult {
    pub frame: String,
    pub length: f64,
    /// Forces on the element at ends I and J in local axes.
    pub end_forces_local: [f64; 12],
    pub stations: Vec<Station>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Station {
    pub x: f64,
    pub rel: f64,
    /// [P, V2, V3, T, M2, M3], convention in decision 0003.
    pub actions: [f64; 6],
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Checks {
    /// ‖K u − f‖ / max(‖f‖, ‖K u‖) on the assembled operator.
    pub residual_relative: f64,
    /// Applied load resultant about the global origin [FX..MZ], computed from
    /// load definitions, not from equivalent nodal loads.
    pub applied_resultant: [f64; 6],
    pub reaction_resultant: [f64; 6],
    pub equilibrium_force_error: f64,
    pub equilibrium_moment_error: f64,
    /// ½ uᵀ f with consistent nodal loads.
    pub external_work: f64,
}
