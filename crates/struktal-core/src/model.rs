//! Canonical physical model, schema v21.
//!
//! Entity names are free text (SAP2000 names are not assumed to be integers).
//! Values are stored in the declared `units` and converted to SI by
//! [`Model::to_si`] before validation turns them into an immutable snapshot.

use serde::{Deserialize, Serialize};

use crate::laminate::Layer;
use crate::units::{Dim, UnitSystem};

/// v2 (2026-10-30): shear areas `as2`, `as3` on frame sections. v1 files are
/// migrated with both set to 0, which keeps their v1 meaning.
/// v3 (2026-11-05): rigid end offsets on frames, joint constraints, joint
/// springs and imposed joint displacements. Older files are migrated with
/// none of them (decisions 0010, 0011 and 0012).
/// v4 (2026-11-05): linearly varying and partial span loads, span moments.
/// Older files have no such loads, so they migrate unchanged (decision 0014).
/// v5 (2026-11-05): automatic subdivision of frames. Older files have none
/// (decision 0015).
/// v7 (2026-11-06): mass_source. Older files have none (decision 0022).
/// v8 (2026-11-09): auto_seismic on load patterns. Older files have none
/// (decision 0024).
/// v9 (2026-12-17): nonlinear static load cases with P-Delta (decision 0028);
/// in the parallel branch, also `areas[].auto_mesh` (decision 0038). Older
/// files have none and migrate unchanged.
/// v10 (2026-12-17): nonlinear uniaxial material laws, fiber sections and load
/// steps (decision 0029); in the parallel branch, also `area_sections[].layers`
/// (decision 0039). Older files migrate unchanged; files carrying these fields
/// in an earlier version are rejected.
/// v11 (2026-12-17): tension-only and compression-only frames and the OOFEM
/// asymmetric elastic uniaxial law (decisions 0031 and 0032); in the parallel
/// branch, also the `Plane` area behaviour (decision 0040). Older files with
/// these fields are rejected.
/// v12 (2026-11-16, parallel branch): axisymmetric area behaviour and the
/// centrifugal direction (decision 0041).
/// v13 (2026-12-19): union of the two branches above (the fields of v9–v12);
/// in the second parallel branch, also load-only frames and accidental
/// eccentricity of automatic seismic loads (decisions 0042 and 0044).
/// v14 (2026-12-19): integration of all branches into one schema; v1 to v13
/// migrate unchanged and each branch keeps its meaning.
/// v15 (2026-12-19): concentrated plastic hinges (`sections[].plastic`) and
/// `Pushover` load cases (decision 0045, ported from PyNiteFEA). Older files
/// have neither and migrate unchanged; carrying them in an older version is
/// rejected.
/// v16 (2026-12-20): nonlinear static control modes (`control` on
/// `NonlinearStatic`: load, displacement and cylindrical arc-length, OOFEM
/// `nlinearstatic`/`nrsolver`/`calmls`, decision 0046). Older files have no
/// `control` and migrate with load control; carrying it in an older version is
/// rejected. `Bilinear.hardening` also admits negative values (linear
/// softening, in (-1, 1)).
/// v17 (2026-12-20): linearized buckling load cases (`Buckling { loads, modes,
/// tolerance }`, from OOFEM `linearstability.C`, decision 0047). Older files
/// have no buckling cases and migrate unchanged; carrying one in an older
/// version is rejected.
/// v18 (2026-12-20): co-rotational large-displacement frames (`geometric:
/// Corotational` on `NonlinearStatic`, decision 0048). Older files migrate
/// unchanged; carrying that value in an older version is rejected.
/// v19 (2026-12-21): concrete and Mazars damage uniaxial laws
/// (`materials[].nonlinear.kind: Concrete | Mazars`, decision 0049). Older
/// files migrate unchanged; carrying those kinds in an older version is
/// rejected.
/// v20 (2026-12-21): two-joint links (`links[].components` with elastic,
/// gap, hook and bilinear component laws), taut cables (`cables[]` with
/// initial tension or parabolic sag) and prestressing tendons (`tendons[]`
/// with equivalent anchor/deviator loads), decision 0050. Older files migrate
/// unchanged; carrying any of these collections in an older version is
/// rejected.
/// v21 (2026-12-21): time functions and `LoadCase::TimeHistory` (decision
/// 0051): piecewise-linear excitation functions, direct Newmark/HHT
/// integration, modal linear history, uniform base acceleration, prescribed
/// support motions and nonlinear direct integration. Older files migrate
/// unchanged; carrying `time_functions` or a `TimeHistory` case in an earlier
/// version is rejected.
pub const SCHEMA_VERSION: u32 = 21;

pub type Name = String;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Model {
    pub schema_version: u32,
    #[serde(default)]
    pub title: String,
    #[serde(default)]
    pub units: UnitSystem,
    pub materials: Vec<Material>,
    pub sections: Vec<FrameSection>,
    pub joints: Vec<Joint>,
    #[serde(default)]
    pub frames: Vec<Frame>,
    /// Two-joint links with independent global component laws (decision 0050).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub links: Vec<Link>,
    /// Taut two-joint cables with initial tension or parabolic sag (decision 0050).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cables: Vec<Cable>,
    /// Prestressing tendons applying equivalent anchor and deviator loads
    /// (decision 0050).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tendons: Vec<Tendon>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub area_sections: Vec<AreaSection>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub areas: Vec<Area>,
    #[serde(default)]
    pub constraints: Vec<Constraint>,
    #[serde(default)]
    pub load_patterns: Vec<LoadPattern>,
    #[serde(default)]
    pub joint_loads: Vec<JointLoad>,
    #[serde(default)]
    pub joint_displacements: Vec<JointDisplacement>,
    #[serde(default)]
    pub frame_loads: Vec<FrameLoad>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub area_loads: Vec<AreaLoad>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub response_spectra: Vec<SpectrumFunction>,
    /// Without one, modal cases use the elements and the added masses.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass_source: Option<MassSource>,
    #[serde(default)]
    pub load_cases: Vec<LoadCase>,
    /// Piecewise-linear time functions for time-history cases (decision 0051).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub time_functions: Vec<TimeFunction>,
    #[serde(default)]
    pub combinations: Vec<Combination>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Material {
    pub name: Name,
    /// Young's modulus [force/length²].
    pub e: f64,
    /// Poisson's ratio; G = E / (2 (1 + nu)) unless `g` is given.
    pub nu: f64,
    /// Optional explicit shear modulus [force/length²].
    #[serde(default)]
    pub g: Option<f64>,
    /// Weight per unit volume [force/length³], used by self-weight.
    #[serde(default)]
    pub unit_weight: f64,
    /// Mass per unit volume [force·s²/length⁴], used by modal analysis.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub mass_density: f64,
    /// Nonlinear uniaxial stress-strain law for fiber sections (decision 0029).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nonlinear: Option<UniaxialLaw>,
}

/// Uniaxial material law for fiber sections (decision 0029). The initial
/// modulus is the `e` of the material; stresses are in the model's stress
/// units and the hardening ratio is dimensionless.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", deny_unknown_fields)]
pub enum UniaxialLaw {
    /// Bilinear kinematic hardening (Steel01-like): initial modulus E, yield
    /// stress and post-yield tangent ratio b = Et/E in (-1, 1). Zero is
    /// elastic-perfectly plastic; negative is linear softening (decision 0046).
    Bilinear { yield_stress: f64, hardening: f64 },
    /// Elastic-perfectly plastic: yields at `yield_stress` and keeps the
    /// stress there under further strain in the same direction.
    ElasticPerfectlyPlastic { yield_stress: f64 },
    /// OOFEM `isoasymm1d` (LGPL-2.1-or-later, decision 0032): smooth transition
    /// between `tension_modulus` (Et) and the material `e` (Ec) with
    /// `0.5*(Et-Ec)*ln(cosh(m eps))/m + 0.5*(Ec+Et)*eps`. Optional failure
    /// strains set the stress and tangent to zero outside the interval.
    AsymmetricElastic {
        tension_modulus: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tension_failure_strain: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        compression_failure_strain: Option<f64>,
        #[serde(default = "UniaxialLaw::default_smoothing")]
        smoothing: f64,
    },
    /// Uniaxial concrete law (decision 0049): parabolic compression up to
    /// `peak_strain`, linear softening to `residual_strength` at
    /// `ultimate_strain`, linear tension softening, and hysteretic
    /// unloading/reloading with the unloading slope degrading from `e` to
    /// `unloading_slope_ratio * e` at `ultimate_strain`.
    Concrete {
        /// Peak compressive strength magnitude [stress], > 0.
        compressive_strength: f64,
        /// Compression strain magnitude at peak stress, > 0.
        peak_strain: f64,
        /// Crushing strength magnitude [stress], 0 <= residual_strength <= compressive_strength.
        residual_strength: f64,
        /// Ultimate compression strain magnitude, > peak_strain.
        ultimate_strain: f64,
        /// Ratio of the unloading slope at `ultimate_strain` to the initial
        /// tangent `e` (in (0, 1]).
        unloading_slope_ratio: f64,
        /// Tensile strength [stress], >= 0; zero means no tension.
        tensile_strength: f64,
        /// Linear tension softening stiffness magnitude [stress], > 0.
        tension_softening_modulus: f64,
    },
    /// One-dimensional Mazars scalar damage law (decision 0049), reduced from
    /// OOFEM `MazarsMaterial` (`src/sm/Materials/ConcreteMaterials/mazarsmodel.C`,
    /// LGPL-2.1-or-later): equivalent strain from the uniaxial strain and the
    /// lateral Poisson contraction, tensile/compressive damage functions
    /// `gt`, `gc`, and secant unloading at the maximum damage reached.
    Mazars {
        /// Damage threshold strain `e0`, > 0.
        threshold_strain: f64,
        /// Tensile damage parameter `At`, in [0, 1].
        tensile_parameter: f64,
        /// Tensile damage rate `Bt`, > 0.
        tensile_rate: f64,
        /// Compressive damage parameter `Ac`, in [0, 1].
        compressive_parameter: f64,
        /// Compressive damage rate `Bc`, > 0.
        compressive_rate: f64,
        /// Exponent `beta` combining the two damage functions; default 1.06.
        #[serde(default = "UniaxialLaw::default_mazars_beta")]
        beta: f64,
    },
}

impl UniaxialLaw {
    fn default_smoothing() -> f64 {
        15.0
    }

    fn default_mazars_beta() -> f64 {
        1.06
    }

    pub fn scale_stress(&mut self, factor: f64) {
        match self {
            UniaxialLaw::Bilinear { yield_stress, .. } | UniaxialLaw::ElasticPerfectlyPlastic { yield_stress } => {
                *yield_stress *= factor
            }
            UniaxialLaw::AsymmetricElastic { tension_modulus, .. } => *tension_modulus *= factor,
            UniaxialLaw::Concrete {
                compressive_strength,
                residual_strength,
                tensile_strength,
                tension_softening_modulus,
                ..
            } => {
                *compressive_strength *= factor;
                *residual_strength *= factor;
                *tensile_strength *= factor;
                *tension_softening_modulus *= factor;
            }
            UniaxialLaw::Mazars { .. } => {}
        }
    }
}

fn is_zero(v: &f64) -> bool {
    *v == 0.0
}

fn all_zero(v: &[f64; 6]) -> bool {
    v.iter().all(|c| *c == 0.0)
}

/// General frame section. Axis naming follows SAP2000: I33 is the inertia
/// about local axis 3 (bending in the 1-2 plane), I22 about local axis 2.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FrameSection {
    pub name: Name,
    pub material: Name,
    /// Parametric shape: validation derives every property below from it, so
    /// they must not be given as well (decision 0017).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shape: Option<SectionShape>,
    /// With a shape: drop its automatic shear areas (Euler–Bernoulli).
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub neglect_shear: bool,
    #[serde(default)]
    pub area: f64,
    #[serde(default)]
    pub i33: f64,
    #[serde(default)]
    pub i22: f64,
    /// Torsional constant, independent from the inertias.
    #[serde(default)]
    pub j: f64,
    /// Shear area for shear force V2 (bending in the 1-2 plane, with I33).
    /// 0 neglects shear deformation in that plane (decision 0007).
    #[serde(default)]
    pub as2: f64,
    /// Shear area for V3 (bending in the 1-3 plane, with I22); 0 neglects it.
    #[serde(default)]
    pub as3: f64,
    /// Fiber layout: validation derives area, i33 and i22 from it; the
    /// nonlinear static case integrates the fibers with the material law
    /// (decision 0029). Not with a parametric shape; shear areas must be 0.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fibers: Option<Vec<Fiber>>,
    /// Concentrated plastic hinge surface: yield stress and plastic section
    /// moduli about local axes 2 and 3 (PyNiteFEA `SteelSection.Phi`, decision
    /// 0045). Mutually exclusive with `fibers`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub plastic: Option<PlasticSection>,
}

/// Plastic properties of a frame section for concentrated hinges: fy in stress
/// units, z22 and z33 in length³ (plastic moduli about local axes 2 and 3).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PlasticSection {
    pub yield_stress: f64,
    pub z22: f64,
    pub z33: f64,
}

/// One fiber of a frame section. `y` is along local axis 2 and `z` along
/// local axis 3; the area and coordinates are in the model's length units.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Fiber {
    pub area: f64,
    pub y: f64,
    pub z: f64,
}

/// Parametric section. `depth` is along local axis 2 and `width` along local
/// axis 3, so I33 is the strong-axis inertia of a section deeper than wide.
/// Dimensions in the model's length unit.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", deny_unknown_fields)]
pub enum SectionShape {
    Rectangle {
        depth: f64,
        width: f64,
    },
    Circle {
        diameter: f64,
    },
    Pipe {
        diameter: f64,
        wall: f64,
    },
    Box {
        depth: f64,
        width: f64,
        flange_t: f64,
        web_t: f64,
    },
    /// Doubly symmetric I section.
    ISection {
        depth: f64,
        width: f64,
        flange_t: f64,
        web_t: f64,
    },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Joint {
    pub name: Name,
    pub x: f64,
    pub y: f64,
    pub z: f64,
    /// Restrained components [UX, UY, UZ, RX, RY, RZ] in global axes.
    #[serde(default)]
    pub restraint: [bool; 6],
    /// Grounded springs [UX, UY, UZ, RX, RY, RZ] in global axes; 0 = none.
    /// Units: force/length for translations, force·length/rad for rotations.
    #[serde(default)]
    pub springs: [f64; 6],
    /// Lumped mass [MX, MY, MZ, MMIX, MMIY, MMIZ] in global axes. Units:
    /// force·s²/length for translations, force·length·s² for rotations.
    #[serde(default, skip_serializing_if = "all_zero")]
    pub added_mass: [f64; 6],
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Frame {
    pub name: Name,
    pub i: Name,
    pub j: Name,
    pub section: Name,
    /// Rotation of local axes 2 and 3 about local 1 [degrees], right-hand rule.
    #[serde(default)]
    pub angle_deg: f64,
    /// End releases and partial-fixity springs (decision 0008).
    #[serde(default)]
    pub releases: Option<EndReleases>,
    /// Rigid end offsets (decision 0010).
    #[serde(default)]
    pub offsets: Option<EndOffsets>,
    /// Automatic subdivision for analysis (decision 0015).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub auto_mesh: Option<AutoMesh>,
    /// Tension-only member: active only while its axial force is tension
    /// (decision 0031, ported from PyNiteFEA).
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub tension_only: bool,
    /// Compression-only member: active only while its axial force is
    /// compression (decision 0031, ported from PyNiteFEA).
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub compression_only: bool,
    /// A frame with no stiffness and no mass that only delivers its loads to
    /// its joints, as the fixed-end forces of a prismatic member with its
    /// section (decision 0042). Used to apply line loads along other elements.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub load_only: bool,
}

/// A two-joint link with independent global components (decision 0050).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Link {
    pub name: Name,
    pub i: Name,
    pub j: Name,
    /// Independent component laws; at most one per component.
    pub components: Vec<LinkComponent>,
}

/// One component of a link in global axes.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LinkComponent {
    pub component: DofComponent,
    pub law: LinkLaw,
}

/// Uniaxial force-displacement law of a link component. Stiffness units are
/// force/length for translations and force·length/rad for rotations; gap units
/// are length for translations and radians for rotations; yield_force units
/// are force or force·length accordingly.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", deny_unknown_fields)]
pub enum LinkLaw {
    /// Linear spring F = k Δ with Δ = u_J − u_I on this component.
    Elastic { stiffness: f64 },
    /// Contact gap: open for Δ > −gap, linear compression F = k(Δ + gap)
    /// for Δ <= −gap.
    Gap { stiffness: f64, gap: f64 },
    /// Hook: slack for Δ < gap, linear tension F = k(Δ − gap) for Δ >= gap.
    Hook { stiffness: f64, gap: f64 },
    /// Kinematic-hardening bilinear link: initial slope stiffness, yield force
    /// yield_force and post-yield tangent ratio hardening in [0, 1) (0 is
    /// perfectly plastic friction-like sliding).
    Bilinear { stiffness: f64, yield_force: f64, hardening: f64 },
}

impl LinkLaw {
    /// Elastic stiffness of the component (initial tangent for bilinear).
    pub fn stiffness(self) -> f64 {
        match self {
            LinkLaw::Elastic { stiffness }
            | LinkLaw::Gap { stiffness, .. }
            | LinkLaw::Hook { stiffness, .. }
            | LinkLaw::Bilinear { stiffness, .. } => stiffness,
        }
    }
}

/// Taut cable element between two joints (decision 0050). It has axial
/// stiffness EA/L and transverse geometric stiffness T0/L from its initial
/// tension T0 (zero if omitted). If `sag` is given instead of
/// `initial_tension`, the parabolic approximation gives T0 = w Lh²/(8 sag)
/// with w the material weight per length and Lh the horizontal chord span.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Cable {
    pub name: Name,
    pub i: Name,
    pub j: Name,
    pub material: Name,
    pub area: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub initial_tension: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sag: Option<f64>,
}

/// Prestressing tendon polyline (decision 0050): tension `force` applied along
/// the consecutive joints produces equal opposite anchor forces and the
/// resultant deviator force at each interior joint, all in `pattern`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Tendon {
    pub name: Name,
    pub pattern: Name,
    /// Joint names from one anchorage to the other.
    pub joints: Vec<Name>,
    /// Prestressing force magnitude [force], > 0.
    pub force: f64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum AreaBehavior {
    /// Membrane and plate.
    #[default]
    Shell,
    Membrane,
    Plate,
    /// Plane stress: two degrees of freedom per node, in a global coordinate
    /// plane (decision 0040).
    Plane,
    /// Axisymmetric: two degrees of freedom per node, the radial and the
    /// axial one, in a plane that contains the z axis (decision 0041).
    Axisymmetric,
}

/// Homogeneous isotropic area section (decision 0019).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AreaSection {
    pub name: Name,
    pub material: Name,
    pub thickness: f64,
    /// Thickness for bending and transverse shear, if different.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bending_thickness: Option<f64>,
    #[serde(default)]
    pub behavior: AreaBehavior,
    /// Layers of a laminated section, from the −3 face to the +3 one
    /// (decision 0039). Their thicknesses add up to `thickness`; with layers
    /// present `bending_thickness` does not apply.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub layers: Vec<Layer>,
}

/// Subdivision of an area for the analysis, in its own natural coordinates
/// (decision 0038).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AreaMesh {
    /// Divisions along the first natural coordinate.
    pub m: u32,
    /// Divisions along the second one.
    pub n: u32,
}

/// Flat four-node area, its joints counterclockwise seen from local axis 3.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Area {
    pub name: Name,
    /// Three or four, in order around the area.
    pub joints: Vec<Name>,
    pub section: Name,
    /// Subdivide the area for the analysis; the model keeps one object.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub auto_mesh: Option<AreaMesh>,
}

/// Uniform force per unit area. Local 3 is the normal; Gravity is global −Z.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AreaLoad {
    pub pattern: Name,
    pub area: Name,
    pub direction: LoadDirection,
    pub value: f64,
}

/// The frame stays one object in the model and in its results; the analysis
/// uses its pieces.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AutoMesh {
    /// Equal divisions of the flexible length.
    #[serde(default = "AutoMesh::one")]
    pub segments: u32,
    /// Also split at every joint on the flexible axis, connecting the frame there.
    #[serde(default)]
    pub at_joints: bool,
}

impl AutoMesh {
    fn one() -> u32 {
        1
    }
}

/// Vectors in global axes [length] from joints I and J to the corresponding
/// element ends. The flexible element, its local axes, its length and its
/// span loads lie between the two offset ends; the zones joint-to-end are
/// rigid and weightless.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EndOffsets {
    #[serde(default)]
    pub i: [f64; 3],
    #[serde(default)]
    pub j: [f64; 3],
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum GlobalAxis {
    X,
    Y,
    #[default]
    Z,
}

impl GlobalAxis {
    pub fn index(self) -> usize {
        match self {
            GlobalAxis::X => 0,
            GlobalAxis::Y => 1,
            GlobalAxis::Z => 2,
        }
    }
}

/// Kinematic joint constraints, imposed by exact elimination (decision 0011).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", deny_unknown_fields)]
pub enum Constraint {
    /// Rigid in-plane motion normal to `axis`. The first joint is the
    /// internal reference; results do not depend on the order.
    Diaphragm {
        name: Name,
        #[serde(default)]
        axis: GlobalAxis,
        joints: Vec<Name>,
    },
    /// All six components move as one rigid body with the first joint.
    Body { name: Name, joints: Vec<Name> },
    /// The selected global components [UX, UY, UZ, RX, RY, RZ] are equal in
    /// every joint, with no lever arm.
    Equal { name: Name, components: [bool; 6], joints: Vec<Name> },
}

impl Constraint {
    pub fn name(&self) -> &str {
        match self {
            Constraint::Diaphragm { name, .. } | Constraint::Body { name, .. } | Constraint::Equal { name, .. } => name,
        }
    }

    pub fn joints(&self) -> &[Name] {
        match self {
            Constraint::Diaphragm { joints, .. }
            | Constraint::Body { joints, .. }
            | Constraint::Equal { joints, .. } => joints,
        }
    }

    /// Reference rotations [RX, RY, RZ] that act through a lever arm on the
    /// tied translations: u = u_ref + θ × r with only these θ components.
    pub fn lever_rotations(&self) -> [bool; 3] {
        match self {
            Constraint::Diaphragm { axis, .. } => {
                let mut r = [false; 3];
                r[axis.index()] = true;
                r
            }
            Constraint::Body { .. } => [true; 3],
            Constraint::Equal { .. } => [false; 3],
        }
    }

    /// Joint components tied by the constraint [UX, UY, UZ, RX, RY, RZ].
    pub fn tied_components(&self) -> [bool; 6] {
        match self {
            Constraint::Diaphragm { axis, .. } => {
                let n = axis.index();
                let mut c = [true, true, true, false, false, false];
                c[n] = false;
                c[3 + n] = true;
                c
            }
            Constraint::Body { .. } => [true; 6],
            Constraint::Equal { components, .. } => *components,
        }
    }
}

/// Releases in local components [P, V2, V3, T, M2, M3] (= local DOF order
/// u1, u2, u3, r1, r2, r3) at ends I and J. A released component is joined
/// to the joint through a spring of the given stiffness: 0 is a full
/// release; > 0 is partial fixity. Springs on unreleased components are
/// invalid. Units: force/length for P, V2, V3; force·length/rad for T, M2, M3.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EndReleases {
    #[serde(default)]
    pub i: [bool; 6],
    #[serde(default)]
    pub j: [bool; 6],
    #[serde(default)]
    pub i_springs: [f64; 6],
    #[serde(default)]
    pub j_springs: [f64; 6],
}

pub const RELEASE_COMPONENTS: [&str; 6] = ["P", "V2", "V3", "T", "M2", "M3"];

impl EndReleases {
    /// Components that are released with no spring, as 12 local DOFs.
    pub fn free(&self) -> [bool; 12] {
        let mut f = [false; 12];
        for c in 0..6 {
            f[c] = self.i[c] && self.i_springs[c] == 0.0;
            f[6 + c] = self.j[c] && self.j_springs[c] == 0.0;
        }
        f
    }

    /// Release combinations that leave the element itself with a rigid-body
    /// motion, so its released block cannot be condensed. Derived from the
    /// element's rigid modes restricted to the freely released DOFs: axial
    /// translation (P at both ends), twist (T at both ends), and in each
    /// bending plane transverse translation (V at both ends) or rotation
    /// (M at both ends with V at either end).
    pub fn unstable_combinations(&self) -> Vec<&'static str> {
        let f = self.free();
        let both = |c: usize| f[c] && f[6 + c];
        let either = |c: usize| f[c] || f[6 + c];
        let mut out = Vec::new();
        if both(0) {
            out.push("P released at both ends");
        }
        if both(3) {
            out.push("T released at both ends");
        }
        if both(1) {
            out.push("V2 released at both ends");
        }
        if both(2) {
            out.push("V3 released at both ends");
        }
        if both(5) && either(1) {
            out.push("M3 released at both ends with V2 released at an end");
        }
        if both(4) && either(2) {
            out.push("M2 released at both ends with V3 released at an end");
        }
        out
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LoadPattern {
    pub name: Name,
    /// Multiplier on material unit weight × area, acting in global −Z.
    #[serde(default)]
    pub self_weight_multiplier: f64,
    /// Lateral load computed from the mass of the model (decision 0024).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub auto_seismic: Option<AutoSeismic>,
}

/// Base shear V = C W, with W the weight of the mass along `direction` on
/// joints free in that direction, shared among the joints as
/// F = V m h^k / Σ m h^k, h measured from the lowest joint (decision 0044).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AutoSeismic {
    /// X or Y.
    pub direction: GlobalAxis,
    pub coefficient: f64,
    /// k: 1 gives a linear distribution with height.
    pub exponent: f64,
    /// Accidental eccentricity as a ratio of the diaphragm size normal to the
    /// load. Each joint of a horizontal diaphragm also takes MZ = −e B F (X
    /// loads) or +e B F (Y loads): the load shifted +e B along the normal axis.
    /// It acts only on joints of diaphragms (decision 0044).
    #[serde(default, skip_serializing_if = "is_zero_f64")]
    pub eccentricity: f64,
}

fn is_zero_f64(v: &f64) -> bool {
    *v == 0.0
}

/// Concentrated joint load in global axes: [FX, FY, FZ, MX, MY, MZ].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JointLoad {
    pub pattern: Name,
    pub joint: Name,
    pub values: [f64; 6],
}

/// Imposed displacement in global axes [UX, UY, UZ, RX, RY, RZ], in length
/// and radians, scaled by the load pattern like a load. On a restrained
/// component it is the support movement; on a sprung component, the movement
/// of the grounded end of the spring.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JointDisplacement {
    pub pattern: Name,
    pub joint: Name,
    pub values: [f64; 6],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum LoadDirection {
    Local1,
    Local2,
    Local3,
    GlobalX,
    GlobalY,
    GlobalZ,
    /// Global −Z.
    Gravity,
    /// Centrifugal body force `ρ ω² r` of an axisymmetric area, radial, with
    /// `value` as the angular velocity ω in rad/s (decision 0041). It is not a
    /// direction: only an area with an axisymmetric section can carry it.
    Centrifugal,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", deny_unknown_fields)]
pub enum FrameLoadKind {
    /// Uniform force per unit member length over the full length.
    Uniform { direction: LoadDirection, value: f64 },
    /// Concentrated force at relative distance `rel` ∈ [0, 1] from end I.
    Point { direction: LoadDirection, rel: f64, value: f64 },
    /// Force per unit member length varying linearly between relative
    /// distances `rel_start` < `rel_end`; zero elsewhere.
    Trapezoidal { direction: LoadDirection, rel_start: f64, rel_end: f64, value_start: f64, value_end: f64 },
    /// Concentrated moment about `direction` at relative distance `rel`.
    PointMoment { direction: LoadDirection, rel: f64, value: f64 },
    /// Moment per unit member length about `direction`, varying linearly.
    TrapezoidalMoment { direction: LoadDirection, rel_start: f64, rel_end: f64, value_start: f64, value_end: f64 },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FrameLoad {
    pub pattern: Name,
    pub frame: Name,
    pub load: FrameLoadKind,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ScaledPattern {
    pub pattern: Name,
    pub scale: f64,
}

/// What gives mass to the modal cases (decision 0022).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MassSource {
    /// Mass of frames and areas, from the density of their materials.
    pub elements: bool,
    /// `added_mass` of the joints.
    pub added_masses: bool,
    /// Patterns whose downward load, over standard gravity, is mass.
    #[serde(default)]
    pub patterns: Vec<ScaledPattern>,
}

/// Spectral acceleration against period [s], with periods strictly increasing.
/// Accelerations are multiplied by the `scale` of the case that uses it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SpectrumFunction {
    pub name: Name,
    pub points: Vec<[f64; 2]>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum ModalCombination {
    #[default]
    Cqc,
    Srss,
}

/// Geometric nonlinearity of a nonlinear static case (decision 0028).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum GeometricNonlinearity {
    /// No geometric nonlinearity: the case solves as linear static. Reserved
    /// for material nonlinearity, which is not implemented yet.
    #[default]
    None,
    /// Iterative P-Delta on frames: geometric stiffness from each frame's
    /// axial force, updated until displacements converge.
    PDelta,
    /// Co-rotational large-displacement frames (decision 0048): the current
    /// chord and mean nodal rotation define the local triad, and Newton load
    /// stepping follows the finite-rotation equilibrium path.
    Corotational,
}

/// One of the six global joint components, in the model's result naming.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DofComponent {
    #[serde(rename = "UX")]
    Ux,
    #[serde(rename = "UY")]
    Uy,
    #[serde(rename = "UZ")]
    Uz,
    #[serde(rename = "RX")]
    Rx,
    #[serde(rename = "RY")]
    Ry,
    #[serde(rename = "RZ")]
    Rz,
}

impl DofComponent {
    pub fn index(self) -> usize {
        match self {
            DofComponent::Ux => 0,
            DofComponent::Uy => 1,
            DofComponent::Uz => 2,
            DofComponent::Rx => 3,
            DofComponent::Ry => 4,
            DofComponent::Rz => 5,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            DofComponent::Ux => "UX",
            DofComponent::Uy => "UY",
            DofComponent::Uz => "UZ",
            DofComponent::Rx => "RX",
            DofComponent::Ry => "RY",
            DofComponent::Rz => "RZ",
        }
    }
}

/// Path control for a nonlinear static case (decision 0046, based on OOFEM
/// `nlinearstatic.C`, `nrsolver` and `calmls`).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", deny_unknown_fields)]
pub enum NonlinearControl {
    /// Equal load increments from 0 to the full reference load, `λ = k/steps`.
    /// This is the behaviour of models before schema v16 and the default.
    #[default]
    Load,
    /// Direct displacement control: in each of `steps` increments the total
    /// displacement of the named free component is prescribed to
    /// `k/steps * target`, and the load factor `λ` is solved.
    Displacement { joint: Name, component: DofComponent, target: f64 },
    /// Cylindrical arc-length control (OOFEM CALM): each accepted increment
    /// satisfies `||Δu||² + (psi ||f_ref|| Δλ)² = ΔL²` around the previous
    /// equilibrium point, where `f_ref` is the reduced reference load vector.
    ArcLength {
        /// Weight of the load-factor term; units length/force in the model's
        /// declared units (0 reduces the constraint to a displacement sphere).
        #[serde(default = "NonlinearControl::default_psi")]
        psi: f64,
        /// Maximum arc length, in the model's length units.
        step_length: f64,
        /// Initial arc length; defaults to `step_length`.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        initial_step_length: Option<f64>,
        /// Minimum arc length allowed when a step is cut back; 0 allows any.
        #[serde(default)]
        min_step_length: f64,
        /// Iteration count the step-length adaptation aims for (OOFEM
        /// `reqiterations`, default 3, at least 1).
        #[serde(default = "NonlinearControl::default_required_iterations")]
        required_iterations: u32,
        /// Number of restarts with a quarter step length when a step fails to
        /// converge (OOFEM `maxrestarts`, default 4).
        #[serde(default = "NonlinearControl::default_max_restarts")]
        max_restarts: u32,
    },
}

impl NonlinearControl {
    fn default_psi() -> f64 {
        1.0
    }

    fn default_required_iterations() -> u32 {
        3
    }

    fn default_max_restarts() -> u32 {
        4
    }

    fn is_load(control: &Self) -> bool {
        matches!(control, NonlinearControl::Load)
    }
}

/// Piecewise-linear time function `[t (s), value]` used by time-history cases
/// (decision 0051). Values are in SI units independent of the model's declared
/// force/length units: load multipliers are dimensionless, base accelerations
/// m/s² and support displacements m or rad. Outside the range the end values
/// are held; at knots the left/right slope is used.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TimeFunction {
    pub name: Name,
    pub points: Vec<[f64; 2]>,
}

impl TimeFunction {
    pub fn value(&self, t: f64) -> f64 {
        if self.points.is_empty() {
            return 0.0;
        }
        if self.points.len() == 1 || t <= self.points[0][0] {
            return self.points[0][1];
        }
        let last = self.points[self.points.len() - 1];
        if t >= last[0] {
            return last[1];
        }
        for w in self.points.windows(2) {
            let (a, b) = (w[0], w[1]);
            if t >= a[0] && t <= b[0] {
                let f = (t - a[0]) / (b[0] - a[0]);
                return a[1] + f * (b[1] - a[1]);
            }
        }
        last[1]
    }

    pub fn slope(&self, t: f64) -> f64 {
        if self.points.len() < 2 || t < self.points[0][0] || t >= self.points[self.points.len() - 1][0] {
            return 0.0;
        }
        for w in self.points.windows(2) {
            let (a, b) = (w[0], w[1]);
            if t >= a[0] && t < b[0] {
                return (b[1] - a[1]) / (b[0] - a[0]);
            }
        }
        0.0
    }
}

/// Time integration scheme (decision 0051). Newmark defaults to the average
/// acceleration method (`gamma = 0.5`, `beta = 0.25`); HHT uses `alpha` in
/// `[-1/3, 0]` with the standard `gamma = 0.5 - alpha` and
/// `beta = (1 - alpha)^2 / 4`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", deny_unknown_fields)]
pub enum TimeIntegrator {
    Newmark {
        #[serde(default = "TimeIntegrator::newmark_default_gamma")]
        gamma: f64,
        #[serde(default = "TimeIntegrator::newmark_default_beta")]
        beta: f64,
    },
    Hht {
        alpha: f64,
    },
}

impl TimeIntegrator {
    fn newmark_default_gamma() -> f64 {
        0.5
    }
    fn newmark_default_beta() -> f64 {
        0.25
    }
    pub fn kind_name(self) -> &'static str {
        match self {
            TimeIntegrator::Newmark { .. } => "newmark",
            TimeIntegrator::Hht { .. } => "hht",
        }
    }
    /// Newmark gamma, beta and the HHT alpha weighting (0 for Newmark).
    pub fn coefficients(self) -> (f64, f64, f64) {
        match self {
            TimeIntegrator::Newmark { gamma, beta } => (gamma, beta, 0.0),
            TimeIntegrator::Hht { alpha } => (0.5 - alpha, (1.0 - alpha) * (1.0 - alpha) / 4.0, alpha),
        }
    }
}

impl Default for TimeIntegrator {
    fn default() -> Self {
        TimeIntegrator::Newmark { gamma: 0.5, beta: 0.25 }
    }
}

/// Rayleigh damping `C = mass * M + stiffness * K` for time histories.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RayleighDamping {
    #[serde(default)]
    pub mass: f64,
    #[serde(default)]
    pub stiffness: f64,
}

/// Time-history solution method (decision 0051).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TimeHistoryMethod {
    #[default]
    Direct,
    Modal,
}

/// Uniform base acceleration along a global axis: a time function in m/s²
/// (relative-coordinate formulation, `-M r a_g(t)`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GroundAcceleration {
    pub axis: GlobalAxis,
    pub function: Name,
}

/// Prescribed displacement at a held support joint component: a time function
/// in m (translations) or rad (rotations).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SupportMotion {
    pub joint: Name,
    pub component: DofComponent,
    pub function: Name,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", deny_unknown_fields)]
pub enum LoadCase {
    LinearStatic {
        name: Name,
        loads: Vec<ScaledPattern>,
    },
    /// Nonlinear static case (decision 0028). With `geometric: PDelta` the
    /// frames get geometric stiffness from their axial force, iterated until
    /// the displacements converge; fiber sections and load `steps` are
    /// allowed with P-Delta too (decision 0048). With `geometric:
    /// Corotational` a co-rotational frame formulation follows large rotations
    /// by Newton load stepping (decision 0048).
    NonlinearStatic {
        name: Name,
        loads: Vec<ScaledPattern>,
        #[serde(default)]
        geometric: GeometricNonlinearity,
        #[serde(default = "LoadCase::default_max_iterations")]
        max_iterations: u32,
        #[serde(default = "LoadCase::default_tolerance")]
        tolerance: f64,
        /// Equal increments of the path (load steps, displacement increments
        /// or arc-length increments; decisions 0029 and 0046); 1 applies the
        /// full load in one step under load control.
        #[serde(default = "LoadCase::one_step")]
        steps: u32,
        /// Path control; omitted or `Load` is the historical load stepping.
        #[serde(default, skip_serializing_if = "NonlinearControl::is_load")]
        control: NonlinearControl,
    },
    /// Adaptive pushover analysis with concentrated plastic hinges (decision
    /// 0045, ported from PyNiteFEA). `preload` is applied in full; `push` is
    /// added in `steps` base increments, cut back adaptively when a hinge
    /// forms. First-order only; the model must not contain areas, fibers,
    /// releases, offsets, load-only or tension/compression-only frames.
    Pushover {
        name: Name,
        #[serde(default)]
        preload: Vec<ScaledPattern>,
        push: Vec<ScaledPattern>,
        #[serde(default = "LoadCase::pushover_steps")]
        steps: u32,
        #[serde(default = "LoadCase::default_max_iterations")]
        max_iterations: u32,
        /// Relative tangent stiffness along the push pattern (against the
        /// first step) below which a collapse mechanism is declared.
        #[serde(default = "LoadCase::default_mechanism_tol")]
        mechanism_tol: f64,
    },
    /// Linearized buckling under the reference loads (decision 0047, from
    /// OOFEM `linearstability.C`): solves the linear static reference state
    /// for frame axial forces, assembles the initial-stress matrix and returns
    /// the lowest positive critical load-factor multipliers.
    Buckling {
        name: Name,
        loads: Vec<ScaledPattern>,
        modes: u32,
        #[serde(default = "LoadCase::default_tolerance")]
        tolerance: f64,
    },
    /// Linear or nonlinear time-history response (decision 0051).
    TimeHistory {
        name: Name,
        /// Time increment [s], > 0.
        dt: f64,
        /// Number of steps after the initial state at t = 0.
        steps: u32,
        #[serde(default)]
        method: TimeHistoryMethod,
        #[serde(default)]
        integrator: TimeIntegrator,
        #[serde(default)]
        damping: RayleighDamping,
        /// Modal damping ratio for `method: "modal"` (default 0.05).
        #[serde(default = "LoadCase::default_modal_damping")]
        modal_damping: f64,
        /// Number of modes for `method: "modal"` (default 1; ignored by direct).
        #[serde(default = "LoadCase::one_step")]
        modes: u32,
        /// Reference load patterns scaled by the load function in time.
        #[serde(default)]
        loads: Vec<ScaledPattern>,
        /// Time function multiplying the reference loads; omitted is constant 1.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        load_function: Option<Name>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        ground_acceleration: Option<GroundAcceleration>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        support_motions: Vec<SupportMotion>,
        #[serde(default = "LoadCase::default_max_iterations")]
        max_iterations: u32,
        #[serde(default = "LoadCase::default_tolerance")]
        tolerance: f64,
    },
    /// Natural modes (decision 0020).
    Modal {
        name: Name,
        modes: u32,
    },
    /// Base acceleration along a global axis, on the modes of a modal case.
    /// `scale` turns the function values into length/s² in the model's units.
    ResponseSpectrum {
        name: Name,
        modal_case: Name,
        function: Name,
        direction: GlobalAxis,
        scale: f64,
        #[serde(default)]
        combination: ModalCombination,
        /// Modal damping ratio, used by CQC.
        #[serde(default = "LoadCase::default_damping")]
        damping: f64,
    },
}

impl LoadCase {
    fn default_damping() -> f64 {
        0.05
    }

    fn default_modal_damping() -> f64 {
        0.05
    }

    fn default_max_iterations() -> u32 {
        50
    }

    fn default_tolerance() -> f64 {
        1e-10
    }

    fn one_step() -> u32 {
        1
    }

    fn pushover_steps() -> u32 {
        10
    }

    fn default_mechanism_tol() -> f64 {
        1e-3
    }

    pub fn name(&self) -> &str {
        match self {
            LoadCase::LinearStatic { name, .. }
            | LoadCase::NonlinearStatic { name, .. }
            | LoadCase::Pushover { name, .. }
            | LoadCase::Buckling { name, .. }
            | LoadCase::TimeHistory { name, .. }
            | LoadCase::Modal { name, .. }
            | LoadCase::ResponseSpectrum { name, .. } => name,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ScaledCase {
    pub case: Name,
    pub scale: f64,
}

/// SRSS, absolute and range combinations are pending (features F16-*).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", deny_unknown_fields)]
pub enum Combination {
    LinearAdd {
        name: Name,
        cases: Vec<ScaledCase>,
    },
    /// Maximum and minimum of each result among its scaled terms, with the
    /// term that governs each one (decision 0016). Not a state of the structure,
    /// so it cannot be a term of another combination.
    Envelope {
        name: Name,
        cases: Vec<ScaledCase>,
    },
}

impl Combination {
    pub fn name(&self) -> &str {
        match self {
            Combination::LinearAdd { name, .. } | Combination::Envelope { name, .. } => name,
        }
    }

    pub fn terms(&self) -> &[ScaledCase] {
        match self {
            Combination::LinearAdd { cases, .. } | Combination::Envelope { cases, .. } => cases,
        }
    }
}

impl Model {
    /// Returns a copy with every dimensional value converted to SI and
    /// `units` set to SI. The original units are recorded by the caller.
    pub fn to_si(&self) -> Model {
        let u = self.units;
        let l = u.factor(Dim::LENGTH);
        let mut m = self.clone();
        m.units = UnitSystem::default();
        for mat in &mut m.materials {
            mat.e *= u.factor(Dim::STRESS);
            mat.g = mat.g.map(|g| g * u.factor(Dim::STRESS));
            mat.unit_weight *= u.factor(Dim::FORCE_PER_VOLUME);
            // F s²/L⁴: the second is not converted.
            mat.mass_density *= u.factor(Dim::FORCE_PER_VOLUME) / l;
            if let Some(law) = &mut mat.nonlinear {
                law.scale_stress(u.factor(Dim::STRESS));
            }
        }
        let force_factor = u.factor(Dim::FORCE);
        for c in &mut m.load_cases {
            match c {
                LoadCase::ResponseSpectrum { scale, .. } => *scale *= l,
                LoadCase::NonlinearStatic { control, .. } => match control {
                    NonlinearControl::Displacement { component, target, .. } => {
                        if component.index() < 3 {
                            *target *= l;
                        }
                    }
                    NonlinearControl::ArcLength { psi, step_length, initial_step_length, min_step_length, .. } => {
                        *psi *= l / force_factor;
                        *step_length *= l;
                        if let Some(s) = initial_step_length {
                            *s *= l;
                        }
                        *min_step_length *= l;
                    }
                    NonlinearControl::Load => {}
                },
                _ => {}
            }
        }
        for s in &mut m.sections {
            s.area *= u.factor(Dim::AREA);
            s.i33 *= u.factor(Dim::INERTIA);
            s.i22 *= u.factor(Dim::INERTIA);
            s.j *= u.factor(Dim::INERTIA);
            s.as2 *= u.factor(Dim::AREA);
            s.as3 *= u.factor(Dim::AREA);
            if let Some(shape) = &mut s.shape {
                shape.scale(l);
            }
            if let Some(fibers) = &mut s.fibers {
                for fiber in fibers {
                    fiber.area *= u.factor(Dim::AREA);
                    fiber.y *= l;
                    fiber.z *= l;
                }
            }
            if let Some(plastic) = &mut s.plastic {
                plastic.yield_stress *= u.factor(Dim::STRESS);
                plastic.z22 *= u.factor(Dim::SECTION_MODULUS);
                plastic.z33 *= u.factor(Dim::SECTION_MODULUS);
            }
        }
        for link in &mut m.links {
            for component in &mut link.components {
                let rotational = component.component.index() >= 3;
                let stiff_dim = if rotational { Dim::MOMENT } else { Dim::FORCE_PER_LENGTH };
                let yield_dim = if rotational { Dim::MOMENT } else { Dim::FORCE };
                match &mut component.law {
                    LinkLaw::Elastic { stiffness } => *stiffness *= u.factor(stiff_dim),
                    LinkLaw::Gap { stiffness, gap } | LinkLaw::Hook { stiffness, gap } => {
                        *stiffness *= u.factor(stiff_dim);
                        if !rotational {
                            *gap *= l;
                        }
                    }
                    LinkLaw::Bilinear { stiffness, yield_force, .. } => {
                        *stiffness *= u.factor(stiff_dim);
                        *yield_force *= u.factor(yield_dim);
                    }
                }
            }
        }
        for cable in &mut m.cables {
            cable.area *= u.factor(Dim::AREA);
            if let Some(t) = &mut cable.initial_tension {
                *t *= u.factor(Dim::FORCE);
            }
            if let Some(sag) = &mut cable.sag {
                *sag *= l;
            }
        }
        for tendon in &mut m.tendons {
            tendon.force *= u.factor(Dim::FORCE);
        }
        for s in &mut m.area_sections {
            s.thickness *= l;
            s.bending_thickness = s.bending_thickness.map(|t| t * l);
            for layer in &mut s.layers {
                layer.thickness *= l;
            }
        }
        for a in &mut m.area_loads {
            a.value *= u.factor(Dim::STRESS);
        }
        for j in &mut m.joints {
            j.x *= l;
            j.y *= l;
            j.z *= l;
            for k in 0..3 {
                j.springs[k] *= u.factor(Dim::FORCE_PER_LENGTH);
                j.springs[k + 3] *= u.factor(Dim::MOMENT);
                // F s²/L and F L s².
                j.added_mass[k] *= u.factor(Dim::FORCE_PER_LENGTH);
                j.added_mass[k + 3] *= u.factor(Dim::MOMENT);
            }
        }
        for f in &mut m.frames {
            if let Some(r) = &mut f.releases {
                for c in 0..6 {
                    let dim = if c < 3 { Dim::FORCE_PER_LENGTH } else { Dim::MOMENT };
                    r.i_springs[c] *= u.factor(dim);
                    r.j_springs[c] *= u.factor(dim);
                }
            }
            if let Some(o) = &mut f.offsets {
                for k in 0..3 {
                    o.i[k] *= l;
                    o.j[k] *= l;
                }
            }
        }
        for jl in &mut m.joint_loads {
            for k in 0..3 {
                jl.values[k] *= u.factor(Dim::FORCE);
                jl.values[k + 3] *= u.factor(Dim::MOMENT);
            }
        }
        for jd in &mut m.joint_displacements {
            for k in 0..3 {
                jd.values[k] *= l;
            }
        }
        for fl in &mut m.frame_loads {
            match &mut fl.load {
                FrameLoadKind::Uniform { value, .. } => *value *= u.factor(Dim::FORCE_PER_LENGTH),
                FrameLoadKind::Point { value, .. } => *value *= u.factor(Dim::FORCE),
                FrameLoadKind::Trapezoidal { value_start, value_end, .. } => {
                    *value_start *= u.factor(Dim::FORCE_PER_LENGTH);
                    *value_end *= u.factor(Dim::FORCE_PER_LENGTH);
                }
                FrameLoadKind::PointMoment { value, .. } => *value *= u.factor(Dim::MOMENT),
                // Moment per length has the dimension of a force.
                FrameLoadKind::TrapezoidalMoment { value_start, value_end, .. } => {
                    *value_start *= u.factor(Dim::FORCE);
                    *value_end *= u.factor(Dim::FORCE);
                }
            }
        }
        m
    }
}
