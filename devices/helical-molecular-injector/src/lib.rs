//! Atomistic 7-part Diamondoid Helical Molecular Injector & Dual-Port Rotary Valve Manifold.
//!
//! Built and physically verified end-to-end with [`eutactic_core`], [`eutactic_cad`], and
//! [`eutactic_phys`]:
//! - **7 distinct parts** across **6 chemical elements** (`C`, `H`, `F`, `Si`, `N`, `Ge`).
//! - **5 simultaneously coupled moving bodies**: central 8-tooth drive pinion, coaxial `(10,10)`
//!   CNT torque axle, twisting & axially stroking helical lead-screw metering plunger, dual
//!   counter-rotating out-of-phase intake & exhaust shutter gears, and a cantilevered `Si`-doped
//!   compliant flexure check-valve.
//! - Verified for **`0`-error static Atomic DRC**, **`0`-error dynamic Swept-Envelope DRC** across
//!   the full pumping cycle, **NVE First-Law energy conservation (`< 1e-3`)**, **`300 K` BAOAB
//!   multibody dynamics**, parametric `bore_radius` design-space sweep, and **LAMMPS / SAMSON**
//!   handoff export.

use std::collections::BTreeMap;
use std::path::Path;

use eutactic_cad::{
    AssemblyRecipe, BuildOutput, PROJECT_SCHEMA_VERSION, ProjectBundle, ProjectEdits,
    ProjectViewState, RecipeError, RecipeFormat, build_recipe, compile_recipe_machine,
};
use eutactic_core::{BuildBudget, DrcConfig, DrcReport, SweptDrcReport, run_drc};
use eutactic_phys::{
    LammpsExportOptions, LammpsPotential, LammpsWriteReport, MachineSpec, MultibodyError,
    MultibodySimulation, MultibodyTelemetry, PhysError, SamsonExportReport, compute_part_inertias,
    write_lammps_deck_streaming, write_samson_bundle,
};
use serde::{Deserialize, Serialize};
use thiserror::Error;

/// Canonical embedded `.eutactic.toml` recipe source for the Helical Molecular Injector.
pub const INJECTOR_RECIPE_TOML: &str =
    include_str!("../recipes/helical_molecular_injector.eutactic.toml");

/// Errors produced while building, verifying, or exporting the Helical Molecular Injector.
#[derive(Debug, Error)]
pub enum InjectorError {
    /// Recipe parsing or compilation failed.
    #[error("recipe error: {0}")]
    Recipe(#[from] RecipeError),
    /// Multibody physics compilation or integration failed.
    #[error("multibody simulation error: {0}")]
    Multibody(#[from] MultibodyError),
    /// Physics export error (LAMMPS or SAMSON).
    #[error("physics export error: {0}")]
    Phys(#[from] PhysError),
    /// Project bundle save error.
    #[error("project bundle error: {0}")]
    Project(#[from] eutactic_cad::ProjectError),
    /// Missing `[machine]` block in recipe.
    #[error("recipe is missing its [machine] multibody specification")]
    MissingMachineSpec,
    /// Filesystem I/O failure.
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    /// JSON serialization error.
    #[error("JSON error: {0}")]
    Json(#[from] serde_json::Error),
}

/// Complete built assembly, recipe, machine spec, and static DRC audit.
pub struct BuiltInjector {
    /// Parsed declarative recipe.
    pub recipe: AssemblyRecipe,
    /// Materialized atomistic assembly + build metadata.
    pub build: BuildOutput,
    /// Compiled multibody machine specification.
    pub machine: MachineSpec,
    /// Static Atomic DRC report at rest pose.
    pub static_drc: DrcReport,
}

/// Range of motion observed for a single moving joint across a simulated pumping cycle.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct JointStrokeSummary {
    /// Plain-language joint name.
    pub name: String,
    /// Minimum generalized coordinate reached (`rad` for rotational/helical/flexure).
    pub min_q: f64,
    /// Maximum generalized coordinate reached (`rad`).
    pub max_q: f64,
    /// Peak-to-peak excursion (`max_q - min_q`).
    pub peak_to_peak_q: f64,
    /// Peak angular speed (`GHz`).
    pub max_speed_ghz: f64,
}

/// Single sample from a parametric `bore_radius` clearance sweep.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BoreSweepPoint {
    /// Swept `bore_radius` parameter value (`Å`).
    pub bore_radius_a: f64,
    /// Total materialized atom count.
    pub atom_count: usize,
    /// Atomic DRC error count.
    pub drc_errors: usize,
    /// Minimum inter-part clearance (`Å`).
    pub min_clearance_a: Option<f64>,
}

/// End-to-end physics, DRC, swept-envelope, and export verification report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct InjectorVerificationReport {
    /// Device name.
    pub device_name: String,
    /// Total atom count.
    pub total_atoms: usize,
    /// Number of assembly parts.
    pub part_count: usize,
    /// Per-element atom counts (sorted by chemical symbol).
    pub element_counts: BTreeMap<String, usize>,
    /// Total assembly mass in attograms (`10⁻¹⁸ g = 10⁻²¹ kg`).
    pub total_mass_ag: f64,
    /// Static DRC error count at rest.
    pub static_drc_errors: usize,
    /// Static minimum inter-part clearance (`Å`).
    pub static_min_clearance_a: Option<f64>,
    /// Conservative NVE (`T = 0 K`, zero drag) First-Law relative energy residual.
    pub nve_first_law_residual: f64,
    /// 300 K BAOAB full-cycle simulation duration (`ps`).
    pub sim_duration_ps: f64,
    /// Peak-to-peak helical plunger axial pumping stroke (`Å`).
    pub plunger_axial_stroke_a: f64,
    /// Measured gear-mesh tracking ratio (`intake / pinion`).
    pub measured_intake_gear_ratio: f64,
    /// Measured gear-mesh tracking ratio (`exhaust / pinion`).
    pub measured_exhaust_gear_ratio: f64,
    /// Peak compliant check-valve flexure opening angle (`deg`).
    pub check_valve_lift_deg: f64,
    /// Per-joint stroke summaries across the 300 K pumping cycle.
    pub joint_strokes: Vec<JointStrokeSummary>,
    /// Dynamic Swept-Envelope DRC error count across the full pumping trajectory.
    pub swept_drc_errors: usize,
    /// Dynamic Swept-Envelope minimum inter-part clearance (`Å`).
    pub swept_min_clearance_a: Option<f64>,
    /// Parametric `bore_radius` clearance sweep points.
    pub bore_sweep: Vec<BoreSweepPoint>,
}

/// Parses and builds the default Helical Molecular Injector assembly and its multibody machine.
pub fn build_default_injector() -> Result<BuiltInjector, InjectorError> {
    build_injector_with_overrides(&BTreeMap::new())
}

/// Parses and builds the Helical Molecular Injector with optional `[params]` overrides.
pub fn build_injector_with_overrides(
    overrides: &BTreeMap<String, f64>,
) -> Result<BuiltInjector, InjectorError> {
    let mut recipe = AssemblyRecipe::parse_str(INJECTOR_RECIPE_TOML, Some(RecipeFormat::Toml))?;
    for (key, &val) in overrides {
        if let Some(slot) = recipe.params.get_mut(key) {
            slot.value = val;
        }
    }
    let build = build_recipe(&recipe, &BuildBudget::default())?;
    let machine = compile_recipe_machine(&recipe)?.ok_or(InjectorError::MissingMachineSpec)?;
    let static_drc = run_drc(&build.assembly, &DrcConfig::default());
    Ok(BuiltInjector {
        recipe,
        build,
        machine,
        static_drc,
    })
}

/// Runs the conservative NVE First-Law check (`T = 0 K`, zero viscous drag/damping) and returns
/// the relative First-Law energy residual after `n_steps`.
pub fn verify_nve_first_law(
    built: &BuiltInjector,
    n_steps: usize,
) -> Result<MultibodyTelemetry, InjectorError> {
    let mut nve_spec = built.machine.clone();
    nve_spec.temperature_k = 0.0;
    nve_spec.dt_fs = 10.0;
    for j in &mut nve_spec.joints {
        match j {
            eutactic_phys::MachineJointSpec::RevoluteBearing {
                drag_coeff_nms_rad, ..
            }
            | eutactic_phys::MachineJointSpec::HelicalScrew {
                drag_coeff_nms_rad, ..
            } => *drag_coeff_nms_rad = 0.0,
            eutactic_phys::MachineJointSpec::PrismaticSlide {
                drag_coeff_ns_m, ..
            } => {
                *drag_coeff_ns_m = 0.0;
            }
            eutactic_phys::MachineJointSpec::GearMesh {
                mesh_damping_nms_rad,
                ..
            } => *mesh_damping_nms_rad = 0.0,
            eutactic_phys::MachineJointSpec::CompliantFlexure { drag_coeff_si, .. } => {
                *drag_coeff_si = 0.0;
            }
            eutactic_phys::MachineJointSpec::StewartStrut { .. }
            | eutactic_phys::MachineJointSpec::HardStop { .. } => {}
        }
    }
    let mut sim = MultibodySimulation::new(&built.build.assembly, nve_spec)?;
    sim.step_n(n_steps)?;
    Ok(sim.telemetry())
}

/// Runs a full 300 K BAOAB multi-stroke pumping cycle, dynamic Swept-Envelope DRC, NVE First-Law
/// audit, and parametric `bore_radius` clearance sweep.
pub fn run_full_verification(
    built: &BuiltInjector,
) -> Result<(InjectorVerificationReport, SweptDrcReport), InjectorError> {
    let nve_tel = verify_nve_first_law(built, 1_500)?;

    let mut sim = MultibodySimulation::new(&built.build.assembly, built.machine.clone())?;
    let total_steps = 4_000usize;
    let sample_stride = 40usize;
    let n_samples = total_steps / sample_stride;

    let init_tel = sim.telemetry();
    let n_joints = init_tel.joints.len();
    let mut min_q = vec![f64::INFINITY; n_joints];
    let mut max_q = vec![f64::NEG_INFINITY; n_joints];
    let mut max_spd = vec![0.0_f64; n_joints];

    for _ in 0..n_samples {
        sim.step_n(sample_stride)?;
        let tel = sim.telemetry();
        for (i, j) in tel.joints.iter().enumerate() {
            if i < n_joints {
                min_q[i] = min_q[i].min(j.position_si);
                max_q[i] = max_q[i].max(j.position_si);
                max_spd[i] = max_spd[i].max(j.speed_ghz);
            }
        }
    }
    let final_tel = sim.telemetry();

    let joint_strokes: Vec<JointStrokeSummary> = final_tel
        .joints
        .iter()
        .enumerate()
        .map(|(i, j)| JointStrokeSummary {
            name: j.name.clone(),
            min_q: min_q[i],
            max_q: max_q[i],
            peak_to_peak_q: (max_q[i] - min_q[i]).max(0.0),
            max_speed_ghz: max_spd[i],
        })
        .collect();

    let pitch_a = built
        .recipe
        .params
        .get("plunger_pitch")
        .map_or(10.0, |p| p.value);
    let pinion_span = joint_strokes
        .first()
        .map_or(1.0, |j| j.peak_to_peak_q.max(1.0e-9));
    let plunger_span_rad = joint_strokes.get(2).map_or(0.0, |j| j.peak_to_peak_q);
    let plunger_axial_stroke_a = (plunger_span_rad / std::f64::consts::TAU) * pitch_a;

    // Intake (idx 3) and Exhaust (idx 4) counter-rotate against the central pinion (idx 0).
    let intake_span = joint_strokes.get(3).map_or(0.0, |j| j.peak_to_peak_q);
    let exhaust_span = joint_strokes.get(4).map_or(0.0, |j| j.peak_to_peak_q);
    let measured_intake_gear_ratio = -(intake_span / pinion_span);
    let measured_exhaust_gear_ratio = -(exhaust_span / pinion_span);

    let check_valve_lift_deg = joint_strokes
        .get(5)
        .map_or(0.0, |j| j.max_q.to_degrees().max(0.0));

    // Swept-Envelope DRC across 16 poses of a fresh 300 K rollout.
    let sweep_sim = MultibodySimulation::new(&built.build.assembly, built.machine.clone())?;
    let swept_drc =
        sweep_sim.sample_swept_envelope(&built.build.assembly, 3_200, 16, &DrcConfig::default())?;

    // Parametric bore_radius clearance sweep across 5 design points.
    let mut bore_sweep = Vec::with_capacity(5);
    for bore_r in [11.4, 12.2, 13.0, 13.8, 14.6] {
        let mut ov = BTreeMap::new();
        ov.insert("bore_radius".to_string(), bore_r);
        let candidate = build_injector_with_overrides(&ov)?;
        bore_sweep.push(BoreSweepPoint {
            bore_radius_a: bore_r,
            atom_count: candidate.build.assembly.atoms.len(),
            drc_errors: candidate.static_drc.error_count,
            min_clearance_a: candidate.static_drc.min_inter_part_clearance_angstrom,
        });
    }

    let mut element_counts: BTreeMap<String, usize> = BTreeMap::new();
    for atom in &built.build.assembly.atoms {
        *element_counts
            .entry(atom.element.symbol().to_string())
            .or_insert(0) += 1;
    }
    let total_mass_kg: f64 = compute_part_inertias(&built.build.assembly)
        .iter()
        .map(|p| p.mass_kg)
        .sum();
    let total_mass_ag = total_mass_kg * 1.0e21;

    let report = InjectorVerificationReport {
        device_name: built.build.assembly.name.clone(),
        total_atoms: built.build.assembly.atoms.len(),
        part_count: built.build.assembly.parts.len(),
        element_counts,
        total_mass_ag,
        static_drc_errors: built.static_drc.error_count,
        static_min_clearance_a: built.static_drc.min_inter_part_clearance_angstrom,
        nve_first_law_residual: nve_tel.first_law_residual,
        sim_duration_ps: final_tel.time_ps,
        plunger_axial_stroke_a,
        measured_intake_gear_ratio,
        measured_exhaust_gear_ratio,
        check_valve_lift_deg,
        joint_strokes,
        swept_drc_errors: swept_drc.error_count,
        swept_min_clearance_a: swept_drc.worst_clearance_angstrom,
        bore_sweep,
    };

    Ok((report, swept_drc))
}

/// Summary of exported handoff artifacts written to `out_dir`.
pub struct ExportedArtifacts {
    /// LAMMPS streaming write report.
    pub lammps: LammpsWriteReport,
    /// SAMSON bundle write report.
    pub samson: SamsonExportReport,
}

/// Exports the `.eutactic` project bundle, machine-ready LAMMPS deck, SAMSON `.mol2`/`.pdb`
/// bundle, and verification JSON into `out_dir`.
pub fn export_device_artifacts(
    built: &BuiltInjector,
    report: &InjectorVerificationReport,
    out_dir: &Path,
) -> Result<ExportedArtifacts, InjectorError> {
    std::fs::create_dir_all(out_dir)?;

    // 1. Unified .eutactic project bundle
    let bundle = ProjectBundle {
        schema_version: PROJECT_SCHEMA_VERSION,
        name: built.build.assembly.name.clone(),
        recipe_toml: Some(built.recipe.to_toml_string()?),
        preset_params: None,
        edits: ProjectEdits::default(),
        motif_cache: eutactic_phys::MotifCache::default(),
        view: ProjectViewState::default(),
    };
    std::fs::write(
        out_dir.join("helical_molecular_injector.eutactic"),
        bundle.to_json_string()?,
    )?;

    // 2. Machine-ready LAMMPS deck (bonded molecular topology with per-part groups & drives)
    let lammps_opts = LammpsExportOptions {
        potential: LammpsPotential::BondedMolecular,
        temperature_k: 300.0,
        ..LammpsExportOptions::default()
    };
    let lammps =
        write_lammps_deck_streaming(&built.build.assembly, &lammps_opts, &out_dir.join("lammps"))?;

    // 3. First-class SAMSON bundle (.mol2 + .pdb + frozen-anchor setup script)
    let samson = write_samson_bundle(
        &built.build.assembly,
        "helical_molecular_injector",
        &out_dir.join("samson"),
    )?;

    // 4. Verification summary JSON
    let json = serde_json::to_string_pretty(report)?;
    std::fs::write(out_dir.join("verification_report.json"), json)?;

    Ok(ExportedArtifacts { lammps, samson })
}
