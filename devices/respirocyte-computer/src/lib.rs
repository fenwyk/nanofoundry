//! PDK-1 Merkle rotary diamondoid onboard computer for a Freitas-class respirocyte.
//!
//! Synthesizes, DRC-audits, and physically simulates three complementary `PDK-1`
//! (zero-sliding-sleeve Merkle rotary 4-bar linkage) nanomechanical computer architectures
//! at human core blood temperature (`310.15 K` / `37.0 °C`) using `steric-eda` and `steric-sim`:
//!
//! 1. **Stateful Respirocyte Flight Controller (`respirocyte_controller_pdk1`):**
//!    Compiled from `rtl/respirocyte_controller.v` into 4-phase dual-rail sequential `PDK-1`
//!    Merkle rotary linkages with glitch-free registered O₂/CO₂ sorting-rotor commands,
//!    water-ballast apheresis trim, glucose-O₂ fuel-cell throttling, acoustic physician
//!    command decoding, and a sticky hardware failsafe latch.
//! 2. **Sub-Landauer 2-Tier 3D Mirror Reversible Decision Core (`respirocyte_rev_core_pdk1`):**
//!    Compiled via Automated Bennett Compute–Copy–Uncompute onto a 2-Tier 3D Mirror `PDK-1`
//!    fabric (`Tier 0` Forward `F` at `z = 0.0 / 0.52`, Z-couplers at `z = 1.06`, `Tier 1`
//!    Mirror `F⁻¹` at `z = 1.60 / 2.12`) achieving sub-`kT ln 2` energy dissipation at `310.15 K`.
//! 3. **Bijective 2-Tier 3D Mirror Pendulum Inventory Core (`respirocyte_pendulum_pdk1`):**
//!    Program-specialized 4-register reversible `PDK-1` microcontroller executing
//!    `firmware/respirocyte_gas_loop.pendulum` forward (`DIR = +1`, peripheral tissue transit)
//!    and reversing bit-exactly (`DIR = -1`, pulmonary recharge).

use serde::{Deserialize, Serialize};
use steric_eda::{
    DrcIssue, DrcSeverity, LayoutStats, MirrorLayout, MirrorPnrOptions, Pdk0Rules, PebbleSchedule,
    PendulumProgram, PendulumState, SequentialLayout, SequentialPdk, assemble_pendulum,
    bennett_compile_netlist, compile_verilog_to_netlist, compute_layout_stats,
    lower_and_balance_sequential, lower_rev_netlist, place_and_route_mirror,
    place_and_route_sequential_with_pdk, run_full_drc, run_pendulum_program_physical_step,
    run_reversible_drc, synthesize_pendulum_program_core,
};
use steric_sim::{
    ArticulatedArmSpec, Axis, BOLTZMANN_J_PER_K, CalibratedMaterial, CircuitSpec,
    CustomVisualRigSpec, ExternalMechanismSpec, LinearValveSpec, MaterialPreset, MechanismSnapshot,
    MotionKind, PortMetadata, RigAttachment, RigidVisualPrimitive, SimWorld, SortingRotorSpec,
    VisualShape,
};
use thiserror::Error;

/// Human core blood temperature in Kelvin (`37.0 °C`).
pub const BLOOD_TEMP_K: f64 = 310.15;

/// Landauer minimum bit-erasure energy at `310.15 K` (`k_B T ln 2`, ~`2.968 zJ`).
pub const LANDAUER_LIMIT_310K_J: f64 = BOLTZMANN_J_PER_K * BLOOD_TEMP_K * std::f64::consts::LN_2;

/// Freitas (1998) respirocyte glucose-O₂ chemomechanical powerplant output (`0.3 pW`).
pub const FREITAS_POWER_BUDGET_W: f64 = 0.3e-12;

/// Freitas (1998) respirocyte physiological control loop cadence (`10 kHz`).
pub const FREITAS_CONTROL_RATE_HZ: f64 = 10_000.0;

/// Freitas (1998) respirocyte onboard computer linear dimension envelope (`124 nm` cube).
pub const FREITAS_CORE_ENVELOPE_NM: f64 = 124.0;

/// Freitas (1998) respirocyte outer diamondoid spherical hull diameter (`1,000 nm` = `1 µm`).
pub const FREITAS_HULL_DIAMETER_NM: f64 = 1_000.0;

/// Synthesizable Verilog RTL source for the stateful `PDK-1` Respirocyte Flight Controller.
pub const RESPIROCYTE_CONTROLLER_VERILOG: &str = include_str!("../rtl/respirocyte_controller.v");

/// Synthesizable Verilog RTL source for the combinational decision kernel compiled reversibly.
pub const RESPIROCYTE_REV_DECISION_VERILOG: &str =
    include_str!("../rtl/respirocyte_rev_decision.v");

/// Bijective Pendulum assembly firmware for the 2-Tier 3D Mirror `PDK-1` inventory core.
pub const RESPIROCYTE_PENDULUM_FIRMWARE: &str =
    include_str!("../firmware/respirocyte_gas_loop.pendulum");

/// Physiological `310.15 K` LAMMPS-derived diamondoid `CalibratedMaterial` JSON.
pub const DIAMOND_310K_MATERIAL_JSON: &str =
    include_str!("../data/diamond_310k_physiological.json");

/// Errors returned by respirocyte synthesis, calibration, or physical verification.
#[derive(Debug, Error)]
pub enum RespirocyteError {
    /// Failed to parse the physiological `CalibratedMaterial` JSON.
    #[error("material calibration JSON error: {0}")]
    Material(String),
    /// Failed to compile Verilog RTL into a gate-level netlist.
    #[error("Verilog compilation error: {0}")]
    Verilog(String),
    /// Failed during steric netlist lowering or reversible synthesis.
    #[error("EDA synthesis error: {0}")]
    Eda(String),
    /// Failed to construct or execute the `steric-sim` physics world.
    #[error("physics simulation error: {0}")]
    Simulation(String),
    /// Output or state dual-rail pair did not resolve cleanly above logic threshold.
    #[error("indeterminate dual-rail state on signal '{0}'")]
    IndeterminateSignal(String),
}

/// Physician acoustic command channel (`cmd[1:0]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum AcousticCommand {
    /// `00`: Autonomous physiological O₂/CO₂ transport across lung and tissue capillaries.
    Normal = 0,
    /// `01`: Emergency hypoxia/hypercapnia override (force O₂ release and CO₂ uptake).
    Boost = 1,
    /// `10`: Water-ballast buoyancy trim for apheresis/excretion; locks gas sorting rotors.
    Purge = 2,
    /// `11`: Hard safe standby and sticky hardware fault-latch clear (when `fault_in == false`).
    SafeReset = 3,
}

impl AcousticCommand {
    /// Raw 2-bit encoding (`0..=3`).
    #[must_use]
    pub const fn bits(self) -> u8 {
        self as u8
    }
}

/// Controller operating mode (`mode[1:0]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum OperatingMode {
    /// `00`: Quiescent coasting (tanks full/empty or capillary deadband; fuel cell idle).
    Coast = 0,
    /// `01`: Pulmonary capillary loading (load O₂, vent CO₂).
    LungLoad = 1,
    /// `10`: Peripheral tissue delivery (release O₂, uptake CO₂).
    TissueDeliver = 2,
    /// `11`: Safety interlock engaged (fault latched or physician SAFE_RESET command).
    SafeFault = 3,
}

impl OperatingMode {
    /// Decodes a 2-bit mode code into an [`OperatingMode`].
    #[must_use]
    pub const fn from_bits(bits: u8) -> Self {
        match bits & 0b11 {
            0 => Self::Coast,
            1 => Self::LungLoad,
            2 => Self::TissueDeliver,
            _ => Self::SafeFault,
        }
    }
}

/// Complete physiological and acoustic sensor snapshot driving the Respirocyte Flight Controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct PhysiologicalSensors {
    /// Ambient blood `pO2` level (`0`=hypoxic, `1`=venous, `2`=capillary, `3`=alveolar).
    pub o2_env: u8,
    /// Ambient blood `pCO2` level (`0`=alveolar, `1`=arterial, `2`=venous, `3`=hypercapnic).
    pub co2_env: u8,
    /// Internal `1,000 atm` O₂ tank full limit switch.
    pub o2_full: bool,
    /// Internal O₂ tank empty floor switch.
    pub o2_empty: bool,
    /// Internal `1,000 atm` CO₂ tank full limit switch.
    pub co2_full: bool,
    /// Internal CO₂ tank empty floor switch.
    pub co2_empty: bool,
    /// Decoded physician acoustic command.
    pub cmd: AcousticCommand,
    /// Hardware over-temperature (`>313 K`) or over-pressure (`>1,050 atm`) trip sensor.
    pub fault_in: bool,
}

/// Clocked architectural state and glitch-free actuator outputs of the Respirocyte Controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct ControllerState {
    /// Latched 2-bit operating mode.
    pub mode: u8,
    /// Sticky hardware failsafe latch.
    pub fault_lat: bool,
    /// O₂ sorting rotors INWARD (pulmonary loading).
    pub o2_load: bool,
    /// O₂ sorting rotors OUTWARD (peripheral tissue delivery).
    pub o2_rel: bool,
    /// CO₂ sorting rotors INWARD (tissue scrubbing).
    pub co2_up: bool,
    /// CO₂ sorting rotors OUTWARD (pulmonary venting).
    pub co2_vent: bool,
    /// Glucose-O₂ chemomechanical fuel-cell enable.
    pub gluc_en: bool,
    /// Water-ballast buoyancy trim valve (apheresis purge).
    pub ballast: bool,
    /// Global mechanical rotor safety interlock.
    pub safe_lock: bool,
}

impl ControllerState {
    /// Computes the exact reference next state matching `rtl/respirocyte_controller.v`.
    #[must_use]
    pub const fn reference_next(self, s: PhysiologicalSensors) -> Self {
        let cmd_bits = s.cmd.bits();
        let cmd_normal = cmd_bits == 0;
        let cmd_boost = cmd_bits == 1;
        let cmd_purge = cmd_bits == 2;
        let cmd_safe = cmd_bits == 3;

        let tank_paradox = (s.o2_full && s.o2_empty) || (s.co2_full && s.co2_empty);
        let trip_now = s.fault_in || tank_paradox;
        let next_fault = trip_now || (self.fault_lat && !cmd_safe);
        let locked = next_fault || cmd_safe;

        let lung_zone = (s.o2_env & 0b11) == 0b11 && (s.co2_env & 0b10) == 0;
        let tissue_zone = (s.o2_env & 0b10) == 0 || (s.co2_env & 0b11) == 0b11;
        let deliver_req = (cmd_normal && !lung_zone && tissue_zone) || cmd_boost;

        let o2_load = !locked && cmd_normal && lung_zone && !s.o2_full;
        let o2_rel = !locked && deliver_req && !s.o2_empty;
        let co2_vent = !locked && cmd_normal && lung_zone && !s.co2_empty;
        let co2_up = !locked && deliver_req && !s.co2_full;
        let ballast = !locked && cmd_purge;
        let gluc_en = !locked && (o2_load || o2_rel || co2_vent || co2_up || ballast);
        let mode = if locked {
            3
        } else if o2_rel || co2_up {
            2
        } else if o2_load || co2_vent {
            1
        } else {
            0
        };

        Self {
            mode,
            fault_lat: next_fault,
            o2_load,
            o2_rel,
            co2_up,
            co2_vent,
            gluc_en,
            ballast,
            safe_lock: locked,
        }
    }

    /// Checks safety invariants that must hold on every clock cycle in vivo.
    #[must_use]
    pub const fn safety_invariants_hold(self) -> bool {
        let mutually_exclusive_o2 = !(self.o2_load && self.o2_rel);
        let mutually_exclusive_co2 = !(self.co2_up && self.co2_vent);
        let safe_kills_all = !self.safe_lock
            || (!self.o2_load
                && !self.o2_rel
                && !self.co2_up
                && !self.co2_vent
                && !self.gluc_en
                && !self.ballast);
        mutually_exclusive_o2 && mutually_exclusive_co2 && safe_kills_all
    }
}

/// Mechanical `PDK-1` purity and DRC audit summary for a synthesized [`CircuitSpec`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Pdk1Audit {
    /// Total mechanical rods/bars in the synthesized fabric.
    pub total_rods: usize,
    /// Number of rods using Merkle rotary (`ParallelCrank` or `Rotary`) motion.
    pub rotary_rods: usize,
    /// Number of rods using linear sliding motion (must be `0` for pure `PDK-1`).
    pub linear_rods: usize,
    /// Number of compact covalent rotary pivot anchor pads (`2 × rotary_rods`).
    pub rotary_pivot_pads: usize,
    /// Number of elongated linear sliding guide sleeves (must be `0` for pure `PDK-1`).
    pub sliding_sleeves: usize,
    /// Swept-AABB and reversible DRC error count (target: `0`).
    pub drc_errors: usize,
    /// Swept-AABB and reversible DRC warning count (target: `0`).
    pub drc_warnings: usize,
    /// Physical bounding box `[X, Y, Z]` in nanometers.
    pub bbox_nm: [f64; 3],
    /// Physical bounding volume in cubic nanometers (`nm³`).
    pub volume_nm3: f64,
    /// Equivalent cube edge length (`volume^(1/3)`) in nanometers (compare to Freitas `124 nm`).
    pub equivalent_cube_nm: f64,
    /// Total diamondoid mass in attograms (`10⁻¹⁸ g` = `10⁻²¹ kg`).
    pub mass_ag: f64,
    /// Maximum fan-out across all rods.
    pub max_fanout: usize,
    /// Total steric interlocks.
    pub interlock_count: usize,
}

impl Pdk1Audit {
    /// Computes a [`Pdk1Audit`] from a [`CircuitSpec`] and its DRC results.
    #[must_use]
    pub fn from_spec(spec: &CircuitSpec, drc: &[DrcIssue]) -> Self {
        let stats: LayoutStats = compute_layout_stats(spec);
        let mut rotary_rods = 0usize;
        let mut linear_rods = 0usize;
        for rod in &spec.rods {
            match rod.motion {
                MotionKind::ParallelCrank { .. } | MotionKind::Rotary { .. } => rotary_rods += 1,
                MotionKind::Linear(_) => linear_rods += 1,
            }
        }
        let mut rotary_pivot_pads = 0usize;
        let mut sliding_sleeves = 0usize;
        for g in &spec.guides {
            if g.size[0] <= 0.75 && g.size[1] <= 0.75 {
                rotary_pivot_pads += 1;
            } else {
                sliding_sleeves += 1;
            }
        }
        let drc_errors = drc
            .iter()
            .filter(|i| i.severity == DrcSeverity::Error)
            .count();
        let drc_warnings = drc
            .iter()
            .filter(|i| i.severity == DrcSeverity::Warning)
            .count();
        let nm_per_stroke = spec.scale.length_m * 1.0e9;
        let bbox_nm = [
            f64::from(stats.bbox_stroke[0]) * nm_per_stroke,
            f64::from(stats.bbox_stroke[1]) * nm_per_stroke,
            f64::from(stats.bbox_stroke[2]) * nm_per_stroke,
        ];
        let volume_nm3 = stats.volume_m3 * 1.0e27;
        let equivalent_cube_nm = volume_nm3.cbrt();
        let mass_ag = stats.total_mass_kg * 1.0e21;

        Self {
            total_rods: spec.rods.len(),
            rotary_rods,
            linear_rods,
            rotary_pivot_pads,
            sliding_sleeves,
            drc_errors,
            drc_warnings,
            bbox_nm,
            volume_nm3,
            equivalent_cube_nm,
            mass_ag,
            max_fanout: stats.max_fanout,
            interlock_count: stats.interlock_count,
        }
    }

    /// Returns `true` if every rod is rotary `PDK-1`, there are zero sliding sleeves,
    /// and DRC reports `0` errors and `0` warnings.
    #[must_use]
    pub const fn is_clean_pdk1(&self) -> bool {
        self.total_rods > 0
            && self.rotary_rods == self.total_rods
            && self.linear_rods == 0
            && self.sliding_sleeves == 0
            && self.drc_errors == 0
            && self.drc_warnings == 0
    }
}

/// Synthesized `PDK-1` stateful Respirocyte Flight Controller bundle.
#[derive(Debug, Clone)]
pub struct RespirocyteControllerBuild {
    /// Complete 4-phase dual-rail sequential `PDK-1` layout calibrated to `310.15 K`.
    pub layout: SequentialLayout,
    /// Swept-AABB DRC findings.
    pub drc: Vec<DrcIssue>,
    /// `PDK-1` mechanical purity and footprint audit.
    pub audit: Pdk1Audit,
    /// Compilation front-end used (`"built-in RTL"` or `"Yosys"`).
    pub backend: &'static str,
}

/// Synthesized `PDK-1` 2-Tier 3D Mirror Reversible Decision Core bundle.
#[derive(Debug, Clone)]
pub struct RespirocyteReversibleBuild {
    /// Complete 2-Tier 3D Mirror reversible `PDK-1` layout calibrated to `310.15 K`.
    pub layout: MirrorLayout,
    /// Full reversible 4-layer swept-AABB + uncompute-balance DRC findings.
    pub drc: Vec<DrcIssue>,
    /// `PDK-1` mechanical purity and footprint audit.
    pub audit: Pdk1Audit,
}

/// Synthesized `PDK-1` 2-Tier 3D Mirror Pendulum Inventory Microcontroller bundle.
#[derive(Debug, Clone)]
pub struct RespirocytePendulumBuild {
    /// Assembled bijective Pendulum firmware program.
    pub program: PendulumProgram,
    /// Program-specialized 2-Tier 3D Mirror `PDK-1` layout calibrated to `310.15 K`.
    pub layout: MirrorLayout,
    /// Full reversible DRC findings.
    pub drc: Vec<DrcIssue>,
    /// `PDK-1` mechanical purity and footprint audit.
    pub audit: Pdk1Audit,
}

/// Result of one physiological scenario step executed in `310.15 K` BAOAB Langevin physics.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ScenarioStepResult {
    /// Clinical scenario name.
    pub name: String,
    /// Applied sensor inputs.
    pub sensors: PhysiologicalSensors,
    /// Expected architectural state from reference RTL semantics.
    pub expected: ControllerState,
    /// Measured physical state decoded from `PDK-1` rotary rods in `SimWorld`.
    pub measured: ControllerState,
    /// Whether physical simulation matched reference RTL bit-for-bit.
    pub matched: bool,
    /// Energy dissipated during this state transition in zeptojoules (`zJ`).
    pub dissipation_zj: f64,
    /// First-Law conservation residual in reduced units over this step.
    pub first_law_residual: f64,
    /// Relative First-Law conservation residual normalized by cycle work/dissipation.
    pub first_law_relative_residual: f64,
}

/// Complete physiological scenario verification and Freitas power-budget report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ControllerPhysicsReport {
    /// Per-scenario verification results.
    pub scenarios: Vec<ScenarioStepResult>,
    /// Simulated clock frequency in MHz (`1 / (T_clk_si * 1e6)`).
    pub simulated_clock_mhz: f64,
    /// Mean energy dissipated per state update at the simulated fast clock in `zJ`.
    pub mean_dissipation_per_step_zj: f64,
    /// Upper-bound power at Freitas's `10 kHz` control rate assuming no further adiabatic scaling (`fW`).
    pub power_at_10khz_no_adiabatic_fw: f64,
    /// Viscous adiabatic power at Freitas's `10 kHz` control rate (`P_adiabatic ∝ f^2`, `fW`).
    pub power_at_10khz_adiabatic_fw: f64,
    /// Headroom factor relative to Freitas's `0.3 pW` (`300 fW`) budget (conservative bound).
    pub freitas_power_margin_conservative: f64,
    /// Headroom factor relative to Freitas's `0.3 pW` (`300 fW`) budget (adiabatic scaling).
    pub freitas_power_margin_adiabatic: f64,
    /// Total `O₂` molecular quanta pumped across intake & delivery sorting rotors over the mission.
    pub o2_quanta_pumped: u64,
    /// Total `CO₂` molecular quanta pumped across scrub & vent sorting rotors over the mission.
    pub co2_quanta_pumped: u64,
    /// Peak normalized opening (`0..=1`) reached by the coupled water-ballast valve piston.
    pub peak_ballast_valve_open: f32,
    /// Total pick-and-place strokes completed by the coupled glucose fuel-cell articulated arm.
    pub glucose_arm_cycles: u64,
}

/// Sub-Landauer thermodynamic audit of the 2-Tier 3D Mirror Reversible `PDK-1` Decision Core.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ReversibleEnergyAudit {
    /// Number of physiological test vectors verified bit-for-bit in `310.15 K` physics.
    pub vectors_verified: usize,
    /// Total bijective gates (`RevGate` count) in the Bennett-compiled core.
    pub bijective_gate_count: usize,
    /// Clock period used for the adiabatic audit in reduced units (`T0 = 1 ps`).
    pub period_reduced: f64,
    /// Steady-state heat dissipated per thermalized compute+uncompute retractile cycle (`zJ`).
    pub dissipation_per_cycle_zj: f64,
    /// Steady-state clock work per thermalized cycle (`zJ`, should match dissipation closely).
    pub clock_work_per_cycle_zj: f64,
    /// Dissipation per bijective gate op in units of `k_B T` at `310.15 K`.
    pub dissipation_per_gate_kt: f64,
    /// Dissipation per bijective gate op normalized to the Landauer limit `k_B T ln 2`.
    pub landauer_ratio: f64,
    /// Adiabatic scaling ratio `W_clk(T) / W_clk(T/2)` (ideal viscous `1/T` scaling = `0.50`,
    /// strictly `< 0.70` proves zero snap-through floor and sub-Landauer scaling at lower clocks).
    pub adiabatic_halving_ratio: f64,
    /// Projected dissipation per bijective gate op at Freitas's `10 kHz` rate (`k_B T ln 2` units).
    pub landauer_ratio_at_10khz: f64,
    /// Conservative power at Freitas's `10 kHz` rate without further slowing (`fW`).
    pub power_at_10khz_no_slowdown_fw: f64,
    /// Adiabatic power at Freitas's `10 kHz` rate (`P ∝ f^2`, `aW`).
    pub power_at_10khz_adiabatic_aw: f64,
    /// Maximum uncomputed ancilla rod residual `q` at the mid-cycle hold point.
    pub max_ancilla_residual: f64,
    /// Maximum non-input rod residual `q` after full retractile reset.
    pub max_reset_residual: f64,
    /// First-Law conservation residual over the steady-state retractile cycle (reduced units).
    pub first_law_residual: f64,
}

/// Bijective forward-and-reverse physical execution report for the `PDK-1` Pendulum inventory core.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PendulumTransitReport {
    /// Initial architectural registers `[R0, R1, R2, R3]` before tissue transit.
    pub initial_regs: [u8; 4],
    /// Registers after executing the full tissue-transit firmware forward (`DIR = +1`).
    pub post_transit_regs: [u8; 4],
    /// Registers after reversing (`DIR = -1`) through pulmonary recharge back to start.
    pub post_reverse_regs: [u8; 4],
    /// Number of forward steps executed (`== number of reverse steps`).
    pub steps_each_way: usize,
    /// Maximum ancilla displacement residual across all forward and reverse physical steps.
    pub max_ancilla_residual: f64,
    /// Maximum end-of-cycle retractile reset residual across all physical steps.
    pub max_end_residual: f64,
    /// True iff every forward & reverse step matched `PendulumState::step_arch` and returned to exact initial state.
    pub exact_bijection_verified: bool,
}

/// Loads the physiological `310.15 K` LAMMPS-derived diamondoid [`CalibratedMaterial`].
///
/// # Errors
/// Returns [`RespirocyteError::Material`] if the embedded JSON fails schema validation.
pub fn physiological_diamond_310k() -> Result<CalibratedMaterial, RespirocyteError> {
    CalibratedMaterial::from_json(DIAMOND_310K_MATERIAL_JSON)
        .map_err(|e| RespirocyteError::Material(e.to_string()))
}

/// Shifts a synthesized `PDK-1` diamondoid [`CircuitSpec`]'s thermal bath to human core blood
/// temperature (`310.15 K` / `37.0 °C`) while preserving `PDK-1` covalent rotary-joint damping
/// and steric force balance.
pub fn apply_physiological_blood_temp_310k(spec: &mut CircuitSpec) {
    if let steric_sim::Regime::Nanoscale { ref mut temp_k, .. } = spec.regime {
        *temp_k = BLOOD_TEMP_K;
    }
}

/// Human-readable port metadata for the stateful `PDK-1` Respirocyte Flight Controller.
#[must_use]
pub fn controller_io_metadata() -> Vec<PortMetadata> {
    vec![
        // Outputs
        PortMetadata::new("mode", "Operating Mode")
            .with_description("Active physiological state machine mode")
            .with_value_labels(["Coast", "Lung Load", "Tissue Deliver", "Safe Fault"]),
        PortMetadata::new("fault_lat", "Fault Latch")
            .with_description("Sticky hardware failsafe latch; clears only on Safe Reset")
            .with_value_labels(["Clear", "Tripped"]),
        PortMetadata::new("o2_load", "O₂ Intake Rotors")
            .with_description("Pulmonary oxygen sorting rotors pumping inward")
            .with_value_labels(["Idle", "Loading"]),
        PortMetadata::new("o2_rel", "O₂ Delivery Rotors")
            .with_description("Peripheral tissue oxygen sorting rotors pumping outward")
            .with_value_labels(["Idle", "Releasing"]),
        PortMetadata::new("co2_up", "CO₂ Scrub Rotors")
            .with_description("Tissue carbon-dioxide sorting rotors pumping inward")
            .with_value_labels(["Idle", "Uptake"]),
        PortMetadata::new("co2_vent", "CO₂ Vent Rotors")
            .with_description("Pulmonary carbon-dioxide sorting rotors venting outward")
            .with_value_labels(["Idle", "Venting"]),
        PortMetadata::new("gluc_en", "Glucose Fuel Cell")
            .with_description("Glucose-O₂ chemomechanical powerplant throttle")
            .with_value_labels(["Standby", "Active"]),
        PortMetadata::new("ballast", "Water Ballast Valve")
            .with_description("Buoyancy trim valve for apheresis / excretion purge")
            .with_value_labels(["Closed", "Venting"]),
        PortMetadata::new("safe_lock", "Rotor Safety Lock")
            .with_description("Global mechanical interlock locking all sorting rotors")
            .with_value_labels(["Unlocked", "Locked"]),
        // Inputs
        PortMetadata::new("o2_env", "Ambient Blood O₂")
            .with_description("Local blood oxygen partial pressure (pO₂)")
            .with_value_labels(["Hypoxic", "Venous", "Capillary", "Alveolar"]),
        PortMetadata::new("co2_env", "Ambient Blood CO₂")
            .with_description("Local blood carbon-dioxide partial pressure (pCO₂)")
            .with_value_labels(["Alveolar", "Arterial", "Venous", "Hypercapnic"]),
        PortMetadata::new("cmd", "Acoustic Command")
            .with_description("Physician external modulated acoustic command channel")
            .with_value_labels(["Normal", "Boost", "Purge", "Safe Reset"]),
        PortMetadata::new("o2_full", "O₂ Tank Full (1000 atm)")
            .with_description("Internal O₂ pressure vessel upper safety limit switch")
            .with_value_labels(["OK", "Full"]),
        PortMetadata::new("o2_empty", "O₂ Tank Empty")
            .with_description("Internal O₂ pressure vessel lower floor switch")
            .with_value_labels(["OK", "Empty"]),
        PortMetadata::new("co2_full", "CO₂ Tank Full (1000 atm)")
            .with_description("Internal CO₂ pressure vessel upper safety limit switch")
            .with_value_labels(["OK", "Full"]),
        PortMetadata::new("co2_empty", "CO₂ Tank Empty")
            .with_description("Internal CO₂ pressure vessel lower floor switch")
            .with_value_labels(["OK", "Empty"]),
        PortMetadata::new("fault_in", "Thermal / Pressure Trip")
            .with_description("Hardware over-temperature (>313 K) or >1,050 atm trip sensor")
            .with_value_labels(["OK", "Fault"]),
    ]
}

/// Human-readable port metadata for the 2-Tier 3D Mirror Reversible `PDK-1` Decision Core.
#[must_use]
pub fn reversible_core_io_metadata() -> Vec<PortMetadata> {
    vec![
        PortMetadata::new("o2_load", "O₂ Intake Rotors")
            .with_description("Pulmonary oxygen sorting rotors pumping inward")
            .with_value_labels(["Idle", "Loading"]),
        PortMetadata::new("o2_rel", "O₂ Delivery Rotors")
            .with_description("Peripheral tissue oxygen sorting rotors pumping outward")
            .with_value_labels(["Idle", "Releasing"]),
        PortMetadata::new("safe_lock", "Rotor Safety Lock")
            .with_description("Global mechanical safety interlock")
            .with_value_labels(["Unlocked", "Locked"]),
        PortMetadata::new("o2_hi", "High Blood O₂ (Alveoli)")
            .with_description("Ambient blood pO₂ above pulmonary loading threshold")
            .with_value_labels(["Low", "High"]),
        PortMetadata::new("co2_hi", "High Blood CO₂ (Tissue)")
            .with_description("Ambient blood pCO₂ above peripheral tissue threshold")
            .with_value_labels(["Low", "High"]),
        PortMetadata::new("tank_full", "O₂ Tank Full")
            .with_description("Internal 1,000 atm O₂ tank upper limit switch")
            .with_value_labels(["OK", "Full"]),
        PortMetadata::new("tank_empty", "O₂ Tank Empty")
            .with_description("Internal O₂ tank empty floor switch")
            .with_value_labels(["OK", "Empty"]),
        PortMetadata::new("boost", "Acoustic Boost Override")
            .with_description("Physician emergency hypoxia delivery override")
            .with_value_labels(["Off", "Boost"]),
        PortMetadata::new("fault", "Hardware Fault Trip")
            .with_description("Over-temperature or over-pressure failsafe sensor")
            .with_value_labels(["OK", "Fault"]),
    ]
}

/// Human-readable port metadata for the 2-Tier 3D Mirror `PDK-1` Pendulum Inventory Core.
#[must_use]
pub fn pendulum_core_io_metadata() -> Vec<PortMetadata> {
    vec![
        PortMetadata::new("r0", "O₂ Tank Inventory")
            .with_description("4-bit quantized O₂ pressure register (0..15 bins)"),
        PortMetadata::new("r1", "CO₂ Tank Inventory")
            .with_description("4-bit quantized CO₂ pressure register (0..15 bins)"),
        PortMetadata::new("r2", "Exchange Quantum")
            .with_description("Gas-exchange quantum per capillary transit"),
        PortMetadata::new("r3", "Telemetry Ledger")
            .with_description("Bijective metabolic acoustic checksum register"),
        PortMetadata::new("br", "Branch Offset")
            .with_description("Zero-history reversible Pendulum branch offset"),
        PortMetadata::new("imm", "Immediate Operand")
            .with_description("4-bit instruction immediate value"),
    ]
}

/// Builds the closed-loop Freitas Respirocyte external nanomechanical bulkhead bolted directly
/// onto the `-X` output edge of the 610-bar `PDK-1` flight controller (`X ≈ -186.6`, where all
/// 6 driving output rods exit along `Axis::X` in monotonic `Y` order):
///
/// - **Glucose Fuel-Cell Station (`gluc_en`, `Y = -135.3`):** South `-X` bulkhead deck carrying
///   the serum glucose intake hopper, chemomechanical fuel-cell reactor chamber, and a 3-DOF
///   Drexlerian articulated feeder arm facing `+X` toward the computer.
/// - **O₂ Intake Rotor Bank (`o2_load`, `Y = -132.9`):** Directly inline along `Axis::X`.
/// - **Water Ballast Valve (`ballast`, `Y = -108.9`):** Coaxial `Axis::X` reciprocating piston
///   extending outward (`-X`) from the hull bulkhead during acoustic apheresis `PURGE`.
/// - **O₂ Delivery (`o2_rel`), CO₂ Scrub (`co2_up`), and CO₂ Vent (`co2_vent`) Rotor Banks:**
///   Mounted monotonically along the same `-X` diamondoid hull bulkhead with non-crossing pushrods.
#[must_use]
pub fn respirocyte_coupled_mechanisms(spec: &CircuitSpec) -> Vec<ExternalMechanismSpec> {
    let k0 = spec.scale.stiffness_npm();
    vec![
        ExternalMechanismSpec::SortingRotor(SortingRotorSpec {
            id: "o2_intake_rotor".to_owned(),
            label: "O₂ Intake Rotor Bank".to_owned(),
            clutch_rod_name: "o2_load".to_owned(),
            invert_clutch: false,
            mount_pos: [-234.0, -132.0, 3.5],
            axis: Axis::Z,
            radius_stroke: 16.5,
            thickness_stroke: 7.5,
            pocket_count: 12,
            inertia_kg_m2: 0.0,
            target_omega_rad_per_t0: 0.045,
            drive_torque_reduced: 18.0,
            drag_reduced: 0.12,
            clutch_stiffness_npm: 0.18 * k0,
            color_rgb: [0.18, 0.80, 0.96],
            quanta_unit: "O₂".to_owned(),
        }),
        ExternalMechanismSpec::SortingRotor(SortingRotorSpec {
            id: "o2_delivery_rotor".to_owned(),
            label: "O₂ Delivery Rotor Bank".to_owned(),
            clutch_rod_name: "o2_rel".to_owned(),
            invert_clutch: false,
            mount_pos: [-234.0, -62.0, 3.5],
            axis: Axis::Z,
            radius_stroke: 16.5,
            thickness_stroke: 7.5,
            pocket_count: 12,
            inertia_kg_m2: 0.0,
            target_omega_rad_per_t0: 0.045,
            drive_torque_reduced: 18.0,
            drag_reduced: 0.12,
            clutch_stiffness_npm: 0.18 * k0,
            color_rgb: [0.18, 0.88, 0.58],
            quanta_unit: "O₂".to_owned(),
        }),
        ExternalMechanismSpec::SortingRotor(SortingRotorSpec {
            id: "co2_scrub_rotor".to_owned(),
            label: "CO₂ Scrub Rotor Bank".to_owned(),
            clutch_rod_name: "co2_up".to_owned(),
            invert_clutch: false,
            mount_pos: [-234.0, -22.0, 3.5],
            axis: Axis::Z,
            radius_stroke: 16.5,
            thickness_stroke: 7.5,
            pocket_count: 10,
            inertia_kg_m2: 0.0,
            target_omega_rad_per_t0: 0.045,
            drive_torque_reduced: 18.0,
            drag_reduced: 0.12,
            clutch_stiffness_npm: 0.18 * k0,
            color_rgb: [0.96, 0.70, 0.24],
            quanta_unit: "CO₂".to_owned(),
        }),
        ExternalMechanismSpec::SortingRotor(SortingRotorSpec {
            id: "co2_vent_rotor".to_owned(),
            label: "CO₂ Vent Rotor Bank".to_owned(),
            clutch_rod_name: "co2_vent".to_owned(),
            invert_clutch: false,
            mount_pos: [-234.0, 18.0, 3.5],
            axis: Axis::Z,
            radius_stroke: 16.5,
            thickness_stroke: 7.5,
            pocket_count: 10,
            inertia_kg_m2: 0.0,
            target_omega_rad_per_t0: 0.045,
            drive_torque_reduced: 18.0,
            drag_reduced: 0.12,
            clutch_stiffness_npm: 0.18 * k0,
            color_rgb: [0.94, 0.42, 0.34],
            quanta_unit: "CO₂".to_owned(),
        }),
        // Coaxial Axis::X water-ballast valve bolted directly inline between O2 intake & delivery.
        ExternalMechanismSpec::LinearValve(LinearValveSpec {
            id: "water_ballast_valve".to_owned(),
            label: "Water Ballast Valve".to_owned(),
            drive_rod_name: "ballast".to_owned(),
            mount_pos: [-230.0, -96.0, 3.5],
            axis: Axis::X,
            stroke_length: -18.0,
            housing_size: [26.0, 20.0, 11.0],
            mass_kg: 0.0,
            coupling_stiffness_npm: 0.65 * k0,
            return_stiffness_npm: 0.04 * k0,
            color_rgb: [0.28, 0.66, 0.98],
        }),
        // 3-DOF glucose fuel-cell feeder arm bolted onto the south -X bulkhead, facing +X toward the die,
        // picking serum glucose from the intake hopper and feeding the catalytic fuel-cell reactor.
        ExternalMechanismSpec::ArticulatedArm(ArticulatedArmSpec {
            id: "glucose_feeder_arm".to_owned(),
            label: "Glucose Fuel-Cell Arm".to_owned(),
            trigger_rod_name: Some("gluc_en".to_owned()),
            base_pos: [-252.0, -189.0, -1.0],
            pedestal_height: 16.0,
            upper_len: 28.0,
            forearm_len: 26.0,
            wrist_len: 8.5,
            home_tip: [-226.0, -205.0, 8.5],
            work_tip: [-218.0, -173.0, 8.0],
            tip_mass_kg: 0.0,
            stiffness_npm: 16.0 * k0,
            color_rgb: [0.96, 0.78, 0.28],
        }),
        // Unified diamondoid hull bulkhead, linkage bridge deck, glucose intake hopper, and
        // chemomechanical fuel-cell reactor chamber physically anchoring every actuator to the die.
        ExternalMechanismSpec::CustomVisualRig(CustomVisualRigSpec {
            id: "rotor_manifold_spine".to_owned(),
            label: "Diamondoid Hull Bulkhead".to_owned(),
            attach_to: RigAttachment::WorldStatic {
                position: [-234.0, -88.0, -4.0],
                euler_rad: [0.0, 0.0, 0.0],
            },
            primitives: vec![
                // Main structural diamondoid bulkhead chassis supporting all 6 actuators.
                RigidVisualPrimitive {
                    shape: VisualShape::Box,
                    local_center: [0.0, 0.0, 0.0],
                    size: [48.0, 266.0, 4.5],
                    local_euler_rad: [0.0; 3],
                    color_rgb: [0.20, 0.24, 0.31],
                    glow: 0.0,
                },
                // Linkage guide bridge bolting the bulkhead flush to the -X computer die edge.
                RigidVisualPrimitive {
                    shape: VisualShape::Box,
                    local_center: [35.0, 24.0, 1.4],
                    size: [28.0, 206.0, 1.8],
                    local_euler_rad: [0.0; 3],
                    color_rgb: [0.26, 0.32, 0.40],
                    glow: 0.03,
                },
                // Serum glucose intake hopper housing directly beneath arm home_tip [-226, -205].
                RigidVisualPrimitive {
                    shape: VisualShape::Box,
                    local_center: [8.0, -117.0, 5.2],
                    size: [15.0, 15.0, 5.8],
                    local_euler_rad: [0.0; 3],
                    color_rgb: [0.28, 0.33, 0.42],
                    glow: 0.04,
                },
                // Golden glucose feedstock crystal payload inside the intake hopper.
                RigidVisualPrimitive {
                    shape: VisualShape::Octahedron,
                    local_center: [8.0, -117.0, 9.2],
                    size: [6.5, 6.5, 5.8],
                    local_euler_rad: [0.0; 3],
                    color_rgb: [0.98, 0.82, 0.30],
                    glow: 0.48,
                },
                // Chemomechanical fuel-cell reactor vessel directly beneath arm work_tip [-218, -173].
                RigidVisualPrimitive {
                    shape: VisualShape::CylinderZ,
                    local_center: [16.0, -85.0, 5.6],
                    size: [16.5, 16.5, 6.8],
                    local_euler_rad: [0.0; 3],
                    color_rgb: [0.28, 0.34, 0.43],
                    glow: 0.05,
                },
                // Glowing catalytic reaction core inside the fuel-cell chamber.
                RigidVisualPrimitive {
                    shape: VisualShape::CylinderZ,
                    local_center: [16.0, -85.0, 6.4],
                    size: [9.0, 9.0, 7.6],
                    local_euler_rad: [0.0; 3],
                    color_rgb: [0.96, 0.62, 0.22],
                    glow: 0.56,
                },
                // Mechanical power drive shaft conduit feeding from the fuel-cell reactor into the die edge.
                RigidVisualPrimitive {
                    shape: VisualShape::Box,
                    local_center: [36.0, -85.0, 4.4],
                    size: [28.0, 4.2, 3.0],
                    local_euler_rad: [0.0; 3],
                    color_rgb: [0.68, 0.54, 0.24],
                    glow: 0.20,
                },
            ],
        }),
    ]
}

/// Synthesizes the stateful `PDK-1` Respirocyte Flight Controller from `rtl/respirocyte_controller.v`
/// and configures its BAOAB Langevin bath for human blood temperature (`310.15 K`).
///
/// # Errors
/// Returns [`RespirocyteError`] if Verilog compilation or sequential lowering fails.
pub fn synthesize_respirocyte_controller(
    period_reduced: f64,
) -> Result<RespirocyteControllerBuild, RespirocyteError> {
    let (netlist, backend) = compile_verilog_to_netlist(RESPIROCYTE_CONTROLLER_VERILOG)
        .map_err(|e| RespirocyteError::Verilog(e.to_string()))?;
    let graph =
        lower_and_balance_sequential(&netlist).map_err(|e| RespirocyteError::Eda(e.to_string()))?;
    let rules = Pdk0Rules::for_material(MaterialPreset::DiamondNm);
    let mut layout = place_and_route_sequential_with_pdk(
        &graph,
        rules,
        period_reduced,
        SequentialPdk::Pdk1Rotary,
    );
    apply_physiological_blood_temp_310k(&mut layout.spec);
    layout.spec.name = "respirocyte_controller_pdk1".to_owned();
    layout.spec.io_metadata = controller_io_metadata();
    layout.spec.mechanisms = respirocyte_coupled_mechanisms(&layout.spec);
    let drc = run_full_drc(&layout.spec, rules);
    let audit = Pdk1Audit::from_spec(&layout.spec, &drc);

    Ok(RespirocyteControllerBuild {
        layout,
        drc,
        audit,
        backend,
    })
}

/// Synthesizes the sub-Landauer 2-Tier 3D Mirror Reversible `PDK-1` Respirocyte Decision Core
/// via Automated Bennett Compute–Copy–Uncompute and configures its bath for `310.15 K`.
///
/// # Errors
/// Returns [`RespirocyteError`] if Verilog compilation or Bennett synthesis fails.
pub fn synthesize_respirocyte_reversible_core(
    period_reduced: f64,
) -> Result<RespirocyteReversibleBuild, RespirocyteError> {
    let (netlist, _) = compile_verilog_to_netlist(RESPIROCYTE_REV_DECISION_VERILOG)
        .map_err(|e| RespirocyteError::Verilog(e.to_string()))?;
    let rev = bennett_compile_netlist(&netlist, PebbleSchedule::Linear)
        .map_err(|e| RespirocyteError::Eda(e.to_string()))?;
    let graph = lower_rev_netlist(&rev).map_err(|e| RespirocyteError::Eda(e.to_string()))?;
    let rules = Pdk0Rules::for_material(MaterialPreset::DiamondNm);
    let mut layout = place_and_route_mirror(
        &graph,
        rules,
        MirrorPnrOptions::retractile_pdk1(period_reduced),
    );
    apply_physiological_blood_temp_310k(&mut layout.spec);
    layout.spec.name = "respirocyte_rev_core_pdk1".to_owned();
    layout.spec.io_metadata = reversible_core_io_metadata();
    let drc = run_reversible_drc(&layout.spec, rules, &layout.audit);
    let audit = Pdk1Audit::from_spec(&layout.spec, &drc);

    Ok(RespirocyteReversibleBuild { layout, drc, audit })
}

/// Synthesizes the program-specialized 2-Tier 3D Mirror `PDK-1` Pendulum Respirocyte Inventory Core
/// from `firmware/respirocyte_gas_loop.pendulum` and configures its bath for `310.15 K`.
///
/// # Errors
/// Returns [`RespirocyteError`] if assembly or mirror synthesis fails.
pub fn synthesize_respirocyte_pendulum_core(
    period_reduced: f64,
) -> Result<RespirocytePendulumBuild, RespirocyteError> {
    let program = assemble_pendulum(RESPIROCYTE_PENDULUM_FIRMWARE)
        .map_err(|e| RespirocyteError::Eda(e.to_string()))?;
    let rules = Pdk0Rules::for_material(MaterialPreset::DiamondNm);
    let mut layout = synthesize_pendulum_program_core(
        &program,
        MaterialPreset::DiamondNm,
        period_reduced,
        SequentialPdk::Pdk1Rotary,
    )
    .map_err(|e| RespirocyteError::Eda(e.to_string()))?;
    apply_physiological_blood_temp_310k(&mut layout.spec);
    layout.spec.name = "respirocyte_pendulum_pdk1".to_owned();
    layout.spec.io_metadata = pendulum_core_io_metadata();
    let drc = run_reversible_drc(&layout.spec, rules, &layout.audit);
    let audit = Pdk1Audit::from_spec(&layout.spec, &drc);

    Ok(RespirocytePendulumBuild {
        program,
        layout,
        drc,
        audit,
    })
}

fn apply_sensors_in_spec(
    layout: &mut SequentialLayout,
    s: PhysiologicalSensors,
) -> Result<(), RespirocyteError> {
    let bits: [(&str, bool); 11] = [
        ("o2_env0", (s.o2_env & 0b01) != 0),
        ("o2_env1", (s.o2_env & 0b10) != 0),
        ("co2_env0", (s.co2_env & 0b01) != 0),
        ("co2_env1", (s.co2_env & 0b10) != 0),
        ("o2_full", s.o2_full),
        ("o2_empty", s.o2_empty),
        ("co2_full", s.co2_full),
        ("co2_empty", s.co2_empty),
        ("cmd0", (s.cmd.bits() & 0b01) != 0),
        ("cmd1", (s.cmd.bits() & 0b10) != 0),
        ("fault_in", s.fault_in),
    ];
    for (name, val) in bits {
        if !layout.set_input_in_spec(name, val) {
            return Err(RespirocyteError::IndeterminateSignal(format!(
                "missing input pin {name}"
            )));
        }
    }
    Ok(())
}

fn apply_sensors_live(
    layout: &SequentialLayout,
    world: &mut SimWorld,
    s: PhysiologicalSensors,
) -> Result<(), RespirocyteError> {
    let bits: [(&str, bool); 11] = [
        ("o2_env0", (s.o2_env & 0b01) != 0),
        ("o2_env1", (s.o2_env & 0b10) != 0),
        ("co2_env0", (s.co2_env & 0b01) != 0),
        ("co2_env1", (s.co2_env & 0b10) != 0),
        ("o2_full", s.o2_full),
        ("o2_empty", s.o2_empty),
        ("co2_full", s.co2_full),
        ("co2_empty", s.co2_empty),
        ("cmd0", (s.cmd.bits() & 0b01) != 0),
        ("cmd1", (s.cmd.bits() & 0b10) != 0),
        ("fault_in", s.fault_in),
    ];
    for (name, val) in bits {
        if !layout.set_input_live(world, name, val) {
            return Err(RespirocyteError::IndeterminateSignal(format!(
                "missing input pin {name}"
            )));
        }
    }
    Ok(())
}

fn read_state_bit(
    layout: &SequentialLayout,
    world: &SimWorld,
    name: &str,
) -> Result<bool, RespirocyteError> {
    let Some(&(_, pos, neg)) = layout.state_rods.iter().find(|(n, _, _)| n == name) else {
        return Err(RespirocyteError::IndeterminateSignal(format!(
            "missing state rod {name}"
        )));
    };
    let qp = world
        .rod_snapshot(pos)
        .ok_or_else(|| RespirocyteError::IndeterminateSignal(name.to_owned()))?
        .q;
    let qn = world
        .rod_snapshot(neg)
        .ok_or_else(|| RespirocyteError::IndeterminateSignal(name.to_owned()))?
        .q;
    if qp > 0.55 && qn < 0.45 {
        Ok(true)
    } else if qn > 0.55 && qp < 0.45 {
        Ok(false)
    } else {
        Err(RespirocyteError::IndeterminateSignal(format!(
            "{name} (qp={qp:.3}, qn={qn:.3})"
        )))
    }
}

fn read_controller_state(
    layout: &SequentialLayout,
    world: &SimWorld,
) -> Result<ControllerState, RespirocyteError> {
    let m0 = read_state_bit(layout, world, "mode0")?;
    let m1 = read_state_bit(layout, world, "mode1")?;
    Ok(ControllerState {
        mode: u8::from(m0) | (u8::from(m1) << 1),
        fault_lat: read_state_bit(layout, world, "fault_lat")?,
        o2_load: read_state_bit(layout, world, "o2_load")?,
        o2_rel: read_state_bit(layout, world, "o2_rel")?,
        co2_up: read_state_bit(layout, world, "co2_up")?,
        co2_vent: read_state_bit(layout, world, "co2_vent")?,
        gluc_en: read_state_bit(layout, world, "gluc_en")?,
        ballast: read_state_bit(layout, world, "ballast")?,
        safe_lock: read_state_bit(layout, world, "safe_lock")?,
    })
}

/// Canonical clinical and physiological test mission for a circulating respirocyte.
#[must_use]
pub fn clinical_mission_scenarios() -> Vec<(&'static str, PhysiologicalSensors)> {
    vec![
        (
            "1. Pulmonary Alveolar Transit (load O2, vent CO2)",
            PhysiologicalSensors {
                o2_env: 3,
                co2_env: 0,
                o2_full: false,
                o2_empty: false,
                co2_full: false,
                co2_empty: false,
                cmd: AcousticCommand::Normal,
                fault_in: false,
            },
        ),
        (
            "2. Pulmonary Full O2 Tank Interlock (stop O2 load, finish CO2 vent)",
            PhysiologicalSensors {
                o2_env: 3,
                co2_env: 0,
                o2_full: true,
                o2_empty: false,
                co2_full: false,
                co2_empty: false,
                cmd: AcousticCommand::Normal,
                fault_in: false,
            },
        ),
        (
            "3. Systemic Arterial Coast (deadband, glucose fuel cell idle)",
            PhysiologicalSensors {
                o2_env: 2,
                co2_env: 1,
                o2_full: false,
                o2_empty: false,
                co2_full: false,
                co2_empty: false,
                cmd: AcousticCommand::Normal,
                fault_in: false,
            },
        ),
        (
            "4. Hypoxic Active Tissue Transit (release O2, uptake CO2)",
            PhysiologicalSensors {
                o2_env: 0,
                co2_env: 3,
                o2_full: false,
                o2_empty: false,
                co2_full: false,
                co2_empty: false,
                cmd: AcousticCommand::Normal,
                fault_in: false,
            },
        ),
        (
            "5. Acoustic Physician BOOST Override (emergency capillary dump)",
            PhysiologicalSensors {
                o2_env: 2,
                co2_env: 1,
                o2_full: false,
                o2_empty: false,
                co2_full: false,
                co2_empty: false,
                cmd: AcousticCommand::Boost,
                fault_in: false,
            },
        ),
        (
            "6. Acoustic Apheresis PURGE (water-ballast trim, gas rotors locked)",
            PhysiologicalSensors {
                o2_env: 2,
                co2_env: 1,
                o2_full: false,
                o2_empty: false,
                co2_full: false,
                co2_empty: false,
                cmd: AcousticCommand::Purge,
                fault_in: false,
            },
        ),
        (
            "7. Hardware Over-Temp / Over-Pressure Trip (instant SAFE_FAULT latch)",
            PhysiologicalSensors {
                o2_env: 0,
                co2_env: 3,
                o2_full: false,
                o2_empty: false,
                co2_full: false,
                co2_empty: false,
                cmd: AcousticCommand::Boost,
                fault_in: true,
            },
        ),
        (
            "8. Fault Persistence Check (stays SAFE_LOCK even after fault_in clears)",
            PhysiologicalSensors {
                o2_env: 0,
                co2_env: 3,
                o2_full: false,
                o2_empty: false,
                co2_full: false,
                co2_empty: false,
                cmd: AcousticCommand::Normal,
                fault_in: false,
            },
        ),
        (
            "9. Physician Acoustic SAFE_RESET (clears sticky fault latch safely)",
            PhysiologicalSensors {
                o2_env: 2,
                co2_env: 1,
                o2_full: false,
                o2_empty: false,
                co2_full: false,
                co2_empty: false,
                cmd: AcousticCommand::SafeReset,
                fault_in: false,
            },
        ),
        (
            "10. Post-Reset Recovery in Alveoli (resumes normal O2 loading)",
            PhysiologicalSensors {
                o2_env: 3,
                co2_env: 0,
                o2_full: false,
                o2_empty: false,
                co2_full: false,
                co2_empty: true,
                cmd: AcousticCommand::Normal,
                fault_in: false,
            },
        ),
    ]
}

/// Runs all 10 clinical/physiological mission scenarios on the `PDK-1` Respirocyte Flight Controller
/// inside `310.15 K` BAOAB Langevin physics (`SimWorld`) and audits Freitas's `0.3 pW` power budget.
///
/// # Errors
/// Returns [`RespirocyteError`] if simulation fails or any state rod fails to resolve cleanly.
pub fn verify_controller_physiological_scenarios(
    build: &RespirocyteControllerBuild,
    seed: u64,
) -> Result<ControllerPhysicsReport, RespirocyteError> {
    let scenarios = clinical_mission_scenarios();
    let mut layout = build.layout.clone();
    if let Some(&(_, first_sensors)) = scenarios.first() {
        apply_sensors_in_spec(&mut layout, first_sensors)?;
    }

    let mut world = SimWorld::new(layout.spec.clone(), seed)
        .map_err(|e| RespirocyteError::Simulation(e.to_string()))?;
    world.set_trace_recording(0, 1);

    let period = layout.spec.clock.period_reduced;
    let dt = world.dt_reduced();
    let cycles_per_step = layout.cycles_per_state_step;
    let k_cycles = cycles_per_step as f64;
    let sample_frac = layout.sample_cycle_fraction;
    let energy_to_zj = layout.spec.scale.energy_j() * 1.0e21;

    let step_to_cycle = |world: &mut SimWorld, target_cycles: f64| {
        let target_t = target_cycles * period;
        let rem = (target_t - world.time_reduced()).max(0.0);
        let n = (rem / dt).round() as u64;
        world.step_n(n);
    };

    // Verify initial reset state at Phase 0 hold plateau (`sample_frac`).
    step_to_cycle(&mut world, sample_frac);
    let mut ref_state = ControllerState::default();
    let mut results = Vec::with_capacity(scenarios.len());
    let mut total_diss_zj = 0.0_f64;
    let mut peak_ballast_valve_open = 0.0_f32;

    for (idx, &(name, sensors)) in scenarios.iter().enumerate() {
        let finish_cycle = ((idx + 1) as f64) * k_cycles;
        world.reset_energy_counters();

        // Advance to finish_cycle + sample_frac while holding `sensors` steady for the entire
        // propagation wave, read the newly latched Phase-0 state, and only then stage next_sensors
        // for the following wave (wait: Phase 1 starts at +0.25, so stage next_sensors at +0.05
        // right after Phase 3 completes at -0.01 and before Phase 1 launches at +0.25!).
        if let Some(&(_, next_sensors)) = scenarios.get(idx + 1) {
            step_to_cycle(&mut world, finish_cycle + 0.05);
            apply_sensors_live(&layout, &mut world, next_sensors)?;
        }
        step_to_cycle(&mut world, finish_cycle + sample_frac);

        let measured = read_controller_state(&layout, &world).map_err(|e| {
            RespirocyteError::IndeterminateSignal(format!("scenario #{idx} ({name}): {e}"))
        })?;
        let expected = ref_state.reference_next(sensors);
        let energy = world.energy();
        let diss_zj = energy.cumulative_dissipation * energy_to_zj;
        total_diss_zj += diss_zj;

        let fl_res = energy.first_law_residual();
        let energy_scale = energy
            .cumulative_clock_work
            .abs()
            .max(energy.cumulative_dissipation.abs())
            .max(1.0);
        results.push(ScenarioStepResult {
            name: name.to_owned(),
            sensors,
            expected,
            measured,
            matched: measured == expected && measured.safety_invariants_hold(),
            dissipation_zj: diss_zj,
            first_law_residual: fl_res,
            first_law_relative_residual: fl_res.abs() / energy_scale,
        });
        for snap in world.mechanism_snapshots() {
            if let MechanismSnapshot::LinearValve {
                id, open_fraction, ..
            } = snap
                && id == "water_ballast_valve"
            {
                peak_ballast_valve_open = peak_ballast_valve_open.max(open_fraction);
            }
        }
        ref_state = expected;
    }

    let mut o2_quanta_pumped = 0_u64;
    let mut co2_quanta_pumped = 0_u64;
    let mut glucose_arm_cycles = 0_u64;
    for snap in world.mechanism_snapshots() {
        match snap {
            MechanismSnapshot::SortingRotor {
                quanta_pumped,
                quanta_unit,
                ..
            } => {
                if quanta_unit == "O₂" || quanta_unit == "O2" {
                    o2_quanta_pumped = o2_quanta_pumped.saturating_add(quanta_pumped);
                } else {
                    co2_quanta_pumped = co2_quanta_pumped.saturating_add(quanta_pumped);
                }
            }
            MechanismSnapshot::ArticulatedArm {
                cycles_completed, ..
            } => {
                glucose_arm_cycles = glucose_arm_cycles.saturating_add(cycles_completed);
            }
            _ => {}
        }
    }

    let step_period_si = layout
        .spec
        .scale
        .time_to_si(period * cycles_per_step as f64);
    let simulated_step_hz = 1.0 / step_period_si;
    let simulated_clock_mhz = (1.0 / layout.spec.scale.time_to_si(period)) * 1.0e-6;
    let mean_dissipation_per_step_zj = total_diss_zj / results.len().max(1) as f64;

    // Conservative bound: multiply fast-clock dissipation per step by 10 kHz directly
    // (ignoring the massive viscous reduction when slowing from MHz to 10 kHz).
    let power_at_10khz_no_adiabatic_w =
        (mean_dissipation_per_step_zj * 1.0e-21) * FREITAS_CONTROL_RATE_HZ;
    // Adiabatic viscous scaling: E_diss ∝ 1 / T_step = f_step, so P = E_diss * f_step ∝ f_step^2.
    let speed_ratio = FREITAS_CONTROL_RATE_HZ / simulated_step_hz;
    let power_at_10khz_adiabatic_w = power_at_10khz_no_adiabatic_w * speed_ratio;

    Ok(ControllerPhysicsReport {
        scenarios: results,
        simulated_clock_mhz,
        mean_dissipation_per_step_zj,
        power_at_10khz_no_adiabatic_fw: power_at_10khz_no_adiabatic_w * 1.0e15,
        power_at_10khz_adiabatic_fw: power_at_10khz_adiabatic_w * 1.0e15,
        freitas_power_margin_conservative: FREITAS_POWER_BUDGET_W / power_at_10khz_no_adiabatic_w,
        freitas_power_margin_adiabatic: FREITAS_POWER_BUDGET_W / power_at_10khz_adiabatic_w,
        o2_quanta_pumped,
        co2_quanta_pumped,
        peak_ballast_valve_open,
        glucose_arm_cycles,
    })
}

/// Verifies functional truth-table exactness and sub-Landauer (`< kT ln 2` at `310.15 K`)
/// adiabatic energy dissipation on the 2-Tier 3D Mirror Reversible `PDK-1` Decision Core.
///
/// # Errors
/// Returns [`RespirocyteError`] if simulation fails or any output rail is indeterminate.
pub fn audit_reversible_core_sub_landauer(
    build: &RespirocyteReversibleBuild,
    seed: u64,
) -> Result<ReversibleEnergyAudit, RespirocyteError> {
    struct RevDecisionVector {
        o2_hi: bool,
        co2_hi: bool,
        full: bool,
        empty: bool,
        boost: bool,
        fault: bool,
        exp_load: bool,
        exp_rel: bool,
        exp_safe: bool,
    }

    // Representative clinical vectors covering lung load, tissue release, boost, tank limits,
    // sensor paradox, and hardware fault trip.
    let vectors = [
        RevDecisionVector {
            o2_hi: true,
            co2_hi: false,
            full: false,
            empty: false,
            boost: false,
            fault: false,
            exp_load: true,
            exp_rel: false,
            exp_safe: false,
        },
        RevDecisionVector {
            o2_hi: true,
            co2_hi: false,
            full: true,
            empty: false,
            boost: false,
            fault: false,
            exp_load: false,
            exp_rel: false,
            exp_safe: false,
        },
        RevDecisionVector {
            o2_hi: false,
            co2_hi: true,
            full: false,
            empty: false,
            boost: false,
            fault: false,
            exp_load: false,
            exp_rel: true,
            exp_safe: false,
        },
        RevDecisionVector {
            o2_hi: true,
            co2_hi: false,
            full: false,
            empty: false,
            boost: true,
            fault: false,
            exp_load: false,
            exp_rel: true,
            exp_safe: false,
        },
        RevDecisionVector {
            o2_hi: false,
            co2_hi: true,
            full: true,
            empty: true,
            boost: false,
            fault: false,
            exp_load: false,
            exp_rel: false,
            exp_safe: true,
        },
        RevDecisionVector {
            o2_hi: false,
            co2_hi: true,
            full: false,
            empty: false,
            boost: true,
            fault: true,
            exp_load: false,
            exp_rel: false,
            exp_safe: true,
        },
    ];

    let energy_j = build.layout.spec.scale.energy_j();
    let kt_310_j = BOLTZMANN_J_PER_K * BLOOD_TEMP_K;
    let period = build.layout.spec.clock.period_reduced;

    let mut steady_diss_j = 0.0_f64;
    let mut steady_work_j = 0.0_f64;
    let mut steady_fl = 0.0_f64;
    let mut worst_anc = 0.0_f64;
    let mut worst_reset = 0.0_f64;

    for (idx, v) in vectors.iter().enumerate() {
        let mut step_layout = build.layout.clone();
        step_layout.set_input_in_spec("o2_hi", v.o2_hi);
        step_layout.set_input_in_spec("co2_hi", v.co2_hi);
        step_layout.set_input_in_spec("tank_full", v.full);
        step_layout.set_input_in_spec("tank_empty", v.empty);
        step_layout.set_input_in_spec("boost", v.boost);
        step_layout.set_input_in_spec("fault", v.fault);

        let mut world = SimWorld::new(step_layout.spec.clone(), seed + idx as u64)
            .map_err(|e| RespirocyteError::Simulation(e.to_string()))?;
        world.set_trace_recording(0, 1);

        let dt = world.dt_reduced();
        let half_steps = (step_layout.sample_cycle_fraction * period / dt).round() as u64;
        let full_steps = (period / dt).round() as u64;

        world.step_n(half_steps);
        let got_load = step_layout
            .read_output(&world, "o2_load")
            .ok_or_else(|| RespirocyteError::IndeterminateSignal("o2_load".to_owned()))?;
        let got_rel = step_layout
            .read_output(&world, "o2_rel")
            .ok_or_else(|| RespirocyteError::IndeterminateSignal("o2_rel".to_owned()))?;
        let got_safe = step_layout
            .read_output(&world, "safe_lock")
            .ok_or_else(|| RespirocyteError::IndeterminateSignal("safe_lock".to_owned()))?;
        if (got_load, got_rel, got_safe) != (v.exp_load, v.exp_rel, v.exp_safe) {
            return Err(RespirocyteError::Simulation(format!(
                "reversible vector {idx} mismatch: got ({got_load},{got_rel},{got_safe}), expected ({},{},{})",
                v.exp_load, v.exp_rel, v.exp_safe
            )));
        }
        worst_anc = worst_anc.max(step_layout.max_ancilla_pos_q(&world));

        world.step_n(full_steps.saturating_sub(half_steps));
        worst_reset = worst_reset.max(step_layout.max_non_input_q(&world));

        // On vector 0 (active alveolar O2 loading), run a second thermalized retractile cycle
        // after Cycle 0 brings all axial DOFs from 0 K to 310.15 K equipartition, so Q_diss and
        // W_clock reflect pure steady-state thermodynamic dissipation with zero cold-start bias.
        if idx == 0 {
            world.reset_energy_counters();
            world.step_n(half_steps);
            worst_anc = worst_anc.max(step_layout.max_ancilla_pos_q(&world));
            world.step_n(full_steps.saturating_sub(half_steps));
            worst_reset = worst_reset.max(step_layout.max_non_input_q(&world));
            let e = world.energy();
            steady_diss_j = e.cumulative_dissipation * energy_j;
            steady_work_j = e.cumulative_clock_work * energy_j;
            steady_fl = e.first_law_residual().abs();
        }
    }

    // Measure a half-period reference cycle (T/2) on vector 0 to directly verify O(1/T) adiabatic scaling.
    let half_period = 0.5 * period;
    let mut fast_layout = build.layout.clone();
    fast_layout.spec.clock.period_reduced = half_period;
    fast_layout.set_input_in_spec("o2_hi", vectors[0].o2_hi);
    fast_layout.set_input_in_spec("co2_hi", vectors[0].co2_hi);
    fast_layout.set_input_in_spec("tank_full", vectors[0].full);
    fast_layout.set_input_in_spec("tank_empty", vectors[0].empty);
    fast_layout.set_input_in_spec("boost", vectors[0].boost);
    fast_layout.set_input_in_spec("fault", vectors[0].fault);
    let mut fast_world = SimWorld::new(fast_layout.spec.clone(), seed + 500)
        .map_err(|e| RespirocyteError::Simulation(e.to_string()))?;
    fast_world.set_trace_recording(0, 1);
    let fast_full_steps = (half_period / fast_world.dt_reduced()).round() as u64;
    // Warmup cycle + steady-state measurement cycle.
    fast_world.step_n(fast_full_steps);
    fast_world.reset_energy_counters();
    fast_world.step_n(fast_full_steps);
    let fast_work_j = fast_world.energy().cumulative_clock_work * energy_j;

    let gates = build.layout.gate_count.max(1) as f64;
    // Use thermodynamic clock work over the closed thermalized retractile cycle (equals steady-state
    // heat dissipation in expectation while averaging out single-trajectory Langevin bath jitter).
    let net_diss_j = steady_work_j.max(steady_diss_j);
    let diss_per_gate_kt = (net_diss_j / gates) / kt_310_j;
    let landauer_ratio = (net_diss_j / gates) / LANDAUER_LIMIT_310K_J;
    let adiabatic_halving_ratio = if fast_work_j > 1.0e-30 {
        steady_work_j / fast_work_j
    } else {
        1.0
    };
    let period_si = build.layout.spec.scale.time_to_si(period);
    let sim_hz = 1.0 / period_si;
    let speed_ratio = FREITAS_CONTROL_RATE_HZ / sim_hz;
    let landauer_ratio_at_10khz = landauer_ratio * speed_ratio;
    let power_10khz_no_slowdown_w = net_diss_j * FREITAS_CONTROL_RATE_HZ;
    let power_10khz_adiabatic_w = power_10khz_no_slowdown_w * speed_ratio;

    Ok(ReversibleEnergyAudit {
        vectors_verified: vectors.len(),
        bijective_gate_count: build.layout.gate_count,
        period_reduced: period,
        dissipation_per_cycle_zj: steady_diss_j * 1.0e21,
        clock_work_per_cycle_zj: steady_work_j * 1.0e21,
        dissipation_per_gate_kt: diss_per_gate_kt,
        landauer_ratio,
        adiabatic_halving_ratio,
        landauer_ratio_at_10khz,
        power_at_10khz_no_slowdown_fw: power_10khz_no_slowdown_w * 1.0e15,
        power_at_10khz_adiabatic_aw: power_10khz_adiabatic_w * 1.0e18,
        max_ancilla_residual: worst_anc,
        max_reset_residual: worst_reset,
        first_law_residual: steady_fl,
    })
}

/// Runs the `PDK-1` 2-Tier 3D Mirror Pendulum Respirocyte Inventory Core forward (`DIR = +1`)
/// through a complete peripheral tissue transit and reverses (`DIR = -1`) back to exact initial state.
///
/// # Errors
/// Returns [`RespirocyteError`] if any physical retractile step fails or diverges from the ISA oracle.
pub fn verify_pendulum_bijective_transit(
    build: &RespirocytePendulumBuild,
    seed: u64,
) -> Result<PendulumTransitReport, RespirocyteError> {
    let program = &build.program;
    let n = program.instructions.len();
    let initial = program.initial_state();
    let mut phys = initial;
    let mut arch = initial;
    let mut max_anc = 0.0_f64;
    let mut max_end = 0.0_f64;
    let mut exact = true;

    // Forward pass (DIR = +1): peripheral tissue transit
    for step in 0..n {
        let (next_phys, anc, end_q) =
            run_pendulum_program_physical_step(&build.layout, program, &phys, seed + step as u64)
                .map_err(RespirocyteError::Simulation)?;
        arch.step_arch(&program.instructions);
        max_anc = max_anc.max(anc);
        max_end = max_end.max(end_q);
        if next_phys != arch {
            exact = false;
        }
        phys = next_phys;
    }
    let post_transit_regs = phys.regs;

    // Flip physical direction lever to Reverse (DIR = -1): exact pulmonary recharge
    phys.flip_direction();
    arch.flip_direction();
    for step in 0..n {
        let (next_phys, anc, end_q) = run_pendulum_program_physical_step(
            &build.layout,
            program,
            &phys,
            seed + 100 + step as u64,
        )
        .map_err(RespirocyteError::Simulation)?;
        arch.step_arch(&program.instructions);
        max_anc = max_anc.max(anc);
        max_end = max_end.max(end_q);
        if next_phys != arch {
            exact = false;
        }
        phys = next_phys;
    }

    if phys.regs != initial.regs || phys.pc != initial.pc || phys.br != initial.br {
        exact = false;
    }

    Ok(PendulumTransitReport {
        initial_regs: initial.regs,
        post_transit_regs,
        post_reverse_regs: phys.regs,
        steps_each_way: n,
        max_ancilla_residual: max_anc,
        max_end_residual: max_end,
        exact_bijection_verified: exact,
    })
}

/// Helper to read the initial architectural state of the Pendulum inventory firmware.
#[must_use]
pub fn default_pendulum_initial_state() -> Option<PendulumState> {
    assemble_pendulum(RESPIROCYTE_PENDULUM_FIRMWARE)
        .ok()
        .map(|p| p.initial_state())
}
