//! CLI entry point that builds, verifies, and exports artifacts for the
//! Diamondoid Helical Molecular Injector & Dual-Port Rotary Valve Manifold.

use std::path::PathBuf;

use helical_molecular_injector::{
    build_default_injector, export_device_artifacts, run_full_verification,
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let built = build_default_injector()?;
    let (report, swept) = run_full_verification(&built)?;

    let out_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("artifacts");
    let exported = export_device_artifacts(&built, &report, &out_dir)?;

    println!("=== {} ===", report.device_name);
    println!(
        "Atoms: {} across {} parts | Mass: {:.2} ag | Elements: {:?}",
        report.total_atoms, report.part_count, report.total_mass_ag, report.element_counts
    );
    println!(
        "Static DRC: {} errors | Min inter-part gap: {:.3} Å",
        report.static_drc_errors,
        report.static_min_clearance_a.unwrap_or(0.0)
    );
    println!(
        "Swept DRC (16 poses): {} errors | Worst gap: {:.3} Å",
        report.swept_drc_errors,
        report.swept_min_clearance_a.unwrap_or(0.0)
    );
    for pair in swept.part_pair_clearances.iter().take(8) {
        println!(
            "  Swept pair {:38} <-> {:38} : {:.3} Å",
            pair.part_a_name, pair.part_b_name, pair.min_clearance_angstrom
        );
    }
    println!(
        "NVE First-Law residual: {:.3e} | 300 K sim: {:.1} ps",
        report.nve_first_law_residual, report.sim_duration_ps
    );
    println!(
        "Helical plunger axial stroke: {:.2} Å | Intake ratio: {:.3} | Exhaust ratio: {:.3} | Check-valve lift: {:.2}°",
        report.plunger_axial_stroke_a,
        report.measured_intake_gear_ratio,
        report.measured_exhaust_gear_ratio,
        report.check_valve_lift_deg
    );
    for j in &report.joint_strokes {
        println!(
            "  Joint {:30} | range [{:+.3}, {:+.3}] rad (Δ {:.3} rad) | peak {:.2} GHz",
            j.name, j.min_q, j.max_q, j.peak_to_peak_q, j.max_speed_ghz
        );
    }
    println!(
        "Exported artifacts -> {} (LAMMPS {} atoms / {} bonds; SAMSON {} bytes .mol2)",
        out_dir.display(),
        exported.lammps.atoms,
        exported.lammps.bonds,
        exported.samson.mol2_bytes
    );

    Ok(())
}
