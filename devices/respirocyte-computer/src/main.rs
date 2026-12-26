//! CLI synthesis, `310.15 K` physics verification, and JSON artifact exporter
//! for the `PDK-1` Merkle rotary diamondoid Respirocyte Computer.

use std::fs;
use std::path::PathBuf;

use respirocyte_computer::{
    BLOOD_TEMP_K, ControllerPhysicsReport, FREITAS_CONTROL_RATE_HZ, FREITAS_CORE_ENVELOPE_NM,
    FREITAS_POWER_BUDGET_W, LANDAUER_LIMIT_310K_J, Pdk1Audit, PendulumTransitReport,
    ReversibleEnergyAudit, audit_reversible_core_sub_landauer, synthesize_respirocyte_controller,
    synthesize_respirocyte_pendulum_core, synthesize_respirocyte_reversible_core,
    verify_controller_physiological_scenarios, verify_pendulum_bijective_transit,
};
use serde::Serialize;

#[derive(Serialize)]
struct FullAuditReport {
    blood_temp_k: f64,
    landauer_limit_310k_zj: f64,
    freitas_power_budget_fw: f64,
    freitas_control_rate_hz: f64,
    freitas_core_envelope_nm: f64,
    controller_pdk1: Pdk1Audit,
    reversible_core_pdk1: Pdk1Audit,
    pendulum_core_pdk1: Pdk1Audit,
    controller_physics: ControllerPhysicsReport,
    reversible_energy: ReversibleEnergyAudit,
    pendulum_transit: PendulumTransitReport,
}

fn print_audit(label: &str, a: &Pdk1Audit) {
    println!(
        "{label}:\n  Rods: {} ({} rotary PDK-1, {} linear, {} rotary pivot pads, {} sliding sleeves) | Interlocks: {} | Max fan-out: {}\n  Footprint: {:.1} x {:.1} x {:.1} nm (vol {:.0} nm^3, eq-cube {:.1} nm) | Mass: {:.1} ag\n  DRC: {} error(s), {} warning(s) | PDK-1 clean: {}",
        a.total_rods,
        a.rotary_rods,
        a.linear_rods,
        a.rotary_pivot_pads,
        a.sliding_sleeves,
        a.interlock_count,
        a.max_fanout,
        a.bbox_nm[0],
        a.bbox_nm[1],
        a.bbox_nm[2],
        a.volume_nm3,
        a.equivalent_cube_nm,
        a.mass_ag,
        a.drc_errors,
        a.drc_warnings,
        if a.is_clean_pdk1() { "PASS" } else { "FAIL" }
    );
}

fn write_json(path: &PathBuf, content: &str) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent).map_err(|e| format!("create dir {}: {e}", parent.display()))?;
    }
    fs::write(path, content).map_err(|e| format!("write {}: {e}", path.display()))
}

fn run() -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let export_only = args.iter().any(|a| a == "--export-only");
    let out_dir = args.iter().find(|a| !a.starts_with('-')).map_or_else(
        || PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("artifacts"),
        PathBuf::from,
    );

    println!(
        "=== Freitas-Class Respirocyte Computer (PDK-1 Merkle Rotary · {BLOOD_TEMP_K:.2} K) ==="
    );

    // 1. Stateful Respirocyte Flight Controller (4-phase dual-rail sequential PDK-1)
    let ctrl = synthesize_respirocyte_controller(200.0).map_err(|e| e.to_string())?;
    print_audit(
        "1. Stateful Respirocyte Flight Controller (PDK-1)",
        &ctrl.audit,
    );
    println!(
        "  Pipeline cadence: {} clock cycle(s)/state step (T_clk = {:.0} ps)",
        ctrl.layout.cycles_per_state_step, ctrl.layout.spec.clock.period_reduced
    );

    let mut exported_ctrl = ctrl.layout.spec.clone();
    exported_ctrl.hexapod_actuator = Some(steric_sim::HexapodSpec::auto_fit_for_circuit(
        &exported_ctrl,
    ));
    let ctrl_json = exported_ctrl
        .to_json_pretty()
        .map_err(|e| format!("serialize controller JSON: {e}"))?;
    let ctrl_path = out_dir.join("respirocyte_controller_pdk1.json");
    write_json(&ctrl_path, &ctrl_json)?;

    // 2. Sub-Landauer 2-Tier 3D Mirror Reversible Decision Core (PDK-1)
    // Adiabatic retractile period (2,400 ps = 2.4 ns, 417 MHz) puts 310.15 K dissipation well below kT ln 2.
    let rev = synthesize_respirocyte_reversible_core(2400.0).map_err(|e| e.to_string())?;
    print_audit(
        "2. Sub-Landauer Reversible Decision Core (2-Tier 3D Mirror PDK-1)",
        &rev.audit,
    );

    let rev_json = rev
        .layout
        .spec
        .to_json_pretty()
        .map_err(|e| format!("serialize reversible core JSON: {e}"))?;
    let rev_path = out_dir.join("respirocyte_rev_core_pdk1.json");
    write_json(&rev_path, &rev_json)?;

    // 3. Bijective 2-Tier 3D Mirror Pendulum Inventory Microcontroller (PDK-1)
    let pend = synthesize_respirocyte_pendulum_core(1400.0).map_err(|e| e.to_string())?;
    print_audit(
        "3. Bijective Pendulum Inventory Core (2-Tier 3D Mirror PDK-1)",
        &pend.audit,
    );

    let pend_json = pend
        .layout
        .spec
        .to_json_pretty()
        .map_err(|e| format!("serialize pendulum core JSON: {e}"))?;
    let pend_path = out_dir.join("respirocyte_pendulum_pdk1.json");
    write_json(&pend_path, &pend_json)?;

    if export_only {
        println!(
            "\nExported annotated PDK-1 artifacts to {}/",
            out_dir.display()
        );
        return Ok(());
    }

    // 4. 310.15 K BAOAB Langevin physiological mission verification
    println!("\n--- 310.15 K BAOAB Langevin Clinical Mission Verification ---");
    let ctrl_phys =
        verify_controller_physiological_scenarios(&ctrl, 0x0525_3101).map_err(|e| e.to_string())?;
    for s in &ctrl_phys.scenarios {
        println!(
            "  [{}] {} | mode={} fault={} o2=({},{}) co2=({},{}) gluc={} bal={} safe={} | Q_diss={:.2} zJ",
            if s.matched { "PASS" } else { "FAIL" },
            s.name,
            s.measured.mode,
            u8::from(s.measured.fault_lat),
            u8::from(s.measured.o2_load),
            u8::from(s.measured.o2_rel),
            u8::from(s.measured.co2_up),
            u8::from(s.measured.co2_vent),
            u8::from(s.measured.gluc_en),
            u8::from(s.measured.ballast),
            u8::from(s.measured.safe_lock),
            s.dissipation_zj
        );
    }
    println!(
        "  Freitas 10 kHz Power Budget (limit {:.0} fW): conservative {:.3} fW ({:.0}x margin), adiabatic {:.6} fW ({:.2e}x margin)",
        FREITAS_POWER_BUDGET_W * 1.0e15,
        ctrl_phys.power_at_10khz_no_adiabatic_fw,
        ctrl_phys.freitas_power_margin_conservative,
        ctrl_phys.power_at_10khz_adiabatic_fw,
        ctrl_phys.freitas_power_margin_adiabatic
    );

    // 5. Sub-Landauer reversible energy audit at 310.15 K
    println!("\n--- 310.15 K Sub-Landauer 2-Tier PDK-1 Reversible Audit ---");
    let rev_energy =
        audit_reversible_core_sub_landauer(&rev, 0x0525_3102).map_err(|e| e.to_string())?;
    println!(
        "  Verified {}/{} vectors | {} bijective gates | T = {:.0} ps | W_clk = {:.2} zJ, Q_diss = {:.2} zJ/cycle ({:.2}x Landauer @ 417 MHz) | W(T)/W(T/2) = {:.3} (ideal 0.50) | @ 10 kHz: {:.5}x Landauer, {:.3} fW (no slowdown), {:.4} aW (adiabatic) | max_anc = {:.4} | max_reset = {:.4}",
        rev_energy.vectors_verified,
        rev_energy.vectors_verified,
        rev_energy.bijective_gate_count,
        rev_energy.period_reduced,
        rev_energy.clock_work_per_cycle_zj,
        rev_energy.dissipation_per_cycle_zj,
        rev_energy.landauer_ratio,
        rev_energy.adiabatic_halving_ratio,
        rev_energy.landauer_ratio_at_10khz,
        rev_energy.power_at_10khz_no_slowdown_fw,
        rev_energy.power_at_10khz_adiabatic_aw,
        rev_energy.max_ancilla_residual,
        rev_energy.max_reset_residual
    );

    // 6. Bijective Pendulum forward + reverse tissue transit proof
    println!("\n--- 310.15 K Bijective Pendulum PDK-1 Forward/Reverse Proof ---");
    let pend_report =
        verify_pendulum_bijective_transit(&pend, 0x0525_3103).map_err(|e| e.to_string())?;
    println!(
        "  Init {:?} -> Tissue Transit (+{} steps) {:?} -> Pulmonary Reverse (-{} steps) {:?} | Exact: {} | max_anc = {:.4}",
        pend_report.initial_regs,
        pend_report.steps_each_way,
        pend_report.post_transit_regs,
        pend_report.steps_each_way,
        pend_report.post_reverse_regs,
        pend_report.exact_bijection_verified,
        pend_report.max_ancilla_residual
    );

    let full = FullAuditReport {
        blood_temp_k: BLOOD_TEMP_K,
        landauer_limit_310k_zj: LANDAUER_LIMIT_310K_J * 1.0e21,
        freitas_power_budget_fw: FREITAS_POWER_BUDGET_W * 1.0e15,
        freitas_control_rate_hz: FREITAS_CONTROL_RATE_HZ,
        freitas_core_envelope_nm: FREITAS_CORE_ENVELOPE_NM,
        controller_pdk1: ctrl.audit,
        reversible_core_pdk1: rev.audit,
        pendulum_core_pdk1: pend.audit,
        controller_physics: ctrl_phys,
        reversible_energy: rev_energy,
        pendulum_transit: pend_report,
    };
    let report_json =
        serde_json::to_string_pretty(&full).map_err(|e| format!("serialize audit report: {e}"))?;
    write_json(&out_dir.join("audit_report.json"), &report_json)?;

    println!("\nExported artifacts to {}/", out_dir.display());
    Ok(())
}

fn main() {
    if let Err(err) = run() {
        eprintln!("respirocyte-computer error: {err}");
        std::process::exit(1);
    }
}
