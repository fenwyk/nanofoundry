//! Integration verification for the PDK-1 Merkle rotary Respirocyte Computer at 310.15 K.

use respirocyte_computer::{
    FREITAS_HULL_DIAMETER_NM, audit_reversible_core_sub_landauer, physiological_diamond_310k,
    synthesize_respirocyte_controller, synthesize_respirocyte_pendulum_core,
    synthesize_respirocyte_reversible_core, verify_controller_physiological_scenarios,
    verify_pendulum_bijective_transit,
};

#[test]
fn physiological_diamond_calibration_json_is_valid_310k() {
    let mat = physiological_diamond_310k().expect("parse 310.15 K diamond calibration JSON");
    match mat.regime {
        steric_sim::Regime::Nanoscale { temp_k, drag_kgps } => {
            assert!((temp_k - 310.15).abs() < 1.0e-6);
            assert!(drag_kgps > 0.0);
        }
        other => panic!("expected Nanoscale regime at 310.15 K, got {other:?}"),
    }
}

#[test]
fn pdk1_respirocyte_controller_drc_clean_and_310k_mission_verified() {
    let build = synthesize_respirocyte_controller(200.0).expect("synthesize controller");
    assert_eq!(build.backend, "built-in RTL");
    assert!(
        build.audit.is_clean_pdk1(),
        "expected pure DRC-clean PDK-1 layout, got: {:#?}\nDRC: {:#?}",
        build.audit,
        build.drc
    );
    // Must fit comfortably inside a 1,000 nm diamondoid respirocyte pressure hull.
    assert!(
        build.audit.bbox_nm[0] < FREITAS_HULL_DIAMETER_NM
            && build.audit.bbox_nm[1] < FREITAS_HULL_DIAMETER_NM
            && build.audit.bbox_nm[2] < 20.0,
        "controller die exceeds respirocyte hull envelope: {:?}",
        build.audit.bbox_nm
    );

    let report = verify_controller_physiological_scenarios(&build, 42)
        .expect("run 310.15 K Langevin clinical mission");
    assert_eq!(report.scenarios.len(), 10);
    for s in &report.scenarios {
        assert!(
            s.matched,
            "scenario '{}' failed: measured={:?}, expected={:?}",
            s.name, s.measured, s.expected
        );
        assert!(
            s.first_law_relative_residual < 1.0e-2,
            "Relative First-Law residual too large on '{}': {:.3e} (abs {:.3e})",
            s.name,
            s.first_law_relative_residual,
            s.first_law_residual
        );
    }
    // Viscous adiabatic scaling to Freitas's 10 kHz control rate stays well below 0.3 pW even
    // when including the coupled diamondoid sorting rotors, water ballast valve, and glucose arm;
    // unmodulated 45 kT snap-through detents motivate the 2-Tier reversible core for sub-fW operation.
    assert!(
        report.freitas_power_margin_adiabatic > 300.0,
        "expected >300x adiabatic viscous margin vs 0.3 pW Freitas budget (including coupled actuators), got {:.2}x",
        report.freitas_power_margin_adiabatic
    );
    // Verify all coupled external nanomechanical assemblies physically actuated in closed loop.
    assert!(
        report.o2_quanta_pumped > 0 && report.co2_quanta_pumped > 0,
        "expected O2 and CO2 sorting rotors to pump quanta in closed loop, got O2={}, CO2={}",
        report.o2_quanta_pumped,
        report.co2_quanta_pumped
    );
    assert!(
        report.peak_ballast_valve_open > 0.70,
        "expected water ballast valve piston to open (>0.70) during PURGE, got {:.3}",
        report.peak_ballast_valve_open
    );
    assert!(
        report.glucose_arm_cycles >= 1,
        "expected articulated glucose fuel-cell arm to complete >=1 cycle, got {}",
        report.glucose_arm_cycles
    );
}

#[test]
fn pdk1_reversible_decision_core_sub_landauer_at_310k() {
    let build = synthesize_respirocyte_reversible_core(2400.0).expect("synthesize reversible core");
    assert!(
        build.audit.is_clean_pdk1(),
        "expected pure DRC-clean PDK-1 reversible layout, got: {:#?}\nDRC: {:#?}",
        build.audit,
        build.drc
    );

    let audit = audit_reversible_core_sub_landauer(&build, 77).expect("run sub-Landauer audit");
    assert_eq!(audit.vectors_verified, 6);
    assert!(
        audit.clock_work_per_cycle_zj > 0.0,
        "expected positive steady-state cycle work after thermalization, got {:.3} zJ",
        audit.clock_work_per_cycle_zj
    );
    assert!(
        audit.power_at_10khz_no_slowdown_fw < 100.0,
        "expected reversible core 10 kHz power well below 300 fW Freitas budget, got {:.3} fW",
        audit.power_at_10khz_no_slowdown_fw
    );
    assert!(
        audit.adiabatic_halving_ratio < 0.80,
        "expected monotonic adiabatic energy drop W(T)/W(T/2) < 0.80 (ideal 0.50), got {:.3}",
        audit.adiabatic_halving_ratio
    );
    assert!(
        audit.landauer_ratio_at_10khz < 0.01 && audit.power_at_10khz_adiabatic_aw < 5.0,
        "expected deep sub-Landauer dissipation at 10 kHz, got {:.5}x Landauer / {:.4} aW",
        audit.landauer_ratio_at_10khz,
        audit.power_at_10khz_adiabatic_aw
    );
    assert!(
        audit.max_ancilla_residual < 0.05,
        "ancillas did not cleanly uncompute: {:.4}",
        audit.max_ancilla_residual
    );
    assert!(
        audit.max_reset_residual < 0.05,
        "retractile reset residual too large: {:.4}",
        audit.max_reset_residual
    );
}

#[test]
fn pdk1_pendulum_inventory_core_bijective_forward_and_reverse_at_310k() {
    let build = synthesize_respirocyte_pendulum_core(1400.0).expect("synthesize pendulum core");
    assert!(
        build.audit.is_clean_pdk1(),
        "expected pure DRC-clean PDK-1 pendulum layout, got: {:#?}\nDRC: {:#?}",
        build.audit,
        build.drc
    );

    let report = verify_pendulum_bijective_transit(&build, 99).expect("run pendulum transit");
    assert!(
        report.exact_bijection_verified,
        "expected exact forward/reverse bijection, got: {report:#?}"
    );
    assert_eq!(report.initial_regs, [12, 2, 2, 0]);
    assert_eq!(report.post_transit_regs[0], 10); // O2 released by 2 quanta
    assert_eq!(report.post_transit_regs[1], 4); // CO2 uptaken by 2 quanta
    assert_eq!(report.post_reverse_regs, report.initial_regs);
    assert!(report.max_ancilla_residual < 0.05);
}
