//! End-to-end physics, Atomic DRC, Swept-Envelope, and artifact verification tests for the
//! Diamondoid Helical Molecular Injector & Dual-Port Rotary Valve Manifold.

use helical_molecular_injector::{build_default_injector, run_full_verification};

#[test]
fn helical_molecular_injector_is_drc_clean_and_physically_coupled() {
    let built = build_default_injector().expect("injector recipe must build cleanly");

    assert_eq!(built.build.assembly.parts.len(), 7, "expected 7 parts");
    assert!(
        built.build.assembly.atoms.len() >= 7_500,
        "expected >= 7,500 atoms, got {}",
        built.build.assembly.atoms.len()
    );
    assert_eq!(
        built.static_drc.error_count, 0,
        "static Atomic DRC must report 0 errors: {:?}",
        built.static_drc.findings
    );

    let (report, swept) = run_full_verification(&built).expect("verification must succeed");

    // 6 chemical elements: C, H, F, Si, N, Ge
    for sym in ["C", "H", "F", "Si", "N", "Ge"] {
        assert!(
            report.element_counts.get(sym).copied().unwrap_or(0) > 0,
            "missing expected element {sym} in assembly"
        );
    }

    // Static & Dynamic Swept-Envelope DRC must be 100% clash-free
    assert_eq!(
        report.swept_drc_errors, 0,
        "swept-envelope DRC must report 0 errors across full pumping cycle: {swept:?}"
    );
    assert!(
        report.swept_min_clearance_a.unwrap_or(0.0) >= 2.8,
        "worst swept clearance too tight: {:?}",
        report.swept_min_clearance_a
    );

    // Conservative NVE First-Law energy balance
    assert!(
        report.nve_first_law_residual < 1.0e-3,
        "NVE First-Law residual too large: {:.3e}",
        report.nve_first_law_residual
    );

    // Verify every coupled moving part executes real physical motion
    assert!(
        report.plunger_axial_stroke_a >= 1.5,
        "helical plunger must execute >= 1.5 Å axial stroke, got {:.2} Å",
        report.plunger_axial_stroke_a
    );
    assert!(
        (report.measured_intake_gear_ratio + 1.0).abs() < 0.15,
        "intake shutter gear must counter-rotate near -1:1, got {:.3}",
        report.measured_intake_gear_ratio
    );
    assert!(
        (report.measured_exhaust_gear_ratio + 1.0).abs() < 0.15,
        "exhaust shutter gear must counter-rotate near -1:1, got {:.3}",
        report.measured_exhaust_gear_ratio
    );
    assert!(
        report.check_valve_lift_deg >= 4.0,
        "compliant check-valve flexure must lift >= 4°, got {:.2}°",
        report.check_valve_lift_deg
    );
}
