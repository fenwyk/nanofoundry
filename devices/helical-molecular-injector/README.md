# helical-molecular-injector

A **7-part, 6-element (`C, H, F, Si, N, Ge`) atomistic Diamondoid Helical-Screw Molecular Injector & Synchronized Dual-Port Rotary Valve Manifold**, authored declaratively and physically verified at **`300 K`** using [`eutactic`](https://github.com/fenwyk/eutactic).

## What It Does

Instead of a single bearing or gear pair, the **Helical Molecular Injector** couples **six active nanomechanical degrees of freedom** into one coherent positive-displacement molecular pumping cycle:

1. **Cutaway Fluorinated Pressure Chamber (`manifold_housing`, frozen anchor, `4,383` atoms):** Hollow cubic-diamond pressure barrel (`bore_radius = 13.0 Å`, `chamber_half_len = 15.0 Å`) with reinforcing top/bottom collar flanges, a **Teflon-like Fluorine (`F`) low-friction sliding bore lining**, a **Silicon (`Si`) mid-barrel structural hoop**, and a precision front (`-Y`) CSG cutaway window revealing the internal stroke.
2. **Coaxial Chiral `(10,10)` CNT Torque Axle (`cnt_drive_axle`, `140` atoms):** Sleeved coaxially inside the fluorinated lower bore at `0.35+ nm` vdW clearance, spline-coupled (`+1:1`) to the central drive pinion.
3. **Central 8-Tooth Drive Pinion (`drive_spur_pinion`, `931` atoms):** `Ge`-cored diamondoid spur gear driven by a reciprocating **`10 GHz` harmonic crank drive**, distributing synchronized power upward into the helical plunger and laterally into both rotary valve shutters.
4. **Helical Lead-Screw Metering Plunger (`helical_plunger`, `334` atoms):** Coupled via **`gear_mesh` (`+1:1`)** onto a **`helical_screw` (`10 Å/rev`)** joint with conservative steric `hard_stop` limits—simultaneously twisting `+128°` and stroking **`3.56 Å`** vertically inside the fluorinated barrel, marked with a `N` (blue) phase stripe and `Ge`/`F` non-stick compression crown.
5. **Dual Out-of-Phase Counter-Rotating Shutter Gears (`intake_valve_gear` `-X` `858` atoms & `exhaust_valve_gear` `+X` `892` atoms):** Two 8-tooth spur gears meshed on opposite flanks at **`-1:1` (`-1.008` / `-1.006` measured)** with `180°`-phased eccentric molecular transfer ports (`N`-marked blue intake pocket on `-X`, `F`-lined green exhaust pocket + `Si` hub on `+X`).
6. **Cantilevered `Si`-Doped Compliant Flexure Check-Valve (`check_valve_flexure`, `339` atoms):** Monolithic diamondoid cantilever with a `Si`-doped living hinge and `F`-passivated exhaust sealing face, rocking open by **`11.24°`** in phase with each compression upstroke (`compliant_flexure` + seating `hard_stop`).

## Live `eutactic` Workbench Verification (Apple M4 Metal)

| Cutaway 7-Part Assembly (`0.350 nm` gap, DRC clean) | Live `Design Sweep` on `Chamber bore radius` (`13.10 Å` optimal) |
| :---: | :---: |
| ![7-part Helical Molecular Injector in eutactic Design mode showing fluorinated cutaway barrel, CNT axle, helical plunger, dual shutter gears, and Si check-valve](docs/assets/design_cutaway.png) | ![Interactive Design Sweep clearance bar chart mapping Chamber bore radius across 5 samples with 13.10 Å highlighted optimal](docs/assets/design_sweep.png) |

| `Simulate` Mode — Rest Pose (`t = 0.00 ps`, `Envelope 0.349 nm`) | `Simulate` Mode — Peak Compression (`t = 42.00 ps`, `1st Law 1.0e-4`) |
| :---: | :---: |
| ![Helical Molecular Injector at t = 0.00 ps with 0-error Swept Motion Envelope 0.349 nm](docs/assets/simulate_rest.png) | ![Helical Molecular Injector at t = 42.00 ps showing lifted plunger, -122° counter-rotated green/blue valve ports, and lifted Si check-valve flexure at 60 fps](docs/assets/simulate_peak_stroke.png) |

## Verified Metrics (`300 K` BAOAB & `0 K` NVE)

| Metric | Measured Value |
| :--- | :--- |
| **Total atoms / parts / mass** | **`7,877` atoms** (`4,628 C · 2,279 H · 621 F · 205 Si · 114 Ge · 30 N`) · `7` parts · `0.14 ag` |
| **Static Atomic DRC** | **`0` errors** · min inter-part clearance **`3.501 Å` (`0.350 nm`)** |
| **Dynamic Swept-Envelope DRC (16 poses)** | **`0` errors** · worst clearance **`3.385 Å` (`0.339 nm`)** |
| **Conservative NVE First-Law residual** | **`4.075 × 10⁻⁷`** (`< 10⁻³` gate) |
| **300 K BAOAB First-Law residual (`42 ps`)** | **`1.0 × 10⁻⁴`** (`Drive Work 8.100 eV = Bath 6.984 + Mesh 0.607 + E_mech 0.509 eV`) |
| **Helical plunger stroke / gear ratios / valve lift** | **`3.56 Å`** axial stroke · **`-1.008` / `-1.006`** shutter gear ratios · **`11.24°`** check-valve lift |
| **Live Metal rendering throughput** | **`62 fps`** continuous live playback at Retina `2720 × 1680` (`6.5` avg draw calls) |

## Quick Start

From the [`nanofoundry`](../../README.md) workspace root (requires a sibling checkout of [`eutactic`](https://github.com/fenwyk/eutactic) at `../eutactic`):

```bash
# Build, verify DRC / NVE / 300 K multibody / swept-envelope, and export .eutactic + LAMMPS + SAMSON artifacts
cargo run --release -p helical-molecular-injector

# Run the end-to-end verification test suite
cargo test --release -p helical-molecular-injector

# Open the live-reloading parametric recipe directly in eutactic-app (Design, Design Sweep & Simulate)
cargo run --release --manifest-path ../eutactic/Cargo.toml -p eutactic-app -- \
  --recipe devices/helical-molecular-injector/recipes/helical_molecular_injector.eutactic.toml
```

## License

Dual-licensed under either [MIT](../../LICENSE-MIT) or [Apache-2.0](../../LICENSE-APACHE) at your option.
