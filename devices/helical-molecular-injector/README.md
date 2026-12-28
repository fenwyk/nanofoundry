# helical-molecular-injector

A **7-part, 6-element (`C, H, F, Si, N, Ge`) atomistic Diamondoid Helical-Screw Molecular Injector & Synchronized Dual-Port Rotary Valve Manifold**, authored declaratively and physically verified at **`300 K`** using [`eutactic`](https://github.com/fenwyk/eutactic).

## What It Does

Instead of a single bearing or gear pair, the **Helical Molecular Injector** couples **six active nanomechanical degrees of freedom** into one coherent positive-displacement molecular pumping cycle:

1. **Monolithic Chassis (`manifold_housing`, frozen anchor, `9,202` atoms):** Single covalent cubic-diamond structure fusing the cutaway **Fluorine (`F`)**-lined pressure barrel (`bore_radius = 13.8 Å`, `Si` structural hoop), twin rear frame stanchions, lower gearbox carrier baseplate (with a Fluorinated central pinion thrust pad), two stationary vertical gear bearing axles, and twin upper check-valve clevis forks—zero floating brackets anywhere.
2. **Coaxial `(12,12)` CNT Telescoping Torque Sleeve (`cnt_drive_axle`, `312` atoms):** Nested coaxially inside the fluorinated chamber bore (`3.82 Å` radial gap), physically overlapping both the Drive Pinion's rising spindle below and the Helical Plunger's descending stem above.
3. **Central 8-Tooth Drive Pinion & Integrated Spindle (`drive_spur_pinion`, `1,330` atoms):** `Ge`-cored diamondoid spur gear with a monolithic rising drive spindle nesting inside the `(12,12)` CNT sleeve, driven by a reciprocating `10 GHz` harmonic crank drive.
4. **Helical Lead-Screw Metering Plunger & Stem (`helical_plunger`, `393` atoms):** Coupled via **`gear_mesh` (`+1:1`)** onto a **`helical_screw` (`10 Å/rev`)** joint with conservative steric `hard_stop` limits—simultaneously twisting `+131°` and stroking **`3.64 Å`** vertically while its descending drive stem telescopes inside the CNT sleeve.
5. **Hollow-Hub Counter-Rotating Shutter Gears on Physical Axles (`intake_valve_gear` `-X` `896` atoms & `exhaust_valve_gear` `+X` `908` atoms):** Two 8-tooth spur gears rotating cleanly around the chassis's stationary bearing axles (`3.77 Å` vdW bearing clearance) in `-1:1` (`-1.015` / `-1.020`) elastic tooth mesh, with `180°`-phased rim transfer notches (`N` blue intake notch, `F` green exhaust notch + `Si` counterweight).
6. **Clevis-Mounted `Si`-Doped Compliant Check-Valve (`check_valve_flexure`, `304` atoms):** Cantilevered diamondoid valve with a `Si`-doped root cradled between the chassis's twin upper clevis forks (`4.11 Å` clearance) and a non-stick `F` nozzle sealing face, rocking open by **`11.38°`** on compression upstrokes.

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
| **Total atoms / parts / mass** | **`13,345` atoms** (`7,956 C · 4,325 H · 711 F · 194 Si · 143 Ge · 16 N`, `18,996` bonds) · `7` parts · `0.22 ag` |
| **Static Atomic DRC** | **`0` errors** · min inter-part clearance **`3.829 Å` (`0.383 nm`)** |
| **Dynamic Swept-Envelope DRC (16 poses)** | **`0` errors** · worst clearance **`3.769 Å` (`0.377 nm`)** |
| **Conservative NVE First-Law residual** | **`3.758 × 10⁻⁷`** (`< 10⁻³` gate) |
| **300 K BAOAB First-Law residual (`42 ps`)** | **`2.0 × 10⁻⁵`** (`Drive Work 10.686 eV = Bath 9.096 + Mesh 0.361 + E_mech 1.228 eV`) |
| **Helical plunger stroke / gear ratios / valve lift** | **`3.64 Å`** axial stroke · **`-1.015` / `-1.020`** shutter gear ratios · **`11.38°`** check-valve lift |
| **Live Metal rendering throughput** | **`60 fps`** continuous live playback at Retina `2720 × 1680` |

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
