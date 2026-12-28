# nanofoundry

A workspace of diamondoid nanomechanical computers, mechanisms, and atomistic device designs built and verified with [`eutactic`](https://github.com/fenwyk/eutactic) and [`steric`](https://github.com/fenwyk/steric).

## Devices

| Device | Toolchain | Status | Description |
| :--- | :--- | :--- | :--- |
| [`devices/respirocyte-computer`](devices/respirocyte-computer/) | `steric` (`PDK-1`) | Verified (`310.15 K`) | Closed-loop Freitas-class respirocyte computer & coupled nanomechanical manifold: 6-DOF Stewart hexapod input actuator → 610-bar stateful flight controller → 4 molecular sorting rotors, water-ballast valve & 3-DOF glucose arm, plus sub-Landauer reversible decision core (`558` bars) and bijective Pendulum inventory core (`1,250` bars) — all `0` sliding sleeves, `0` DRC issues |
| [`devices/helical-molecular-injector`](devices/helical-molecular-injector/) | `eutactic` (Atomistic) | Verified (`300 K`) | Zero-floating-parts 7-part, 6-element (`C, H, F, Si, N, Ge`) `13,345`-atom Diamondoid Helical-Screw Molecular Injector & Dual-Port Rotary Valve: monolithic chassis fusing cutaway fluorinated pressure chamber + gearbox baseplate + stationary gear axles + upper check-valve clevis forks, telescoping pinion spindle → `(12,12)` CNT torque sleeve → helical plunger (`3.64 Å` stroke), hollow-hub counter-rotating shutter gears (`-1:1`), and `Si` check-valve (`11.38°` lift) — `0` static & `0` swept DRC errors (`3.769 Å` worst gap), `3.76e-7` NVE First-Law residual |

## Workspace Layout

```text
nanofoundry/
├── devices/        # Individual nanomechanical computers & device assemblies
├── libs/           # Shared sub-assemblies, calibration profiles, and test benches (added as reused)
└── Cargo.toml      # Shared workspace deps (steric / eutactic) and lints
```

## Quick Start

Requires sibling checkouts of [`steric`](https://github.com/fenwyk/steric) (at `../steric`) and, as atomistic devices are added, [`eutactic`](https://github.com/fenwyk/eutactic) (at `../eutactic`):

```bash
# Run the full verification suite across all devices
cargo test --release --workspace

# Synthesize, verify, and export artifacts for a specific device
cargo run --release -p respirocyte-computer

# Inspect an exported PDK-1 circuit live in steric
cargo run --release --manifest-path ../steric/Cargo.toml -p steric-app -- \
  --load devices/respirocyte-computer/artifacts/respirocyte_controller_pdk1.json

# Open the atomistic Helical Molecular Injector live in eutactic (Design, Design Sweep & Simulate)
cargo run --release --manifest-path ../eutactic/Cargo.toml -p eutactic-app -- \
  --recipe devices/helical-molecular-injector/recipes/helical_molecular_injector.eutactic.toml
```

## License

Dual-licensed under either [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE) at your option.
