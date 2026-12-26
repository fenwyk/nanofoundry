# nanofoundry

A workspace of diamondoid nanomechanical computers, mechanisms, and atomistic device designs built and verified with [`eutactic`](https://github.com/fenwyk/eutactic) and [`steric`](https://github.com/fenwyk/steric).

## Devices

| Device | Toolchain | Status | Description |
| :--- | :--- | :--- | :--- |
| [`devices/respirocyte-computer`](devices/respirocyte-computer/) | `steric` (`PDK-1`) | Verified (`310.15 K`) | Closed-loop Freitas-class respirocyte computer & coupled nanomechanical manifold: 6-DOF Stewart hexapod input actuator → 610-bar stateful flight controller → 4 molecular sorting rotors, water-ballast valve & 3-DOF glucose arm, plus sub-Landauer reversible decision core (`558` bars) and bijective Pendulum inventory core (`1,250` bars) — all `0` sliding sleeves, `0` DRC issues |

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
```

## License

Dual-licensed under either [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE) at your option.
