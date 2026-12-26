# respirocyte-computer

A **`PDK-1` (Merkle rotary 4-bar linkage)** diamondoid onboard computer for a Freitas-class mechanical artificial red blood cell (**Respirocyte**), synthesized, DRC-audited, and physically simulated at human core blood temperature (**`310.15 K` / `37.0 °C`**) using [`steric`](https://github.com/fenwyk/steric).

## Why `PDK-1` for a Real Respirocyte?

Robert A. Freitas Jr.'s canonical 1998 exploratory design (*A Mechanical Artificial Red Cell*) specifies a `1 µm` (`1,000 nm`) diamondoid pressure vessel circulating in human blood at `310.15 K` with:

- **Onboard power budget:** `0.3 pW` (`300 fW`) from an endogenous serum glucose + internal O₂ chemomechanical fuel cell.
- **Process-control cadence:** `~10 kHz` (`10⁴ bits/s`) governing O₂/CO₂ sorting rotors, internal `1,000 atm` tank pressure limits, water-ballast buoyancy trim, acoustic physician commands, and hardware failsafes.
- **Computer envelope:** `~124 nm` cube (`~1.91 × 10⁶ nm³`).

Sliding-rod logic (`PDK-0`) relies on slotted linear guide sleeves that introduce sliding phonon drag, wear, and adhesive stiction across billions of physiological duty cycles. **`PDK-1` Merkle rotary linkages (`MotionKind::ParallelCrank`)** replace every sliding guide sleeve with covalent rotary pivot bearings — delivering zero sliding sleeves, clean `0`-error swept-AABB 3D mechanical DRC, and direct compatibility with **2-Tier 3D Mirror reversible logic** for sub-Landauer adiabatic operation well inside the `0.3 pW` power ceiling.

## Live `steric` Workbench Verification (over Lumina MCP)

### 1. Closed-Loop `PDK-1` Respirocyte Flight Controller & Coupled Nanomechanical Manifold (`610` rotary bars, `0` DRC issues)

Opening `artifacts/respirocyte_controller_pdk1.json` in `steric` launches the complete two-way coupled Freitas respirocyte assembly at `310.15 K`:

- **Input actuation:** Overhead XY gantry + 6-DOF diamondoid Stewart Platform hexapod physically toggling the 22 dual-rail bistable input latches via steric contact.
- **Output mechanisms (`ExternalMechanismSpec`):** Four color-coded molecular sorting rotor banks (`o2_load`, `o2_rel`, `co2_up`, `co2_vent`) mounted on a custom diamondoid gas manifold spine (`CustomVisualRig`), a reciprocating water-ballast apheresis valve piston (`ballast`), and a Drexlerian 3-DOF articulated glucose fuel-cell feeder arm (`gluc_en`) — all integrated inside `SimWorld`'s BAOAB solver with Newton's third-law reaction forces and First-Law energy accounting.

![Closed-loop PDK-1 Respirocyte Flight Controller with coupled hexapod, sorting rotors, water ballast valve, and articulated glucose arm in steric](docs/assets/controller_pdk1.png)

### 2. Sub-Landauer 2-Tier 3D Mirror Reversible `PDK-1` Decision Core (`558` rotary bars, `0` DRC issues)

![2-Tier 3D Mirror Reversible PDK-1 Decision Core executing live alveolar O2 load in steric](docs/assets/reversible_core_pdk1.png)

## Synthesized `PDK-1` Architectures (All Verified at `310.15 K`)

Every design below is **100% `MotionKind::ParallelCrank` rotary `PDK-1`** with **`0` linear rods**, **`0` sliding sleeves**, and **`0` DRC errors / `0` DRC warnings**:

| Architecture | Source | Rotary Bars (`PDK-1`) | Pivot Pads / Sliding Sleeves | Interlocks | Footprint (nm) | Volume (`nm³`) | Mass (`ag`) | DRC |
| :--- | :--- | ---: | ---: | ---: | :---: | ---: | ---: | :---: |
| **1. Stateful Flight Controller** (4-phase dual-rail S-serpentine) | [`rtl/respirocyte_controller.v`](rtl/respirocyte_controller.v) | `610` | `1,220` / `0` | `660` | `148.9 × 190.1 × 0.6` | `16,755` (`25.6 nm` cube) | `21.3` | **0 err / 0 warn** |
| **2. Reversible Decision Core** (2-Tier 3D Mirror Bennett) | [`rtl/respirocyte_rev_decision.v`](rtl/respirocyte_rev_decision.v) | `558` | `1,116` / `0` | `952` | `190.6 × 54.2 × 1.2` | `12,557` (`23.2 nm` cube) | `19.5` | **0 err / 0 warn** |
| **3. Pendulum Inventory Core** (2-Tier 3D Mirror bijective MCU) | [`firmware/respirocyte_gas_loop.pendulum`](firmware/respirocyte_gas_loop.pendulum) | `1,250` | `2,500` / `0` | `2,104` | `442.6 × 64.5 × 1.2` | `34,686` (`32.6 nm` cube) | `43.7` | **0 err / 0 warn** |

All three cores combined occupy **`64,000 nm³`** — **30× smaller** than Freitas's `1.91 × 10⁶ nm³` (`124 nm` cube) onboard computer envelope, with a total diamondoid mass of `84.5 attograms`.

## Physics Verification & Freitas Power-Budget Findings

1. **10/10 Clinical Mission Scenarios + Closed-Loop Actuation (`310.15 K` BAOAB Langevin `SimWorld`):**
   - Verified bit-for-bit across alveolar lung loading (`o2_load=1, co2_vent=1`), `1,000 atm` O₂ tank full interlock, systemic arterial coasting (`gluc_en=0`), hypoxic/hypercapnic peripheral tissue delivery (`o2_rel=1, co2_up=1`), emergency physician acoustic `BOOST`, apheresis water-ballast `PURGE`, hardware over-temperature/over-pressure sticky `SAFE_FAULT` latch, fault persistence after sensor recovery, physician acoustic `SAFE_RESET`, and post-reset alveolar resumption — with `< 1%` relative First-Law energy residual while simultaneously driving the 4 sorting rotor banks (verified pumping O₂ and CO₂ quanta), water-ballast valve (`>70%` stroke during `PURGE`), and 3-DOF glucose fuel-cell arm (`≥1` completed pick-and-place strokes).
   - Enforces mechanical mutual exclusion (`!(o2_load && o2_rel)`, `!(co2_up && co2_vent)`) and hard rotor/fuel-cell lockout under any fault or tank-sensor paradox.
2. **Why Reversible Modulated-Detent `PDK-1` Wins the `0.3 pW` Power Budget:**
   - The 4-phase sequential controller uses unmodulated `45 kT` holding detents (snap-through transitions), dissipating `~2.75 × 10⁶ zJ/step` at `5 GHz` (`0.33 fW` viscous-scaled to `10 kHz`, `911×` margin, but unmodulated detents impose a non-adiabatic floor).
   - The **2-Tier 3D Mirror Reversible `PDK-1` Decision Core** uses adiabatically modulated detents with exact Tier-1 `F⁻¹` uncomputation (`max_anc = 0.0475`, `max_reset = 0.0424`), achieving **`W(2,400 ps) / W(1,200 ps) = 0.717`** monotonic adiabatic reduction, **`0.046 fW`** at `10 kHz` even without clock slowdown (**6,500× below `300 fW`**), and **`~1.1 aW`** (`~5.4 × 10⁻⁴ × k_B T ln 2` per gate, **272,000× below `300 fW`**) under adiabatic scaling to Freitas's `10 kHz` control rate.
3. **Bijective Tissue-Transit / Pulmonary-Recharge Reversibility (`PDK-1` Pendulum MCU):**
   - Executes `firmware/respirocyte_gas_loop.pendulum` forward (`DIR = +1`) for 5 physical retractile cycles (`[12, 2, 2, 0] → [10, 4, 2, 13]`, releasing 2 O₂ quanta, uptaking 2 CO₂ quanta, folding bijective telemetry checksum), then flips `DIR = -1` and physically reverses 5 cycles back to exact `[12, 2, 2, 0]` (`max_anc = 0.0440`).
4. **Atomistic Calibration Note (`data/diamond_310k_physiological.json`):**
   - Includes a `310.15 K` diamondoid interlock `CalibratedMaterial` JSON derived from `eutactic`'s 2,215-atom Two-Scale Δ-NN calibration (`k1 = 153.06 N/m`, `M0 = 1.522 × 10⁻²³ kg`, `0.30×` covalent rotary-joint drag). Note that `steric-sim`'s `CalibratedMaterial::apply_to_circuit` caps `PushForward`/`ResetBackward` spring stiffness to `13.67 N/m` without co-scaling `45 kT` unmodulated sequential detents, so the sequential/mirror `PDK-1` builds preserve `steric`'s native force-balanced `PDK-1` diamondoid stiffness while shifting the Langevin bath directly to `310.15 K`.

## Quick Start

From the [`nanofoundry`](../../README.md) workspace root (requires a sibling checkout of [`steric`](https://github.com/fenwyk/steric) at `../steric`):

```bash
# Synthesize all three PDK-1 cores, run 310.15 K physics verification, and export artifacts/*.json
cargo run --release -p respirocyte-computer

# Run the full DRC, 310.15 K clinical mission, adiabatic scaling, and Pendulum bijection test suite
cargo test --release -p respirocyte-computer

# Open any synthesized PDK-1 circuit live in the steric 3D CAD workbench
cargo run --release --manifest-path ../steric/Cargo.toml -p steric-app -- \
  --load devices/respirocyte-computer/artifacts/respirocyte_controller_pdk1.json
cargo run --release --manifest-path ../steric/Cargo.toml -p steric-app -- \
  --load devices/respirocyte-computer/artifacts/respirocyte_rev_core_pdk1.json
```

## License

Dual-licensed under either [MIT](../../LICENSE-MIT) or [Apache-2.0](../../LICENSE-APACHE) at your option.
