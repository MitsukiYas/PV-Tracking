# Plant Model Validation Report — Single-Axis Solar Tracker (Phase E2)

> **Task:** E2.4 · **Model:** `model/tracker_plant.slx` · **Parameters:** `model/tracker_params.m` · **Validation Script:** `model/validate_plant_model.m`  
> **Solver:** Fixed-step RK4 (`ode4`), `dt = 5 ms` (`200 Hz`), deterministic noise seeds.

---

## 1. Physical Model Summary & Assumptions

All parameters live in a single source of truth ([tracker_params.m](../model/tracker_params.m)):

| Subsystem | Key Parameters | Basis / Reference |
|---|---|---|
| **Motor (`E2.1`)** | 24 V DC brushed motor (about `200 W` of electrical input), `R_a = 0.45 Ω`, `K_t = K_e = 0.098 N·m/A`, `I_0 = 1.0 A`, `I_nom = 8.5 A`, H-bridge `I_limit = 16.0 A` | **Assumed, not a catalogue motor.** Sized for `0.50°/s` calm slew and `≤ 130 s` stow against `18 m/s` opposing wind (`REQ-03`, `REQ-10`). |
| **Gearbox (`E2.1`)** | Worm slew drive (`75:1`) × planetary pre-stage (`360:1`) = `N = 27,000:1`, `η_fwd = 0.38`, **self-locking (`η_rev < 0`)**, conservative/worn-gear output backlash **`0.40°` (`±0.20°`)**, torsional mesh stiffness `K_mesh = 1.5×10⁶ N·m/rad`, `B_mesh = 3.5×10⁴ N·m·s/rad` (`ζ ≈ 0.70`, `f_n ≈ 9.5 Hz`) | Self-locking worm + backlash concept reused from Pedro Yasuda's PUCP thesis (Ch. 5). **Ratio, efficiency, stiffness and friction are assumed, without a datasheet.** The `0.40°` backlash is meant to be pessimistic, to stress the control. Regularized unilateral spring-damper deadzone avoids stiff chattering for fast SiL execution. |
| **Structure (`E2.2`)** | 1P 28-module row (`W = 2.28 m`, `L = 32.2 m`, `A = 73.42 m²`), `m_mod = 896 kg`, `m_tube = 420 kg`, `J_load = 420.1 kg·m²`, `h_cg = 0.08 m`, `e_lat = 0.015 m`, bearing Coulomb friction `120 N·m` + viscous `800 N·m·s/rad`, hard stops at `±60.0°` | First-principles inertia `m(W²/12 + h_cg²) + I_tube` and utility 1P tracker geometry (`REQ-01`). |
| **Wind Load (`E2.2`)** | Air density `ρ = 0.90 kg/m³`: standard-atmosphere pressure at `2530 m` (`74.4 kPa`) with an assumed air temperature of `15°C`. At the standard temperature for that height (`-1.4°C`) the density, and the wind load, would be 6% higher; simplified quasi-static envelope `T_wind = wind_dir · C_m(θ) · ½ρV² · A · W`, with `C_m` varying from `0.035` (`0°` stow) to `0.220` (`±55°`) | **Assumed coefficients, without a published source for this geometry.** The model is quasi-static. Two effects are left out: vortex shedding in tilted rows (Strobel and Banks, 2014) and torsional instability, which in single-axis trackers is more likely at low and medium tilt (Zaracho, 2025). So `0°` is not necessarily the safest stow angle in a real tracker. The angle is configurable (`STOW_ANGLE_DEG`). Wind test speed `75 km/h` (`20.83 m/s`) is the minimum design speed of Peru's Norma E.020 (article 12.3). Its wind map may give a higher speed for this site ([details](requirements.md#3-summary-of-sourced-values-vs-design-assumptions)). |
| **Sensors (`E2.3`)** | **Inclinometer:** `τ = 0.15 s`, bias `+0.10°`, `σ = 0.05°`, `0.01°` quant. **Anemometer:** `τ = 0.50 s`, bias `+0.05 m/s`, `σ = 0.15 m/s`, `0.1 m/s` quant. **Current shunt:** `τ = 0.05 s`, bias `+0.02 A`, `σ = 0.05 A`, `0.01 A` quant. **Fault switches:** frozen, OOR (`±99.99°`, `99.9 m/s`), motor jam, forced hard limits | Linked to Thesis Ch. 6 MEMS inclinometer error budget and PLC Modbus scaling (`INT` `0.01°`, `0.1 m/s`, `0.01 A`). |

---

## 2. Standalone Validation Results vs. Hand Calculations (E2.4)

> **How to read this table.** Rows marked *Implementation check* compare the model with the same formula worked by hand. A `0.00%` difference there shows that the formula was coded correctly, not that it describes a real tracker. No measured data from a physical tracker was available, so the wind, friction and gearbox parameters are not validated experimentally.

All tests ran standalone (no PLC) via `model/validate_plant_model.m`:

| Test | Scenario | Metric | Hand Calculation | Simulink Result | Error / Check | Requirement |
|---|---|---|---:|---:|---|---|
| **T1** | Calm sweep (`-55° → +55°`, `V_w = 2 m/s`) | Avg slew speed | `0.5075°/s` | `0.5075°/s` (`216.74 s`) | Implementation check | **PASS** (`REQ-03`: `0.50±0.05°/s`) |
| **T1** | Calm sweep (`-55° → +55°`) | Mean current & energy | `1.25 A` (`@ 0°`) | `1.32 A` (`1.952 Wh` / sweep) | Gravity tilt adds `+0.07 A` | Physically consistent (`~4 Wh/day`) |
| **T2** | Stow (`+55° → 0°`, `18 m/s` opposing) | Peak wind torque `@ +55°` | `5,366.2 N·m` | `5,366.2 N·m` | Implementation check (same formula on both sides) | **PASS** |
| **T2** | Stow (`+55° → 0°`, `18 m/s` opposing) | Peak current & stow time | `7.10 A` | `7.26 A` / **`117.50 s`** | `2.3%` (viscous + dyn.) | **PASS** (`REQ-03`: `≤ 130 s`, `< I_nom = 8.5 A`) |
| **T2** | Stow (`+55° → 0°`, `18 m/s` aiding) | Stow time & current | Near no-load (`~0.51°/s`) | `108.16 s` / `1.37 A` | Self-locking prevents runaway | Physically consistent |
| **T3a** | Hold (`u = 0`, `20.83 m/s` reversing wind `@ 0°` stow) | Max drift from `0.0°` | `~0.25°` (`0.20°` BL + `0.05°` elast.) | **`0.286°`** | 2× margin below `0.50°` | **PASS** (`REQ-09`: `≤ 0.50°`) |
| **T3b** | Hold (`u = 0`, `20.83 m/s` reversing wind `@ 30°` harsh) | Max drift from `30.0°` | `0.385°` static (`0.20°` BL + `0.185°` elast.) | **`0.469°`** (`0.908°` p-p on reversal) | `+0.084°` from gravity + reversal step | **PASS** (`REQ-09`: `≤ 0.50°`) |
| **T4** | Blocked rotor jam at `t = 5 s` | Current & motion | `I_limit = 16.00 A`, `Δθ = 0°` | `16.00 A`, `0.0000°` | Implementation check (imposed clamp) | **PASS** (`> 1.5×I_nom = 12.75 A`, `REQ-10`) |
| **T5** | Sensor fidelity & fault injection | Normal `(meas − real)` | `+0.10° − 0.507×0.15 = +0.024°`, `σ = 0.05°` | `+0.025° ± 0.052°` | Exact lag + bias + noise | **PASS** (`E2.3`) |
| **T5** | Fault switches (frozen / OOR / limit) | Fault outputs | Frozen `5.26°`, OOR `99.99°` / `99.9 m/s`, `lim = 1` | Exact match | Verified live mid-sim | **PASS** (`E2.3`) |

---

## 3. Physics Interpretation & Order-of-Magnitude Checks

1. **Energy Consumption Order of Magnitude:** A `110°` calm sweep takes `1.952 Wh`, so a full daily tracking cycle (`~220°` total motion including backtracking and night stow) consumes **`~4–5 Wh/day`** (`1.77 kWh/year` in the 24-hour runs). Compared against a 28-module `15.4 kWp` row generating about `36,673 kWh/year` in the energy analysis, actuator consumption is **`< 0.005%`** of generation — a negligible share, as expected for a slow self-locking drive.
2. **Self-Locking Worm & Backlash Behavior (Test 3):** Under reversing `75 km/h` wind with motor power OFF, the row shifts cleanly across the `±0.20°` (`0.40°`) gear backlash deadzone plus `~0.25°` structural/slew-ring elastic deflection, while the worm gear remains completely locked with zero back-driving drift.
3. **Opposing vs. Aiding Wind (Test 2):** Against `18 m/s` opposing wind, motor current rises from `1.3 A` to `7.24 A` (`85%` of `I_nom = 8.5 A`), dropping speed slightly from `0.508°/s` to `0.468°/s` and still stowing in `117.5 s`. With `18 m/s` aiding wind, the self-locking worm absorbs the overhauling load cleanly (`1.37 A`, `108.2 s`) without overspeeding.
4. **Numerical Performance:** At `dt = 5 ms` (`ode4`), all 5 validation simulations (total `~575 s` simulated physics) ran in `< 15 s` wall time. That is Simulink alone. Connected to the PLC it is slower than real time and is only valid at 1× (`NT-04`).

---

## 4. Validation Figures

* **Sweep & Wind Stow (Tests 1 & 2):** `model/figures/e2_sweep_and_wind_stow.png`
* **Self-Locking Hold, Jam & Sensor Faults (Tests 3, 4 & 5):** `model/figures/e2_hold_jam_and_sensors.png`

---

## 5. Sources and what is still missing

| Topic | Source | Status |
|---|---|---|
| Vortex shedding | Strobel, K. and Banks, D. (2014), *Effects of vortex shedding in arrays of long inclined flat plates and ramifications for ground-mounted photovoltaic arrays*, J. Wind Eng. Ind. Aerodyn. 133, 146–149 | Found |
| Torsional instability of trackers | Zaracho (2025), PhD thesis, James Cook University, ResearchOnline@JCU 89345 | Found; only its summary was read |
| Motor for comparison | Dunkermotoren GR 63x55: 99 W continuous, 286 W peak | Found |
| Wind moment coefficients (`0.22`, `0.035`) | None | **Assumption** |
| Motor, gearbox, friction and stiffness values | None | **Assumption** |
| Minimum wind speed of 75 km/h | Norma Técnica E.020 (Peru), article 12.3 | Checked. The value of its wind map for the site cannot be read with certainty |
| Row spacing, `GCR` and travel | García Salinas et al. (2025), Figgis et al. (2025), Torrentenergy 4 project (2024); [full references](requirements.md#3-summary-of-sourced-values-vs-design-assumptions) | Checked |
| Tracker angle measurement within ±1° | IEC 61724-1:2021, 10.1 | Checked |
