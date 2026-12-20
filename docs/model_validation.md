# Plant Model Validation Report — Single-Axis Solar Tracker (Phase E2)

> **Task:** E2.4 · **Model:** `model/tracker_plant.slx` · **Parameters:** `model/tracker_params.m` · **Validation Script:** `model/validate_plant_model.m`  
> **Solver:** Fixed-step RK4 (`ode4`), `dt = 5 ms` (`200 Hz`), deterministic noise seeds.

---

## 1. Physical Model Summary & Assumptions

All parameters live in a single source of truth ([tracker_params.m](../model/tracker_params.m)):

| Subsystem | Key Parameters | Basis / Reference |
|---|---|---|
| **Motor (`E2.1`)** | 24 V DC brushed motor (`~200 W` industrial tracker class), `R_a = 0.45 Ω`, `K_t = K_e = 0.098 N·m/A`, `I_0 = 1.0 A`, `I_nom = 8.5 A`, H-bridge `I_limit = 16.0 A` | Sized for `0.50°/s` calm slew and `≤ 130 s` stow against `18 m/s` opposing wind (`REQ-03`, `REQ-10`). |
| **Gearbox (`E2.1`)** | Worm slew drive (`75:1`) × planetary pre-stage (`360:1`) = `N = 27,000:1`, `η_fwd = 0.38`, **self-locking (`η_rev < 0`)**, conservative/worn-gear output backlash **`0.40°` (`±0.20°`)**, torsional mesh stiffness `K_mesh = 1.5×10⁶ N·m/rad`, `B_mesh = 3.5×10⁴ N·m·s/rad` (`ζ ≈ 0.70`, `f_n ≈ 9.5 Hz`) | Self-locking worm + backlash concept reused from Pedro Yasuda's PUCP thesis (Ch. 5). Note: new commercial HSAT slew drives specify `0.05°–0.15°` backlash; `0.40°` is a conservative worn-gear assumption chosen to stress closed-loop compensation. Regularized unilateral spring-damper deadzone avoids stiff chattering for fast SiL execution. |
| **Structure (`E2.2`)** | 1P 28-module row (`W = 2.28 m`, `L = 32.2 m`, `A = 73.42 m²`), `m_mod = 896 kg`, `m_tube = 420 kg`, `J_load = 420.1 kg·m²`, `h_cg = 0.08 m`, `e_lat = 0.015 m`, bearing Coulomb friction `120 N·m` + viscous `800 N·m·s/rad`, hard stops at `±60.0°` | First-principles inertia `m(W²/12 + h_cg²) + I_tube` and utility 1P tracker geometry (`REQ-01`). |
| **Wind Load (`E2.2`)** | Yura/Arequipa ISA air density `ρ = 0.9016 kg/m³` (`2530 m`, `74.57 kPa`, `15°C`); simplified quasi-static envelope `T_wind = wind_dir · C_m(θ) · ½ρV² · A · W`, with `C_m` varying from `0.035` (`0°` stow) to `0.220` (`±55°`) | **Simplified quasi-static pitching-moment envelope** within the `0.1–0.3` literature hinge-moment range. **Explicit limitation:** dynamic vortex shedding, wake buffeting, and aeroelastic torsional galloping (e.g. Strobel & Banks, 2014, *J. Wind Eng. Ind. Aerodyn.*) are **out of scope** (Project E Sec. 2: *"Left out: Detailed aerodynamic analysis"*); `0°` stow is configurable (`STOW_ANGLE_DEG`) because aeroelastic designs may stow at `±30°`. Wind test speed `75 km/h` (`20.83 m/s`) is Peru **RNE Norma E.020 Art. 12** statutory minimum floor (Thesis p. 90). |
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

1. **Energy Consumption Order of Magnitude:** A `110°` calm sweep takes `1.952 Wh`, so a full daily tracking cycle (`~220°` total motion including backtracking and night stow) consumes **`~4–5 Wh/day`** (`~1.6 kWh/year`). Compared against a 28-module `15.4 kWp` row generating `~35,000 kWh/year` in Arequipa, actuator consumption is **`< 0.005%`** of generation — a negligible share, as expected for a slow self-locking drive.
2. **Self-Locking Worm & Backlash Behavior (Test 3):** Under reversing `75 km/h` wind with motor power OFF, the row shifts cleanly across the `±0.20°` (`0.40°`) gear backlash deadzone plus `~0.25°` structural/slew-ring elastic deflection, while the worm gear remains completely locked with zero back-driving drift.
3. **Opposing vs. Aiding Wind (Test 2):** Against `18 m/s` opposing wind, motor current rises from `1.3 A` to `7.24 A` (`85%` of `I_nom = 8.5 A`), dropping speed slightly from `0.508°/s` to `0.468°/s` and still stowing in `117.5 s`. With `18 m/s` aiding wind, the self-locking worm absorbs the overhauling load cleanly (`1.37 A`, `108.2 s`) without overspeeding.
4. **Numerical Performance:** At `dt = 5 ms` (`ode4`), all 5 validation simulations (total `~575 s` simulated physics) ran in `< 15 s` wall time, leaving ample headroom for `1×` and `60×` accelerated SiL integration in Phase E5.

---

## 4. Validation Figures

* **Sweep & Wind Stow (Tests 1 & 2):** `model/figures/e2_sweep_and_wind_stow.png`
* **Self-Locking Hold, Jam & Sensor Faults (Tests 3, 4 & 5):** `model/figures/e2_hold_jam_and_sensors.png`
