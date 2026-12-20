# Real Plant Comparison (PVDAQ `SR_CO`) & Annual Net Energy Gain (Task E5.4)

- **Analysis Script:** [`tracking/e5_4_real_plant_and_energy.py`](../tracking/e5_4_real_plant_and_energy.py)
- **Structured Results:** [`tracking/e5_4_results.json`](../tracking/e5_4_results.json)
- **Figures:**
  - [`tracking/figures/e5_4_pvdaq_sr_co_comparison.png`](../tracking/figures/e5_4_pvdaq_sr_co_comparison.png)
  - [`tracking/figures/e5_4_arequipa_energy_gain.png`](../tracking/figures/e5_4_arequipa_energy_gain.png)

---

## 1. 11-Day Comparison Against Real Utility-Scale Plant Data (NREL PVDAQ `SR_CO`, System 9068)

### 1.1 Dataset & Plant Metadata
Real 5-minute operational telemetry was retrieved from the DOE/NREL **PVDAQ 2023 Solar Data Prize** open data lake on AWS OpenEI (`s3://oedi-data-lake/pvdaq/2023-solar-data-prize/9068_OEDI/`, cached locally in [`tracking/pvdaq_9068_sample/`](../tracking/pvdaq_9068_sample/)):

| Metadata Field | Value ([`9068_system_metadata.json`](../tracking/pvdaq_9068_sample/9068_system_metadata.json)) |
|---|---|
| **Plant Name / ID** | `SR_CO` (System `9068`, Site `s_SR_CO_1`) |
| **Location** | Kersey, Colorado, USA (`40.3864° N`, `-104.5512° W`, `1,407 m` ASL, `Bsk` climate) |
| **DC Capacity / Modules** | `4,738 kW DC` (`40,320 × 117.5 W` CdTe thin-film modules) |
| **Mount Geometry** | Horizontal N–S single-axis tracker (`axis_azimuth = 180°`, `axis_tilt = 0°`), `224` monitored rows |
| **Sample Analyzed** | `2024-01-01` → `2024-01-11` (`11` days, `3,074` 5-min samples across `224` tracker rows + POA pyranometers + ambient temperature) |

### 1.2 Operational Parameters Deduced & Scope of Validation
Comparing the fleet median of the `220` active rows against our tracking kernel ([`tracking/target_angle.py`](../tracking/target_angle.py)):

1. **Mechanical Travel Limits (`±60.0°`):** Real rows operate between **`-60.09°`** (East morning) and **`+59.80°`** (West afternoon), matching our sign convention (`−` East, `+` West).
2. **Nighttime / Winter Snow Stow (`+29.79°`):** Unlike our arid-climate `0.0°` flat rest stow, `SR_CO` stows overnight at **`~+30°`**. With January ambient temperatures reaching **`-17.3°C`** (`2024-01-09`), a `30°` tilt prevents snow accumulation.
3. **Pure True Tracking Only (Scope Limitation):** Throughout all 11 days, `SR_CO` pre-positioned from `+29.8°` directly to `-60.0°` at `06:30`, tracked linearly across midday, held at `+59.7°` in the afternoon, and returned to `+29.8°` stow at `16:00` — **no backtracking was observed**. Consequently, this comparison validates our **solar position and midday true-tracking kinematics**, **not** the sloped-ground backtracking algorithm.
4. **Full 11-Day Midday Error & 1-Hour Logger Clock Offset (`09:00–13:15`):**
   - Without shifting the timestamps (`UTC-7` MST, matching pyranometer sunrise/sunset), every single day shows **`23.2°–24.5°` MAE**.
   - Shifting tracker timestamps by **`-1.00 hour` (`UTC-8`)** collapses the error consistently across **all 11 days**:
     - **10 of 11 days (`Jan 1–2, 4–11`):** midday **`MAE = 0.129°–0.233°`** (`RMSE = 0.155°–0.281°`, `bias = -0.02°` to `+0.22°`), confirming a persistent 1-hour tracker-logger clock offset.
     - **`2024-01-03` (`MAE = 1.805°`):** caused by a real `~15-minute` midday fleet excursion from `+40.5°` toward **`+19.5°–21.3°`** (`12:30–12:45`, max deviation `23.0°`, consistent with a brief wind/operational stow) plus a single 5-min step at `10:30`.
5. **Real-World Fleet Anomalies Observed:**
   - **4 Stuck / Offline Rows (`1.8%` of fleet):** Channels `1.2-136`, `1.2-236`, `2.1-120`, and `2.2-269` stayed permanently at `0.0°` across all 11 days.
   - **Cold-Weather Staggered Un-Stow (`2024-01-09`, `T_min = -17.3°C`):** Over `25%` of the fleet (upper quartile) stayed at `+30°` stow until `07:55` (`85 min` after median deployment at `06:30`).
   - **Row-to-Row Spread:** Median fleet interquartile range is `0.31°`.

![PVDAQ SR_CO 11-Day Telemetry vs Tracking Models](../tracking/figures/e5_4_pvdaq_sr_co_comparison.png)

---

## 2. Full-Year (`8,760 h`) Energy Yield & Net Balance — Hypothetical `+10°` Sloped Site (Yura / Arequipa Climate)

> **Site Attribution Note:** Weather data is sourced for the **Yura / Arequipa, Peru climate** (`-16.268° S`, `-71.686° W`, `2,530 m` ASL). The **`+10.0°` West-down cross-axis slope**, `GCR = 0.40`, and `1P` 28-module tracker row are **hypothetical design assumptions** for this simulation study — they do **not** describe the terrain, equipment, or performance of any existing commercial plant.

### 2.1 Weather, Performance & Electrical Shading Models
- **Weather Dataset:** Live **PVGIS TMY** (NSRDB/ERA5 Typical Meteorological Year via `pvlib.iotools.get_pvgis_tmy`): annual GHI = `2,312.4 kWh/m²/yr`, DNI = `2,720.3 kWh/m²/yr`; solar position evaluated at hourly midpoints (`HH:30 UTC`).
- **Transposition & Ray-Traced Shading:** Hay-Davies sky diffuse (`albedo = 0.25`) + 2D cross-axis ray-traced shading ([`compute_shaded_fraction`](../tracking/target_angle.py)) on the assumed `+10.0°` slope (`W = 2.28 m`, `P_horiz = 5.70 m`, `GCR = 0.40`).
- **PV System:** 28 × 550 W 1P portrait half-cut modules (`15.4 kWp` row), Faiman cell temperature, `γ_Pmp = -0.35 %/°C`, `14%` PVWatts system losses (`0.86`).
- **Electrical Shading Sensitivity (Direct Beam Only):** Because a portrait module's bottom-edge shadow hits all three vertical cell strings simultaneously, a landscape 1/3-step model does not match `1P` portrait geometry. We therefore adopt **Half-Cut 1P Portrait** (`50%` beam loss for `0 < f_s ≤ 0.50`, `100%` for `f_s > 0.50`) as the primary electrical model and report the full four-model sensitivity range below.
- **Actuator Energy:** Annualized from live E5.2 seasonal runs (Python plant model matching Simulink to `0.0018°` RMS): average `4.854 Wh/day` = **`1.772 kWh/yr`** per `15.4 kWp` row.

### 2.2 Annual Energy Comparison (`+10.0°` Assumed Slope, `GCR = 0.40`, Half-Cut 1P Portrait Primary)

| Configuration | Effective Geometric POA `[kWh/m²/yr]` | Shaded Hours `[h/yr]` | Specific Yield — Geometric `[kWh/kWp/yr]` | Specific Yield — Half-Cut 1P Portrait `[kWh/kWp/yr]` | Row Annual AC Yield (`15.4 kWp`, Half-Cut) `[kWh/yr]` | Gain vs. Fixed Tilt (`16° N`) |
|---|---|---|---|---|---|---|
| **Fixed Tilt (`16° N` baseline)** *(best fixed tilt `18° N` = `2,065 kWh/kWp`)* | `2,478.1` | `0` | `2,063.4` | `2,063.4` | `31,776.6` | Baseline (`0.0%`) |
| **True Tracking (`±55°`, No BT)** | `2,983.2` | `1,057` | `2,458.7` | `2,364.6` | `36,414.5` | `+14.60%` |
| **Flat Backtracking on `+10°` Slope** | `2,939.6` | `667` | `2,421.8` | `2,341.4` | `36,058.2` | `+13.47%` |
| **Sloped Backtracking (`+10°`, Ours)** | `2,956.5` | **`0`** | `2,437.1` | **`2,437.1`** | **`37,530.9`** | **`+18.11%`** |

### 2.3 Sensitivity of Gain Over Flat Backtracking Across Direct-Beam Shading Models

| Direct-Beam Electrical Shading Model | Flat BT on `+10°` `[kWh/kWp/yr]` | Sloped BT (`+10°`) `[kWh/kWp/yr]` | Sloped BT Gain vs. Flat BT | Sloped BT Gain vs. Fixed Tilt (`16° N`) |
|---|---|---|---|---|
| **Proportional to shaded area** (linear lower bound) | `2,421.8` | `2,437.1` | **`+0.63%`** | `+18.11%` (invariant) |
| **Landscape 3-substring step** (`ceil(3·f_s)/3`, landscape ref.) | `2,369.0` | `2,437.1` | **`+2.87%`** | `+18.11%` (invariant) |
| **Half-Cut 1P Portrait (Primary — 550 W 1P modules)** | `2,341.4` | `2,437.1` | **`+4.09%`** | `+18.11%` (invariant) |
| **Full-Cell 1P Portrait** (upper-bound penalty) | `2,241.5` | `2,437.1` | **`+8.73%`** | `+18.11%` (invariant) |

### 2.4 Net Energy Balance & Key Takeaways
1. **Net Gain vs. Fixed Tilt (`16° N`):** Sloped backtracking produces **`+5,754.3 kWh/yr`** gross per `15.4 kWp` row. Subtracting the **`1.772 kWh/yr`** motor load gives **`+5,752.5 kWh/yr` (`+18.11%`)** net per row. Motor consumption is **`0.0047%`** of annual row production (`3,247 : 1` net energy payback).
2. **Gain vs. Flat Backtracking on `+10°` Slope (`+0.63%` to `+8.73%`, Primary `+4.09%`):** Eliminating all **`667 shaded hours/year`** avoids bypass-diode stress and adds **`+4.09%`** (`+1,472.7 kWh/yr` per `15.4 kWp` row) under the half-cut 1P portrait model (spanning `+0.63%` linear geometric to `+8.73%` full-cell portrait). These are simplified direct-beam shading models and should be interpreted as a bounded range.

![Hypothetical +10 deg Sloped Site Annual Energy Yield & Shading Sensitivity](../tracking/figures/e5_4_arequipa_energy_gain.png)
