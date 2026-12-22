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
3. **Pure True Tracking Only (Scope Limitation):** Throughout all 11 days, `SR_CO` pre-positioned from `+29.8°` directly to `-60.0°` at `06:30`, tracked linearly across midday, held at `+59.7°` in the afternoon, and returned to `+29.8°` at `15:45–15:50` (logger time). **There is no backtracking:** with a low sun the rows stay within `0.11°` of the East limit, where backtracking would move them about `45°` away. Consequently, this comparison validates our **solar position and midday true-tracking kinematics**, **not** the sloped-ground backtracking algorithm.
4. **Error at midday, and a 1-hour error in the tracker clock (`09:00–13:15`):**
   - The two loggers of the plant disagree. The centre of a clear day in the pyranometer data matches local time, `UTC-7`. The tracker angles fit the sun best as `UTC-8`. Both offsets are calculated from the data.
   - **Without a correction, the error is `23.2°–24.5°` every day.**
   - Adding **`+1 hour`** to the tracker times brings all the days into agreement:
     - **10 of 11 days (`Jan 1–2, 4–11`):** midday **`MAE = 0.129°–0.233°`** (`RMSE = 0.155°–0.281°`, `bias = -0.02°` to `+0.22°`), confirming a persistent 1-hour tracker-logger clock offset.
     - **`2024-01-03` (`MAE = 1.805°`):** caused by a real `~15-minute` midday fleet excursion from `+40.5°` toward **`+19.5°–21.3°`** (`12:30–12:45`, max deviation `23.0°`, consistent with a brief wind/operational stow) plus a single 5-min step at `10:30`.
5. **Real-World Fleet Anomalies Observed:**
   - **4 Stuck / Offline Rows (`1.8%` of fleet):** Channels `1.2-136`, `1.2-236`, `2.1-120`, and `2.2-269` stayed permanently at `0.0°` across all 11 days.
   - **Cold-Weather Staggered Un-Stow (`2024-01-09`, `T_min = -17.3°C`):** Over `25%` of the fleet (upper quartile) stayed at `+30°` stow until `07:55` (`85 min` after median deployment at `06:30`).
   - **Row-to-Row Spread:** Median fleet interquartile range is `0.31°`.

![PVDAQ SR_CO 11-Day Telemetry vs Tracking Models](../tracking/figures/e5_4_pvdaq_sr_co_comparison.png)

---

## 2. Energy in a full year: hypothetical site with a 10° slope

> The weather is from Yura (Arequipa, Peru). The slope, the row spacing and the tracker are assumptions of this study. They do not describe any existing plant.

### 2.1 Method

- **Weather:** PVGIS typical meteorological year for `-16.268°, -71.686°`: radiation from `PVGIS-ERA5` and meteorology from `ERA5`, years 2005 to 2023. The file is saved in [`tracking/pvgis_tmy_yura.csv`](../tracking/pvgis_tmy_yura.csv). Annual GHI 2,312.4 kWh/m².
- **Direct light:** calculated again from the global and diffuse light of the file, which gives 2,607.1 kWh/m² per year. The reason is in [2.5](#25-an-error-in-the-direct-light-of-the-weather-file).
- **Light on the panels:** Hay-Davies model, albedo 0.25, and shade between rows calculated geometrically.
- **Panels:** 28 half-cut modules of 550 W in portrait (15.4 kWp), Faiman cell temperature, -0.35 %/°C.
- **Losses:** PVWatts v5 default values without the 3% for shading, which is calculated here: soiling 2%, mismatch 2%, wiring 2%, connections 0.5%, light-induced degradation 1.5%, nameplate 1%, availability 3%. Total 11.42%.
- **Inverter:** constant efficiency of 96%, without clipping. The results are AC.
- **Own consumption:** motor 1.78 kWh/year (mean of the 24-hour runs on the slope) plus controller 13.1 kWh/year (1.5 W all year, the budget of the electronics specification).

### 2.2 Results

| Configuration | Shaded hours per year | AC yield, loss proportional to shade (kWh/kWp) | AC yield, half-cut portrait (kWh/kWp) | Row, half-cut (kWh/year) | Gain over fixed |
|---|---|---|---|---|---|
| Fixed structure, 16° north | 0 | 1,995.3 | 1,995.3 | 30,728 | – |
| Tracking without backtracking | 732 | 2,394.6 | 2,325.7 | 35,816 | +16.56% |
| Flat backtracking on the slope | 507 | 2,348.9 | 2,292.2 | 35,299 | +14.88% |
| **Slope-aware backtracking** | 0 | 2,381.4 | 2,381.4 | 36,673 | +19.35% |

Shade is counted only with the sun over the plane of the ground. Until 2026-12-21 this report gave 667 hours for the flat formula, which included 160 with the sun still behind the hillside. The energy did not change, because the weather file has no direct light in those hours.

**Net of its own consumption**, the slope-aware tracker produces **5,930 kWh/year more per row than the fixed structure (+19.30%)**. The controller uses about 7 times more energy than the motor. Together they take 0.04% of the production.

**Left out:** reflection on the glass, light on the back of the panels, and the sky that each row hides from its neighbours. The fixed structure is assumed to have no shade between its rows, and the tracker to follow its ideal angle exactly. In the simulated days the moving row has some shade, which costs 1.2% to 1.6% of the light of a clear day with half-cut modules ([details](../tests/normal_tests.md#shade-on-the-row-as-it-really-moves)). So the gain is an estimate, not a yield study.

### 2.3 How the gain depends on the shading model

| Loss caused by shade on the direct light | Gain over flat backtracking |
|---|---|
| Proportional to the shaded area | +1.38% |
| In thirds (modules in landscape) | +3.06% |
| **Half-cut modules in portrait (the ones assumed)** | **+3.89%** |
| Full-cell modules in portrait | +7.34% |

These are simplified models of direct light only, so read them as a range. The gain over the fixed structure does not depend on them, because the slope-aware tracker has no shade.

![Annual energy and sensitivity to the shading model](../tracking/figures/e5_4_arequipa_energy_gain.png)

### 2.4 How the gain depends on the slope

10° is a steep case. In the three hilly Spanish plants described by García Salinas et al. (2025, Table 3), at most 0.8% of the tables have an East–West slope above 16% (9.1°), so gentler slopes are also given:

| Ground slope | Gain over fixed | Gain over flat backtracking | Shaded hours with flat backtracking |
|---|---|---|---|
| 0° (flat) | +20.75% | 0.00% | 0 |
| 3° (5%), down towards the West | +20.79% | +2.48% | 588 |
| 5° (9%), down towards the West | +20.66% | +2.63% | 525 |
| **10° (18%), down towards the West: the one used here** | +19.35% | +3.89% | 507 |
| 10° (18%), down towards the East | +17.41% | +2.84% | 634 |

Half-cut modules in portrait. The slope-aware version has no shaded hours in any of these cases.

### 2.5 An error in the direct light of the weather file

PVGIS states that its ERA5 radiation belongs to half past each hour. The global light of the file confirms it: on the clearest days it is symmetric between morning and afternoon only at HH:30. The direct light (DNI) of the same file fits the sun at HH:00 instead. On one clear October morning it gives 1,241 W/m² with the sun at 9.5°, when a clear sky gives about 780, and over the year it is 64% higher in the mornings than in the afternoons.

The first versions of this analysis used it as it was. The direct light is now calculated from the global and diffuse light of the file with the sun at HH:30. The result depends on this choice:

| Direct light used (kWh/m² per year) | Gain over fixed | Gain over flat backtracking |
|---|---|---|
| **Calculated from the global and diffuse light of the file (2,607)** | **+19.35%** | **+3.89%** |
| Estimated from the global light only, Erbs-Driesse model (2,348) | +16.45% | +3.12% |
| The one of the file, not consistent (2,720) | +18.11% | +4.08% |

A fair reading is **+16% to +19% over the fixed structure, and +3% to +4% over flat backtracking** with half-cut modules. The correction is checked by `test_e5_4_direct_light_agrees_with_the_sun` in [`test_tracking.py`](../tests/test_tracking.py).

**Also corrected on 2026-12-21.** Earlier versions used 14% of losses, which counted shade twice, had no inverter although the table said AC, and left out the controller. The absolute values changed; the percentages between configurations did not.
