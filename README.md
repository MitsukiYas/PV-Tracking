# Single-Axis Solar Tracker Control System for Sloped Ground (Software-in-the-Loop)

[![Validation](https://img.shields.io/badge/SiL%20Validation-21%2F21%20Automated%20%7C%208%2F8%20Faults-brightgreen)](tests/fault_tests.md)
[![PLC](https://img.shields.io/badge/PLC-OpenPLC%20v4%20(IEC%2061131--3%20ST)-blue)](docs/plc_design.md)
[![SCADA](https://img.shields.io/badge/SCADA-FUXA%20ISA--101%20%2B%20Modbus%20TCP-orange)](scada/build_fuxa_project.py)
[![Electronics E6.1](https://img.shields.io/badge/Phase%20E6.1%20Electronics-Work%20in%20Progress%20(Spec%20Defined)-yellow)](electronics/e6_1_electronics_spec.md)

> **Validation Scope:** This project is **designed and validated in live Software-in-the-Loop (SiL) simulation** (Simulink dynamic plant ↔ OpenPLC Runtime v4 ↔ FUXA SCADA over Modbus TCP). No physical tracker prototype has been constructed.  
> **Phase E6.1 Hardware Electronics Status:** **Work in Progress** — controller electrical architecture, requirements, protection blocks, and candidate component specifications are defined in [`electronics/e6_1_electronics_spec.md`](electronics/e6_1_electronics_spec.md); KiCad schematic capture and PCB layout are pending.

---

## Demo Video & Headline Results

> 🎬 **Demo Video:** *[Record & embed 2.5-min split-screen SiL demo following [`docs/video_script.md`](docs/video_script.md)]*

### The Problem
Utility-scale horizontal single-axis trackers (HSAT) installed on sloped Andean terrain (such as **Planta Solar Yura S.A., Arequipa, Peru**: `-16.268° S`, `-71.686° W`, `2,530 m` ASL, cross-axis slope **`+10.0°` West-down**, `GCR = 0.40`) suffer severe morning inter-row shading (`667 hours/year`) when controlled with conventional flat-ground backtracking. At the same time, industrial tracker PLCs must protect rows autonomously against high wind gusts (Peru **RNE Norma E.020 Art. 12**), mechanical jams, sensor failures, and SCADA outages.

### Key Verified Results (Live Closed-Loop SiL + PVGIS TMY + PVDAQ `SR_CO`)
- **Zero Inter-Row Shading on `+10°` Slope:** Slope-aware backtracking (Anderson & Mikofski, 2020) cuts direct-beam shaded hours from **`667 h/yr`** (flat backtracking) and **`1,057 h/yr`** (true tracking) to **`0 h/yr`**.
- **Annual Net Energy Gain (PVGIS TMY, Yura/Arequipa):** **`2,437.1 kWh/kWp/yr`** — **`+18.11%`** over optimal `16° N` fixed tilt (`+5,752.5 kWh/yr` net per 28-module `15.4 kWp` row) and **`+2.87%`** over flat backtracking on the same `+10°` slope. Measured SiL actuator energy is **`1.77 kWh/yr` (`0.0047%` of yield; `3,248 : 1` net energy payback)**.
- **Precision & Actuator Duty (`NT-01`–`NT-03`):** Industrial lead-step deadband (`1.20°` engage / `0.75°` lead stop) achieves **`0.63°` RMS tracking error** (`≤ 1.0°`) with **`86 starts/day`** (`≤ 120 starts/day`) and **`4.85 Wh/day`** motor consumption.
- **Safety & Autonomy (`8/8` Fault Scenarios):** `19 m/s` opposing-wind stow completes in **`100.0 s`** (`≤ 130 s`) with zero chattering across `12–15 m/s` gusts; `16 A` motor jam trips `FAULT` in **`2.09 s`**; hard limit cuts drive in **`66.9 ms`**; stopping the **FUXA SCADA container** leaves OpenPLC tracking and **autonomously stowing on wind gusts**.
- **Real Plant Benchmark (`PVDAQ SR_CO`, System 9068):** Solar tracking kernel matches real 4.7 MW Colorado utility telemetry to **`0.129°` midday MAE** (`-0.020°` bias) after diagnosing a 1-hour tracker logger clock offset, 4 stuck rows (`0°`), and an 85-minute cold-weather (`-17.3°C`) un-stow delay.

---

## System Architecture

```mermaid
flowchart LR
    PY["Python (pvlib 0.16.1)\nNREL SPA + Slope-Aware Backtracking\n1-min PLC Lookup Tables (1440 pts/day)"]
    SIM["Simulink (MATLAB R2026a)\ntracker_plant.slx & solar_tracker_sil.slx\n24V DC Motor · Worm Gear (0.40° backlash)\n28-Mod Row Inertia · Wind Torque · Fault Switches"]
    PLC["OpenPLC Runtime v4 (Docker)\nIEC 61131-3 ST (T#50ms)\n6-State Machine · Lead-Step Control\nWind Hysteresis & Critical Fault Interlocks"]
    SCADA["FUXA SCADA (Docker, ISA-101)\nOverview · Operation/Config · Trends · Alarms\n1 s Heartbeat Script · CSV Export"]
    E6["Phase E6.1 Hardware TCU\n(Work in Progress — Spec Defined)\n24V H-Bridge · Shunt · Isolated RS-485"]

    PY -- "Embedded 1-min ST Tables" --> PLC
    SIM -- "Modbus TCP (%MW0..%MW8)\nSensors, Clock, Plant HB" --> PLC
    PLC -- "Modbus TCP (%MW20..%MW26)\nMotor Cmd, State, Alarms" --> SIM
    SCADA -- "Modbus TCP (%MW10..%MW19)\nCommands, Config, SCADA HB" --> PLC
    PLC -- "Modbus TCP (%MW20..%MW36)\nTelemetry, Alarms, Reject Codes" --> SCADA
    E6 -. "Future physical replacement\nfor Simulink plant bridge" .-> PLC
```

---

## PLC State Machine & Safety Hierarchy

All safety logic resides strictly in the **PLC** (never in the SCADA). When multiple conditions occur in the same `50 ms` scan, priority is strictly enforced: **1. `FAULT` > 2. `WIND_PROTECTION` > 3. `START` > 4. `MANUAL` > 5. `TRACKING` / `NIGHT`**.

```mermaid
stateDiagram-v2
    [*] --> START : Power-up / Restart (u = 0)
    START --> FAULT : Critical fault active
    START --> WIND_PROTECTION : 2 s OK & (Wind high / Wind OOR / Manual stow)
    START --> TRACKING : 2 s OK & Daytime & Wind OK
    START --> NIGHT : 2 s OK & Night & Wind OK

    NIGHT --> FAULT : Critical fault
    NIGHT --> WIND_PROTECTION : Wind ≥ 14 m/s (3 s) | Gust ≥ 18 m/s | Wind OOR
    NIGHT --> TRACKING : Sunrise (elev ≥ 2°)
    NIGHT --> MANUAL : SCADA SET_MANUAL

    TRACKING --> FAULT : Critical fault
    TRACKING --> WIND_PROTECTION : Wind ≥ 14 m/s (3 s) | Gust ≥ 18 m/s | Wind OOR
    TRACKING --> NIGHT : Sunset (elev < 2°)
    TRACKING --> MANUAL : SCADA SET_MANUAL

    MANUAL --> FAULT : Critical fault
    MANUAL --> WIND_PROTECTION : Wind ≥ 14 m/s (3 s) | Gust ≥ 18 m/s | Wind OOR
    MANUAL --> TRACKING : SCADA SET_AUTO & Daytime
    MANUAL --> NIGHT : SCADA SET_AUTO & Night

    WIND_PROTECTION --> FAULT : Critical fault (Priority 1 override)
    WIND_PROTECTION --> TRACKING : Wind < 11 m/s for 600 s & OK & Daytime
    WIND_PROTECTION --> NIGHT : Wind < 11 m/s for 600 s & OK & Night

    FAULT --> START : All critical faults cleared & SCADA FAULT_RESET
```

---

## Modbus TCP Variable Map Summary

Full contract with scaling, ranges, and rejection codes: [`docs/variable_map.md`](docs/variable_map.md). Every register has **exactly one writer** (`qwCount = 0, mwCount = 64` → `%MW0..%MW63` map 1:1 to 0-based `0..63` / 1-based `1..64`).

| Register Block | Writer | Key Signals |
|---|---|---|
| **`%MW0` – `%MW8`** | **Simulink (Plant)** | `plant_incl_cdeg` (`0.01°`), `plant_wind_dms` (`0.1 m/s`), `plant_curr_ca` (`0.01 A`), `plant_limits_bits` (E/W), `plant_sim_time_dmin` (`0.1 min`), `plant_sim_day_sel` (`0..3`), `plant_sim_accel_x` (`1..120`), `plant_heartbeat`, `plant_slope_mode` (`0=Flat, 1=+10°`) |
| **`%MW10` – `%MW19`** | **FUXA (SCADA)** | `scada_cmd_code` (`1..8`), `scada_cmd_seq` (edge counter), `scada_manual_sp_cdeg` (`±5500`), `scada_heartbeat`, configurable thresholds (`stow_angle`, `deadband`, `wind_enter/exit/gust`, `wind_dwell_s`) |
| **`%MW20` – `%MW36`** | **OpenPLC (PLC)** | `plc_state` (`0..5`), `plc_motor_cmd_pm` (`-1000..+1000`), `plc_target_cdeg`, `plc_incl_filt_cdeg`, `plc_error_cdeg`, `plc_motor_starts`, `plc_active_alarms` (bits `0..9`), `plc_latched_faults` (bits `0..5`), `plc_unack_alarms`, `plc_last_fault_code/dmin`, `plc_cmd_ack_seq`, `plc_cmd_reject_code` (`0..6`), `plc_wind_dwell_rem_s`, `plc_mode_flags`, `plc_heartbeat`, `plc_table_target_cdeg` |

---

## Verification & Test Summary

| Validation Suite | Scope | Key Obtained Results | Report / Evidence |
|---|---|---|---|
| **E1 Solar & Backtracking** | NREL SPA vs. NOAA, `pvlib` cross-check, 2D ray-trace shading, 1-min PLC table | Zenith MAE `0.0038°`; `0.0%` shading on `+10°` slope; 1-min table max interp error `0.0055°`; **`12/12` pytest** | [`tests/test_tracking.py`](tests/test_tracking.py) · [`tracking/e1_solar_tracking.ipynb`](tracking/e1_solar_tracking.ipynb) |
| **E2 Dynamic Plant Model** | Standalone Simulink vs. hand calculations (calm slew, wind torque, opposing stow, worm hold, jam, sensor faults) | Calm slew `0.5075°/s`; wind torque `5,366.2 N·m` (`0.00%` diff); hold drift `0.286°` at `0°` (`20.83 m/s`); **`5/5` pass** | [`docs/model_validation.md`](docs/model_validation.md) |
| **E5.2 Normal SiL (`NT-01..05`)** | Full 24 h closed-loop days (flat, `+10°` Mar/Jun/Dec), `1×` vs. `5×` Simulink pacing, FUXA manual control | `RMS = 0.629°–0.684°` (`≤ 1.0°`); **`86–91 starts/day`** (`≤ 120`); `4.85 Wh/day`; `1×` vs. `5×` **`0.4875°` RMS** (`≤ 0.50°`); **`6/6` pass** | [`tests/normal_tests.md`](tests/normal_tests.md) · [`e5_normal_tests.png`](tests/figures/e5_normal_tests.png) |
| **E5.3 Fault & Safety (`FT-01..08`)** | Opposing `19 m/s` gust + `12–15 m/s` anti-chatter + `600 s` dwell, `16 A` jam, sensor faults, hard limit, real FUXA container stop, bad orders, real OpenPLC restart, dual fault | Stow `100.0 s` (`≤ 130 s`); jam trip `2.09 s`; limit cut `66.9 ms`; autonomous wind stow with FUXA stopped; Priority-1 `FAULT` overrides `WIND` in `2.33 s`; **`8/8` pass** | [`tests/fault_tests.md`](tests/fault_tests.md) · [`e5_fault_tests.png`](tests/figures/e5_fault_tests.png) |
| **E5.4 Real Plant & Energy** | PVDAQ `SR_CO` (ID `9068`, 224 rows) + PVGIS TMY 8,760 h Yura/Arequipa energy yield | `SR_CO` midday MAE **`0.129°`**; Arequipa Sloped BT **`2,437 kWh/kWp/yr`** (**`+18.11%`** vs. fixed, **`+2.87%`** vs. flat BT, motor `0.0047%`) | [`docs/real_plant_comparison.md`](docs/real_plant_comparison.md) |
| **Full Automated Regression** | `pytest -v tests/test_tracking.py tests/test_plc_live.py tests/test_scada_live.py` | **`21/21 passed`** against live OpenPLC + FUXA stack | [`tests/`](tests/) |

### Known Limitations & Engineering Simplifications
1. **Quasi-Static Aerodynamics:** The Simulink plant uses a quasi-static torsional moment coefficient (`C_m ∈ [0.035, 0.220]`) rather than aeroelastic torsional galloping / dynamic vortex-shedding CFD (structural wind-tunnel certification is out of scope).
2. **Lumped Single-Row Mechanics:** Torque-tube torsional flexibility along the 32 m row is lumped into a rigid-body inertia (`J = 420.1 kg·m²`) plus compliant worm-gear mesh (`0.40°` conservative worn-gear backlash).
3. **Simulated 1-Min Seasonal Tables:** The PLC embeds four representative seasonal lookup tables (`Mar 20`, `Jun 21`, `Sep 22`, `Dec 21`) at 1-minute resolution rather than running full floating-point NREL SPA onboard every scan; extending to a 365-day table or compact Michalsky solar algorithm is straightforward on Runtime v4.
4. **Localhost-Only Modbus Security Warning:** Standard Modbus TCP (`127.0.0.1:502`) has **no authentication or TLS encryption**. All containers in `docker-compose.yml` bind strictly to `127.0.0.1` for local SiL testing and must never be exposed directly to an untrusted network without an industrial firewall/VPN or Modbus/TLS gateway.
5. **Hardware Electronics Pending (Phase E6.1):** Physical controller schematics and PCB layout are currently Work in Progress ([`electronics/e6_1_electronics_spec.md`](electronics/e6_1_electronics_spec.md)).

---

## Installation & Start-Up Guide

### Verified Tool Versions
- **OS:** Windows 11 (x64) with Docker Desktop `29.10.1` (Compose `v5.8.1`)
- **MATLAB / Simulink:** MATLAB `R2026a` (`26.1`) + Simulink + Industrial Communication Toolbox (`26.1`)
- **Virtual PLC:** OpenPLC Editor v4 + `openplc-cli` (Windows host) + `ghcr.io/autonomy-logic/openplc-runtime:latest` (Docker)
- **SCADA:** FUXA `V.1.3.6-3126` with `modbus-serial@8.0.19` baked via [`scada/Dockerfile.fuxa`](scada/Dockerfile.fuxa)
- **Python:** Python `3.12.1` (`pvlib 0.16.1`, `pymodbus 3.16.3`, `pytest 9.2.0`, `numpy`, `scipy`, `pandas`, `matplotlib`, `requests`)

### Step-by-Step Launch
```powershell
# 1. Create Python virtual environment & install dependencies
python -m venv .venv
.\.venv\Scripts\pip install -r requirements.txt

# 2. Build & start OpenPLC Runtime v4 (127.0.0.1:502, :8443) and FUXA SCADA (127.0.0.1:8081)
docker compose up -d --build
docker compose ps

# 3. Compile & upload the IEC 61131-3 Structured Text PLC program to OpenPLC Runtime v4
& "$env:LOCALAPPDATA\Programs\openplc-cli\openplc-cli.cmd" upload .\plc\solar_tracker_plc `
    --host 127.0.0.1 --port 8443 --user openplc --password openplc --yes

# 4. Deploy the ISA-101 FUXA SCADA project and open http://127.0.0.1:8081
.\.venv\Scripts\python.exe -m scada.build_fuxa_project

# 5. Run the automated test suites (tracking + live PLC + live SCADA)
.\.venv\Scripts\pytest.exe -v tests/test_tracking.py tests/test_plc_live.py tests/test_scada_live.py

# 6. Run full 24h closed-loop normal & fault validation suites
.\.venv\Scripts\python.exe tests/run_e5_normal_sil.py
.\.venv\Scripts\python.exe tests/run_e5_fault_sil.py
```
To run interactive Simulink closed-loop pacing (`1×` or `5×`), open `model/solar_tracker_sil.slx` in MATLAB or execute `run('model/run_e5_nt4_pacing.m')` (details in [`docs/startup_guide.md`](docs/startup_guide.md)).

---

## Repository Structure

```text
fv-tracking/
├── README.md                              # Project overview, results & reproducible setup (E7.2)
├── docker-compose.yml                     # Local-only (127.0.0.1) OpenPLC v4 + FUXA stack
├── docs/
│   ├── requirements.md                    # 18 VDI 2221 verifiable requirements (REQ-01..REQ-18)
│   ├── decision_log.md                    # Architectural & engineering trade-off log
│   ├── communication.md                   # E0.3 Modbus TCP latency benchmarks
│   ├── model_validation.md                # E2.4 standalone plant validation vs. hand calc
│   ├── variable_map.md                    # E3.1 single-writer Modbus TCP register contract
│   ├── plc_design.md                      # E3.2–E3.4 state machine, lead-step & timers
│   ├── startup_guide.md                   # E5.1 integrated SiL launch & pacing guide
│   ├── real_plant_comparison.md           # E5.4 PVDAQ SR_CO & PVGIS Arequipa energy gain
│   ├── video_script.md                    # E7.1 demo video storyboard & recording checklist
│   └── portfolio_and_cv.md                # E7.3 Notion page copy, CV bullets & interview pitch
├── tracking/                              # E1 solar geometry, sloped backtracking & E5.4 scripts
├── model/                                 # E2 Simulink plant, params, bridge & E5.1/NT-04 scripts
├── plc/                                   # E3 OpenPLC v4 ST generator & compiled project
├── scada/                                 # E4 FUXA Dockerfile, builder, JSON & CSV exports
├── tests/                                 # Automated pytest suites + E5.2/E5.3 runners & reports
└── electronics/
    └── e6_1_electronics_spec.md           # Phase E6.1 controller electronics spec (Work in Progress)
```

---

## Licenses & Data Sources

- **Open-Source Tools:** [OpenPLC Runtime/Editor v4](https://github.com/Autonomy-Logic/openplc-runtime) (GPL-3.0 / Apache-2.0), [FUXA SCADA](https://github.com/frangoteam/FUXA) (MIT), [`pvlib-python`](https://pvlib-python.readthedocs.io/) (BSD-3-Clause), [`pymodbus`](https://github.com/pymodbus-dev/pymodbus) (BSD-3-Clause). Commercial toolchain: MATLAB/Simulink R2026a & Industrial Communication Toolbox (MathWorks academic/user license).
- **Open Datasets & Standards:**
  - **NREL / DOE PVDAQ 2023 Solar Data Prize** (`SR_CO`, System `9068`, Kersey, CO — AWS OpenEI Data Lake, CC-BY-4.0).
  - **PVGIS TMY** (European Commission JRC / NSRDB-ERA5 Typical Meteorological Year API for `-16.268°, -71.686°`).
  - Anderson, K., & Mikofski, M. (2020), *Slope-Aware Backtracking for Single-Axis Trackers*, `NREL/TP-5K00-76626` (`doi:10.2172/1660126`).
  - Peru **RNE Norma Técnica E.020 (Art. 12)** statutory minimum design wind floor (`75 km/h = 20.83 m/s`).
  - Grounded in Pedro Yasuda's PUCP undergraduate thesis (*Planta Solar Yura S.A.*, Arequipa, Peru, self-locking worm transmission & MEMS tilt feedback).
