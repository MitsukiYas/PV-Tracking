# Phase E6.1 — Tracker Controller Electronics Specification (Work in Progress)

> **Status:** **Work in Progress (Architecture & Component Specification Defined — Schematic Capture & PCB Layout Pending)**  
> **Scope:** Hardware control board specification bridging the real field sensors and 24 V DC slew-drive actuator to the validated IEC 61131-3 PLC logic ([main.st](../plc/solar_tracker_plc/pous/programs/main.st)) and Modbus register contract ([variable_map.md](../docs/variable_map.md)).  
> **Disclaimer:** This document defines the electrical architecture, requirements, functional blocks, protection strategy, and candidate component ratings. **No schematic, PCB layout, or physical prototype has been built or bench-tested yet.**

---

## 1. System Boundary & Functional Architecture

In the physical tracker deployment, the **Tracker Controller Unit (TCU)** replaces the Simulink Modbus plant bridge (`%MW0..%MW8` and `%MW21`) with conditioned sensor interfaces, a protected 24 V DC H-bridge power stage, and an isolated RS-485 (Modbus RTU) / Ethernet (Modbus TCP) fieldbus uplink to the plant PLC/SCADA.

```mermaid
flowchart LR
    subgraph PWR["1. Power & Surge Protection"]
        PV["24 V DC Bus / Aux Battery\n(21–29 V DC, Fuse 20 A)"]
        PROT_P["Reverse-Polarity PFET\n+ 33 V TVS (SMDJ33A)\n+ Common-Mode Choke"]
        BUCK["24 V → 5 V Buck (2 A)\n+ 3.3 V LDO (Analog/MCU)"]
        PV --> PROT_P --> BUCK
    end

    subgraph MCU["2. Control & Diagnostics Core"]
        CPU["Industrial MCU / Local PLC\n(3.3 V, CAN/RS-485/ETH,\nHardware Watchdog)"]
    end

    subgraph SENS["3. Field Sensor Interfaces"]
        INCL["MEMS Inclinometer\n(I2C/SPI on Torque Tube\nor 4–20 mA / RS-485)"]
        WIND["Anemometer Input\n(Pulse/Freq or 4–20 mA,\nESD + RC Filter)"]
        LIM["East/West Hard Limits\n(24 V NC Fail-Safe,\nOpto-Isolated + HW Cut)"]
        CURR["Inline Current Shunt\n(3 mΩ, Bidirectional\nHigh-Side Amp → ADC)"]
    end

    subgraph DRV["4. 24 V DC Motor Drive Stage"]
        HBR["Full H-Bridge Power Stage\n(24 V, 8.5 A nom / 16 A limit,\nPWM Soft-Start 20 kHz)"]
        OC_HW["Hardware Overcurrent\nComparator (> 18 A Latch)"]
        MOT["24 V / 200 W DC Motor\n+ Self-Locking Worm Drive"]
        HBR --> MOT
        CURR --> OC_HW --> HBR
    end

    subgraph COMM["5. Isolated Fieldbus"]
        ISO["Isolated RS-485 / Modbus\n(2.5 kVrms, ±15 kV ESD,\n120 Ω Term, TVS SM712)"]
    end

    PROT_P --> HBR
    BUCK --> CPU
    INCL --> CPU
    WIND --> CPU
    LIM --> CPU
    LIM -. "Direct Hardware\nInhibit (REQ-12)" .-> HBR
    CURR --> CPU
    CPU --> HBR
    CPU <--> ISO
```

---

## 2. Electrical & Environmental Requirements (Derived from Phases E0–E5)

| ID | Category | Specification | Traceability / Origin |
|---|---|---|---|
| **EL-01** | Primary Supply | Nominal `24.0 V DC` (`21.0–29.0 V DC` operating window for 24 V LiFePO₄ / VRLA battery + MPPT charger); survives `36 V` load dump transient | `[SOURCE]` [tracker_params.m](../model/tracker_params.m) (`V_nom = 24 V`); `[ASSUMPTION]` standard self-powered solar tracker battery bus |
| **EL-02** | Motor Drive Rating | Continuous bidirectional current **`≥ 12.0 A`** (`I_nom = 8.5 A` calm/wind slew), active current limiting / foldback at **`16.0 A`** (`REQ-10` stall clamp), the power stage must withstand the short-circuit current during the `< 100 µs` that the `18 A` hardware trip takes; PWM soft-start/stop ramp `0.5 s` (`15–20 kHz`) | `[SOURCE]` [tracker_params.m](../model/tracker_params.m) (`I_nom = 8.5 A`, `I_limit = 16.0 A`) & E2.4 validation (`7.26 A` peak in the opposing wind stow) |
| **EL-03** | Current Sensing | Range `±24 A`, above the `18 A` hardware trip (mapped to `%MW2` in `0.01 A`), accuracy **`≤ ±2%` FSR**, bandwidth `≥ 500 Hz`, plus independent hardware fast-trip comparator at `18 A` (`< 100 µs`) | `[SOURCE]` `REQ-10` (`1.5 × I_nom = 12.75 A` for `2.0 s` PLC trip) + [variable_map.md](../docs/variable_map.md) |
| **EL-04** | Inclinometer Interface | Range `±90°`, resolution `≤ 0.02°`, calibrated accuracy **`≤ ±0.3°`** (`REQ-02`), sampling `≥ 20 Hz` (matching `50 ms` PLC scan); OOR open/short detection outside `±65°` (`REQ-11`) | `[SOURCE]` Pedro Yasuda PUCP Thesis Sec. 6.2 (MEMS IMU feedback) & `REQ-02` / `REQ-11` |
| **EL-05** | Anemometer Interface | Supports industrial `4–20 mA` (`0–60 m/s`, live-zero `< 3.2 mA` / `> 21.5 mA` maps to OOR `999` → fail-safe wind stow) **or** reed/Hall pulse input (`0–200 Hz`, open-collector pull-up) | `[SOURCE]` `REQ-07`, `REQ-11` (`0–60 m/s`, `99.9 m/s` OOR fail-safe stow) |
| **EL-06** | Hard Limit Switches | Dual **Normally-Closed (NC)** fail-safe `24 V` inputs (`East -60°`, `West +60°`, opto-isolated to MCU `%MW3`) **plus** direct hardware direction-inhibit gating the H-bridge enable lines independently of firmware | `[SOURCE]` `REQ-12` (broken wire opens NC loop → fails safe to `FAULT`) |
| **EL-07** | Fieldbus Isolation | Isolated **RS-485 (Modbus RTU, 9600–115200 bps)** with `≥ 2.5 kVrms` galvanic isolation, `±15 kV` IEC 61000-4-2 ESD protection, and optional Ethernet/Modbus TCP gateway header | `[SOURCE]` [variable_map.md](../docs/variable_map.md) & `REQ-13` watchdogs |
| **EL-08** | Surge & ESD Protection | Input surge per **IEC 61000-4-5** (`±1 kV` diff / `±2 kV` common-mode on 24 V & RS-485 field lines using TVS + GDT/PTC coordination) for exposed Andean desert PV arrays | `[ASSUMPTION]` High-altitude (`2,530 m` Yura/Arequipa) outdoor lightning/induced-surge environment |
| **EL-09** | Environment & Enclosure | Operating temperature **`-20°C` to `+70°C`** (ambient `-10°C..+45°C` + internal rise in desert solar load), conformal coating, **IP65 / NEMA 4X** UV-stabilized polycarbonate or powder-coated aluminum enclosure with Gore-Tex breather vent | `[SOURCE]` High-altitude Andean UV/dust + diurnal swing (`-17°C` observed in cold-site PVDAQ `SR_CO` validation) |
| **EL-10** | Quiescent Power Budget | Standby controller power **`≤ 1.5 W`** (`~60 mA @ 24 V`) so daily standby (`~36 Wh/day`) + measured SiL motor energy (`4.87 Wh/day` from E5.2) needs about `41 Wh/day`, to be supplied by a single `30 Wp` self-powered auxiliary PV panel + `12 Ah / 24 V` battery (≥ 5 days autonomy) | `[SOURCE]` E5.2 live SiL motor energy (`4.87 Wh/day`) + `[ASSUMPTION]` off-grid row controller sizing |

---

## 3. Functional Module Breakdown & Candidate Component Families

*(Values below are datasheet-class reference families for preliminary architecture sizing; exact MPNs, derating calculations, and thermal PCB copper sizing will be finalized during Schematic & PCB implementation.)*

| Module | Function | Candidate Component Family / Rating | Design Justification |
|---|---|---|---|
| **M1. Power Entry & Protection** | Fuse, reverse polarity, transient clamping, EMI filter | `20 A` slow-blow automotive blade fuse; P-MOSFET or smart ideal diode (`LM74700-Q1`); `SMDJ33A` (`3 kW` unidirectional TVS, `V_BR = 36.7 V`); `10 µH` common-mode choke | Protects against reversed battery hookup, inductive motor load-dump, and coupled desert lightning transients (`EL-01`, `EL-08`). |
| **M2. Auxiliary Power Rails** | Step down `24 V` → `5 V` (logic/opto) and `3.3 V` (MCU/ADC) | Wide-input synchronous buck `LM5164` / `TPS54360B` (`4.5–60 V` in, `5 V / 1.5 A` out) + low-noise LDO `TPS7A20` (`3.3 V / 300 mA`) for analog/MEMS supply | `60 V` input headroom survives `36–48 V` transients without regulator failure; separate `3.3 V` analog rail protects inclinometer/shunt SNR. |
| **M3. Motor H-Bridge & Gate Drive** | Bidirectional `24 V / 16 A` PWM drive with soft-start & brake | `4 × 60 V / 60 A` N-channel MOSFETs (`R_DS(on) ≤ 6 mΩ`, e.g., `BSC059N06NS` / `STL60N6F7`) + integrated full-bridge gate driver (`DRV8701` or `DRV8703-Q1` with built-in shunt amp, dead-time control, `V_DS` short protection, and sleep mode) | At `I = 16 A` stall, conduction loss per pair is `2 × 16² × 0.006 = 3.07 W` (and only `0.87 W` at `8.5 A` nominal slew), requiring no bulky heatsink on a 2 oz Cu 4-layer PCB. |
| **M4. Current Sense & Hardware OC** | Precision current feedback (`%MW2`) + fast hardware stall cutoff | `3 mΩ` 4-terminal (Kelvin) shunt, `±1%` + high-side bidirectional current sense amp (`INA240A1`, `20 V/V`, PWM rejection), powered at `3.3 V` with its zero at `1.65 V` → `0.06 V/A`: `2.61 V` at `16 A`, `2.73 V` at `18 A`, about `3.1 V` at `24 A` + window comparator (`TLV3201`) latching `DRV_EN` low at `> 18 A` | Rejects `20 kHz` PWM common-mode switching noise (`INA240`); dual-layer protection (PLC `2.0 s` `12.75 A` trip + `< 100 µs` hardware `18 A` short-circuit trip). |
| **M5. Sensor Front-Ends** | Inclinometer, anemometer, and fail-safe NC limit switches | **Inclinometer:** Dual-axis industrial MEMS (`SCL3300-D01`, `±0.1°` typ, SPI, `-40..+125°C`, mounted on torque tube) or isolated `4–20 mA` receiver (`150 Ω` precision burden + TVS + RC filter). **Anemometer:** `4–20 mA` channel (`150 Ω`, live-zero fault detect) + isolated pulse input (`PC817` / `TLP291`). **Limits:** Dual `24 V` NC inputs through `TLP291` optocouplers + hardware AND gate on directional enable signals | Guarantees `REQ-11` (live-zero detects cut wire immediately) and `REQ-12` (broken limit switch wire or tripped switch cuts directional drive even if firmware hangs). |
| **M6. MCU & Watchdog** | Local I/O acquisition, Modbus RTU slave, fail-safe timeout | `STM32G431` / `STM32F407` (`3.3 V`, 12-bit ADC, hardware timers for PWM/anemometer) + external hardware watchdog supervisor (`TPS3823`, `1.6 s` timeout forcing motor-disable safe state) | Keeps hard real-time PWM, ADC filtering, and safety interlocks deterministic while exposing the exact `%MW0..%MW37` Modbus register map to the central PLC/SCADA. |
| **M7. Isolated RS-485 Fieldbus** | Robust multi-drop tracker row networking (up to 32–128 rows) | Isolated transceiver: `ADM2587E` or `ISOW1412` (isolated supply included), or `ISO1410` with a separate isolated DC/DC for its bus side + `SM712` asymmetric RS-485 TVS (`-7 V / +12 V`) + `10 Ω` pulse-proof series resistors + jumper-selectable `120 Ω` termination | Prevents ground loops across `> 500 m` utility PV tracker rows and satisfies `EL-07` / `EL-08`. |

---

> **Corrected on 2026-12-21.** The first version used a 5 mΩ shunt with a gain of 50 (4.0 V at 16 A), which saturated a 3.3 V ADC at 13.2 A. It also asked for 25 A of surge with an 18 A trip, quoted a motor peak of 11.2 A that no test gives, and said that the `ISO1410` includes its isolated supply. The new values are hand calculations and have not been simulated.

---

## 4. Signal Mapping to Validated PLC Contract

| Physical PCB Channel | Electrical Type | Scaling / Fault Behavior | Mapped PLC Register ([variable_map.md](../docs/variable_map.md)) |
|---|---|---|---|
| Torque-tube MEMS inclinometer | SPI (`SCL3300`) / `4–20 mA` | `0.01°/LSB`; SPI CRC fail or `< 3.2 mA` → `+9999` (`OOR`) | `%MW0` (`plant_incl_cdeg`) |
| Mast anemometer | `4–20 mA` (`0–60 m/s`) or pulse | `0.1 m/s/LSB`; `< 3.2 mA` or `> 21.5 mA` → `999` (`OOR` fail-safe stow) | `%MW1` (`plant_wind_dms`) |
| High-side motor shunt (`INA240A1`) | `0–3.3 V` ADC (`±24 A` around `1.65 V`) | `12-bit` → `13 mA` per step, sent as `0.01 A` | `%MW2` (`plant_curr_ca`) |
| East / West NC limit switches | `24 V` opto-isolated NC + HW gate | Open contact → `bit0 = 1` (East) / `bit1 = 1` (West) | `%MW3` (`plant_limits_bits`) |
| H-bridge PWM & direction | `20 kHz` PWM + `DIR` + `EN` | `-1000..+1000` permille from PLC soft-ramp | `%MW21` (`plc_motor_cmd_pm`) |
| Local status LEDs & fault relay | `3 × LED` (Run/Wind/Fault) + dry contact | Mirrors `plc_state` (`%MW20`) & `plc_active_alarms` (`%MW26`) | `%MW20`, `%MW26` |

---

## 5. Planned Next Steps (Not Yet Executed — Work in Progress)

- [ ] **Schematic Capture (KiCad 8/9):** Multi-sheet hierarchical schematic (`Power`, `Motor_Drive`, `Sensors_Limits`, `MCU_Comms`) + full Electrical Rules Check (`ERC = 0`).
- [ ] **SPICE Verification (`Ngspice`):** Simulate `24 V` H-bridge switching losses, `SMDJ33A` surge clamping, `INA240` current-sense filter response, and `18 A` hardware overcurrent comparator trip.
- [ ] **4-Layer PCB Layout:** `2 oz` outer copper for `16 A` motor power polygons, Kelvin shunt routing, `≥ 3 mm` creepage/clearance across the RS-485 isolation barrier, and `DRC = 0`.
- [ ] **Manufacturing Release Package:** BOM with LCSC/DigiKey MPNs, Gerbers, drill files, CPL pick-and-place, and thermal derating calculations.
