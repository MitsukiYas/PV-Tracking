# Communication Setup & Verification — Simulink ↔ OpenPLC v4 ↔ FUXA (Task E0.3)

> **Security notice:** Modbus TCP has **no encryption or authentication**. All Docker ports in `docker-compose.yml` are explicitly bound to `127.0.0.1` (localhost only). This setup is strictly for local Software-in-the-Loop (SiL) testing.

---

## 1. Verified Tool Versions

| Component | Version | Role |
|---|---|---|
| **Windows Host** | Windows 11 Pro (Build 26300) | Runs MATLAB/Simulink, OpenPLC Editor/CLI, Python `.venv`, Docker Desktop |
| **MATLAB & Simulink** | R2026a Update 2 (`26.1`) + **Industrial Communication Toolbox** (`26.1`) + **Simscape** (`26.1`) | Plant simulation & direct Modbus TCP client |
| **OpenPLC Editor + `openplc-cli`** | v4 (`STruC++ 1.0.0`) | IEC 61131-3 ST editing, compilation, upload & headless debugging |
| **OpenPLC Runtime v4** | `ghcr.io/autonomy-logic/openplc-runtime`, fixed by digest in `docker-compose.yml` | Virtual PLC runtime + built-in Modbus TCP server (`modbus_slave` plugin) |
| **FUXA SCADA** | `frangoteam/fuxa`, fixed by digest in `scada/Dockerfile.fuxa` (`1.3.7-3126`, Docker + `modbus-serial 8.0.19`) | SCADA HMI, alarms, trends, operator commands |
| **Docker / Compose** | Docker `29.10.1` / Compose `v5.8.1` | Container orchestration for OpenPLC + FUXA |
| **Python `.venv`** | Python `3.12.1` (`pvlib 0.16.1`, `pymodbus 3.16.3`, `pytest 9.2.0`) | Tracking algorithm, energy analysis, automated Modbus tests |

---

## 2. Architecture & Port Map

```text
┌───────────────────────────┐   Modbus TCP (127.0.0.1:502)   ┌───────────────────────────┐
│  MATLAB / Simulink R2026a │ <────────────────────────────> │  OpenPLC Runtime v4       │
│  (Windows Host)           │                                │  (Docker: openplc)        │
│  Industrial Comm Toolbox  │                                │  - 502/tcp  Modbus Server │
└───────────────────────────┘                                │  - 8443/tcp HTTPS API     │
                                                             └─────────────┬─────────────┘
┌───────────────────────────┐   HTTPS (127.0.0.1:8443)                     │ Modbus TCP
│  OpenPLC Editor / CLI     │ ─────────────────────────────────────────────┤ (openplc:502
│  (Windows Host)           │                                              │  inside Docker)
└───────────────────────────┘                                              ▼
                                                             ┌───────────────────────────┐
                                                             │  FUXA SCADA               │
                                                             │  (Docker: fuxa)           │
                                                             │  - Web UI: 127.0.0.1:8081 │
                                                             └───────────────────────────┘
```

### Windows-Specific Port Note
* Windows 11 Hyper-V frequently reserves TCP port `1881` in its dynamic excluded port range (`bind: forbidden by access permissions`).
* Therefore, `docker-compose.yml` maps FUXA to **`http://127.0.0.1:8081`** (host `8081` → container `1881`).

---

## 3. Modbus TCP Addressing Convention (Critical!)

OpenPLC Runtime v4 allocates Modbus register blocks based on `devices/servers/modbus_tcp.json`:

| IEC 61131-3 Area | Buffer Mapping Count (`e0_comm_test`) | 0-Based Offset (`pymodbus`) | 1-Based Address (MATLAB `modbus` & FUXA) | FUXA `memaddress` |
|---|---|---|---|---|
| `%QX0.0..%QX1.7` (Coils) | `qxBits = 16` | `0..15` | `1..16` | `000000` |
| `%QW0..%QW15` (Holding Regs) | `qwCount = 16` | `0..15` | `1..16` | `400000` |
| `%MW0..%MW15` (Holding Regs) | `mwCount = 16` | `16..31` | `17..32` | `400000` |

> **Watch out for addressing differences:**
> * **`pymodbus`** uses **0-based** addresses (`%MW0` = `16`).
> * **MATLAB `modbus()`** and **FUXA** use **1-based** addresses (`%MW0` = `17`).
> * In FUXA, Coil tags require `memaddress: "000000"` (six zeros), and Holding Register tags require `memaddress: "400000"`.
> * In Phase E3.1 (`docs/variable_map.md`), we will lock in a fixed `qwCount` so `%MW` offsets never shift between uploads.

---

## 4. Minimal Test Configuration (`e0_comm_test`)

| Variable | IEC Address | Modbus (0-based / 1-based) | Writer | Purpose |
|---|---|---|---|---|
| `btn_in` | `%QX0.0` | Coil `0` / `1` | FUXA / Test | E0.2 minimal button input |
| `light_out` | `%QX0.1` | Coil `1` / `2` | OpenPLC | E0.2 minimal light output (`light_out := btn_in`) |
| `sim_in` | `%MW0` | HR `16` / `17` | Simulink | E0.3 ramp `1000 → 1500` from Simulink |
| `plc_out` | `%MW1` | HR `17` / `18` | OpenPLC | `sim_in + 100 + scada_cmd` returned to Simulink & FUXA |
| `scada_cmd` | `%MW2` | HR `18` / `19` | FUXA | Operator command/offset from SCADA |
| `cmd_to_sim` | `%MW3` | HR `19` / `20` | OpenPLC | Echo of `scada_cmd` received by Simulink |
| `plc_heartbeat` | `%MW4` | HR `20` / `21` | OpenPLC | Free-running `50 ms` scan counter (`0..29999`) |

Files created:
* PLC project: `plc/e0_comm_test/` (`pous/programs/main.st`, `devices/servers/modbus_tcp.json`)
* Simulink model & block: `model/e0_comm_test.slx`, `model/build_e0_comm_test.m`, `model/OpenPLCModbusTestBlock.m`
* FUXA project backup: `scada/e0_comm_test_project.json`

---

## 5. Verification Results & Measured Latency

All E0.2 and E0.3 checks passed on `2026-12-13`:

1. **E0.2 Minimal PLC Program (`btn_in → light_out`):**
   * `btn_in = TRUE` → `light_out = TRUE`; `btn_in = FALSE` → `light_out = FALSE`.
2. **E0.3 Full 3-Way Loop (FUXA ↔ OpenPLC ↔ Simulink):**
   * FUXA wrote `scada_cmd = 77` and `btn_in = 1` via `openplc:502`.
   * Simulink (`model/e0_comm_test.slx`, `0.2 s` step, paced `1×` real time for `5.0 s`) wrote `sim_in = 1000 → 1500` and received `cmd_to_sim = 77`, `plc_out = 1177 → 1677`, and advancing `plc_heartbeat` (`6642 → 6742`) in `5.78 s` wall time.
   * FUXA live tag read confirmed `sim_in = 1500`, `plc_out = 1677`, `scada_cmd = 77`, `cmd_to_sim = 77`, `btn_in = 1`, `light_out = 1`.
3. **Measured Round-Trip Latency (`50 ms` PLC scan, `200 ms` FUXA poll):**

| Path | Trials | Mean | P95 / Max | Requirement (`REQ-17`) | Status |
|---|---|---|---|---|---|
| MATLAB `modbus` write + read (raw TCP) | 20 | `35.4 ms` | `71.0 ms` / `96.2 ms` | `≤ 500 ms` | **PASS** |
| MATLAB → OpenPLC scan → MATLAB echo | 1 | `108.3 ms` | — | `≤ 500 ms` | **PASS** |
| FUXA (`setTagValue`) → OpenPLC → Plant read | 10 | `49.3 ms` | max `51.7 ms` | `≤ 500 ms` | **PASS** |
| Plant write → OpenPLC → FUXA (`getTagValue`) | 10 | `197.5 ms` | max `211.6 ms` | `≤ 500 ms` | **PASS** |

---

## 6. Quick Start-Up Procedure

```powershell
# 1. Build (first time) and start OpenPLC Runtime v4 + FUXA SCADA (modbus-serial baked in via scada/Dockerfile.fuxa)
docker compose up -d --build

# 2. (First time only on a fresh volume) Bootstrap OpenPLC admin user
#    - OpenPLC Runtime REST API: https://127.0.0.1:8443  (user: openplc / pass: openplc)
#    - FUXA Web UI:              http://127.0.0.1:8081  (Modbus TCP plugin pre-installed)

# 3. Compile & upload PLC program via openplc-cli (re-run if OpenPLC container was recreated)
& "$env:LOCALAPPDATA\Programs\openplc-cli\openplc-cli.cmd" upload .\plc\e0_comm_test `
    --host 127.0.0.1 --target "OpenPLC Runtime v4" --credentials openplc:openplc -y

# 4. Run Simulink test model in MATLAB
#    >> addpath('model'); sim('e0_comm_test');
```
