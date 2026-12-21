"""Export FUXA SCADA DAQ trends and alarm history to CSV for Python/MATLAB analysis (Task E4.2)."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import time
import pandas as pd
import requests

FUXA_URL = "http://127.0.0.1:8081"
DEFAULT_TAGS = [
    "t_plc_incl_filt",
    "t_plc_target",
    "t_plc_table_target",
    "t_plant_wind",
    "t_plant_curr",
    "t_plc_state",
    "t_plc_motor_cmd",
    "t_plant_sim_time",
    "t_plc_active_alarms",
]


def export_daq_csv(out_dir: Path, minutes_back: float = 30, start_ms: int | None = None) -> tuple[Path, Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    end_ms = int(time.time() * 1000)
    if start_ms is None:
        start_ms = int(end_ms - minutes_back * 60 * 1000)

    # 1. Fetch DAQ historical tag readings via FUXA /api/daq
    query = {"from": start_ms, "to": end_ms, "sids": DEFAULT_TAGS}
    r = requests.get(f"{FUXA_URL}/api/daq", params={"query": json.dumps(query)}, timeout=15)
    r.raise_for_status()
    payload = r.json()

    frames = []
    if isinstance(payload, list):
        for tag_id, series in zip(DEFAULT_TAGS, payload):
            if isinstance(series, list) and series:
                df_t = pd.DataFrame(series)
                if "dt" in df_t.columns and "value" in df_t.columns:
                    df_t = df_t[["dt", "value"]].rename(columns={"value": tag_id})
                    df_t["dt"] = pd.to_datetime(df_t["dt"], unit="ms", utc=True)
                    frames.append(df_t.set_index("dt"))

    if frames:
        merged = pd.concat(frames, axis=1, sort=True).ffill()
    else:
        merged = pd.DataFrame(columns=DEFAULT_TAGS)
    daq_csv = out_dir / "scada_trends.csv"
    merged.to_csv(daq_csv)

    # 2. Fetch Alarm History via FUXA /api/alarmsHistory
    r_alm = requests.get(
        f"{FUXA_URL}/api/alarmsHistory",
        params={"start": start_ms, "end": end_ms},  # FUXA reads them directly; any other form returns the whole history
        timeout=15,
    )
    r_alm.raise_for_status()
    alm_rows = r_alm.json() if r_alm.text else []
    df_alm = pd.DataFrame(alm_rows)
    alm_csv = out_dir / "scada_alarms_history.csv"
    df_alm.to_csv(alm_csv, index=False)

    return daq_csv, alm_csv


def main() -> None:
    parser = argparse.ArgumentParser(description="Export FUXA SCADA trends & alarms to CSV")
    parser.add_argument("--minutes", type=int, default=30, help="Lookback window in minutes")
    parser.add_argument("--out", type=Path, default=Path("scada/exports"), help="Output directory")
    args = parser.parse_args()
    daq_csv, alm_csv = export_daq_csv(args.out, minutes_back=args.minutes)
    print(f"Exported trends -> {daq_csv}")
    print(f"Exported alarms -> {alm_csv}")


if __name__ == "__main__":
    main()
