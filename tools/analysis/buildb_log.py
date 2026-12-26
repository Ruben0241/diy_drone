"""
buildb_log.py - Binaerlog der eigenen Firmware (Build B) entschluesseln

Format: siehe src/core/logrec.h (32-Byte-Datensaetze, CRC8 Polynom 0xD5).
Jeder Kopfsatz (0x5A) beginnt einen neuen Flug. Ergebnis pro Flug: ein DataFrame
mit den Spalten, die fc_analysis.load_buildb_csv erwartet, plus Metadaten.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import pandas as pd

REC = 32
TYPE_DATA, TYPE_HEADER, TYPE_PAD, TYPE_ERASED = 0xA5, 0x5A, 0x00, 0xFF
TYPE_NAV = 0xB6                                          # GPS, Kompass, Barometer (10 Hz)
DATA_STRUCT = struct.Struct("<BBI3h3h4HHHB")      # ohne CRC (31 Byte)
HEADER_STRUCT = struct.Struct("<BBIHH9BHBB")       # 23 Byte (Version 1)
NAV_STRUCT = struct.Struct("<BBI2i2h3hHBBHB")        # ohne CRC (31 Byte)
TYPE_ALT = 0xC7                                          # Hoehe halten, Safe Landing (50 Hz)
ALT_STRUCT = struct.Struct("<BBI5hHHHhB")            # ohne Reserve und CRC (25 Byte)
ALT_MODES = ("aus", "halten", "landen", "landen_ohne_baro", "landen_baro_ausgefallen", "abgebrochen")
HEADER_V2_EXTRA = struct.Struct("<3HB")             # Byte 23..29: Feedforward, Flags (Version 2)


def crc8_d5(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


_CRC_TABLE = [crc8_d5(bytes([i])) for i in range(256)]


def crc8_fast(data: bytes) -> int:
    crc = 0
    for b in data:
        crc = _CRC_TABLE[crc ^ b]
    return crc


@dataclass
class Flight:
    index: int
    header: dict
    rows: list = field(default_factory=list)
    nav_rows: list = field(default_factory=list)
    alt_rows: list = field(default_factory=list)

    def alt_dataframe(self) -> pd.DataFrame:
        """Hoehenschaetzer und Hoehenregler (50 Hz), leer ohne Barometer"""
        raw = pd.DataFrame(self.alt_rows, columns=[
            "t_us", "mode", "h_m", "v_mps", "v_soll_mps", "baro_alt_m", "acc_fehler_mps2",
            "gas", "schwebegas", "boden_s", "acc_hoch_mps2", "zustand"])
        for c, k in {"h_m": 0.01, "v_mps": 0.01, "v_soll_mps": 0.01, "baro_alt_m": 0.01, "acc_fehler_mps2": 0.001,
                     "gas": 1e-4, "schwebegas": 1e-4, "boden_s": 0.001, "acc_hoch_mps2": 0.01}.items():
            raw[c] = raw[c].astype(float) * k
        state = raw.pop("zustand").astype(int)               # ab v0.3.2, Bit 7 = Felder vorhanden
        raw.loc[state < 0x80, "acc_hoch_mps2"] = np.nan
        for bit, name in enumerate(("am_boden", "baro_uebergangen", "bodennaehe")):
            raw[name] = (state // (1 << bit)) % 2 == 1
        raw["schaetzer_ok"] = raw["mode"].astype(int) >= 0x80
        raw["mode"] = [ALT_MODES[m & 0x7F] if (m & 0x7F) < len(ALT_MODES) else str(m & 0x7F) for m in raw["mode"]]
        return raw

    def nav_dataframe(self) -> pd.DataFrame:
        """GPS, Kompass und Barometer (10 Hz), leer ohne Navigation. Winkel: 0 = Nord, im Uhrzeigersinn."""
        raw = pd.DataFrame(self.nav_rows, columns=[
            "t_us", "flags", "lat", "lon", "gps_alt_m", "baro_alt_m", "vel_n", "vel_e", "vel_d",
            "heading_deg", "sats", "h_acc_m", "home_dist_m", "home_bearing_deg"]).astype(float)
        for c, k in {"lat": 1e-7, "lon": 1e-7, "gps_alt_m": 0.1, "baro_alt_m": 0.01, "vel_n": 0.01,
                     "vel_e": 0.01, "vel_d": 0.01, "heading_deg": 0.1, "h_acc_m": 0.1,
                     "home_dist_m": 0.1, "home_bearing_deg": 2.0}.items():
            raw[c] = raw[c] * k
        flags = raw.pop("flags").astype(int)
        for bit, name in enumerate(("gps_ok", "home_ok", "mag_ok", "baro_ok")):
            raw[name] = (flags // (1 << bit)) % 2 == 1
        return raw

    def to_dataframe(self) -> pd.DataFrame:
        cols = ["t_us", "flags", "sp_roll", "sp_pitch", "sp_yaw", "gyro_roll", "gyro_pitch",
                "gyro_yaw", "m1", "m2", "m3", "m4", "throttle", "vbat", "lq"]
        df = pd.DataFrame(self.rows, columns=cols)
        for c in ("sp_roll", "sp_pitch", "sp_yaw", "gyro_roll", "gyro_pitch", "gyro_yaw"):
            df[c] = df[c] / 10.0
        df["throttle"] = df["throttle"] / 10000.0
        df["vbat"] = df["vbat"] / 1000.0
        return df[["t_us", "sp_roll", "sp_pitch", "sp_yaw", "gyro_roll", "gyro_pitch", "gyro_yaw",
                   "throttle", "m1", "m2", "m3", "m4", "flags", "vbat", "lq"]]


@dataclass
class DecodeResult:
    flights: list
    crc_errors: int
    unknown: int
    bytes_used: int


def decode(data: bytes) -> DecodeResult:
    flights: list[Flight] = []
    crc_err = unknown = 0
    current: Flight | None = None
    end = len(data) - len(data) % REC
    pos = 0
    for pos in range(0, end, REC):
        rec = data[pos:pos + REC]
        t = rec[0]
        if t == TYPE_ERASED and rec == b"\xff" * REC:
            break                                        # Ende der Daten
        if crc8_fast(rec[:31]) != rec[31]:
            crc_err += 1
            continue
        if t == TYPE_PAD:
            continue
        if t == TYPE_HEADER:
            v = HEADER_STRUCT.unpack_from(rec)
            pid = v[5:14]
            header = {
                "format_version": v[1],
                "git_hash": f"{v[2]:08x}",
                "loop_hz": v[3],
                "log_hz": v[4],
                "pid": {"roll": pid[0:3], "pitch": pid[3:6], "yaw": pid[6:9]},
                "max_rate_dps": v[14],
                "gyro_lpf_hz": v[15],
                "dterm_lpf_hz": v[16],
            }
            if v[1] >= 2:
                e = HEADER_V2_EXTRA.unpack_from(rec, 23)
                header["ff"] = {"roll": e[0], "pitch": e[1], "yaw": e[2]}
                header["iterm_relax"] = bool(e[3] & 1)
                header["tpa"] = bool(e[3] & 2)
                header["runaway_prevention"] = bool(e[3] & 4)
            current = Flight(index=len(flights) + 1, header=header)
            flights.append(current)
            continue
        if t == TYPE_DATA:
            if current is None:                          # Daten ohne Kopf (sollte nicht vorkommen)
                current = Flight(index=len(flights) + 1, header={})
                flights.append(current)
            v = DATA_STRUCT.unpack_from(rec)
            # Reihenfolge wie Flight.to_dataframe: t, flags, sp*3, gyro*3, m*4, thr, vbat, lq
            current.rows.append((v[2], v[1], *v[3:6], *v[6:9], *v[9:13], v[13], v[14], v[15]))
            continue
        if t == TYPE_NAV:
            if current is not None:
                v = NAV_STRUCT.unpack_from(rec)
                current.nav_rows.append((v[2], v[1], *v[3:]))
            continue
        if t == TYPE_ALT:
            if current is not None:
                v = ALT_STRUCT.unpack_from(rec)
                current.alt_rows.append((v[2], v[1], *v[3:]))
            continue
        unknown += 1
    return DecodeResult(flights=flights, crc_errors=crc_err, unknown=unknown, bytes_used=pos)


def write_csvs(result: DecodeResult, out_dir: str | Path, prefix: str) -> list[Path]:
    """Ein CSV pro Flug: <prefix>_B_<NN>.csv, dazu <prefix>_B_<NN>.json mit den Einstellungen."""
    import json
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    paths = []
    for f in result.flights:
        df = f.to_dataframe()
        if df.empty:
            continue
        name = f"{prefix}_B_{f.index:02d}"
        p = out / f"{name}.csv"
        df.to_csv(p, index=False)
        if f.nav_rows:                                   # eigene Datei, die Spalten des Fluglogs bleiben gleich
            f.nav_dataframe().to_csv(out / f"{name}_nav.csv", index=False)
        if f.alt_rows:
            f.alt_dataframe().to_csv(out / f"{name}_hoehe.csv", index=False)
        meta = dict(f.header)
        meta["samples"] = int(len(df))
        meta["duration_s"] = float((df.t_us.iloc[-1] - df.t_us.iloc[0]) % (1 << 32) / 1e6)
        (out / f"{name}.json").write_text(json.dumps(meta, indent=2))
        paths.append(p)
    return paths


def main() -> None:
    import argparse
    ap = argparse.ArgumentParser(description="Binaerlog (Build B) in CSV umwandeln")
    ap.add_argument("bin", help="Datei aus 'fc_cli.py dump'")
    ap.add_argument("--out", default=".")
    ap.add_argument("--prefix", default="flug")
    a = ap.parse_args()
    res = decode(Path(a.bin).read_bytes())
    paths = write_csvs(res, a.out, a.prefix)
    print(f"{len(res.flights)} Flug/Fluege, CRC-Fehler: {res.crc_errors}")
    for p in paths:
        print(" ", p)


if __name__ == "__main__":
    main()
