"""
alt_sim.py - Hoehe halten und Safe Landing in der Simulation (Firmware-Kern + Physikmodell)

    cmake -S tests -B build-tests && cmake --build build-tests
    python tools/sim/alt_sim.py --out sim_ergebnisse      # alle Szenarien, Tabelle + Diagramm

Zusaetzlich zu run_sim.py: Boden, Wind, Barometer (Rauschen, Verzoegerung, Drift, Fehler durch
Propellerwind in Bodennaehe und durch Fahrtwind), Vibration und Nullpunktfehler am Beschleunigungssensor.
Alle Stoergroessen sind SCHAETZUNGEN und muessen mit echten Logs abgeglichen werden.
"""
from __future__ import annotations

import argparse
import ctypes as C
import math
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np
import pandas as pd

import quad_model as qm
import run_sim as rs

HZ = 1000
SUB = 2
OFF, HOLD, LAND, LAND_LEVEL, LAND_BLIND, RESUME = range(6)
HOLD_CH, LAND_CH = 8, 9                       # Kanaele (1..16) in der Simulation


def frame_v51(hover_cmd: float = 0.395) -> qm.DroneParams:
    """Frame v5.1: Motorabstand 156 x 104 mm (laengs/quer angenommen), Masse so gewaehlt, dass das
    Schwebegas zum Log vom 26.12.2026 passt (36 % Gas = Motorbefehl 0.395)."""
    p = qm.DroneParams(motor_dx=0.156 / 2, motor_dy=0.104 / 2)
    m = 4 * p.k_T * (hover_cmd * p.omega_max) ** 2 / qm.G
    return replace(p, m_rest=p.m_rest + m - p.mass, J=None)


@dataclass
class Baro:
    rate_hz: float = 16.0
    noise_m: float = 0.10
    delay_s: float = 0.04
    drift_mps: float = 0.01                   # Temperatur, Wetter
    # Propellerwind am Boden: Druck hoeher -> Hoehe zu klein. GEMESSEN in den Logs 25-29 vom 26.12.2026:
    # am Boden mit 25 % Gas -10 m, beim Aufsetzen Spruenge bis -12 m, ab etwa 0.5 m Hoehe weg.
    ground_err_m: float = 12.0
    ground_len_m: float = 0.20                # Hoehe, in der der Fehler auf 37 % gefallen ist (geschaetzt)
    wind_err: float = 0.010                   # m pro (m/s)^2 Fahrtwind


@dataclass
class Pilot:
    """Zeitplan: Listen (t, Wert). Bis t_auto haelt der Pilot die Hoehe selbst (kennt sie genau)."""
    alt: float = 5.0
    t_auto: float = 14.0
    hold: list = field(default_factory=list)  # (t, 0/1)
    land: list = field(default_factory=list)
    stick_after: list = field(default_factory=list)   # (t, Gasstick absolut oder None = unveraendert)
    roll: list = field(default_factory=list)  # (t, Stick -1..1)
    arm_off: float | None = None
    rc_lost: float | None = None


def at(sched, t, default):
    v = default
    for ts, x in sched:
        if t >= ts:
            v = x
    return v


def fly(fc: rs.FC, p: qm.DroneParams, pilot: Pilot, seconds: float, baro: Baro | None = Baro(),
        wind=None, ground_after: tuple | None = None, baro_fail: float | None = None,
        acc_bias_g=0.03, acc_noise_g=0.15, voltage=None, settings=None, seed=1):
    """wind(t) -> Vektor m/s; ground_after = (t, z): Gelaende aendert sich; voltage(t) -> Faktor auf omega_max"""
    lib = fc.lib
    lib.fc_baro.argtypes = [C.c_float]
    lib.fc_alt.argtypes = [C.c_float * 8]
    base = {"hold_ch": HOLD_CH, "land_ch": LAND_CH, "alt_p": 1.0, "alt_vel_p": 0.06, "alt_vel_i": 0.04,
            "alt_climb": 1.0, "land_speed": 0.5, "land_speed_high": 1.5, "land_tilt": 15}
    lib.fc_init()
    for k, v in {**base, **(settings or {})}.items():
        fc.set(k, v)
    fc.reset()
    rng = np.random.default_rng(seed + 100)
    sim = qm.QuadSim(p, dt_phys=1 / (HZ * SUB), seed=seed)
    sim.ground = True
    idle, hover = 0.055, sim.hover_command()
    thr_hover = (hover - idle) / (1 - idle)
    w0 = p.omega_max
    tilt_err = math.radians(1.2)              # Sensor nicht ganz waagrecht eingebaut
    hist, rows = [], []
    alt_i, drift, next_baro, stick_thr, swirl = 0.0, 0.0, 0.0, 0.0, 0.7
    ev = dict(armed_at=None, disarmed_at=None, landed_at=None, touchdown_at=None, flipped=False, z_disarm=None)
    out8 = (C.c_float * 8)()
    pilot_p = p
    for k in range(int(seconds * HZ)):
        t = k / HZ
        if voltage:
            sim.p = replace(pilot_p, omega_max=w0 * voltage(t))
        if wind is not None:
            sim.wind = np.asarray(wind(t), float)
        if ground_after and t >= ground_after[0]:
            sim.ground_z = ground_after[1]
        ch = [992] * 16
        ch[5] = 1811                          # Angle-Mode wie in der Praxis
        armed_sw = 2.5 <= t and not (pilot.arm_off is not None and t >= pilot.arm_off)
        ch[4] = 1811 if armed_sw else 172
        ch[HOLD_CH - 1] = 1811 if at(pilot.hold, t, 0) else 172
        ch[LAND_CH - 1] = 1811 if at(pilot.land, t, 0) else 172
        if t < 3.0:
            stick_thr = 0.0
        elif t < pilot.t_auto:
            goal = min(pilot.alt, (t - 3.0) * 1.0)
            err = goal - sim.pos[2]
            alt_i += err / HZ
            stick_thr = float(np.clip(thr_hover + 0.08 * err - 0.08 * sim.vel[2] + 0.02 * alt_i, 0, 0.9))
        else:
            s = at(pilot.stick_after, t, None)
            if s is not None:
                stick_thr = s
        ch[2] = rs.thr_to_crsf(stick_thr)
        ch[0] = rs.stick_to_crsf(at(pilot.roll, t, 0.0))
        rc_ok = not (pilot.rc_lost is not None and t >= pilot.rc_lost)

        if baro is not None:
            v_air = np.linalg.norm(sim.vel - sim.wind)
            z = sim.pos[2]
            drift += baro.drift_mps * rng.normal() / math.sqrt(HZ)
            thrust = float(np.mean(sim.Omega ** 2)) / (hover * w0) ** 2
            swirl += (float(rng.uniform(0.3, 1.0)) - swirl) * 0.01     # der Fehler schwankt stark (0.1 s)
            hist.append(z + drift - baro.ground_err_m * thrust * swirl * math.exp(-(max(z - sim.ground_z, 0.0) / baro.ground_len_m) ** 2)
                        - baro.wind_err * v_air ** 2)
            if t >= next_baro and not (baro_fail is not None and t >= baro_fail):
                next_baro += 1 / baro.rate_hz
                i = max(0, len(hist) - 1 - int(baro.delay_s * HZ))
                lib.fc_baro(float(hist[i] + rng.normal(0, baro.noise_m)))

        acc = sim.acc_reading()
        acc = acc + np.array([math.sin(tilt_err), 0, acc_bias_g]) + rng.normal(0, acc_noise_g, 3) * (sim.Omega.mean() > 100)
        flags, motors, sp, att, gf, ps = fc.step(sim.gyro_reading(), acc, ch, rc_ok)
        armed = bool(flags & 1)
        lib.fc_alt(out8)
        if armed and ev["armed_at"] is None:
            ev["armed_at"] = t
        if ev["armed_at"] is not None and not armed and ev["disarmed_at"] is None:
            ev["disarmed_at"], ev["z_disarm"] = t, float(sim.pos[2] - sim.ground_z)
        sim.u = motors if armed else np.zeros(4)
        if t > 5 and sim.contact and ev["touchdown_at"] is None:
            ev["touchdown_at"] = t
        if t < 5:
            sim.impact = 0.0
        for _ in range(SUB):
            sim.step()
        roll, pitch = sim.euler_deg()
        ev["flipped"] |= sim.R[2, 2] < 0.3
        if k % 10 == 0:
            rows.append((t, *sim.pos, *sim.vel, roll, pitch, stick_thr, *motors, int(armed), *out8, sim.ground_z))
    df = pd.DataFrame(rows, columns=["t", "x", "y", "z", "vx", "vy", "vz", "roll", "pitch", "stick", "m1", "m2",
                                     "m3", "m4", "armed", "mode", "valid", "h_est", "v_est", "v_sp", "thr",
                                     "hover", "bias", "ground"])
    ev["impact"] = sim.impact
    return df, ev


def gust(speed):
    """Wind mit Boeen: im Mittel speed nach vorne, dazu quer und senkrecht"""
    return lambda t: (speed * (1 + 0.5 * math.sin(1.3 * t) + 0.3 * math.sin(4.1 * t)),
                      0.4 * speed * math.sin(0.7 * t), 0.25 * speed * math.sin(1.9 * t))


SCENARIOS = {
    "Hoehe halten, windstill": (Pilot(5, hold=[(14, 1)]), 34, {}),
    "Hoehe halten, Wind 6 m/s": (Pilot(5, hold=[(14, 1)]), 34, dict(wind=gust(6))),
    "Landung aus 5 m, windstill": (Pilot(5, land=[(14, 1)]), 40, {}),
    "Landung aus 20 m, windstill": (Pilot(20, t_auto=26, land=[(26, 1)]), 75, {}),
    "Landung aus 20 m, Wind 6 m/s": (Pilot(20, t_auto=26, land=[(26, 1)]), 75, dict(wind=gust(6))),
    "Landung, Stick voll ausgeschlagen": (Pilot(8, roll=[(12.5, 1.0)], land=[(14, 1)]), 50, {}),
    "Landung nach Gas 0": (Pilot(10, stick_after=[(14, 0.0)], land=[(14.6, 1)]), 50, {}),
    "Landung, Gelaende 4 m tiefer": (Pilot(5, land=[(14, 1)]), 50, dict(ground_after=(6, -4))),
    "Landung, Barometer faellt aus": (Pilot(5, land=[(14, 1)]), 40, dict(baro_fail=17)),
}


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="sim_ergebnisse")
    out = Path(ap.parse_args().out)
    out.mkdir(parents=True, exist_ok=True)
    fc, p, rows, data = rs.FC(), frame_v51(), [], {}
    for name, (pilot, sec, kw) in SCENARIOS.items():
        df, ev = fly(fc, p, pilot, sec, **kw)
        d = df[df.t >= pilot.t_auto]
        end = ev["touchdown_at"] or sec
        e = d[d.t <= end]
        rows.append({"Szenario": name, "Hoehe min/max [m]": f"{d.z.min():.1f} / {d.z.max():.1f}",
                     "Aufsetzen nach [s]": "" if ev["touchdown_at"] is None else f"{end - pilot.t_auto:.1f}",
                     "Stoss [m/s]": f"{ev['impact']:.2f}",
                     "Motoren aus nach Aufsetzen [s]": "" if ev["disarmed_at"] is None else f"{ev['disarmed_at'] - end:.1f}",
                     "abgetrieben [m]": f"{math.hypot(e.x.iloc[-1] - e.x.iloc[0], e.y.iloc[-1] - e.y.iloc[0]):.0f}"})
        data[name] = d.assign(t=d.t - pilot.t_auto)
        print(rows[-1])
    pd.DataFrame(rows).to_csv(out / "hoehe_szenarien.csv", index=False)

    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    for n, c in (("Hoehe halten, windstill", "#2a6fbb"), ("Hoehe halten, Wind 6 m/s", "#d1782a")):
        ax[0].plot(data[n].t, data[n].z, color=c, label=n.split(", ")[1])
    for n, c in (("Landung aus 20 m, windstill", "#2a6fbb"), ("Landung aus 20 m, Wind 6 m/s", "#d1782a"),
                 ("Landung nach Gas 0", "#3a8f5c")):
        ax[1].plot(data[n].t, data[n].z, color=c, label=n.replace("Landung ", ""))
    ax[0].set(title="H\u00f6he halten", ylim=(0, 7)); ax[1].set(title="Safe Landing", ylim=(-0.5, 22))
    for a in ax:
        a.set(xlabel="Zeit nach dem Einschalten [s]", ylabel="H\u00f6he [m]"); a.grid(alpha=0.3); a.legend(frameon=False)
    fig.suptitle("Simulation, keine Flugdaten", fontsize=10)
    fig.tight_layout()
    fig.savefig(out / "hoehe_landung.png", dpi=140)


if __name__ == "__main__":
    main()
