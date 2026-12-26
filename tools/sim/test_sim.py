"""
Tests mit der Physik-Simulation (Software-in-the-Loop). Benoetigt build-tests/libfc_core.so.

    python tools/sim/test_sim.py
"""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).parent))
import quad_model as qm   # noqa: E402
import run_sim as rs      # noqa: E402
import alt_sim as al      # noqa: E402

FC = rs.FC()
P = qm.DroneParams()


def test_model_plausible():
    s = rs.model_summary(P)
    assert 0.35 < s["masse_kg"] < 0.5
    assert 3 < s["schub_gewicht_verhaeltnis"] < 15          # typisch fuer FPV: 5-12
    assert 0.2 < s["schwebe_befehl"] < 0.5
    assert 0.01 < s["motor_tau_s"] < 0.05
    J = P.J
    assert J[2] > J[1] > J[0]                                 # Gieren > Nicken > Rollen (gestreckter Frame)


def test_hover_stable():
    df, ev = rs.fly(FC, P, seconds=6, axis=None)
    d = df[df.t_us >= 3e6]
    assert not ev["crash"] and ev["disarmed_at"] is None
    assert d.true_roll.abs().max() < 2 and d.true_pitch.abs().max() < 2


def test_roll_step_response():
    df, ev = rs.fly(FC, P, seconds=8, axis=0, amp=0.4)
    assert not ev["crash"] and ev["disarmed_at"] is None
    m = rs.analyse(df)["roll"]["step"]
    assert m["rise_time_ms"] < 60
    assert m["overshoot_pct"] < 50
    assert abs(m["steady_state_error_pct"]) < 5


def test_yaw_step_response():
    df, ev = rs.fly(FC, P, seconds=8, axis=2, amp=0.4)
    assert not ev["crash"] and ev["disarmed_at"] is None
    m = rs.analyse(df)["yaw"]["step"]
    assert m["overshoot_pct"] < 30          # ohne Rotor-Reaktionsmoment im Modell: ca. 70 %


def test_rotor_inertia_estimate():
    assert 1.5e-6 < qm.rotor_inertia() < 3e-6 and abs(qm.rotor_inertia() - P.J_rotor) / P.J_rotor < 0.3


def test_gust_rejected():
    df, ev = rs.fly(FC, P, seconds=6, axis=None, wind_gust=(4.0, 0.2, (0.05, 0, 0)))
    assert df[df.t_us >= 3.9e6].true_roll.abs().max() < 10
    assert df[df.t_us >= 5.2e6].true_roll.abs().max() < 1


def test_runaway_protection_disarms_on_wrong_gyro_sign():
    df, ev = rs.fly(FC, P, seconds=4, axis=None, settings={"gyro_sign_roll": "-1"})
    FC.set("gyro_sign_roll", "1")
    assert ev["runaway"] and ev["disarmed_at"] is not None and ev["disarmed_at"] < 2.5


# ---------- Hoehe halten, Safe Landing (alt.c) ----------

V51 = al.frame_v51()


def _wind(t):
    return (6 * (1 + 0.5 * al.math.sin(1.3 * t)), 2.4 * al.math.sin(0.7 * t), 1.5 * al.math.sin(1.9 * t))


def test_hold_altitude_in_wind():
    df, ev = al.fly(FC, V51, al.Pilot(alt=5, hold=[(14, 1)]), 26, wind=_wind)
    d = df[df.t > 14.1]
    assert set(d["mode"]) == {al.HOLD} and ev["disarmed_at"] is None
    assert (d.z - d.z.iloc[0]).abs().max() < 1.5


def test_hold_works_on_6s():
    """Mit 6S liegt das Schwebegas unter airmode_start"""
    df, ev = al.fly(FC, al.frame_v51(0.27), al.Pilot(alt=3, t_auto=10, hold=[(10, 1)]), 16)
    d = df[df.t > 10.1]
    assert set(d["mode"]) == {al.HOLD} and (d.z - d.z.iloc[0]).abs().max() < 0.8


def test_hold_baro_failure_returns_to_pilot():
    df, ev = al.fly(FC, V51, al.Pilot(alt=4, t_auto=10, hold=[(10, 1)]), 16, baro_fail=13)
    assert df["mode"].iloc[-1] == al.OFF and ev["disarmed_at"] is None and df.z.iloc[-1] > 3


def test_safe_landing_in_wind():
    df, ev = al.fly(FC, V51, al.Pilot(alt=4, t_auto=10, land=[(10, 1)]), 32, wind=_wind)
    assert ev["impact"] < 1.5 and not ev["flipped"]
    assert ev["touchdown_at"] is not None and ev["disarmed_at"] is not None and ev["z_disarm"] < 0.03


def test_safe_landing_levels_despite_full_stick():
    df, ev = al.fly(FC, V51, al.Pilot(alt=6, t_auto=10, roll=[(9.3, 1.0)], land=[(10, 1)]), 40)
    assert df[df.t > 11.5].roll.abs().max() < 5
    assert ev["impact"] < 1.5 and ev["disarmed_at"] is not None and ev["z_disarm"] < 0.03


def test_safe_landing_catches_throttle_cut():
    df, ev = al.fly(FC, V51, al.Pilot(alt=8, t_auto=11.5, stick_after=[(11.5, 0.0)], land=[(12, 1)]), 40)
    assert ev["impact"] < 1.5 and ev["disarmed_at"] is not None and ev["z_disarm"] < 0.03


def test_safe_landing_without_baro_leaves_throttle_to_pilot():
    df, ev = al.fly(FC, V51, al.Pilot(alt=4, t_auto=10, land=[(10, 1)]), 14, baro=None)
    d = df[df.t > 10.1]
    assert set(d["mode"]) == {al.LAND_LEVEL} and (d.thr - d.stick).abs().max() < 0.002


def test_safe_landing_continues_without_radio():
    df, ev = al.fly(FC, V51, al.Pilot(alt=6, t_auto=10, land=[(10, 1)], rc_lost=11), 36, wind=_wind)
    assert ev["impact"] < 1.5 and ev["disarmed_at"] is not None and ev["z_disarm"] < 0.03


def test_radio_loss_in_normal_flight_still_stops_motors():
    df, ev = al.fly(FC, V51, al.Pilot(alt=4, t_auto=10, rc_lost=11), 12)
    assert abs(ev["disarmed_at"] - 11) < 0.01


def test_abort_landing_waits_for_throttle_stick():
    """Abbruch mit Gas 0: stehen bleiben, erst beim passenden Gas uebernimmt der Pilot"""
    df, ev = al.fly(FC, V51, al.Pilot(alt=7, t_auto=10, land=[(10, 1), (12, 0)],
                                      stick_after=[(11, 0.0), (17, 0.2), (18, 0.36)]), 19.5)
    d = df[(df.t > 13) & (df.t < 18)]
    assert set(d["mode"]) == {al.RESUME} and d.z.max() - d.z.min() < 0.8
    assert df["mode"].iloc[-1] == al.OFF and df.z.iloc[-1] > 4 and ev["disarmed_at"] is None


def test_landing_switch_on_ground_never_takes_off():
    df, ev = al.fly(FC, V51, al.Pilot(t_auto=3, stick_after=[(3, 0.1)], land=[(4, 1)]), 9)
    assert df.z.max() < 0.02 and ev["disarmed_at"] is not None


def test_landing_does_not_bounce_in_prop_wash():
    """Logs 26 und 27 vom 26.12.2026: Barometer am Boden bis -12 m, v0.3.1 sprang wieder hoch."""
    for length in (0.12, 0.35):
        df, ev = al.fly(FC, V51, al.Pilot(alt=2, t_auto=9, land=[(9, 1)]), 25, baro=al.Baro(ground_len_m=length))
        z = df[df.t > ev["touchdown_at"]].z
        assert z.max() < 0.1 and ev["impact"] < 1.2
        assert ev["disarmed_at"] is not None and ev["disarmed_at"] - ev["touchdown_at"] < 6


def test_estimator_survives_takeoff_in_prop_wash():
    df, _ = al.fly(FC, V51, al.Pilot(alt=2, t_auto=9), 9)
    d = df[df.t > 5]
    assert (d.v_est - d.vz).abs().max() < 0.6 and (d.h_est - d.z).abs().max() < 0.8


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok  ", name)
