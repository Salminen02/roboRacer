"""Vertailulinja: kierrosajaltaan optimaalinen ajolinja samalla automallilla ja rajoilla kuin MPC.

    .venv/bin/python tools/min_time_line.py [--build build] [-o line.csv]
    .venv/bin/python tools/min_time_line.py --compare ajo.csv --plot vertailu.png
        (ajo.csv: build/mpc_benchmark 30 ajo.csv normal 8)

Tarkoitus: MPC:n linjaa ei voi arvioida ilman tietoa siitä, mikä olisi mahdollista. Tämä
ratkaisee koko kierroksen kerralla (offline, IPOPT), jolloin tulos on alaraja kierrosajalle
näillä oletuksilla. MPC ei saavuta sitä täysin (5 s horisontti, 1 SQP-iteraatio / askel,
pehmeät rajat), mutta suuret erot mutkissa kertovat, missä MPC:n linja on huono.

Malli = acados.py:n car_ode (ja CarModel, car_model.hpp), samat vakiot:
  kinemaattinen polkupyörämalli taka-akselin keskipisteelle, ohjausservo 1. kertaluvun
  viiveellä (steer seuraa asetusarvoa delta, τ = 0.1 s), vierintävastus ja ilmanvastus.
  Huom: kopiot vakioista (acados.py): pidä samana.
Rajat kuten acados.py:ssä, mutta kaikki kovina (MPC:ssä osa pehmeitä):
  a ∈ [-4, 4] m/s², d_delta ∈ [-1, 1] rad/s, |delta|, |steer| ≤ 0.65 rad,
  |a_lat| = |v² tan(steer) / L| ≤ --alat (7), a² + a_lat² ≤ --total² (8.5²),
  taka-akseli käytävässä: -(w_right - margin) ≤ n ≤ w_left - margin (margin 0.15 m).
  Huom: MPC:n käytäväraja sisältää myös lag-virheen (konservatiivinen); tässä n on tarkka
  projektio keskiviivalle, kuten mpc_benchmarkin lateral_offset.

Muotoilu: tila keskiviivan kaarenpituuden s funktiona (spatiaalinen muoto, ei aika):
  tila z = [n, xi, v, delta, steer]
    n     [m]   etumerkillinen sivuetäisyys keskiviivasta (> 0 vasemmalla)
    xi    [rad] auton suunta miinus keskiviivan tangentin suunta
    v     [m/s] nopeus; delta, steer [rad] servon asetusarvo ja pyörien todellinen kulma
  ohjaus u = [a, d_delta] (paloittain vakio)
  ṡ = v cos(xi) / (1 - n κ),  dz/ds = ż / ṡ,  dt/ds = 1 / ṡ,  κ = keskiviivan kaarevuus
  Kustannus: kierrosaika Σ Δt + pieni ohjausten tasoitus (1e-3, ei vaikuta aikaan
  millisekunteja enempää). Jaksollisuus: z(L) = z(0) (lentävä kierros).
  Diskretointi: N tasaväliä, RK4 yhdellä askeleella / väli.
"""

import argparse
import csv
import sys
from pathlib import Path

import casadi as ca
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import tracklib  # noqa: E402

# --- Mallin vakiot. Huom: kopio acados.py:stä (car_ode ja rajat); pidä samana. ---
WHEELBASE = tracklib.WHEELBASE   # 0.30 m
STEER_TIME_CONSTANT = 0.1        # [s]
ROLLING_RESISTANCE = 0.45        # [m/s²], v²/(v²+0.01) pehmentää nollanopeudessa
QUADRATIC_DRAG = 0.04            # [1/m]
MAX_ACCEL, MAX_BRAKE = 4.0, -4.0  # [m/s²]
MAX_STEER_RATE = 1.0             # [rad/s] asetusarvon muutosnopeus
MAX_STEER = 0.65                 # [rad]
MIN_SPEED = 0.5                  # [m/s] vain numeriikkaa varten (ṡ > 0); lentävä kierros ei hidastu näin


def curvature(track, s):
    d1 = track.position(s, 1)
    d2 = track.position(s, 2)
    return (d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / np.linalg.norm(d1, axis=1) ** 3


def spatial_rhs(z, u, kappa):
    """dz/ds ja dt/ds. z = [n, xi, v, delta, steer], u = [a, d_delta]."""
    n, xi, v, delta, steer = z[0], z[1], z[2], z[3], z[4]
    s_dot = v * ca.cos(xi) / (1 - n * kappa)
    z_dot = ca.vertcat(
        v * ca.sin(xi),
        v * ca.tan(steer) / WHEELBASE - kappa * s_dot,
        u[0] - ROLLING_RESISTANCE * v**2 / (v**2 + 0.01) - QUADRATIC_DRAG * v**2,
        u[1],
        (delta - steer) / STEER_TIME_CONSTANT,
    )
    return z_dot / s_dot, 1 / s_dot


def solve(track, n_intervals, alat_max, total_max, margin):
    L = track.length
    h = L / n_intervals
    s_nodes = np.arange(n_intervals) * h
    # Kaarevuus solmuissa ja välien keskipisteissä (RK4 tarvitsee molemmat).
    k_nodes = curvature(track, s_nodes)
    k_mid = curvature(track, s_nodes + h / 2)
    w_left = track.width_left(s_nodes) - margin
    w_right = track.width_right(s_nodes) - margin

    opti = ca.Opti()
    Z = opti.variable(5, n_intervals)  # tila solmuissa; solmu N = solmu 0 (jaksollinen)
    U = opti.variable(2, n_intervals)
    lap_time = 0
    for k in range(n_intervals):
        z, u = Z[:, k], U[:, k]
        k0, km, k1 = k_nodes[k], k_mid[k], k_nodes[(k + 1) % n_intervals]
        # RK4 laajennettuna aikatilalla t.
        f1, t1 = spatial_rhs(z, u, k0)
        f2, t2 = spatial_rhs(z + h / 2 * f1, u, km)
        f3, t3 = spatial_rhs(z + h / 2 * f2, u, km)
        f4, t4 = spatial_rhs(z + h * f3, u, k1)
        z_next = z + h / 6 * (f1 + 2 * f2 + 2 * f3 + f4)
        lap_time += h / 6 * (t1 + 2 * t2 + 2 * t3 + t4)
        opti.subject_to(Z[:, (k + 1) % n_intervals] == z_next)

    n, v, steer = Z[0, :], Z[2, :], Z[4, :]
    a_lat = v**2 * ca.tan(steer) / WHEELBASE
    opti.subject_to(opti.bounded(-w_right.reshape(1, -1), n, w_left.reshape(1, -1)))
    opti.subject_to(opti.bounded(-MAX_STEER, Z[3:5, :], MAX_STEER))
    opti.subject_to(v >= MIN_SPEED)
    opti.subject_to(opti.bounded(-np.pi / 2 + 0.1, Z[1, :], np.pi / 2 - 0.1))
    opti.subject_to(opti.bounded(-alat_max, a_lat, alat_max))
    opti.subject_to(U[0, :]**2 + a_lat**2 <= total_max**2)
    opti.subject_to(opti.bounded(MAX_BRAKE, U[0, :], MAX_ACCEL))
    opti.subject_to(opti.bounded(-MAX_STEER_RATE, U[1, :], MAX_STEER_RATE))

    # Pieni tasoitus: ilman sitä ohjaukset voivat väreillä aktiivisten rajojen kohdalla.
    opti.minimize(lap_time + 1e-3 * h * ca.sumsqr(U[0, :] / 4) + 1e-3 * h * ca.sumsqr(U[1, :]))

    # Alkuarvaus: keskiviiva, ohjaus kaarevuuden mukaan, nopeus sivukiihtyvyysrajasta.
    steer0 = np.arctan(WHEELBASE * k_nodes)
    v0 = np.clip(np.sqrt(alat_max / np.maximum(np.abs(k_nodes), 1e-3)), 1.0, 6.0)
    opti.set_initial(Z[0, :], 0)
    opti.set_initial(Z[1, :], 0)
    opti.set_initial(Z[2, :], v0)
    opti.set_initial(Z[3, :], steer0)
    opti.set_initial(Z[4, :], steer0)
    opti.set_initial(U, 0)

    opti.solver("ipopt", {"print_time": False}, {"print_level": 0, "max_iter": 3000, "tol": 1e-8, "sb": "yes"})
    sol = opti.solve()
    Zv = sol.value(Z)
    Uv = sol.value(U)
    # Aika solmuissa: dt/ds puolisuunnikkailla (raportointiin; kierrosaika on RK4-arvo).
    n_v, xi_v, v_v = Zv[0], Zv[1], Zv[2]
    dtds = (1 - n_v * k_nodes) / (v_v * np.cos(xi_v))
    t_nodes = np.concatenate(([0.0], np.cumsum(h * 0.5 * (dtds + np.roll(dtds, -1)))))[:-1]
    xy = track.position(s_nodes) + n_v[:, None] * track.normal_left(s_nodes)
    return {
        "s": s_nodes, "t": t_nodes, "x": xy[:, 0], "y": xy[:, 1], "n": n_v, "xi": xi_v, "v": v_v,
        "steer": Zv[4], "a": Uv[0], "a_lat": v_v**2 * np.tan(Zv[4]) / WHEELBASE,
        "w_left": w_left, "w_right": w_right, "lap_time": float(sol.value(lap_time)),
    }


def load_flying_lap(path, track_length):
    """mpc_benchmarkin CSV:stä viimeinen kokonainen kierros (path_theta = projektio, m)."""
    rows = list(csv.DictReader(open(path)))
    theta = np.array([float(r["path_theta"]) for r in rows])
    lap = np.floor(theta / track_length)
    full = [k for k in np.unique(lap) if k >= 1 and (lap == k + 1).any()]
    if not full:
        raise SystemExit(f"{path}: ei kokonaista lentävää kierrosta (aja pidempään, esim. 30 s)")
    k = full[-1]
    m = lap == k
    time = np.array([float(r["time"]) for r in rows])
    get = lambda key: np.array([float(r[key]) for r in rows])[m]  # noqa: E731
    # CSV:n näyteväli on 0.1 s: maaliviivan ylityshetket interpoloidaan (muuten virhe ≤ 0.1 s).
    t_start = np.interp(k * track_length, theta, time)
    t_end = np.interp((k + 1) * track_length, theta, time)
    return {"s": theta[m] - k * track_length, "t": get("time") - t_start, "lap_time": t_end - t_start,
            "x": get("x"), "y": get("y"), "n": get("lateral_offset"), "v": get("speed"),
            "a_lat": get("lateral_acceleration")}


def plot(track, line, run, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(16, 9))
    ax_map = fig.add_subplot(1, 2, 1)
    s = np.linspace(0, track.length, 800)
    for side in (1, -1):
        e = track.boundary(s, side)
        ax_map.plot(e[:, 0], e[:, 1], "k", lw=1)
    ax_map.plot(line["x"], line["y"], "g", lw=2, label=f"optimi {line['lap_time']:.2f} s")
    if run:
        ax_map.plot(run["x"], run["y"], "r", lw=1.5, label=f"MPC {run['lap_time']:.2f} s")
    # s-merkit kartalle, jotta oikean puolen kuvaajat voi yhdistää paikkaan.
    for sm in np.arange(0, track.length, 5.0):
        p = track.position(np.array([sm]))[0]
        ax_map.annotate(f"{sm:.0f}", p, fontsize=7, color="0.4")
    ax_map.set_aspect("equal")
    ax_map.legend()
    ax_map.set_title("Ajolinja (numerot: s [m] keskiviivalla)")

    ax = [fig.add_subplot(3, 2, k) for k in (2, 4, 6)]
    ax[0].fill_between(line["s"], -line["w_right"], line["w_left"], color="0.9", label="käytävä")
    ax[0].plot(line["s"], line["n"], "g", label="optimi")
    ax[1].plot(line["s"], line["v"], "g")
    if run:
        o = np.argsort(run["s"])
        ax[0].plot(run["s"][o], run["n"][o], "r", label="MPC")
        ax[1].plot(run["s"][o], run["v"][o], "r")
        # Aikaero s:n funktiona: kasvava käyrä = MPC häviää aikaa tällä välillä.
        t_opt = np.interp(run["s"][o], line["s"], line["t"])
        ax[2].plot(run["s"][o], run["t"][o] - t_opt, "k")
    ax[0].set_ylabel("n [m] (+ vasen)")
    ax[0].legend(fontsize=8)
    ax[1].set_ylabel("v [m/s]")
    ax[2].set_ylabel("aikaero MPC − optimi [s]")
    ax[2].set_xlabel("s [m]")
    for a in ax:
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=90)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--build", type=Path, default=ROOT / "build",
                        help="build-hakemisto, jonka rata (track_path.txt) käytetään")
    parser.add_argument("--track", type=Path, help="rata (CSV); ohittaa --buildin")
    parser.add_argument("-n", "--intervals", type=int, default=400, help="diskretointivälit / kierros")
    parser.add_argument("--alat", type=float, default=7.0, help="sivukiihtyvyysraja [m/s²] (acados.py max_lateral_accel)")
    parser.add_argument("--total", type=float, default=8.5, help="pitoympyrä [m/s²] (acados.py max_total_accel)")
    parser.add_argument("--margin", type=float, default=0.15, help="marginaali reunoista [m] (controller.hpp trackMargin)")
    parser.add_argument("-o", "--output", type=Path, help="optimaalinen linja CSV:ksi")
    parser.add_argument("--compare", type=Path, help="mpc_benchmarkin CSV (vähintään 2 kierrosta)")
    parser.add_argument("--plot", type=Path, help="kuva (PNG)")
    args = parser.parse_args()

    track_path = args.track or Path((args.build / "track_path.txt").read_text().strip())
    track = tracklib.load_track(track_path)
    line = solve(track, args.intervals, args.alat, args.total, args.margin)
    usage = np.mean(np.abs(line["n"]) / np.where(line["n"] > 0, line["w_left"], line["w_right"]))
    print(f"track={track.name} length={track.length:.3f} m optimal_lap={line['lap_time']:.3f} s "
          f"max_speed={line['v'].max():.2f} m/s min_speed={line['v'].min():.2f} m/s width_usage={usage:.2f}")

    if args.output:
        keys = ["s", "t", "x", "y", "n", "xi", "v", "steer", "a", "a_lat"]
        with open(args.output, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(keys)
            w.writerows(zip(*(np.round(line[k], 5) for k in keys)))

    run = None
    if args.compare:
        run = load_flying_lap(args.compare, track.length)
        n_opt = np.interp(run["s"], line["s"], line["n"], period=track.length)
        rms = np.sqrt(np.mean((run["n"] - n_opt) ** 2))
        print(f"mpc_lap={run['lap_time']:.3f} s gap={run['lap_time'] - line['lap_time']:+.3f} s "
              f"({100 * (run['lap_time'] / line['lap_time'] - 1):+.1f} %) line_rms_diff={rms:.3f} m")
    if args.plot:
        plot(track, line, run, args.plot)


if __name__ == "__main__":
    main()
