"""Kisa-ajon animaatio (GIF) mpc_benchmarkin CSV:stä: rata, auto ja nopeuden mukaan
väritetty jälki. README:n kuva docs/race.gif:

    build/mpc_benchmark --duration 16 --progress-weight 8 --csv /tmp/race.csv
    .venv/bin/python tools/race_gif.py /tmp/race.csv docs/race.gif [--build build] [--fps 20]

CSV:n sarakkeet (mpc_benchmark): time [s], x, y [m] (taka-akseli), heading [rad], speed [m/s].
Rata luetaan buildin track_path.txt:stä (sama rata, jolla CSV ajettiin). Animaatio on
reaaliaikainen: kuva 1/fps sekunnin välein sim-aikaa. Tekstit englanniksi (README).
"""

import argparse
import sys
from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import tracklib  # noqa: E402

# Auto piirretään 2× todellista (F1TENTH ~0.5 × 0.3 m) isompana: koko radan kuvassa
# oikean kokoinen auto on vain muutaman pikselin kokoinen.
CAR_LENGTH, CAR_WIDTH = 1.00, 0.56  # [m] piirretty laatikko
REAR_OVERHANG = 0.20                # [m] laatikon takareuna taka-akselin takana


def car_polygon(x, y, heading):
    """Auton ääriviiva (taka-akseli = (x, y)) ja kärkikolmio suunnan näyttämiseksi."""
    c, s = np.cos(heading), np.sin(heading)
    nose = 0.25 * CAR_LENGTH
    local = np.array([[-REAR_OVERHANG, -CAR_WIDTH / 2], [CAR_LENGTH - REAR_OVERHANG - nose, -CAR_WIDTH / 2],
                      [CAR_LENGTH - REAR_OVERHANG, 0.0], [CAR_LENGTH - REAR_OVERHANG - nose, CAR_WIDTH / 2],
                      [-REAR_OVERHANG, CAR_WIDTH / 2]])
    return local @ np.array([[c, s], [-s, c]]) + [x, y]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("csv", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--build", type=Path, default=ROOT / "build")
    # 20 fps = 50 ms / kuva tarkasti (GIF tallentaa ajan 10 ms:n tarkkuudella; 15 fps nopeutti ~5 %)
    parser.add_argument("--fps", type=float, default=20.0)
    parser.add_argument("--dpi", type=float, default=60.0)
    args = parser.parse_args()

    d = np.genfromtxt(args.csv, delimiter=",", names=True)
    track = tracklib.load_track((args.build / "track_path.txt").read_text().strip())
    t, x, y, heading, v = d["time"], d["x"], d["y"], d["heading"], d["speed"]
    frames = np.searchsorted(t, np.arange(t[0], t[-1], 1.0 / args.fps))

    fig, ax = plt.subplots(figsize=(8, 7))
    s = np.linspace(0, track.length, 2000)
    for side in (1, -1):
        b = track.boundary(s, side)
        ax.plot(b[:, 0], b[:, 1], "k-", lw=1.5)
    ax.set_aspect("equal")
    ax.axis("off")
    norm = matplotlib.colors.Normalize(0.0, max(8.0, float(np.ceil(v.max()))))
    trail = LineCollection([], cmap="viridis", norm=norm, lw=3)
    ax.add_collection(trail)
    fig.colorbar(trail, ax=ax, shrink=0.7, label="speed [m/s]")
    car = Polygon(car_polygon(x[0], y[0], heading[0]), closed=True, fc="tab:red", ec="k", zorder=5)
    ax.add_patch(car)
    title = ax.set_title("")
    fig.tight_layout()

    def draw(k):
        i = frames[k]
        points = np.column_stack((x[: i + 1], y[: i + 1]))
        trail.set_segments(list(np.stack((points[:-1], points[1:]), axis=1)) if i > 0 else [])
        trail.set_array(v[:i])
        car.set_xy(car_polygon(x[i], y[i], heading[i]))
        title.set_text(f"MPCC racing line (own simulator)   t = {t[i]:4.1f} s   v = {v[i]:3.1f} m/s")
        return trail, car, title

    FuncAnimation(fig, draw, frames=len(frames), blit=False).save(
        args.out, writer=PillowWriter(fps=args.fps), dpi=args.dpi)
    print(f"{len(frames)} kuvaa -> {args.out} ({args.out.stat().st_size / 1e6:.1f} MB)")


if __name__ == "__main__":
    main()
