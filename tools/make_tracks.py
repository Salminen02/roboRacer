"""Esimerkkiratojen generointi CSV:ksi (tracks/). Ajetaan käsin; tulokset ovat repossa.

    .venv/bin/python tools/make_tracks.py

random22  Alkuperäinen arvottu rata (ennen 2026-12-11 splineTest.py: siemen 22, 20 ohjauspistettä,
          leveys = kaksi siniaaltoa + Gaussin kavennus kulman θ = 2π u / L funktiona).
          Näytteistetään tiheästi (0.25 m), jotta tracklib-sovitus toistaa saman muodon.
hairpin   Käsin suunniteltu (ohjauspisteet): pitkä suora, hiusneula, kapea S-mutka ja laaja kaarre;
          leveydet epäsymmetriset (vasen ≠ oikea). Testaa, ettei mikään oleta symmetristä
          tai ympyrämäistä rataa.

Muoto: tracklib.py (x_m, y_m, w_tr_right_m, w_tr_left_m).
"""

from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline

OUT = Path(__file__).resolve().parents[1] / "tracks"


def write_csv(name, points, w_right, w_left, comment):
    OUT.mkdir(exist_ok=True)
    path = OUT / f"{name}.csv"
    with open(path, "w", encoding="utf-8") as f:
        for line in comment.strip().splitlines():
            f.write(f"# {line}\n")
        f.write("# x_m, y_m, w_tr_right_m, w_tr_left_m\n")
        for (x, y), wr, wl in zip(points, w_right, w_left):
            f.write(f"{x:.4f}, {y:.4f}, {wr:.4f}, {wl:.4f}\n")
    print(f"kirjoitettu {path} ({len(points)} pistettä)")


# --- random22: alkuperäinen splineTest.py-rata -----------------------------------------
SEED = 22
TRACK_HALF_WIDTH = 1.25
WIDTH_AMPLITUDE_1 = 0.18
WIDTH_AMPLITUDE_2 = 0.12
WIDTH_PHASE_2 = 0.6
WIDTH_GAUSSIAN_AMPLITUDE = -0.35
WIDTH_GAUSSIAN_CENTER = np.pi
WIDTH_GAUSSIAN_SCALE = 0.22


def legacy_half_width(theta):
    g = 2.0 * np.sin((theta - WIDTH_GAUSSIAN_CENTER) / 2.0) / WIDTH_GAUSSIAN_SCALE
    return (TRACK_HALF_WIDTH + WIDTH_AMPLITUDE_1 * np.sin(theta)
            + WIDTH_AMPLITUDE_2 * np.sin(2.0 * theta + WIDTH_PHASE_2)
            + WIDTH_GAUSSIAN_AMPLITUDE * np.exp(-(g**2)))


def legacy_spline(points):
    closed = np.vstack((points, points[0]))
    u = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(closed, axis=0), axis=1))))
    return CubicSpline(u, closed, bc_type="periodic"), u[-1]


def legacy_check(spline, length):
    """splineTest.py:n check_track (vain hyväksyntä): kaarresäde > kääntösäde,
    κ · puolileveys < 0.9 ja kaukaisten osuuksien väli > 2 · suurin puolileveys."""
    u = np.linspace(0.0, length, 1000, endpoint=False)
    points, d1, d2 = spline(u), spline(u, 1), spline(u, 2)
    speed = np.linalg.norm(d1, axis=1)
    curvature = np.abs(d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / speed**3
    if 1.0 / curvature.max() <= 0.30 / np.tan(0.65):
        return False
    if np.any(curvature * legacy_half_width(2.0 * np.pi * u / length) >= 0.9):
        return False
    max_half = TRACK_HALF_WIDTH + abs(WIDTH_AMPLITUDE_1) + abs(WIDTH_AMPLITUDE_2)
    seg = np.linalg.norm(np.roll(points, -1, axis=0) - points, axis=1)
    arc = np.concatenate(([0.0], np.cumsum(seg)))
    sep = np.abs(arc[:-1, None] - arc[None, :-1])
    sep = np.minimum(sep, arc[-1] - sep)
    dist = np.linalg.norm(points[:, None, :] - points[None, :, :], axis=2)
    far = sep > 6.0 * max_half
    return not np.any(far) or np.min(dist[far]) > 2.0 * max_half


def random22():
    # Sama arvonta kuin splineTest.py:n find_track: yritetään, kunnes legacy_check hyväksyy
    # (siemenellä 22 toinen yritys).
    rng = np.random.default_rng(SEED)
    angles = np.linspace(-np.pi / 2, 3 * np.pi / 2, 20, endpoint=False)
    for _ in range(100):
        phases = rng.uniform(0.0, 2.0 * np.pi, 3)
        amplitudes = rng.uniform(-2.0, 2.0, 3)
        radii = 7.5 + sum(a * np.cos(h * angles + p) for h, a, p in zip((2, 3, 4), amplitudes, phases))
        points = np.column_stack((radii * np.cos(angles), radii * np.sin(angles)))
        points -= points[0]
        spline, length = legacy_spline(points)
        t = spline(0.0, 1)
        r = np.arctan2(t[1], t[0])
        points = points @ np.array([[np.cos(r), -np.sin(r)], [np.sin(r), np.cos(r)]])
        spline, length = legacy_spline(points)
        if legacy_check(spline, length):
            break
    else:
        raise RuntimeError("rataa ei löytynyt")
    u = np.linspace(0.0, length, int(length / 0.25), endpoint=False)
    w = legacy_half_width(2.0 * np.pi * u / length)
    write_csv("random22", spline(u), w, w, __doc__.split("random22")[1].split("hairpin")[0])


# --- hairpin: käsin suunniteltu ---------------------------------------------------------
def hairpin():
    # Ohjauspisteet (vastapäivään); tracklib sovittaa niiden läpi periodisen splinin.
    # Pääsuora y = 0, hiusneula (R ≈ 2.2) oikeassa päässä, paluu y ≈ 4.4, S-mutka ylös,
    # laaja vasen kaarre takaisin lähtöön. Leveydet ohjauspisteittäin, epäsymmetriset.
    #        x      y    oikea  vasen
    design = [
        (0.0,   0.0,  1.20, 1.30),
        (5.0,   0.0,  1.25, 1.40),
        (10.0,  0.0,  1.20, 1.30),
        (14.0,  0.0,  1.10, 0.90),   # hiusneulaan: vasen (sisäreuna) kapenee
        (16.2,  0.6,  1.20, 0.85),
        (17.2,  2.2,  1.25, 0.80),
        (16.2,  3.8,  1.20, 0.85),
        (14.0,  4.4,  1.10, 0.90),
        (10.5,  4.4,  1.00, 1.00),
        (8.0,   5.0,  0.85, 0.95),   # S-mutka, kapea
        (6.0,   6.6,  0.75, 0.85),
        (3.5,   7.4,  0.80, 0.90),
        (0.0,   7.4,  1.00, 1.10),
        (-3.0,  6.6,  1.20, 1.00),
        (-4.6,  4.4,  1.40, 1.00),   # laaja vasen kaarre: ulkoreuna (oikea) leveä
        (-4.2,  1.8,  1.40, 1.05),
        (-2.6,  0.3,  1.30, 1.20),
    ]
    d = np.array(design)
    write_csv("hairpin", d[:, :2], d[:, 2], d[:, 3], __doc__.split("hairpin")[1].split("Muoto")[0])


if __name__ == "__main__":
    random22()
    hairpin()
