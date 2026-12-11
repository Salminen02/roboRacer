"""Mielivaltainen suljettu rata: CSV-keskiviiva -> kaarenpituudella parametroitu splini.

Kaikki radan käyttäjät lukevat radan tämän moduulin kautta, jotta geometria on sama:
  - MPC-solveri (src/robot/controller/acados.py): splini leivotaan generoituun C-koodiin
  - C++ (src/track.hpp): splinin kertoimet generoituun headeriin (export_header)
  - Gazebo-maailma (gazebo/make_world.py): reunaviivat ja seinät

Syöte: CSV, rivi = keskiviivan piste (kuten F1TENTH- ja TUM-työkaluissa):
    x_m, y_m, w_tr_right_m, w_tr_left_m
  - x, y [m]: keskiviiva kulkusuunnassa (suljettu: viimeistä pistettä EI toisteta alussa;
    jos toistetaan, duplikaatti poistetaan)
  - w_tr_right / w_tr_left [m]: radan reunan etäisyys keskiviivasta oikealle / vasemmalle
    (kulkusuuntaan katsottuna); radan leveys = summa
  - '#'-alkuiset rivit ovat kommentteja; pisteväli saa olla epätasainen
  - Direktiivi '# tracklib: frame=map': säilytä koordinaatit (ei normalisointia, kohta 3).
    Kartasta irrotetulle radalle (trackextract.py): rata ja SLAM-kartta samassa kehyksessä.

Sovitus (fit_track):
  1. Periodinen splini pisteiden läpi jännevälin parametrilla (smoothing > 0: tasoittava,
     kohinaiselle datalle kuten SLAM-kartasta irrotetulle keskiviivalle).
  2. Uudelleenparametrointi kaarenpituudella: tasavälit solmut (~segment_length) ja uusi
     interpoloiva periodinen kuutiosplini niiden läpi. Tällöin |dr/ds| ≈ 1, eli MPC:n
     etenemismuuttuja s on metrejä (ennen: kulma 0..2π ja jänneväliparametri).
  3. Normalisointi (oletus): s = 0 origossa ja tangentti +x-suuntaan. Auto lähtee origosta
     (oma simulaatio, Gazebo). frame=map: ei normalisointia (s = 0 on ensimmäinen piste).
  4. Leveydet interpoloidaan samoihin solmuihin (periodinen kuutiosplini).

Tulos Track: yksi kuutiosplini neljällä sarakkeella [x, y, w_left, w_right] s:n funktiona.
"""

from __future__ import annotations

import csv
import hashlib
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.interpolate import BSpline, CubicSpline, splev, splprep

# Auton mitat geometrian tarkistukseen. Huom: kopio CarModelista (car_model.hpp: wheelbase,
# maxSteer); pidä samana.
WHEELBASE = 0.30
MAX_STEERING = 0.65
# Seinät radan reunasta (track_walls.hpp: walls::wallOffset, thickness); pidä samana.
WALL_OFFSET = 0.3
WALL_THICKNESS = 0.10

# [m] sisäseinän pinnan pienin sallittu kaarresäde (random22: 0.14 m kohdassa s ≈ 28 m).
MIN_INNER_WALL_RADIUS = 0.05

DEFAULT_SEGMENT_LENGTH = 0.5  # [m] solmuväli; tarkka kaarrekuvaus, ~110 palaa / 55 m


@dataclass
class Track:
    name: str
    length: float           # [m] keskiviivan pituus
    spline: CubicSpline     # s [m] -> [x, y, w_left, w_right], periodinen, solmut tasavälein
    source_hash: str        # syötetiedoston sisällön tiiviste (generoinnin tunnistukseen)

    @property
    def knots(self) -> np.ndarray:
        return self.spline.x

    def position(self, s, derivative=0):
        return self.spline(np.mod(s, self.length), derivative)[..., 0:2]

    def width_left(self, s):
        return self.spline(np.mod(s, self.length))[..., 2]

    def width_right(self, s):
        return self.spline(np.mod(s, self.length))[..., 3]

    def normal_left(self, s):
        """Yksikkönormaali vasemmalle (tangentti käännettynä +90°)."""
        t = self.position(s, 1)
        t = t / np.linalg.norm(t, axis=-1, keepdims=True)
        return np.stack((-t[..., 1], t[..., 0]), axis=-1)

    def boundary(self, s, side, offset=0.0):
        """Reunaviiva: side = +1 vasen, -1 oikea; offset [m] reunasta ulospäin."""
        width = self.width_left(s) if side > 0 else self.width_right(s)
        return self.position(s) + side * (width + offset)[..., None] * self.normal_left(s)

    def casadi_bspline_data(self):
        """CasADin ca.bspline-funktiolle: (solmut, kertoimet) neljälle sarakkeelle.

        Muunnos potenssikannasta B-splinikantaan on tarkka (sama polynomi)."""
        splines = [
            BSpline.from_power_basis(
                CubicSpline(self.knots, self.spline(self.knots)[:, k], bc_type="periodic"),
                bc_type="periodic")
            for k in range(4)
        ]
        knots = splines[0].t.tolist()
        coefficients = np.column_stack([b.c for b in splines]).T.reshape(-1, order="F")
        return knots, coefficients


def load_csv(path, directives=None):
    """Lukee CSV:n -> (points (n, 2), w_right (n,), w_left (n,)).

    directives: dict, johon kerätään '# tracklib: avain=arvo' -rivit."""
    rows = []
    with open(path, newline="", encoding="utf-8") as f:
        for row in csv.reader(f):
            if row and row[0].strip().startswith("# tracklib:") and directives is not None:
                for item in ",".join(row).split(":", 1)[1].split():
                    key, _, value = item.partition("=")
                    directives[key.strip()] = value.strip()
            if not row or row[0].strip().startswith("#"):
                continue
            rows.append([float(v) for v in row[:4]])
    data = np.asarray(rows)
    if data.ndim != 2 or data.shape[1] != 4:
        raise ValueError(f"{path}: odotettiin 4 saraketta (x, y, w_right, w_left)")
    if np.linalg.norm(data[0, :2] - data[-1, :2]) < 1e-6:
        data = data[:-1]  # suljettu silmukka annettu toistamalla ensimmäinen piste
    if len(data) < 4:
        raise ValueError(f"{path}: liian vähän pisteitä ({len(data)})")
    if np.any(data[:, 2:] <= 0.0):
        raise ValueError(f"{path}: leveyksien on oltava positiivisia")
    return data[:, :2], data[:, 2], data[:, 3]


def _arc_length_samples(curve, u_end, count):
    """Tiheä näytteistys -> (u, pisteet, kumulatiivinen kaarenpituus)."""
    u = np.linspace(0.0, u_end, count + 1)
    points = curve(u)
    s = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))))
    return u, points, s


def fit_track(points, w_right, w_left, name="track", smoothing=0.0,
              segment_length=DEFAULT_SEGMENT_LENGTH, source_hash="", normalize=True):
    """Sovittaa radan (ks. moduulin kuvaus). smoothing [m]: pisteiden kohinan keskihajonta."""
    points = np.asarray(points, dtype=float)
    n = len(points)
    closed = np.vstack((points, points[0]))
    chord = np.linalg.norm(np.diff(closed, axis=0), axis=1)
    if np.any(chord <= 1e-9):
        raise ValueError("Peräkkäiset ratapisteet eivät saa olla samoja")
    u = np.concatenate(([0.0], np.cumsum(chord)))

    # 1. Alkuperäinen käyrä jännevälin parametrilla.
    if smoothing > 0.0:
        tck, _ = splprep([closed[:, 0], closed[:, 1]], u=u, s=n * smoothing**2, per=1, k=3)
        curve = lambda uu: np.column_stack(splev(np.mod(uu, u[-1]), tck))  # noqa: E731
    else:
        curve = CubicSpline(u, closed, bc_type="periodic")

    # Syötepisteiden kaarenpituusasema leveyksien interpolointiin.
    dense_u, dense_points, dense_s = _arc_length_samples(curve, u[-1], max(20000, 50 * n))
    point_s = np.interp(u[:-1], dense_u, dense_s)
    widths = np.column_stack((w_left, w_right))

    # 2. Kaarenpituusparametrointi. Toisto: uuden splinin pituus poikkeaa hieman tiheän
    #    näytteistyksen pituudesta, joten solmut sovitetaan uudelleen (2 kierrosta riittää).
    source_u, source_s, source = dense_u, dense_s, curve
    for _ in range(3):
        length = source_s[-1]
        count = max(8, int(round(length / segment_length)))
        knots = np.linspace(0.0, length, count + 1)
        knot_points = source(np.interp(knots, source_s, source_u))
        knot_points[-1] = knot_points[0]
        xy = CubicSpline(knots, knot_points, bc_type="periodic")
        source_u, _, source_s = _arc_length_samples(xy, length, 50 * count)
        source = xy
        if abs(source_s[-1] - length) < 1e-6 * length:
            break
    length = source_s[-1]
    knots = np.linspace(0.0, length, count + 1)
    knot_points = xy(np.interp(knots, source_s, source_u))
    knot_points[-1] = knot_points[0]

    # 3. Normalisointi: alku origoon, tangentti +x (frame=map: ei).
    if normalize:
        start_xy = CubicSpline(knots, knot_points, bc_type="periodic")
        tangent = start_xy(0.0, 1)
        angle = -np.arctan2(tangent[1], tangent[0])
        rotation = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
        knot_points = (knot_points - knot_points[0]) @ rotation.T

    # 4. Leveydet solmuihin: syötepisteiden s-asemat skaalataan lopulliseen pituuteen.
    scaled_s = point_s * length / dense_s[-1]
    knot_widths = np.column_stack([
        np.interp(knots, scaled_s, widths[:, k], period=length) for k in range(2)])
    knot_widths[-1] = knot_widths[0]

    spline = CubicSpline(knots, np.column_stack((knot_points, knot_widths)), bc_type="periodic")
    return Track(name=name, length=float(length), spline=spline, source_hash=source_hash)


def load_track(path, smoothing=None, segment_length=DEFAULT_SEGMENT_LENGTH):
    """smoothing None: CSV:n direktiivi '# tracklib: smoothing=…' tai 0."""
    path = Path(path)
    digest = hashlib.sha1(path.read_bytes()).hexdigest()[:12]
    directives = {}
    points, w_right, w_left = load_csv(path, directives)
    if smoothing is None:
        smoothing = float(directives.get("smoothing", 0.0))
    frame = directives.get("frame", "track")
    if frame not in ("track", "map"):
        raise ValueError(f"{path}: tuntematon frame={frame} (track | map)")
    return fit_track(points, w_right, w_left, name=path.stem, smoothing=smoothing,
                     segment_length=segment_length, source_hash=digest, normalize=frame == "track")


def check_track(track, samples_per_meter=20):
    """Geometrian tarkistus. Palauttaa (virheet, tiedot); virheet = lista merkkijonoja.

    Näytteistettyjä arvioita, ei takuita:
      - kaarresäde > auton pienin kääntösäde (wheelbase / tan(maxSteer))
      - sisäseinä ei mene ristiin: sisäseinän pinnan kaarresäde
        R − (w_sisä + WALL_OFFSET + paksuus/2) > MIN_INNER_WALL_RADIUS
      - kaukaiset rataosuudet eivät leikkaa toisiaan (seinät mukaan lukien)
      - kaarenpituusparametrointi: |dr/ds| ≈ 1"""
    count = max(200, int(track.length * samples_per_meter))
    s = np.linspace(0.0, track.length, count, endpoint=False)
    d1 = track.position(s, 1)
    d2 = track.position(s, 2)
    speed = np.linalg.norm(d1, axis=1)
    curvature = (d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / speed**3  # > 0: vasen kaarre
    wl, wr = track.width_left(s), track.width_right(s)
    errors = []
    max_curvature = np.max(np.abs(curvature))
    min_radius = 1.0 / max_curvature if max_curvature > 0 else np.inf
    steering_radius = WHEELBASE / np.tan(MAX_STEERING)
    if min_radius <= steering_radius:
        errors.append(f"pienin kaarresäde {min_radius:.2f} m <= auton kääntösäde {steering_radius:.2f} m")
    inner = np.where(curvature > 0, wl, wr) + WALL_OFFSET + WALL_THICKNESS / 2
    radius = 1.0 / np.maximum(np.abs(curvature), 1e-9)
    worst = np.argmin(radius - inner)
    inner_wall_radius = radius[worst] - inner[worst]
    if inner_wall_radius <= MIN_INNER_WALL_RADIUS:
        errors.append(f"sisäseinä menee ristiin kohdassa s = {s[worst]:.1f} m "
                      f"(R = {radius[worst]:.2f} m, leveys + seinä {inner[worst]:.2f} m)")
    if np.any(np.abs(speed - 1.0) > 0.01):
        errors.append(f"kaarenpituusparametrointi epätarkka: |dr/ds| {speed.min():.4f}..{speed.max():.4f}")

    points = track.position(s)
    reach = np.maximum(wl, wr) + WALL_OFFSET + WALL_THICKNESS
    separation = np.abs(s[:, None] - s[None, :])
    separation = np.minimum(separation, track.length - separation)
    distant = separation > 3.0 * (reach[:, None] + reach[None, :])
    gap = np.linalg.norm(points[:, None, :] - points[None, :, :], axis=2) - (reach[:, None] + reach[None, :])
    min_gap = np.min(gap[distant]) if np.any(distant) else np.inf
    if min_gap <= 0.0:
        errors.append(f"kaukaiset rataosuudet (seinineen) leikkaavat: väli {min_gap:.2f} m")
    info = {
        "length": track.length,
        "segments": len(track.knots) - 1,
        "min_radius": min_radius,
        "width_min": float(min(wl.min(), wr.min())),
        "width_max": float(max(wl.max(), wr.max())),
        "min_gap": min_gap,
        "min_inner_wall_radius": inner_wall_radius,
    }
    return errors, info


def export_header(track, destination):
    """C++-header (src/track.hpp lukee): pituus ja palat potenssikannassa.

    Pala i: s ∈ [start, start + segmentLength), paikallinen t = s − start,
    arvo = ((c[0] t + c[1]) t + c[2]) t + c[3]  (scipy CubicSpline.c -järjestys)."""
    c = track.spline.c  # (4, palat, 4 saraketta)
    lines = [
        "#pragma once",
        f"// Generoitu: tracklib.py export_header (rata '{track.name}', lähde {track.source_hash}).",
        "// Älä muokkaa käsin. Sisältö: src/track.hpp.",
        "",
        "namespace track_data {",
        "struct Segment {",
        "    double start;  // [m]",
        "    double x[4], y[4], widthLeft[4], widthRight[4];",
        "};",
        f'inline constexpr const char* name = "{track.name}";',
        f"inline constexpr double length = {track.length:.17g};",
        f"inline constexpr double segmentLength = {track.knots[1] - track.knots[0]:.17g};",
        "inline constexpr Segment segments[] = {",
    ]
    fmt = lambda values: ", ".join(f"{v:.17g}" for v in values)  # noqa: E731
    for i, start in enumerate(track.knots[:-1]):
        cols = [fmt(c[:, i, k]) for k in range(4)]
        lines.append(f"    {{{start:.17g}, {{{cols[0]}}}, {{{cols[1]}}}, {{{cols[2]}}}, {{{cols[3]}}}}},")
    lines += ["};", "inline constexpr int segmentCount = sizeof(segments) / sizeof(segments[0]);", "}", ""]
    Path(destination).write_text("\n".join(lines), encoding="utf-8")


def main():
    import argparse

    parser = argparse.ArgumentParser(description="Radan sovitus ja tarkistus")
    parser.add_argument("csv", type=Path)
    parser.add_argument("--export-header", type=Path, help="kirjoita C++-header (CMake)")
    parser.add_argument("--plot", action="store_true", help="piirrä rata (matplotlib)")
    args = parser.parse_args()
    track = load_track(args.csv)
    errors, info = check_track(track)
    print(f"{track.name}: pituus {info['length']:.2f} m, {info['segments']} palaa, "
          f"pienin kaarresäde {info['min_radius']:.2f} m, leveys {info['width_min']:.2f}..{info['width_max']:.2f} m, "
          f"kaukaisten osuuksien väli {info['min_gap']:.2f} m, sisäseinän pienin säde {info['min_inner_wall_radius']:.2f} m")
    for e in errors:
        print(f"VIRHE: {e}")
    if args.export_header:
        if errors:
            raise SystemExit(1)
        export_header(track, args.export_header)
    if args.plot:
        import matplotlib.pyplot as plt

        s = np.linspace(0.0, track.length, 2000)
        center = track.position(s)
        plt.figure(figsize=(8, 8))
        plt.plot(center[:, 0], center[:, 1], "b-", lw=0.8, label="keskiviiva")
        for side in (1, -1):
            b = track.boundary(s, side)
            w = track.boundary(s, side, WALL_OFFSET)
            plt.plot(b[:, 0], b[:, 1], "g-")
            plt.plot(w[:, 0], w[:, 1], color="0.5", lw=0.8)
        points, *_ = load_csv(args.csv)
        plt.plot(0, 0, "ko", label="lähtö (s = 0)")
        plt.axis("equal")
        plt.grid(True)
        plt.legend()
        plt.title(track.name)
        plt.show()
    raise SystemExit(1 if errors else 0)


if __name__ == "__main__":
    main()
