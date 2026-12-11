"""Rata ruudukkokartasta: keskiviiva ja leveydet -> radan CSV (tracklib.py).

Putki (docs/ARCHITECTURE.md -> Radat): kartoituskierros (SLAM) -> kartta -> TÄMÄ -> CSV ->
tracklib -> solveri. Kartan muoto on ROSin map_server (YAML + PGM), jota myös oma SLAM
kirjoittaa, joten slam_toolboxin kartat käyvät sellaisenaan.

    python trackextract.py kartta.yaml -o tracks/x.csv [--start x y yaw] [--wall-clearance 0.25]

Koordinaatistot:
  - Kartta: YAML:n origin = vasemman ALAkulman solun kulman paikka maailmassa [x, y, yaw]
    (yaw = 0 oletetaan). PGM:n rivi 0 on YLIN rivi (suurin y). Sisäisesti ruudukko
    käännetään niin, että grid[iy, ix]: iy kasvaa y:n mukana.
  - Tulos-CSV on kartan kehyksessä ('# tracklib: frame=map'): rata, kartta ja paikannus
    samassa koordinaatistossa. SLAM-kartan origo on auton lähtöpaikka.
  - start (x, y, yaw): auton lähtöasento; kulkusuunta = yaw. Oletus (0, 0, 0).

Algoritmi:
  1. Solut: varattu / vapaa / tuntematon (YAML:n kynnykset). Tuntematon = este.
     Pienet irralliset varatut läikät (< min_blob_area) poistetaan (SLAM-kohina).
  2. Rata = lähtösolusta 4-yhtenäinen vapaa alue.
  3. Keskiviivan seuranta etäisyysmuunnoksen (EDT) harjannetta pitkin: askel 0.1 m
     eteenpäin, sitten EDT:n maksimi normaalin suunnassa kapealta väliltä (±0.3 m,
     paraabelitarkennus). Harjanne = mediaaliakseli = seinien puoliväli. Kierros päättyy,
     kun palataan lähtöpisteeseen.
     Huom: ensimmäinen versio keskitti poikkileikkauksella edellisen askeleen normaalia
     pitkin; tiukassa mutkassa leikkaus osui käytävään viistosti ja piste hyppäsi.
  4. Leveydet: poikkileikkaus (säde vapaata pitkin esteeseen, puolitushaku solun reunaan)
     tasoitetun keskiviivan normaalia pitkin; piste siirretään leikkauksen keskelle.
  5. Leveys kumpaankin suuntaan = puolikas poikkileikkaus − wall_clearance.
     Keskiviiva on seinien puolivälissä, joten leveydet ovat symmetriset; alkuperäinen
     epäsymmetrinen rata on sama ALUE eri keskiviivalla (vertailu reunaviivoilla).

wall_clearance [m]: radan reunan etäisyys seinän pinnasta. Omassa simulaatiossa ja
Gazebossa seinän keskiviiva on WALL_OFFSET = 0.3 m reunasta ja paksuus 0.10 m, joten
pinta on 0.25 m reunasta (tracklib.py). Oikealla radalla (ei maalattuja viivoja) tämä on
turvaväli seinään.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from PIL import Image
from scipy import ndimage

FREE, OCCUPIED, UNKNOWN = 0, 1, 2


@dataclass
class OccupancyGrid:
    cells: np.ndarray       # (ny, nx) uint8: FREE / OCCUPIED / UNKNOWN; [iy, ix], iy kasvaa y:n mukana
    resolution: float       # [m / solu]
    origin: tuple           # (x, y) [m]: solun (0, 0) vasen alakulma maailmassa

    def to_cell(self, x, y):
        return (np.floor((np.asarray(y) - self.origin[1]) / self.resolution).astype(int),
                np.floor((np.asarray(x) - self.origin[0]) / self.resolution).astype(int))

    def cell_center(self, iy, ix):
        return (self.origin[0] + (ix + 0.5) * self.resolution, self.origin[1] + (iy + 0.5) * self.resolution)

    def is_free(self, x, y, mask=None):
        """mask: bool-taulukko (sama muoto); vapaa = mask[iy, ix]. Kartan ulkopuoli = este."""
        iy, ix = self.to_cell(x, y)
        inside = (iy >= 0) & (iy < self.cells.shape[0]) & (ix >= 0) & (ix < self.cells.shape[1])
        grid = (self.cells == FREE) if mask is None else mask
        out = np.zeros(np.shape(iy), dtype=bool)
        out[inside] = grid[iy[inside], ix[inside]]
        return out


# --- ROS map_server -muoto ---------------------------------------------------------------
def _parse_yaml(path):
    """Minimijäsennin map_serverin YAML:lle (avain: arvo, lista [a, b, c])."""
    data = {}
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        line = line.split("#", 1)[0].strip()
        if not line or ":" not in line:
            continue
        key, value = (part.strip() for part in line.split(":", 1))
        if value.startswith("["):
            data[key] = [float(v) for v in value.strip("[]").split(",")]
        else:
            try:
                data[key] = float(value)
            except ValueError:
                data[key] = value.strip("'\"")
    return data


def load_map(yaml_path):
    meta = _parse_yaml(yaml_path)
    image = np.asarray(Image.open(Path(yaml_path).parent / meta["image"]).convert("L"), dtype=float)
    occupancy = image / 255.0 if meta.get("negate", 0) else (255.0 - image) / 255.0
    cells = np.full(image.shape, UNKNOWN, dtype=np.uint8)
    cells[occupancy > meta.get("occupied_thresh", 0.65)] = OCCUPIED
    cells[occupancy < meta.get("free_thresh", 0.196)] = FREE
    if abs(meta["origin"][2]) > 1e-9:
        raise ValueError("kartan origin yaw ≠ 0 ei tueta")
    return OccupancyGrid(np.flipud(cells), float(meta["resolution"]), tuple(meta["origin"][:2]))


def save_map(grid, yaml_path):
    """PGM + YAML (map_server, trinary): vapaa 254, varattu 0, tuntematon 205."""
    yaml_path = Path(yaml_path)
    pgm = yaml_path.with_suffix(".pgm")
    values = np.choose(grid.cells, [254, 0, 205]).astype(np.uint8)
    Image.fromarray(np.flipud(values)).save(pgm)
    yaml_path.write_text(
        f"image: {pgm.name}\nmode: trinary\nresolution: {grid.resolution}\n"
        f"origin: [{grid.origin[0]:.4f}, {grid.origin[1]:.4f}, 0.0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n", encoding="utf-8")


# --- Irrotus -------------------------------------------------------------------------------
@dataclass
class ExtractConfig:
    step: float = 0.25             # [m] keskiviivan pisteväli (tulos-CSV)
    trace_step: float = 0.10       # [m] harjanteen seurannan askel
    recenter_window: float = 0.3   # [m] harjanteen haku normaalin suunnassa ±
    max_half_width: float = 4.0    # [m] poikkileikkauksen haun raja kumpaankin suuntaan
    wall_clearance: float = 0.25   # [m] radan reuna seinän pinnasta (ks. moduulin kuvaus)
    min_blob_area: float = 0.05    # [m²] pienemmät irralliset varatut läikät poistetaan
    smoothing: float = 0.03        # [m] tracklibin tasoitus (CSV-direktiivi): keskiviivan kohina
    width_smoothing: float = 0.5   # [m] leveyksien Gaussin tasoitus (keskihajonta s:n suunnassa)


def clean(grid, config):
    """Poistaa pienet irralliset varatut läikät (8-yhtenäiset)."""
    occupied = grid.cells == OCCUPIED
    labels, count = ndimage.label(occupied, structure=np.ones((3, 3)))
    if count == 0:
        return grid
    sizes = ndimage.sum(occupied, labels, index=np.arange(1, count + 1)) * grid.resolution**2
    small = np.isin(labels, np.flatnonzero(sizes < config.min_blob_area) + 1)
    cells = grid.cells.copy()
    cells[small] = FREE
    return OccupancyGrid(cells, grid.resolution, grid.origin)


def track_region(grid, start):
    """Lähtösolusta 4-yhtenäinen vapaa alue (bool-maski)."""
    free = grid.cells == FREE
    labels, _ = ndimage.label(free)
    iy, ix = grid.to_cell(start[0], start[1])
    if not free[iy, ix]:
        raise ValueError(f"lähtöpaikka ({start[0]:.2f}, {start[1]:.2f}) ei ole vapaalla solulla")
    return labels == labels[iy, ix]


def _free_distance(grid, region, point, direction, limit):
    """Etäisyys pisteestä suuntaan direction ensimmäiseen alueen ulkopuoliseen kohtaan.

    Askel res/4, sitten puolitushaku vapaan ja esteen välillä (tarkkuus ~1 mm solun
    reunasta). Palauttaa limit, jos estettä ei löydy."""
    res = grid.resolution
    steps = np.arange(res / 4, limit, res / 4)
    xs = point[0] + steps * direction[0]
    ys = point[1] + steps * direction[1]
    free = grid.is_free(xs, ys, region)
    blocked = np.flatnonzero(~free)
    if len(blocked) == 0:
        return limit
    hi = steps[blocked[0]]
    lo = steps[blocked[0] - 1] if blocked[0] > 0 else 0.0
    for _ in range(12):
        mid = 0.5 * (lo + hi)
        if grid.is_free(np.array([point[0] + mid * direction[0]]), np.array([point[1] + mid * direction[1]]), region)[0]:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def cross_section(grid, region, point, tangent, config):
    """Poikkileikkaus normaalia pitkin -> (keskipiste, vasen etäisyys, oikea etäisyys)."""
    tangent = tangent / np.linalg.norm(tangent)
    normal = np.array([-tangent[1], tangent[0]])
    left = _free_distance(grid, region, point, normal, config.max_half_width)
    right = _free_distance(grid, region, point, -normal, config.max_half_width)
    center = point + 0.5 * (left - right) * normal
    return center, left, right


def trace_centerline(grid, region, start, config):
    """Etäisyysmuunnoksen harjanne lähtöpaikasta takaisin lähtöön -> pisteet trace_step välein."""
    edt = ndimage.distance_transform_edt(region) * grid.resolution  # [m] solun keskeltä esteeseen

    def distance_at(points):
        # Bilineaarinen interpolointi; solun (iy, ix) keskipiste = indeksi (iy, ix).
        iy = (points[:, 1] - grid.origin[1]) / grid.resolution - 0.5
        ix = (points[:, 0] - grid.origin[0]) / grid.resolution - 0.5
        return ndimage.map_coordinates(edt, [iy, ix], order=1, mode="constant", cval=0.0)

    def recenter(point, direction, window):
        normal = np.array([-direction[1], direction[0]])
        offsets = np.arange(-window, window + 1e-9, 0.01)
        values = distance_at(point + offsets[:, None] * normal)
        k = int(np.argmax(values))
        offset = offsets[k]
        if 0 < k < len(offsets) - 1:  # paraabeli kolmen pisteen läpi
            a, b, c = values[k - 1], values[k], values[k + 1]
            denom = a - 2 * b + c
            if denom < 0:
                offset += 0.01 * 0.5 * (a - c) / denom
        return point + offset * normal

    d = np.array([np.cos(start[2]), np.sin(start[2])])
    p = recenter(np.array(start[:2], dtype=float), d, config.max_half_width)
    points = [p]
    travelled = 0.0
    max_steps = int(4 * region.sum() * grid.resolution**2 / config.trace_step**2) + 1000
    for _ in range(max_steps):
        q = recenter(p + config.trace_step * d, d, config.recenter_window)
        if distance_at(q[None, :])[0] <= grid.resolution:
            raise RuntimeError(f"keskiviivan seuranta ajautui esteeseen kohdassa ({q[0]:.2f}, {q[1]:.2f})")
        step = np.linalg.norm(q - p)
        d = (q - p) / step
        travelled += step
        p = q
        # Kierros valmis: lähellä alkua ja kuljettu selvästi enemmän kuin käytävän leveys.
        if travelled > 4 * config.max_half_width and np.linalg.norm(p - points[0]) < config.trace_step:
            return np.array(points)
        points.append(p)
    raise RuntimeError("keskiviiva ei palannut lähtöön (avoin rata tai haarautuva käytävä?)")


def _resample_closed(points, spacing):
    """Suljettu murtoviiva -> tasavälinen (spacing [m]) pistejono."""
    closed = np.vstack((points, points[0]))
    s = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(closed, axis=0), axis=1))))
    count = max(8, int(round(s[-1] / spacing)))
    target = np.linspace(0.0, s[-1], count, endpoint=False)
    return np.column_stack([np.interp(target, s, closed[:, k]) for k in range(2)])


def extract(grid, start=(0.0, 0.0, 0.0), config=ExtractConfig()):
    """Kartta -> (pisteet (n, 2), w_right, w_left) kartan kehyksessä."""
    grid = clean(grid, config)
    region = track_region(grid, start)
    first = _resample_closed(trace_centerline(grid, region, start, config), config.step)
    # Tangentti keskeisdifferenssillä (± 2 pistettä = ± 0.5 m), poikkileikkaus sen normaalia pitkin.
    n = len(first)
    tangents = np.roll(first, -2, axis=0) - np.roll(first, 2, axis=0)
    centers, lefts, rights = [], [], []
    for point, tangent in zip(first, tangents):
        c, left, right = cross_section(grid, region, point, tangent, config)
        centers.append(c)
        lefts.append(left)
        rights.append(right)
    half = 0.5 * (np.array(lefts) + np.array(rights)) - config.wall_clearance
    # Leveyksien tasoitus (periodinen): rosoiset seinät näkyvät muuten leveyden kohinana.
    half = ndimage.gaussian_filter1d(half, config.width_smoothing / config.step, mode="wrap")
    if np.any(half <= 0.05):
        worst = int(np.argmin(half))
        raise RuntimeError(f"rata liian kapea (leveys {half[worst]:.2f} m) kohdassa "
                           f"({centers[worst][0]:.2f}, {centers[worst][1]:.2f}): wall_clearance?")
    assert n == len(centers)
    return np.array(centers), half, half.copy()


def write_track_csv(path, points, w_right, w_left, source, config):
    with open(path, "w", encoding="utf-8") as f:
        f.write(f"# Irrotettu kartasta {source} (trackextract.py, wall_clearance {config.wall_clearance} m).\n")
        f.write(f"# tracklib: frame=map smoothing={config.smoothing}\n")
        f.write("# x_m, y_m, w_tr_right_m, w_tr_left_m\n")
        for (x, y), wr, wl in zip(points, w_right, w_left):
            f.write(f"{x:.4f}, {y:.4f}, {wr:.4f}, {wl:.4f}\n")


def main():
    parser = argparse.ArgumentParser(description="Rata ruudukkokartasta (map_server YAML)")
    parser.add_argument("map", type=Path)
    parser.add_argument("-o", "--output", type=Path, required=True)
    parser.add_argument("--start", type=float, nargs=3, default=(0.0, 0.0, 0.0), metavar=("X", "Y", "YAW"))
    parser.add_argument("--wall-clearance", type=float, default=ExtractConfig.wall_clearance)
    args = parser.parse_args()
    config = ExtractConfig(wall_clearance=args.wall_clearance)
    points, w_right, w_left = extract(load_map(args.map), tuple(args.start), config)
    write_track_csv(args.output, points, w_right, w_left, args.map.name, config)
    print(f"{len(points)} pistettä -> {args.output}")


if __name__ == "__main__":
    main()
