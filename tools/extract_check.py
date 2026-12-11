"""Radan irrotuksen tarkistus: tunnettu rata -> ideaalikartta -> trackextract -> vertailu.

    .venv/bin/python tools/extract_check.py [--noise] [--save DIR] [radat...]
    .venv/bin/python tools/extract_check.py --map kartta.yaml rata.csv

--map: kartta annetaan (esim. SLAMin kartoituskierrokselta, tools/mapping_lap.cpp), ja
siitä irrotettua rataa verrataan annettuun todelliseen rataan.

Ideaalikartta = se, minkä täydellinen SLAM antaisi: seinät (tracklib: WALL_OFFSET radan
reunasta, paksuus WALL_THICKNESS) rasteroituna 5 cm:n ruudukkoon, radan sisäalue vapaa,
seinien takana tuntematon (lidar ei näe läpi). --noise lisää SLAM-tyyppistä kohinaa:
yksittäisiä virheellisiä varattuja soluja (0.3 % vapaista) ja rosoiset seinät (seinän
reunasolut käännetään todennäköisyydellä 0.3). Kiinteä siemen -> deterministinen.

Vertailu reunaviivoilla, ei keskiviivoilla: irrotettu keskiviiva on seinien puolivälissä,
alkuperäinen voi olla epäsymmetrinen (hairpin). Sama ALUE -> samat reunaviivat.
Tulostaa avain=arvo-rivit (check.sh jäsentää): boundary_rms, boundary_max [m] ja
length_error [m].
"""

import argparse
import sys
import tempfile
from pathlib import Path

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import tracklib  # noqa: E402
import trackextract as te  # noqa: E402

RESOLUTION = 0.05  # [m] kuten OccupancyMap (partikkelisuodin)


def truth_map(track, noise=False, seed=3):
    s = np.linspace(0.0, track.length, int(track.length / 0.01), endpoint=False)
    walls = np.vstack([track.boundary(s, side, tracklib.WALL_OFFSET) for side in (1, -1)])
    lo = walls.min(axis=0) - 1.0
    hi = walls.max(axis=0) + 1.0
    nx, ny = (np.ceil((hi - lo) / RESOLUTION)).astype(int)
    grid = te.OccupancyGrid(np.full((ny, nx), te.UNKNOWN, dtype=np.uint8), RESOLUTION, (lo[0], lo[1]))
    iy, ix = np.mgrid[0:ny, 0:nx]
    cx, cy = grid.cell_center(iy, ix)
    distance, _ = cKDTree(walls).query(np.column_stack((cx.ravel(), cy.ravel())))
    occupied = (distance <= tracklib.WALL_THICKNESS / 2).reshape(ny, nx)
    labels, _ = ndimage.label(~occupied)
    sy, sx = grid.to_cell(0.0, 0.0)
    free = labels == labels[sy, sx]
    grid.cells[occupied] = te.OCCUPIED
    grid.cells[free] = te.FREE
    if noise:
        rng = np.random.default_rng(seed)
        # Rosoiset seinät: vapaan ja varatun rajan solut käännetään satunnaisesti.
        edge_free = free & ndimage.binary_dilation(occupied)
        edge_occ = occupied & ndimage.binary_dilation(free)
        grid.cells[edge_free & (rng.random(free.shape) < 0.3)] = te.OCCUPIED
        grid.cells[edge_occ & (rng.random(free.shape) < 0.3)] = te.FREE
        # Yksittäiset virheelliset osumat radalla.
        grid.cells[free & (rng.random(free.shape) < 0.003)] = te.OCCUPIED
    return grid


def compare(truth, extracted):
    """Reunaviivojen etäisyys (molemmat puolet): irrotetun reunan pisteistä lähimpään
    tosireunan pisteeseen ja päinvastoin. -> (rms, max)."""
    errors = []
    for side in (1, -1):
        a = extracted.boundary(np.linspace(0.0, extracted.length, 4000, endpoint=False), side)
        b = truth.boundary(np.linspace(0.0, truth.length, 20000, endpoint=False), side)
        errors.append(cKDTree(b).query(a)[0])
        errors.append(cKDTree(a).query(b)[0])
    e = np.concatenate(errors)
    return float(np.sqrt(np.mean(e**2))), float(e.max())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("tracks", nargs="*", type=Path)
    parser.add_argument("--noise", action="store_true")
    parser.add_argument("--save", type=Path, help="tallenna kartat ja irrotetut CSV:t tähän hakemistoon")
    parser.add_argument("--map", type=Path, help="valmis kartta (map_server YAML); vaatii yhden radan")
    args = parser.parse_args()
    if args.map and len(args.tracks) != 1:
        parser.error("--map vaatii täsmälleen yhden todellisen radan")
    tracks = args.tracks or sorted((ROOT / "tracks").glob("*.csv"))
    for path in tracks:
        truth = tracklib.load_track(path)
        grid = te.load_map(args.map) if args.map else truth_map(truth, noise=args.noise)
        config = te.ExtractConfig()
        points, w_right, w_left = te.extract(grid, (0.0, 0.0, 0.0), config)
        out_dir = args.save or Path(tempfile.mkdtemp(prefix="extract_check_"))
        out_dir.mkdir(parents=True, exist_ok=True)
        suffix = "_map" if args.map else ("_noise" if args.noise else "")
        csv_path = out_dir / f"{path.stem}_extracted{suffix}.csv"
        te.write_track_csv(csv_path, points, w_right, w_left, f"{args.map.name if args.map else path.stem + suffix + ' (ideaalikartta)'}", config)
        if args.save and not args.map:
            te.save_map(grid, out_dir / f"{path.stem}{suffix}.yaml")
        extracted = tracklib.load_track(csv_path)
        errors, _ = tracklib.check_track(extracted)
        rms, worst = compare(truth, extracted)
        print(f"track={path.stem}{suffix} points={len(points)} boundary_rms={rms:.4f} boundary_max={worst:.4f} "
              f"length_error={extracted.length - truth.length:+.3f} geometry_errors={len(errors)}")
        for e in errors:
            print(f"  VIRHE: {e}")
        if not args.save:
            for f in out_dir.iterdir():
                f.unlink()
            out_dir.rmdir()


if __name__ == "__main__":
    main()
