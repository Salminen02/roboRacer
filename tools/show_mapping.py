"""Kartoituskierros näkyväksi: ajaa mapping_lapin, irrottaa radan SLAM-kartasta ja piirtää
kartan, todellisen radan reunat (vihreä) ja irrotetun radan reunat (punainen katko).

    .venv/bin/python tools/show_mapping.py [build-hakemisto] [--save kuva.png]

Build-hakemisto määrää radan (RR_TRACK), oletus ./build.
"""

import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import tracklib  # noqa: E402
import trackextract as te  # noqa: E402


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("build", nargs="?", type=Path, default=ROOT / "build")
    parser.add_argument("--save", type=Path)
    args = parser.parse_args()
    build = args.build.resolve()
    truth = tracklib.load_track((build / "track_path.txt").read_text().strip())
    with tempfile.TemporaryDirectory() as tmp:
        map_yaml = Path(tmp) / "map.yaml"
        result = subprocess.run([str(build / "mapping_lap"), str(map_yaml)], capture_output=True, text=True)
        print(result.stdout, end="")
        if not map_yaml.exists():
            sys.exit("kartoituskierros epäonnistui")
        grid = te.load_map(map_yaml)
        config = te.ExtractConfig()
        points, w_right, w_left = te.extract(grid, (0.0, 0.0, 0.0), config)
        csv = Path(tmp) / "slam_track.csv"
        te.write_track_csv(csv, points, w_right, w_left, "SLAM", config)
        extracted = tracklib.load_track(csv)

    fig, ax = plt.subplots(figsize=(10, 9))
    extent = [grid.origin[0], grid.origin[0] + grid.cells.shape[1] * grid.resolution,
              grid.origin[1], grid.origin[1] + grid.cells.shape[0] * grid.resolution]
    # vapaa valkoinen, varattu musta, tuntematon harmaa
    ax.imshow(np.choose(grid.cells, [1.0, 0.0, 0.6]), origin="lower", cmap="gray", vmin=0, vmax=1, extent=extent)
    for side in (1, -1):
        b = truth.boundary(np.linspace(0, truth.length, 2000), side)
        ax.plot(b[:, 0], b[:, 1], "g-", lw=1, label="todellinen rata" if side == 1 else None)
        b = extracted.boundary(np.linspace(0, extracted.length, 2000), side)
        ax.plot(b[:, 0], b[:, 1], "r--", lw=1, label="SLAM-kartasta irrotettu" if side == 1 else None)
    c = extracted.position(np.linspace(0, extracted.length, 2000))
    ax.plot(c[:, 0], c[:, 1], ":", color="tab:blue", lw=0.8, label="irrotettu keskiviiva")
    ax.plot(0, 0, "o", color="tab:orange", label="lähtö (kartan origo)")
    ax.set_aspect("equal")
    ax.legend(loc="upper right")
    ax.set_title(f"{truth.name}: SLAM-kartta (musta = seinä, harmaa = näkymätön)")
    if args.save:
        fig.savefig(args.save, dpi=100)
        print(f"kuva -> {args.save}")
    else:
        plt.show()


if __name__ == "__main__":
    main()
