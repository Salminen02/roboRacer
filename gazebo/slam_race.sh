#!/usr/bin/env bash
# Koko roboRacer-putki Gazebossa, kuten kisassa:
#   1. kartoituskierros: auto ajaa radan tuntematta sitä (GapFollower), SLAM tekee kartan
#   2. rata irrotetaan kartasta (trackextract.py)
#   3. rata leivotaan solveriin (oma build, ~40 s)
#   4. kisa: MPC irrotetulla radalla, partikkelisuodin SLAM-kartalla, maailma = todellinen rata
#
#   ./slam_race.sh [--track tracks/x.csv] [--headless] [--out hakemisto]
#
# --track: todellinen rata (Gazebon maailma), oletus ../build:n rata. --out: kartta, rata ja
# build (oletus ../build_slam/<rata>). Kartoituskierros ajetaan aina ilman ikkunaa (nopeampi);
# --headless koskee kisaa (30 s yhteenvedolla), muuten kisa avautuu Gazebo-ikkunaan.
set -eo pipefail
CALLER_DIR=$PWD
cd "$(dirname "$0")"
ROOT=$(cd .. && pwd)
abspath() { (cd "$CALLER_DIR" && realpath -m "$1"); }
TRACK=""
HEADLESS=0
OUT=""
while [ $# -gt 0 ]; do
    case "$1" in
        --track) TRACK="$(abspath "$2")"; shift ;;
        --headless) HEADLESS=1 ;;
        --out) OUT="$(abspath "$2")"; shift ;;
        *) echo "tuntematon argumentti: $1" >&2; exit 2 ;;
    esac
    shift
done
source /opt/ros/humble/setup.bash
TRACK=${TRACK:-$(cat "$ROOT/build/track_path.txt")}
PY=$(sed -n 's/^RR_PYTHON:FILEPATH=//p' "$ROOT/build/CMakeCache.txt")  # sama Python kuin buildissa
# Uudet buildit perivät pääbuildin acadosin, Pythonin ja raylibin lähdekoodin.
INHERIT=(-DACADOS_DIR="$(sed -n 's/^ACADOS_DIR:PATH=//p' "$ROOT/build/CMakeCache.txt")" -DRR_PYTHON="$PY"
         -DFETCHCONTENT_SOURCE_DIR_RAYLIB="$ROOT/build/_deps/raylib-src" -DCMAKE_BUILD_TYPE=Release)
NAME=$(basename "$TRACK" .csv)
OUT=${OUT:-$ROOT/build_slam/$NAME}
mkdir -p "$OUT"

# Kartoitusbuild = todellisen radan build (rr_mapping käyttää rataa vain mittareihin).
MAP_BUILD=$ROOT/build_tracks/$NAME
[ "$(cat "$ROOT/build/track_path.txt")" = "$TRACK" ] && MAP_BUILD=$ROOT/build
echo "== 1/4 kartoituskierros ($NAME)"
cmake -S "$ROOT" -B "$MAP_BUILD" -DRR_TRACK="$TRACK" "${INHERIT[@]}" > /dev/null
cmake --build "$MAP_BUILD" -j8 --target rr_mapping rr_sim_sensors > /dev/null
./run.sh --headless --mapping "$OUT/map.yaml" --build "$MAP_BUILD" 2>&1 \
    | grep -E "^(mapping_done|keyframes|slam_rms|min_wall|track=|  VIRHE)"

echo "== 2/4 rata kartasta"
"$PY" "$ROOT/trackextract.py" "$OUT/map.yaml" -o "$OUT/track.csv"
"$PY" "$ROOT/tracklib.py" "$OUT/track.csv"

echo "== 3/4 solveri irrotetulle radalle"
cmake -S "$ROOT" -B "$OUT/build" -DRR_TRACK="$OUT/track.csv" "${INHERIT[@]}" > /dev/null
cmake --build "$OUT/build" -j8 > /dev/null

echo "== 4/4 kisa (maailma: $NAME, solveri ja paikannus: SLAM)"
ARGS=(--build "$OUT/build" --world-track "$TRACK" --map "$OUT/map.yaml")
[ "$HEADLESS" = 1 ] && ARGS+=(--headless --report-after 30)
./run.sh "${ARGS[@]}"
