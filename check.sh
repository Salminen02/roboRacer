#!/usr/bin/env bash
# Headless-tarkistus (deterministinen). ./check.sh [kesto_s, oletus 30]
#
# Oletusradalla (build/, RR_TRACK):
#   vakiot ja mallit   C++ vs. constants.py, CarModel vs. acadosin malli (model_consistency)
#   kartta             säteenheitto vs. tarkka geometria, radan irrotus kartasta
#   mapping            kartoituskierros: SLAM -> kartta -> rata vs. todellinen
#   normal, racing     säädin näkee todellisen tilan (progress_weight 1 ja 8)
#   dynamic            racing dynaamisella fysiikalla (renkaat luistavat, kuten Gazebossa)
#   dynamic_estimated  dynamic + estimaattori (pyörien luisto näkyy pyöräanturissa)
#   estimated, lidar   säädin näkee EKF:n tilan; paikannus = tosi + kohina tai partikkelisuodin
# Muilla radoilla (tracks/*.csv, omat buildit build_tracks/): racing ja mapping.
# Huom: dynaamista fysiikkaa ei ajeta muilla radoilla, koska hairpin ajaa ulos (avoin ongelma,
# docs/ARCHITECTURE.md).
#
# Ajo hylätään, jos solveri epäonnistuu, auto karkaa radalta, tulosteessa on NaN tai jokin
# mittari ylittää rajansa. Ohjauslaskennan kesto riippuu koneen kuormasta, joten yli 50 ms:n
# laskennat ovat vain varoitus (muuten tarkistus olisi epädeterministinen).
set -euo pipefail
cd "$(dirname "$0")"
DURATION="${1:-30}"
fail() { echo "CHECK FAILED: $1" >&2; exit 1; }

# limits <nimi> <tuloste> "avain op raja" ...: avain=arvo-parit tulosteesta, op on < tai >.
# Puuttuva avain on virhe.
limits() {
    local name=$1 out=$2
    shift 2
    printf '%s\n' "$@" | awk -v name="$name" -v out="$out" '
        BEGIN { n = split(out, words, /[ \t\n]+/); for (i = 1; i <= n; ++i) if (split(words[i], kv, "=") == 2) v[kv[1]] = kv[2] }
        !($1 in v) { print "CHECK FAILED: " name ": " $1 " puuttuu"; bad = 1; next }
        ($2 == "<" && !(v[$1] + 0 < $3 + 0)) || ($2 == ">" && !(v[$1] + 0 > $3 + 0)) {
            print "CHECK FAILED: " name ": " $1 "=" v[$1] ", vaadittu " $2 " " $3; bad = 1 }
        END { exit bad }' >&2
}

# laps <kierroksia 30 sekunnissa>: raja suhteutettuna ajon kestoon.
laps() { awk -v l="$1" -v t="$DURATION" 'BEGIN { printf "%.3f", l * t / 30 }'; }

# drive <nimi> <build> [mpc_benchmarkin valitsimet]: ajaa, tarkistaa perusasiat, tulos $OUT:iin.
drive() {
    local name=$1 build=$2
    shift 2
    echo "== $name"
    OUT=$("$build/mpc_benchmark" --duration "$DURATION" "$@") || fail "$name: ajo kaatui"
    echo "$OUT"
    grep -qiw 'nan' <<<"$OUT"                       && fail "$name: NaN tulosteessa"
    grep -q 'failures=0 ' <<<"$OUT"                 || fail "$name: solverin epäonnistumisia"
    grep -q 'track_center_violations=0' <<<"$OUT"   || fail "$name: keskipiste radan ulkopuolella"
    grep -q 'controls_over_50ms=0' <<<"$OUT"        || echo "VAROITUS: ohjauslaskenta yli 50 ms (riippuu koneen kuormasta)" >&2
}

# mapping <nimi> <build> <rata.csv>: GapFollower ajaa radan tuntematta sitä, SLAM rakentaa
# kartan, trackextract irrottaa radan ja sitä verrataan todelliseen. 2026-12-15: random22
# slam_rms_pos 0.047, reunat rms 0.043 / max 0.106 m; hairpin 0.116, 0.083 / 0.209 m.
mapping() {
    local name=$1 build=$2 track=$3 map out
    echo "== $name"
    map="$TMP/map.yaml"
    out=$("$build/mapping_lap" "$map") || fail "$name: silmukka ei sulkeutunut"
    out+=$'\n'$("$PYTHON" tools/extract_check.py --map "$map" "$track") || fail "$name: radan irrotus SLAM-kartasta kaatui"
    echo "$out"
    grep -q 'VIRHE' <<<"$out" && fail "$name: SLAM-kartasta irrotettu rata ei läpäise geometriatarkistusta"
    limits "$name" "$out" "collisions < 1" "slam_rms_pos < 0.20" "boundary_rms < 0.12" "boundary_max < 0.30"
}

TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT
PYTHON=$(sed -n 's/^RR_PYTHON:FILEPATH=//p' build/CMakeCache.txt)  # sama kuin CMakessa
DEFAULT_TRACK=$(cat build/track_path.txt)

./build/model_consistency || fail "C++:n ja Pythonin vakiot tai mallit eroavat"

# 2026-12-11: mediaani 0.014 m, p95 0.036 m, poikkeamat 0.14 % (seinän suuntaiset säteet,
# ks. tools/localization_check.cpp).
out=$(./build/localization_check)
echo "$out"
limits "säteenheitto" "$out" "raycast_median_error < 0.04" "raycast_p95_error < 0.10" "raycast_outliers < 0.01"

# Radan irrotus ideaalikartasta ja kohinaisesta kartasta, kaikki radat. 2026-12-11: reunat
# rms 0.019..0.024 m, max 0.057..0.087 m.
out=$(for noise in "" --noise; do "$PYTHON" tools/extract_check.py $noise; done) || fail "radan irrotus kaatui"
echo "$out"
grep -q 'VIRHE' <<<"$out" && fail "irrotettu rata ei läpäise geometriatarkistusta"
while read -r line; do
    limits "radan irrotus" "$line" "boundary_rms < 0.04" "boundary_max < 0.12"
done < <(grep '^track=' <<<"$out")

mapping mapping build "$DEFAULT_TRACK"

# Kierrosrajat ~5 % alle mitatun (30 s, 2026-12-15: racing 3.194, dynamic 3.13,
# dynamic_estimated 3.036). Estimointirajat ~2 × mitattu (2026-12-11: estimated est_rms_pos
# 0.020 / max 0.056 m, lidar 0.009 / 0.049 m). est_rms_v ilman luistoa ~0.05, luistolla 0.087.
drive normal build
drive racing build --progress-weight 8
limits racing "$OUT" "progress > $(laps 3.03)"
drive dynamic build --progress-weight 8 --dynamic
limits dynamic "$OUT" "progress > $(laps 2.97)"
drive dynamic_estimated build --scenario estimated --progress-weight 8 --dynamic
limits dynamic_estimated "$OUT" "progress > $(laps 2.88)" "est_rms_v < 0.15"
ESTIMATOR=("est_rms_pos < 0.04" "est_max_pos < 0.12" "gyro_bias_est > 0.015" "gyro_bias_est < 0.025")  # tosi 0.02
drive estimated build --scenario estimated
limits estimated "$OUT" "${ESTIMATOR[@]}"
# Partikkelisuodin, 2026-12-11: loc_rms_pos 0.011, loc_max_pos 0.056 m. Huom: omassa
# simulaatiossa ei ole viivettä (pyyhkäisy käsitellään heti); Gazebossa on.
drive lidar build --scenario lidar
limits lidar "$OUT" "${ESTIMATOR[@]}" "loc_rms_pos < 0.05" "loc_max_pos < 0.15"

# Muut radat: jokainen leivotaan omaan solveriinsa. Varmistaa, ettei mikään oleta
# oletusrataa (muoto, symmetriset leveydet, pituus). Ensimmäinen ajo generoi solverin
# (~40 s / rata). acados, Python ja raylib otetaan pääbuildista (ei verkkoa).
for csv in tracks/*.csv; do
    [ "$(realpath "$csv")" = "$(realpath "$DEFAULT_TRACK")" ] && continue
    name=$(basename "$csv" .csv)
    build=build_tracks/$name
    cmake -S . -B "$build" -DRR_TRACK="$PWD/$csv" -DCMAKE_BUILD_TYPE=Release \
        -DACADOS_DIR="$(sed -n 's/^ACADOS_DIR:PATH=//p' build/CMakeCache.txt)" -DRR_PYTHON="$PYTHON" \
        -DFETCHCONTENT_SOURCE_DIR_RAYLIB="$PWD/build/_deps/raylib-src" > /dev/null \
        || fail "$name: konfigurointi (rata tai solverin generointi) epäonnistui"
    cmake --build "$build" -j8 --target mpc_benchmark mapping_lap > /dev/null || fail "$name: käännös epäonnistui"
    drive "rata $name (racing)" "$build" --progress-weight 8
    # Keskinopeus yli 4 m/s (hairpin 2026-12-15 ~6.0; rauhallinen viritys ~3).
    length=$(sed -nE 's/.*track_length=([0-9.]+).*/\1/p' <<<"$OUT")
    limits "rata $name" "$OUT" "progress > $(awk -v t="$DURATION" -v l="$length" 'BEGIN { print 4 * t / l }')"
    mapping "rata $name (mapping)" "$build" "$csv"
done
echo "CHECK OK"
