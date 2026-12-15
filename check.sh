#!/usr/bin/env bash
# Headless-tarkistus (deterministinen) oletusradalla (build/, RR_TRACK):
#   normal     säädin näkee todellisen tilan
#   racing     normal kilpavirityksellä (progress_weight 8)
#   estimated  säädin näkee EKF:n tilan simuloiduista antureista (paikannus = tosi + kohina)
#   lidar      kuten estimated, mutta paikannus lidarista partikkelisuotimella
#   dynamic    racing dynaamisella fysiikalla (CarDynamicsModel: renkaat luistavat, kuten
#              Gazebossa; MPC:n malli pysyy kinemaattisena)
#   dynamic_estimated  dynamic + estimaattori (pyörien luisto näkyy pyöräanturissa)
# kartoituskierros (SLAM -> kartta -> rata, ks. mapping_check)
# sekä racing ja kartoitus jokaisella muulla radalla (tracks/*.csv, omat buildit build_tracks/), ja
# hylkää ajon, jos solveri epäonnistuu, auto karkaa radalta, tulosteessa on NaN tai
# estimointi- / paikannusvirhe on liian suuri. Lisäksi mallin yhtäpitävyys (CarModel vs.
# acados) ja kartan säteenheiton tarkkuus.
# Ohjauslaskennan kesto riippuu koneen kuormasta, joten yli 50 ms:n laskennat ovat vain
# varoitus (muuten tarkistus olisi epädeterministinen).
set -euo pipefail
cd "$(dirname "$0")"
fail() { echo "CHECK FAILED: $1" >&2; exit 1; }
./build/model_consistency || fail "C++-malli (CarModel) ja MPC-malli (acados.py) eroavat"

# Kartan säteenheitto vs. tarkka geometria. 2026-12-11: mediaani 0.014 m, p95 0.036 m,
# poikkeamat 0.14 % (seinän suuntaiset säteet, ks. tools/localization_check.cpp).
loc=$(./build/localization_check)
echo "$loc"
awk '/raycast_median_error=/ { for (i = 1; i <= NF; ++i) { split($i, kv, "="); v[kv[1]] = kv[2] } }
    END {
        if (v["raycast_median_error"] > 0.04) { print "CHECK FAILED: säteenheiton mediaanivirhe " v["raycast_median_error"]; exit 1 }
        if (v["raycast_p95_error"] > 0.10)    { print "CHECK FAILED: säteenheiton p95-virhe " v["raycast_p95_error"]; exit 1 }
        if (v["raycast_outliers"] > 0.01)     { print "CHECK FAILED: säteenheiton poikkeamia " v["raycast_outliers"]; exit 1 }
    }' <<<"$loc" >&2

# Avain=arvo-parit tulosteesta taulukkoon ja rajojen tarkistus (awk-ehto, jossa v["avain"]).
check_values() {  # $1 = tuloste, $2 = awk-ehdot
    awk '{ for (i = 1; i <= NF; ++i) if (split($i, kv, "=") == 2) v[kv[1]] = kv[2] } END { '"$2"' }' <<<"$1" >&2
}

# Radan irrotus kartasta (trackextract.py): jokaisesta radasta ideaalikartta ja kohinainen
# kartta -> irrotettu rata vs. alkuperäinen reunaviivoina. 2026-12-11: rms 0.019..0.024 m,
# max 0.057..0.087 m, kaikki geometriatarkistukset läpi. Python = sama kuin CMakessa.
python=$(grep -oP '^RR_PYTHON:FILEPATH=\K.*' build/CMakeCache.txt)
extract_out=$(for noise in "" --noise; do "$python" tools/extract_check.py $noise; done) \
    || fail "radan irrotus kaatui"
echo "$extract_out"
grep -q 'VIRHE' <<<"$extract_out" && fail "irrotettu rata ei läpäise geometriatarkistusta"
while read -r line; do
    check_values "$line" '
        if (v["boundary_rms"] > 0.04) { print "CHECK FAILED: " v["track"] " reunojen rms " v["boundary_rms"] " > 0.04 m"; exit 1 }
        if (v["boundary_max"] > 0.12) { print "CHECK FAILED: " v["track"] " reunojen max " v["boundary_max"] " > 0.12 m"; exit 1 }'
done < <(grep '^track=' <<<"$extract_out")

# Kartoituskierros (tools/mapping_lap.cpp): GapFollower ajaa radan tuntematta sitä, SLAM
# rakentaa kartan, trackextract irrottaa radan ja sitä verrataan todelliseen.
# $1 = build-hakemisto, $2 = rata (CSV). 2026-12-11: random22 slam_rms_pos 0.043 m,
# reunat rms 0.051 / max 0.133 m; hairpin 0.116 m, reunat 0.083 / 0.228 m.
mapping_check() {
    local dir map out
    dir=$(mktemp -d)
    map="$dir/map.yaml"
    out=$("$1/mapping_lap" "$map") || { rm -rf "$dir"; fail "$2: kartoituskierros: silmukka ei sulkeutunut"; }
    out+=$'\n'$("$python" tools/extract_check.py --map "$map" "$2") || { rm -rf "$dir"; fail "$2: radan irrotus SLAM-kartasta kaatui"; }
    rm -rf "$dir"
    echo "$out"
    grep -q 'VIRHE' <<<"$out" && fail "$2: SLAM-kartasta irrotettu rata ei läpäise geometriatarkistusta"
    grep -q ' collisions=0' <<<"$out" || fail "$2: kartoituskierroksella törmäyksiä"
    check_values "$out" '
        if (v["slam_rms_pos"] > 0.20)  { print "CHECK FAILED: slam_rms_pos " v["slam_rms_pos"] " > 0.20 m"; exit 1 }
        if (v["boundary_rms"] > 0.12)  { print "CHECK FAILED: SLAM-radan reunojen rms " v["boundary_rms"] " > 0.12 m"; exit 1 }
        if (v["boundary_max"] > 0.30)  { print "CHECK FAILED: SLAM-radan reunojen max " v["boundary_max"] " > 0.30 m"; exit 1 }'
}
echo "== mapping"
mapping_check build "$(cat build/track_path.txt)"

# racing = normal kilpavirityksellä (progress_weight 8, kuten Gazebon run.sh ja raylib).
for scenario in normal racing dynamic dynamic_estimated estimated lidar; do
    echo "== $scenario"
    if [ "$scenario" = dynamic ]; then
        out=$(./build/mpc_benchmark "${1:-30}" - normal 8 --dynamic)
        echo "$out"
        # 2026-12-13, 30 s: 3.129 kierrosta (kinemaattinen 3.195). Rajoilla 5 / 7 m/s² 2.821
        # (kinemaattinen 2.901, Gazebo tosipaikalla 2.677). Raja ~5 % alempi.
        check_values "$out" '
            if (v["progress"] < 2.97 * '"${1:-30}"' / 30) { print "CHECK FAILED: dynamic: liian hidas (" v["progress"] " kierrosta)"; exit 1 }'
    elif [ "$scenario" = dynamic_estimated ]; then
        out=$(./build/mpc_benchmark "${1:-30}" - estimated 8 --dynamic)
        echo "$out"
        # 2026-12-13, 30 s: 3.038 kierrosta, est_rms_v 0.087 m/s (Gazebo, koko ketju: 2.754 ja
        # 0.099). Rajoilla 5 / 7 m/s² 2.655 ja 0.109. Ilman luistoa est_rms_v on ~0.05.
        check_values "$out" '
            if (v["progress"] < 2.88 * '"${1:-30}"' / 30) { print "CHECK FAILED: dynamic_estimated: liian hidas (" v["progress"] " kierrosta)"; exit 1 }
            if (v["est_rms_v"] > 0.15) { print "CHECK FAILED: dynamic_estimated: est_rms_v " v["est_rms_v"] " > 0.15 m/s"; exit 1 }'
    elif [ "$scenario" = racing ]; then
        out=$(./build/mpc_benchmark "${1:-30}" - normal 8)
        echo "$out"
        # 2026-12-13, 30 s: 3.195 kierrosta, lentävä kierros 8.31 s (optimi samoilla rajoilla
        # 7.85 s, tools/min_time_line.py); rajoilla 5 / 7 m/s² 2.901, ennen tarkkaa
        # etenemisehtoa (acados.py) 2.444. Raja ~5 % alempi.
        check_values "$out" '
            if (v["progress"] < 3.03 * '"${1:-30}"' / 30) { print "CHECK FAILED: racing: liian hidas (" v["progress"] " kierrosta)"; exit 1 }'
    else
        out=$(./build/mpc_benchmark "${1:-30}" - "$scenario")
        echo "$out"
    fi
    grep -qiw 'nan' <<<"$out"                        && fail "$scenario: NaN tulosteessa"
    grep -q  'failures=0 '              <<<"$out"    || fail "$scenario: solverin epäonnistumisia"
    grep -q  'track_center_violations=0' <<<"$out"   || fail "$scenario: keskipiste radan ulkopuolella"
    grep -q  'controls_over_50ms=0'     <<<"$out"    || echo "VAROITUS: ohjauslaskenta yli 50 ms (riippuu koneen kuormasta)" >&2
    case "$scenario" in normal|racing|dynamic|dynamic_estimated) continue ;; esac

    # Estimaattori (anturikohinat: src/robot/estimator/sensors.hpp). 2026-12-11, 30 s:
    # estimated est_rms_pos 0.020 / est_max_pos 0.056 m, lidar 0.009 / 0.049 m;
    # gyron bias 0.020 estimoitu 0.020 rad/s. Rajat noin kaksinkertaiset.
    check_values "$out" '
        if (!("est_rms_pos" in v)) { print "CHECK FAILED: estimaattorin tulos puuttuu"; exit 1 }
        if (v["est_rms_pos"] > 0.04) { print "CHECK FAILED: est_rms_pos " v["est_rms_pos"] " > 0.04 m"; exit 1 }
        if (v["est_max_pos"] > 0.12) { print "CHECK FAILED: est_max_pos " v["est_max_pos"] " > 0.12 m"; exit 1 }
        e = v["gyro_bias_est"] - v["gyro_bias_true"]; if (e < 0) e = -e
        if (e > 0.005) { print "CHECK FAILED: gyron bias väärin (" e " rad/s)"; exit 1 }'
    [ "$scenario" = lidar ] || continue

    # Partikkelisuodin. 2026-12-11, 30 s: loc_rms_pos 0.011 m, loc_max_pos 0.056 m.
    # Huom: omassa simulaatiossa ei ole viivettä (pyyhkäisy käsitellään heti); Gazebossa on.
    check_values "$out" '
        if (!("loc_rms_pos" in v)) { print "CHECK FAILED: paikannuksen tulos puuttuu"; exit 1 }
        if (v["loc_rms_pos"] > 0.05) { print "CHECK FAILED: loc_rms_pos " v["loc_rms_pos"] " > 0.05 m"; exit 1 }
        if (v["loc_max_pos"] > 0.15) { print "CHECK FAILED: loc_max_pos " v["loc_max_pos"] " > 0.15 m"; exit 1 }'
done

# Muut radat (tracks/*.csv): jokainen leivotaan omaan solveriinsa (build_tracks/<nimi>),
# ja kilpaviritys ajetaan 30 s. Varmistaa, ettei mikään oleta oletusrataa (muoto,
# symmetriset leveydet, pituus). Ensimmäinen ajo generoi solverin (~40 s / rata).
# raylibin lähdekoodi otetaan pääbuildista (ei verkkoa).
default_track=$(cat build/track_path.txt)
for csv in tracks/*.csv; do
    [ "$(realpath "$csv")" = "$(realpath "$default_track")" ] && continue
    name=$(basename "$csv" .csv)
    echo "== rata $name (racing)"
    # acados, Python ja raylib pääbuildista (ei verkkoa, samat polut kuin käyttäjä antoi).
    cmake -S . -B "build_tracks/$name" -DRR_TRACK="$PWD/$csv" -DCMAKE_BUILD_TYPE=Release \
        -DACADOS_DIR="$(sed -n 's/^ACADOS_DIR:PATH=//p' build/CMakeCache.txt)" -DRR_PYTHON="$python" \
        -DFETCHCONTENT_SOURCE_DIR_RAYLIB="$PWD/build/_deps/raylib-src" > /dev/null \
        || fail "$name: konfigurointi (rata tai solverin generointi) epäonnistui"
    cmake --build "build_tracks/$name" -j8 --target mpc_benchmark mapping_lap > /dev/null || fail "$name: käännös epäonnistui"
    out=$("build_tracks/$name/mpc_benchmark" "${1:-30}" - normal 8)
    echo "$out"
    grep -qiw 'nan' <<<"$out"                      && fail "$name: NaN tulosteessa"
    grep -q 'failures=0 '              <<<"$out"   || fail "$name: solverin epäonnistumisia"
    grep -q 'track_center_violations=0' <<<"$out"  || fail "$name: keskipiste radan ulkopuolella"
    # Keskinopeus ≥ 4 m/s (random22 ~5.2, hairpin ~5.5; rauhallinen viritys ~3.2).
    check_values "$out" '
        avg = v["progress"] * v["track_length"] / '"${1:-30}"'
        if (avg < 4.0) { print "CHECK FAILED: '"$name"': keskinopeus " avg " m/s < 4"; exit 1 }'
    echo "== rata $name (mapping)"
    mapping_check "build_tracks/$name" "$csv"
done
echo "CHECK OK"
