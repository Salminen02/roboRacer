#!/usr/bin/env bash
# Headless-tarkistus Gazebossa (1) kisa ja (2) kartoituskierros (alempana).
# (1) Kisa: lidar-paikannus (rr_localization) + estimaattori
# (CarEstimator) + MPCC-säädin ajavat Gazebon fysiikalla 30 s run.sh:n oletusvirityksellä
# (kilpalinja, progress_weight 8, ~7 m/s). Säädin näkee vain anturit (lidar, IMU, pyörät);
# tosipaikkaa käytetään vain mittareihin.
#
# Gazebo + ROS 2 ei ole bitintarkasti deterministinen (prosessit ajavat rinnakkain), ja
# Gazebo arpoo gyron biaksen etumerkin. Tulokset ovat silti toistettavia: 3 ajoa
# 2026-12-11 antoivat 2.332–2.342 kierrosta, suurin etäisyys keskiviivasta 1.13–1.15 m
# (kilpalinja käyttää radan leveyden), 0 näytettä radan ulkopuolella, 0 solverivirhettä,
# est_rms_pos 0.016–0.017 m, est_max_pos 0.065–0.087 m, est_rms_v 0.081–0.086 m/s,
# loc_rms_pos 0.014–0.015 m, loc_max_pos 0.078–0.088 m, |gyro_bias_est| 0.020 rad/s
# (tosi 0.02). Virheet verrataan tosipaikkaan samalla aikaleimalla (rr_mpc_node).
# est_rms_v: takapyörät luistavat jarrutuksessa; ilman EKF:n luistomallia (slipNoise) 0.16.
# Rajat ovat siksi väljiä: ne kaatuvat oikeista vioista, eivät vaihtelusta.
# 2026-12-13 tarkan etenemisehdon jälkeen (acados.py, yksi ajo): 2.546 kierrosta, max etäisyys
# 1.27 m, 0 ulosajoa, est_rms_pos 0.019 m, est_rms_v 0.099 m/s (enemmän luistoa), loc_rms_pos 0.013 m.
# Vertailu: oma simulaatio (mpc_benchmark --duration 30 --scenario lidar --progress-weight 8) 2.42 kierrosta (ennen ehtoa).
# 2026-12-13 rajat 7 / 8.5 m/s² (acados.py, yksi ajo): 2.754 kierrosta, max nopeus 7.3 m/s,
# 0 ulosajoa, est_rms_pos 0.020 / est_max_pos 0.120 m, est_rms_v 0.099 m/s, loc_rms_pos 0.014 m.
# Rauhallisella virityksellä (--progress-weight 1) 1.51 kierrosta, est 0.027 / loc 0.05 m.
set -euo pipefail
cd "$(dirname "$0")"
fail() { echo "CHECK FAILED: $1" >&2; exit 1; }
duration="${1:-30}"
# Seinäkelloraja: jos jokin osa ei käynnisty (esim. viestit eivät kulje), ajo ei
# muuten päättyisi koskaan. Normaalisti 30 s ajo kestää ~35 s.
limit=$(awk -v t="$duration" 'BEGIN { printf "%d", 4 * t + 60 }')
out=$(timeout --kill-after=10 "$limit" ./run.sh --headless --report-after "$duration" 2>&1) \
    || { echo "$out" | grep -vE "^(iter|[0-9]+\s)" | tail -20; fail "ajo kaatui tai ei valmistunut ${limit} s:ssa"; }
summary=$(grep -E "^(simulated|off_track|solves|est_rms|gyro_bias|loc_rms)" <<<"$out") || { echo "$out" | tail -20; fail "ei yhteenvetoa"; }
echo "$summary"
get() { sed -nE "s/.*(^| )$1=(-?[0-9.]+).*/\2/p" <<<"$summary" | head -1; }
[ "$(get finite)" = 1 ]           || fail "tila ei pysynyt äärellisenä"
[ "$(get failures)" = 0 ]         || fail "solverin epäonnistumisia: $(get failures)"
[ "$(get off_track_samples)" = 0 ] || fail "auto kävi radan ulkopuolella"
[ -n "$(get est_rms_pos)" ]       || fail "estimaattorin tulos puuttuu"
awk -v d="$(get max_distance)" -v l="$(get laps)" -v t="$duration" \
    -v ep="$(get est_rms_pos)" -v em="$(get est_max_pos)" -v b="$(get gyro_bias_est)" \
    -v ev="$(get est_rms_v)" \
    -v lp="$(get loc_rms_pos)" -v lm="$(get loc_max_pos)" 'BEGIN {
    # Radalla pysyminen tarkistetaan off_track_samples:lla (yllä); d vain tiedoksi.
    # Lähtökiihdytys vie ~2 s; sen jälkeen n. 0.084 kierrosta / s (30 s ajossa 2.36).
    if (l < 0.075 * (t - 2)) { print "CHECK FAILED: liian vähän kierroksia (" l ")"; exit 1 }
    if (ep > 0.05)        { print "CHECK FAILED: est_rms_pos " ep " > 0.05 m"; exit 1 }
    if (em > 0.20)        { print "CHECK FAILED: est_max_pos " em " > 0.20 m"; exit 1 }
    if (ev > 0.12)        { print "CHECK FAILED: est_rms_v " ev " > 0.12 m/s (luisto?)"; exit 1 }
    # Biaksen itseisarvo (etumerkki arvotaan): tosi 0.02 rad/s, ks. make_world.py GYRO_BIAS.
    if (b < 0) b = -b
    if (b < 0.01 || b > 0.03) { print "CHECK FAILED: |gyro_bias_est| " b " ei välillä 0.01–0.03 rad/s"; exit 1 }
    # Lidar-paikannus (/pose vs. tosipaikka pyyhkäisyn aikaleimalla). Huom: lp == "" jos
    # paikannus puuttuu kokonaan.
    if (lp == "")         { print "CHECK FAILED: paikannuksen tulos (loc_rms_pos) puuttuu"; exit 1 }
    if (lp > 0.04)        { print "CHECK FAILED: loc_rms_pos " lp " > 0.04 m"; exit 1 }
    if (lm > 0.15)        { print "CHECK FAILED: loc_max_pos " lm " > 0.15 m"; exit 1 }
}' >&2

# Kartoituskierros Gazebossa (run.sh --mapping): GapFollower + SLAM Gazebon antureista,
# rata irrotetaan kartasta ja verrataan todelliseen. 2026-12-11: random22 slam_rms_pos
# 0.085 m, reunat rms 0.081 / max 0.188 m, 0 törmäystä, ~30 s sim-aikaa.
map_dir=$(mktemp -d)
trap 'rm -rf "$map_dir"' EXIT
out=$(timeout --kill-after=10 300 ./run.sh --headless --mapping "$map_dir/map.yaml" 2>&1) \
    || { echo "$out" | tail -20; fail "kartoituskierros kaatui tai ei valmistunut"; }
summary=$(grep -E "^(mapping_done|keyframes|slam_rms|min_wall|track=|  VIRHE)" <<<"$out") || { echo "$out" | tail -20; fail "kartoituksen yhteenveto puuttuu"; }
echo "$summary"
grep -q 'VIRHE' <<<"$summary" && fail "SLAM-kartasta irrotettu rata ei läpäise geometriatarkistusta"
[ "$(get collisions)" = 0 ] || fail "kartoituskierroksella törmäyksiä: $(get collisions)"
awk -v s="$(get slam_rms_pos)" -v br="$(get boundary_rms)" -v bm="$(get boundary_max)" 'BEGIN {
    if (s == "" || br == "") { print "CHECK FAILED: kartoituksen mittarit puuttuvat"; exit 1 }
    if (s > 0.20)  { print "CHECK FAILED: slam_rms_pos " s " > 0.20 m"; exit 1 }
    if (br > 0.15) { print "CHECK FAILED: SLAM-radan reunojen rms " br " > 0.15 m"; exit 1 }
    if (bm > 0.35) { print "CHECK FAILED: SLAM-radan reunojen max " bm " > 0.35 m"; exit 1 }
}' >&2
echo "CHECK OK"
