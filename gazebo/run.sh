#!/usr/bin/env bash
# roboRacer Gazebossa: maailma + ROS 2 -silta + MPC-solmu (rr_mpc_node).
#
#   ./run.sh                               Gazebo-ikkunan kanssa; sulje ikkuna lopettaaksesi
#   ./run.sh --headless --report-after 30  ilman ikkunaa; solmu tulostaa yhteenvedon ja
#                                          kaikki sammuu (check.sh)
#   --csv polku                            solmun loki joka ohjausaskeleelta (--mapping: SLAMin
#                                          syöteloki, toisto: build/slam_replay polku)
#   --steer-gain k                         ohjausservon P-vahvistus (oletus make_world.py)
#   --state-source ground_truth            säädin saa tosipaikan (ohittaa estimaattorin)
#   --localization truth                   paikannus = tosipaikka + kohina (oletus: lidar)
#   --progress-weight w, --max-speed v     MPC:n viritys (oletus 8.0 = kilpalinja ja 200 = rajaton;
#                                          1.0 = rauhallinen keskiviivan seuranta, ~3.5 m/s)
#   --build dir                            build-hakemisto (oletus ../build); rata = sen RR_TRACK,
#                                          esim. cmake -B build_hairpin -DRR_TRACK=.../hairpin.csv
#   --track-margin m                       marginaali radan reunoista [m] (oletus säätimen:
#                                          controller.hpp trackMargin = auton puolikas leveys)
#   --mapping [kartta.yaml]                kartoituskierros MPC:n sijaan: rr_mapping (GapFollower +
#                                          SLAM) ajaa radan tuntematta sitä ja kirjoittaa kartan
#                                          (oletus $BUILD/slam_map.yaml); lopuksi rata irrotetaan
#                                          kartasta ja sitä verrataan todelliseen (extract_check.py)
#   --world-track rata.csv                 Gazebo-maailma (seinät) tästä radasta, ei buildin radasta.
#                                          Kisa SLAM-kartasta irrotetulla radalla: --build = sen
#                                          rata (solveri), --world-track = todellinen rata
#   --map kartta.yaml                      partikkelisuotimen kartta (map_server, esim. SLAMista);
#                                          oletus: buildin radan seinät
#   --gpu nvidia|intel                     IKKUNAN näytönohjain (oletus nvidia). Intel (WSL:n oletus-
#                                          GPU, Iris Xe) kuormitti ikkunaprosessin ytimen 100 %:iin ja
#                                          kuva nyki; NVIDIA 73 %, sulava (2026-12-11, uudet ajurit).
#                                          2026-12-10 NVIDIA-ikkuna kaatui vanhassa WSL-ajurissa: jos
#                                          kaatuu, päivitä ajuri tai käytä --gpu intel.
#
# GPU:t: palvelin (fysiikka + lidarin renderöinti) ja ikkuna ajetaan erillisinä prosesseina.
# Palvelin renderöi AINA NVIDIAlla ilman ikkunaa (EGL). Mitattu 2026-12-11 (WSL2):
#   Intel, 1200 erillistä laatikkoa: ~4 % reaaliajasta; seinät meshinä (make_world.py
#   BoxMesh): ~25 %. Jäljelle jäävä ~90 ms / lidar-kuva ei riipu säteiden määrästä eikä
#   geometriasta (20 Hz kaksinkertaisti nopeuden), joten se on WSL:n Intel-ajuripolun kiinteä
#   kustannus. NVIDIA: ~reaaliaika.
# Koneella ilman NVIDIAa Mesa käyttää oletus-GPU:ta: tulokset ovat samat (kaikki kulkee
# sim-ajassa), ajo vain kestää kauemmin.
# Ikkunan kanssa hitauden pääsyy ei ollut GPU vaan entiteettien määrä (seinien törmäys-
# laatikot, ks. make_world.py walls_model) ja raskas oletusikkuna (gui.config).
# rr_mpc_node tulostaa reaaliaikakertoimen (RTF) lokiin 5 s välein ja yhteenvetoon.
#
# Osat ja viestit:
#   gz sim --/imu, /clock------------------> bridge --> rr_mpc_node (estimaattori + MPC)
#   gz sim --/joint_states, /ground_truth/odom --> bridge --> rr_sim_sensors --/wheel_odom--> rr_mpc_node
#   gz sim --/scan, /imu --> bridge --> rr_localization (partikkelisuodin) --/pose--> rr_mpc_node
#          (rr_localization saa myös /wheel_odom; --localization truth: /pose = rr_sim_sensors, tosi + kohina)
#   gz sim <--/cmd_vel---------------------- bridge <-- rr_mpc_node
#   (/ground_truth/odom menee myös rr_mpc_nodelle, vain mittareihin)
# Oikeassa autossa gz sim, bridge ja rr_sim_sensors korvautuvat ajureilla ja paikannuksella.
# Vaatii: ../build/rr_mpc_node, rr_sim_sensors, rr_localization (käännä ROS 2 ladattuna, ks. sim.yaml).
set -eo pipefail   # ei -u: ROS:n setup.bash viittaa asettamattomiin muuttujiin
CALLER_DIR=$PWD    # suhteelliset polut (--csv, --build) kutsujan hakemistosta
cd "$(dirname "$0")"
abspath() { (cd "$CALLER_DIR" && realpath -m "$1"); }

HEADLESS=0
REPORT_AFTER=0
CSV=""
STEER_GAIN=""
GPU=nvidia
STATE_SOURCE=estimator
LOCALIZATION=lidar
PROGRESS_WEIGHT=8.0
MAX_SPEED=200.0
TRACK_MARGIN=-1  # < 0: säätimen oletus
BUILD=../build
MAPPING=0
MAP_OUT=""
WORLD_TRACK=""
MAP_IN=""
while [ $# -gt 0 ]; do
    case "$1" in
        --headless) HEADLESS=1 ;;
        --report-after) REPORT_AFTER="$2"; shift ;;
        --csv) CSV="$(abspath "$2")"; shift ;;
        --steer-gain) STEER_GAIN="$2"; shift ;;
        --gpu) GPU="$2"; shift ;;
        --state-source) STATE_SOURCE="$2"; shift ;;
        --localization) LOCALIZATION="$2"; shift ;;
        --progress-weight) PROGRESS_WEIGHT="$2"; shift ;;
        --max-speed) MAX_SPEED="$2"; shift ;;
        --track-margin) TRACK_MARGIN="$2"; shift ;;
        --build) BUILD="$(abspath "$2")"; shift ;;
        --world-track) WORLD_TRACK="$(abspath "$2")"; shift ;;
        --map) MAP_IN="$(abspath "$2")"; shift ;;
        --mapping) MAPPING=1
                   if [ -n "${2:-}" ] && [ "${2#--}" = "$2" ]; then MAP_OUT="$(abspath "$2")"; shift; fi ;;
        *) echo "tuntematon argumentti: $1" >&2; exit 2 ;;
    esac
    shift
done

source /opt/ros/humble/setup.bash
# Headless-ajo eristetään: oma Gazebo-osio ja ROS-domain, jotta tarkistus ei sekoitu
# samaan aikaan auki olevaan Gazebo-ikkunaan (muuten molemmat käyttäisivät /cmd_vel ja /odom).
if [ "$HEADLESS" = 1 ]; then
    export GZ_PARTITION="s_check_$$"
    export ROS_DOMAIN_ID=$(( $$ % 100 + 1 ))
fi
# WSLg: OpenGL käyttää oletuksena Intelin integroitua GPU:ta; tämä muuttuja vaihtaa NVIDIAan.
# Asetetaan prosessikohtaisesti (env), ks. "GPU:t" yllä.
NVIDIA_ENV=MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
GUI_ENV=""; [ "$GPU" = nvidia ] && GUI_ENV="$NVIDIA_ENV"
NODE=$BUILD/rr_mpc_node
SENSORS=$BUILD/rr_sim_sensors
LOCALIZER=$BUILD/rr_localization
if [ "$MAPPING" = 1 ]; then
    NODE=$BUILD/rr_mapping
    LOCALIZER=$NODE  # ei partikkelisuodinta (karttaa ei vielä ole); tarkistetaan vain solmu
    LOCALIZATION=none
    MAP_OUT=${MAP_OUT:-$BUILD/slam_map.yaml}
fi
# Rata on leivottu buildiin (solveri ja C++); maailma tehdään samasta CSV:stä.
[ -f "$BUILD/track_path.txt" ] || { echo "Puuttuu $BUILD/track_path.txt: aja cmake" >&2; exit 1; }
TRACK=$(cat "$BUILD/track_path.txt")
case "$LOCALIZATION" in lidar|truth|none) ;; *) echo "--localization: lidar | truth" >&2; exit 2 ;; esac
# Python = sama kuin buildissa (CMake: RR_PYTHON).
PY=$(sed -n 's/^RR_PYTHON:FILEPATH=//p' "$BUILD/CMakeCache.txt")
[ -x "$PY" ] || { echo "RR_PYTHON puuttuu $BUILD/CMakeCache.txt:stä: aja cmake uudelleen" >&2; exit 1; }
for exe in "$NODE" "$SENSORS" "$LOCALIZER"; do
    [ -x "$exe" ] || { echo "Puuttuu $exe: käännä ROS 2 ladattuna: source /opt/ros/humble/setup.bash && cmake -S . -B $BUILD && cmake --build $BUILD -j8" >&2; exit 1; }
done

WORLD_TRACK=${WORLD_TRACK:-$TRACK}
"$PY" make_world.py world.sdf --track "$WORLD_TRACK" ${STEER_GAIN:+--steer-gain "$STEER_GAIN"} > /dev/null

# Jokainen osa omaan prosessiryhmäänsä (setsid), jotta niiden lapsiprosessit
# (gz sim käynnistää erillisen palvelimen ja GUI:n) saadaan suljettua varmasti.
GROUPS_TO_KILL=()
cleanup() {
    trap - EXIT INT TERM
    for g in "${GROUPS_TO_KILL[@]}"; do kill -TERM -- "-$g" 2>/dev/null || true; done
    sleep 1
    for g in "${GROUPS_TO_KILL[@]}"; do kill -KILL -- "-$g" 2>/dev/null || true; done
}
trap cleanup EXIT INT TERM

# Palvelin: --headless-rendering = lidar (gpu_lidar) renderöi ilman ikkunaa (EGL).
setsid env "$NVIDIA_ENV" gz sim -s -r --headless-rendering -v 1 world.sdf > /dev/null 2>&1 &
GZ=$!; GROUPS_TO_KILL+=("$GZ")
WATCH=("$GZ")
if [ "$HEADLESS" = 0 ]; then
    # Ikkuna (gz sim -g) liittyy palvelimeen gz-transportin kautta.
    # gui.config: kevyt ikkuna (vain 3D-näkymä ja ohjaimet), ks. kommentti tiedostossa.
    setsid env $GUI_ENV gz sim -g -v 1 --gui-config "$PWD/gui.config" &
    GUI=$!; GROUPS_TO_KILL+=("$GUI"); WATCH+=("$GUI")
fi

setsid ros2 run ros_gz_bridge parameter_bridge \
    "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist" \
    "/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry" \
    "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU" \
    "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model" \
    "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan" \
    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock" > /dev/null 2>&1 &
GROUPS_TO_KILL+=("$!")

PUBLISH_POSE=false; [ "$LOCALIZATION" = truth ] && PUBLISH_POSE=true
setsid "$SENSORS" --ros-args -p use_sim_time:=true -p "publish_pose:=$PUBLISH_POSE" > /dev/null 2>&1 &
GROUPS_TO_KILL+=("$!")

if [ "$LOCALIZATION" = lidar ]; then
    # Alkupaikka = radan lähtö (make_world.py: auto origossa, yaw 0).
    setsid "$LOCALIZER" --ros-args -p use_sim_time:=true ${MAP_IN:+-p "map_yaml:=$MAP_IN"} &
    GROUPS_TO_KILL+=("$!")
fi

# ROS-parametrit: report_after muotoillaan desimaaliluvuksi (30 olisi int, parametri on double);
# csv annetaan vain jos asetettu (ROS ei hyväksy tyhjää arvoa "csv:=").
if [ "$MAPPING" = 1 ]; then
    NODE_ARGS=(--ros-args -p use_sim_time:=true -p "map_path:=$MAP_OUT")
    [ -n "$CSV" ] && NODE_ARGS+=(-p "log_path:=$CSV")  # SLAMin syöteloki (tools/slam_replay)
else
NODE_ARGS=(--ros-args -p use_sim_time:=true -p "report_after:=$(printf "%.3f" "$REPORT_AFTER")"
           -p "state_source:=$STATE_SOURCE"
           -p "progress_weight:=$(printf "%.3f" "$PROGRESS_WEIGHT")" -p "max_speed:=$(printf "%.3f" "$MAX_SPEED")"
           -p "track_margin:=$(printf "%.3f" "$TRACK_MARGIN")")
[ -n "$CSV" ] && NODE_ARGS+=(-p "csv:=$CSV")
fi
setsid "$NODE" "${NODE_ARGS[@]}" &
NODE_PID=$!; GROUPS_TO_KILL+=("$NODE_PID")

# Lopetetaan, kun joko Gazebo (ikkuna suljettu tai kaatui) tai solmu (yhteenveto
# tulostettu) päättyy. Palautetaan ensin päättyneen prosessin koodi, jotta kaatuminen
# näkyy kutsujalle (esim. 139 = SIGSEGV) eikä näytä normaalilta lopetukselta.
set +e
wait -n -p FINISHED "${WATCH[@]}" "$NODE_PID"
RC=$?
if [ "$FINISHED" != "$NODE_PID" ] && [ "$RC" -ne 0 ]; then
    echo "Gazebo ($([ "$FINISHED" = "$GZ" ] && echo palvelin || echo ikkuna)) päättyi virheeseen (exit $RC)" >&2
fi
if [ "$MAPPING" = 1 ] && [ "$FINISHED" = "$NODE_PID" ] && [ -f "$MAP_OUT" ]; then
    # Simulaatiossa tosirata tunnetaan: irrotetaan rata kartasta ja verrataan.
    "$PY" ../tools/extract_check.py --map "$MAP_OUT" "$WORLD_TRACK" || RC=1
    echo "Rata kartasta: $PY ../trackextract.py $MAP_OUT -o rata.csv"
fi
exit "$RC"
