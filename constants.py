"""Vakiot, joita usea ohjelma tarvitsee: auto, MPC:n rajat, seinät, anturit.

Tämä on Python-puolen ainoa paikka niille. Käyttäjät: tracklib.py, acados.py (solveri),
tools/min_time_line.py (vertailulinja) ja gazebo/make_world.py (Gazebon maailma).

C++:ssa samat luvut ovat rakenteiden oletusarvoina (CarModel, LidarSpec, SensorSpec,
track_walls.hpp). CMake vie tämän tiedoston headeriksi build/generated/shared_constants.hpp, ja
tools/model_consistency (check.sh) kaatuu, jos arvot eroavat. PROGRESS_SCALE:n C++ lukee
suoraan headerista.

    python constants.py --export-header shared_constants.hpp
"""

import math
import sys
from pathlib import Path

# --- Auto (C++: CarModel, car_model.hpp) ---
WHEELBASE = 0.30             # [m]
MAX_STEER = 0.65             # [rad]
WHEEL_RADIUS = 0.05          # [m] C++: suoraan headerista (gazebo/sim_sensors_node.cpp)
STEER_TIME_CONSTANT = 0.1    # [s] ohjausservon 1. kertaluvun viive; Gazebossa 1 / steer_p_gain
ROLLING_RESISTANCE = 0.45    # [m/s²], kerroin v²/(v²+0.01) pehmentää nollanopeudessa
QUADRATIC_DRAG = 0.04        # [1/m]

# --- MPC:n rajat (vain Python; perustelut acados.py:ssä) ---
MAX_ACCEL, MAX_BRAKE = 4.0, -4.0  # [m/s²]
MAX_STEER_RATE = 1.0              # [rad/s] asetusarvon muutosnopeus
MAX_LATERAL_ACCEL = 7.0           # [m/s²] sivukiihtyvyys
MAX_TOTAL_ACCEL = 8.5             # [m/s²] pitoympyrä

# Solverin etenemismuuttujan skaala [m / yksikkö], perustelu acados.py:ssä.
PROGRESS_SCALE = 55.467742092310985 / (2.0 * math.pi)

# --- Seinät (C++: track_walls.hpp) ---
WALL_OFFSET = 0.3      # [m] seinän keskiviiva radan reunasta
WALL_THICKNESS = 0.10  # [m]
WALL_HEIGHT = 0.30     # [m]
WALL_SEGMENTS = 300    # palaa / puoli

# --- Anturit (C++: SensorSpec, sensors.hpp ja LidarSpec, lidar.hpp) ---
GYRO_NOISE = 0.01                # [rad/s]
GYRO_BIAS = 0.02                 # [rad/s]
LIDAR_BEAMS = 1081
LIDAR_ANGLE = 2.356194490192345  # [rad] ±135°
LIDAR_RANGE_MIN, LIDAR_RANGE_MAX = 0.06, 10.0  # [m]
LIDAR_RATE = 40                  # [Hz]
LIDAR_NOISE = 0.02               # [m]
LIDAR_MOUNT_OFFSET = 0.25        # [m] TAKA-AKSELIN edellä (base_linkistä 0.25 − WHEELBASE / 2)


def export_header(destination):
    lines = ["#pragma once", "// Generoitu: constants.py. Älä muokkaa käsin.", "", "namespace shared_constants {"]
    lines += [f"inline constexpr double {name} = {float(value):.17g};"
              for name, value in globals().items() if name.isupper() and isinstance(value, (int, float))]
    Path(destination).write_text("\n".join(lines + ["}  // namespace shared_constants", ""]), encoding="utf-8")


if __name__ == "__main__":
    if len(sys.argv) != 3 or sys.argv[1] != "--export-header":
        sys.exit("Käyttö: constants.py --export-header <tiedosto.hpp>")
    export_header(sys.argv[2])
