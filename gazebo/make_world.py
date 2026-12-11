"""Generoi Gazebo-maailman (SDF) roboRacerin radasta ja F1TENTH-kokoisesta autosta.

    python make_world.py [ulostulo.sdf] --track tracks/random22.csv [--rtf 1.0]

Rata luetaan tracklib.py:llä samasta CSV:stä kuin solveriin leivottu (run.sh antaa
build/track_path.txt:n polun), joten Gazebo-rata, MPC:n rata ja raylib-rata ovat samat.

Koordinaatistot: Gazebon maailma = radan koordinaatisto (x, y metreinä, z ylös).
Rata alkaa origosta suuntaan +x, joten auto aloittaa pisteestä (0, 0), yaw = 0.

Auto (mitat vastaavat CarModelia, car_model.hpp):
  akseliväli 0.30 m, raideväli 0.24 m, pyörän säde 0.05 m, ohjauskulma ±0.65 rad.
  Ohjaus: gz AckermannSteering ottaa /cmd_vel (Twist: linear.x = nopeus [m/s],
  angular.z = kääntymisnopeus [rad/s]) ja laskee siitä etupyörien kulmat
  (Ackermann-geometria) ja takapyörien nopeudet (takaveto).
  Anturit (vastaavat oikean auton antureita, ks. src/robot/estimator/sensors.hpp):
    /imu            IMU base_linkissä, 100 Hz, gyron kohina ja bias (gz Imu)
    /joint_states   takapyörien nivelnopeudet 100 Hz (gz JointStatePublisher);
                    rr_sim_sensors muuntaa ne pyörien nopeudeksi /wheel_odom
    /scan           2D-lidar (gpu_lidar, Hokuyo UST-10LX:n arvot), 40 Hz
  Seinät radan molemmin puolin (lidar näkee ne): src/robot/localization/track_walls.hpp.
  Tosipaikka: /ground_truth/odom (gz OdometryPublisher, 100 Hz). Säädin ei käytä sitä
    suoraan: se on mittareita varten ja simuloidun paikannuksen pohja (rr_sim_sensors).
Fysiikka (kitka, massat, ohjausservon nopeus) tulee Gazebosta, ei CarModelista:
tämä on se "todellisuus", jota vasten säädintä testataan.
"""

import argparse
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tracklib import load_track  # noqa: E402

# --- Auton mitat (pidä samana kuin CarModel: wheelbase, maxSteer) ---
WHEELBASE = 0.30
TRACK_WIDTH = 0.24          # vasemman ja oikean pyörän keskiöiden väli
WHEEL_RADIUS = 0.05
WHEEL_WIDTH = 0.04
MAX_STEER = 0.65
CHASSIS = (0.45, 0.20, 0.06)  # pituus, leveys, korkeus [m]
CHASSIS_MASS = 3.0
WHEEL_MASS = 0.15
STEER_MASS = 0.05
# Ohjausservo: AckermannSteering kääntää pyöriä nopeudella steer_p_gain * (tavoite - nykyinen),
# eli servon aikavakio on noin 1 / steer_p_gain [s]. 10 -> 0.1 s (lähellä oikeaa RC-servoa).
# Huom: MPC:n malli olettaa saman aikavakion (CarModel::steerTimeConstant, acados.py);
# --steer-gain muuttaa vain Gazeboa, ei säädintä.
STEER_P_GAIN = 10.0
BOUNDARY_SEGMENTS = 300       # radan reunaviivan palat / reuna
# IMU:n gyron kohina. Huom: kopio SensorSpecistä (src/robot/estimator/sensors.hpp:
# gyroNoise, gyroBias); pidä samana. gz arpoo biaksen etumerkin satunnaisesti.
GYRO_NOISE = 0.01   # [rad/s]
GYRO_BIAS = 0.02    # [rad/s]
SENSOR_RATE = 100   # [Hz] IMU ja pyörien nopeudet
# Seinät. Huom: kopio track_walls.hpp:stä (walls::wallOffset, segmentsPerSide, thickness,
# height); pidä samana, muuten partikkelisuotimen kartta ei vastaa Gazebon seiniä.
WALL_OFFSET = 0.3      # [m] radan reunasta
WALL_SEGMENTS = 300    # palaa / puoli
WALL_THICKNESS = 0.10  # [m]
WALL_HEIGHT = 0.30     # [m]
# Lidar. Huom: kopio LidarSpecistä (src/robot/localization/lidar.hpp); pidä samana.
LIDAR_BEAMS = 1081
LIDAR_ANGLE = 2.356194490192345  # [rad] ±135°
LIDAR_RANGE = (0.06, 10.0)       # [m]
LIDAR_RATE = 40                  # [Hz]
LIDAR_NOISE = 0.02               # [m]
LIDAR_FORWARD = 0.10             # [m] base_linkin edellä (= 0.25 m taka-akselin edellä, mountOffset)
LIDAR_UP = 0.08                  # [m] base_linkin yläpuolella (0.16 m maasta)


def box_inertia(m, x, y, z):
    return (m * (y * y + z * z) / 12, m * (x * x + z * z) / 12, m * (x * x + y * y) / 12)


def inertial(m, ixx, iyy, izz):
    return (f"<inertial><mass>{m}</mass><inertia><ixx>{ixx:.6g}</ixx><iyy>{iyy:.6g}</iyy>"
            f"<izz>{izz:.6g}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>")


def wheel_link(name, x, y):
    # Sylinterin akseli on SDF:ssä z; käännetään roll = π/2, jolloin akseli osoittaa y:hyn.
    r, w, m = WHEEL_RADIUS, WHEEL_WIDTH, WHEEL_MASS
    i_axis = m * r * r / 2
    i_other = m * (3 * r * r + w * w) / 12
    geom = f"<geometry><cylinder><radius>{r}</radius><length>{w}</length></cylinder></geometry>"
    return f"""
      <link name="{name}">
        <pose>{x} {y} {r} {math.pi / 2} 0 0</pose>
        {inertial(m, i_other, i_other, i_axis)}
        <collision name="c">{geom}
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="v">{geom}<material><diffuse>0.1 0.1 0.1 1</diffuse></material></visual>
      </link>"""


def steer_link(name, x, y):
    i = STEER_MASS * 0.01 ** 2
    return f"""
      <link name="{name}">
        <pose>{x} {y} {WHEEL_RADIUS} 0 0 0</pose>
        {inertial(STEER_MASS, i, i, i)}
      </link>"""


def car_model(steer_gain=STEER_P_GAIN):
    lx, ly, lz = CHASSIS
    half_wb, half_tw = WHEELBASE / 2, TRACK_WIDTH / 2
    chassis_z = WHEEL_RADIUS + 0.02
    ixx, iyy, izz = box_inertia(CHASSIS_MASS, lx, ly, lz)
    box = f"<geometry><box><size>{lx} {ly} {lz}</size></box></geometry>"
    # Nivelet: takapyörät pyörivät y-akselin ympäri; etupyörillä ensin ohjausnivel (z),
    # sitten pyörimisnivel (y). Akselit annetaan lapsilinkin koordinaatistossa;
    # pyörälinkki on käännetty roll = π/2, joten sen y-akseli on linkin -z.
    return f"""
    <model name="racer">
      <pose>0 0 0.01 0 0 0</pose>
      <link name="base_link">
        <pose>0 0 {chassis_z} 0 0 0</pose>
        {inertial(CHASSIS_MASS, ixx, iyy, izz)}
        <collision name="c">{box}</collision>
        <visual name="v">{box}<material><diffuse>0.1 0.3 0.9 1</diffuse></material></visual>
        <visual name="nose"><pose>{lx / 2 - 0.03} 0 {lz / 2 + 0.01} 0 0 0</pose>
          <geometry><box><size>0.06 0.12 0.02</size></box></geometry>
          <material><diffuse>0.9 0.9 0.9 1</diffuse></material></visual>
        <visual name="lidar_body"><pose>{LIDAR_FORWARD} 0 {LIDAR_UP - 0.02} 0 0 0</pose>
          <geometry><cylinder><radius>0.025</radius><length>0.04</length></cylinder></geometry>
          <material><diffuse>0.1 0.1 0.1 1</diffuse></material></visual>
        <sensor name="lidar" type="gpu_lidar">
          <pose>{LIDAR_FORWARD} 0 {LIDAR_UP} 0 0 0</pose>
          <topic>/scan</topic>
          <update_rate>{LIDAR_RATE}</update_rate>
          <always_on>true</always_on>
          <lidar>
            <scan><horizontal><samples>{LIDAR_BEAMS}</samples><resolution>1</resolution>
              <min_angle>{-LIDAR_ANGLE}</min_angle><max_angle>{LIDAR_ANGLE}</max_angle></horizontal></scan>
            <range><min>{LIDAR_RANGE[0]}</min><max>{LIDAR_RANGE[1]}</max><resolution>0.01</resolution></range>
            <noise><type>gaussian</type><mean>0</mean><stddev>{LIDAR_NOISE}</stddev></noise>
          </lidar>
        </sensor>
        <sensor name="imu" type="imu">
          <always_on>true</always_on>
          <update_rate>{SENSOR_RATE}</update_rate>
          <topic>/imu</topic>
          <imu><angular_velocity><z><noise type="gaussian">
            <mean>0</mean><stddev>{GYRO_NOISE}</stddev>
            <bias_mean>{GYRO_BIAS}</bias_mean><bias_stddev>0</bias_stddev>
          </noise></z></angular_velocity></imu>
        </sensor>
      </link>
      {wheel_link("rear_left_wheel", -half_wb, half_tw)}
      {wheel_link("rear_right_wheel", -half_wb, -half_tw)}
      {steer_link("front_left_steer", half_wb, half_tw)}
      {steer_link("front_right_steer", half_wb, -half_tw)}
      {wheel_link("front_left_wheel", half_wb, half_tw)}
      {wheel_link("front_right_wheel", half_wb, -half_tw)}

      <joint name="rear_left_wheel_joint" type="revolute">
        <parent>base_link</parent><child>rear_left_wheel</child>
        <axis><xyz>0 0 -1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
      </joint>
      <joint name="rear_right_wheel_joint" type="revolute">
        <parent>base_link</parent><child>rear_right_wheel</child>
        <axis><xyz>0 0 -1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
      </joint>
      <joint name="front_left_steering_joint" type="revolute">
        <parent>base_link</parent><child>front_left_steer</child>
        <axis><xyz>0 0 1</xyz><limit><lower>{-MAX_STEER}</lower><upper>{MAX_STEER}</upper></limit></axis>
      </joint>
      <joint name="front_right_steering_joint" type="revolute">
        <parent>base_link</parent><child>front_right_steer</child>
        <axis><xyz>0 0 1</xyz><limit><lower>{-MAX_STEER}</lower><upper>{MAX_STEER}</upper></limit></axis>
      </joint>
      <joint name="front_left_wheel_joint" type="revolute">
        <parent>front_left_steer</parent><child>front_left_wheel</child>
        <axis><xyz>0 0 -1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
      </joint>
      <joint name="front_right_wheel_joint" type="revolute">
        <parent>front_right_steer</parent><child>front_right_wheel</child>
        <axis><xyz>0 0 -1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
      </joint>

      <plugin filename="gz-sim-ackermann-steering-system" name="gz::sim::systems::AckermannSteering">
        <left_joint>rear_left_wheel_joint</left_joint>
        <right_joint>rear_right_wheel_joint</right_joint>
        <left_steering_joint>front_left_steering_joint</left_steering_joint>
        <right_steering_joint>front_right_steering_joint</right_steering_joint>
        <kingpin_width>{TRACK_WIDTH}</kingpin_width>
        <steering_limit>{MAX_STEER}</steering_limit>
        <wheel_base>{WHEELBASE}</wheel_base>
        <wheel_separation>{TRACK_WIDTH}</wheel_separation>
        <wheel_radius>{WHEEL_RADIUS}</wheel_radius>
        <min_velocity>-10</min_velocity>
        <max_velocity>10</max_velocity>
        <min_acceleration>-8</min_acceleration>
        <max_acceleration>8</max_acceleration>
        <steer_p_gain>{steer_gain}</steer_p_gain>
        <topic>/cmd_vel</topic>
      </plugin>
      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
        <odom_frame>odom</odom_frame>
        <robot_base_frame>base_link</robot_base_frame>
        <odom_topic>/ground_truth/odom</odom_topic>
        <dimensions>2</dimensions>
        <odom_publish_frequency>100</odom_publish_frequency>
      </plugin>
      <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
        <topic>/joint_states</topic>
        <joint_name>rear_left_wheel_joint</joint_name>
        <joint_name>rear_right_wheel_joint</joint_name>
        <update_rate>{SENSOR_RATE}</update_rate>
      </plugin>
    </model>"""


class BoxMesh:
    """Monta laatikkoa YHDEKSI mesh-tiedostoksi (OBJ).

    Huom: suorituskyky. Jokainen SDF:n <visual> on oma piirtokutsunsa, ja lidar (gpu_lidar)
    renderöi näkymän useasta kamerasta joka pyyhkäisyllä. 1200 erillistä laatikkoa hidasti
    simulaation Intel-GPU:lla ~4 %:iin reaaliajasta (2026-12-11); yksi mesh / materiaali
    poistaa ongelman. Törmäysmallit pysyvät laatikkoina (niitä ei renderöidä).
    """

    # Laatikon tahkot: normaali ja neljä kulmaa (±1 yksiköissä) vastapäivään ulkoa katsoen.
    FACES = [
        ((1, 0, 0), [(1, -1, -1), (1, 1, -1), (1, 1, 1), (1, -1, 1)]),
        ((-1, 0, 0), [(-1, 1, -1), (-1, -1, -1), (-1, -1, 1), (-1, 1, 1)]),
        ((0, 1, 0), [(1, 1, -1), (-1, 1, -1), (-1, 1, 1), (1, 1, 1)]),
        ((0, -1, 0), [(-1, -1, -1), (1, -1, -1), (1, -1, 1), (-1, -1, 1)]),
        ((0, 0, 1), [(-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1)]),
        ((0, 0, -1), [(-1, 1, -1), (1, 1, -1), (1, -1, -1), (-1, -1, -1)]),
    ]

    def __init__(self):
        self.vertices, self.normals, self.faces = [], [], []

    def add(self, x, y, z, yaw, size):
        """Laatikko: keskipiste (x, y, z), kierto yaw z-akselin ympäri, size = (pituus, leveys, korkeus)."""
        c, s = math.cos(yaw), math.sin(yaw)
        hx, hy, hz = (v / 2 for v in size)
        for (nx, ny, nz), corners in self.FACES:
            self.normals.append((c * nx - s * ny, s * nx + c * ny, nz))
            n = len(self.normals)
            ids = []
            for px, py, pz in corners:
                lx, ly = px * hx, py * hy
                self.vertices.append((x + c * lx - s * ly, y + s * lx + c * ly, z + pz * hz))
                ids.append(len(self.vertices))
            self.faces.append((ids, n))

    def write(self, path):
        lines = [f"v {x:.5f} {y:.5f} {z:.5f}" for x, y, z in self.vertices]
        lines += [f"vn {x:.5f} {y:.5f} {z:.5f}" for x, y, z in self.normals]
        for (a, b, c, d), n in self.faces:  # kaksi kolmiota / tahko
            lines.append(f"f {a}//{n} {b}//{n} {c}//{n}")
            lines.append(f"f {a}//{n} {c}//{n} {d}//{n}")
        Path(path).write_text("\n".join(lines) + "\n", encoding="utf-8")


def mesh_visual(name, path, rgb):
    return (f'<visual name="{name}"><geometry><mesh><uri>file://{Path(path).resolve()}</uri></mesh></geometry>'
            f'<material><diffuse>{rgb} 1</diffuse><ambient>{rgb} 1</ambient></material></visual>')


def track_model(track, mesh_dir):
    """Radan reunaviivat ja lähtöviiva (vain näköä varten): yksi mesh."""
    s = np.linspace(0.0, track.length, BOUNDARY_SEGMENTS + 1)
    lines = BoxMesh()
    for sign in (1, -1):
        edge = track.boundary(s, sign)
        for i in range(BOUNDARY_SEGMENTS):
            a, b = edge[i], edge[i + 1]
            mid, d = (a + b) / 2, b - a
            lines.add(mid[0], mid[1], 0.005, math.atan2(d[1], d[0]), (np.linalg.norm(d) + 0.01, 0.06, 0.01))
    lines_path = Path(mesh_dir) / "track_lines.obj"
    lines.write(lines_path)
    # Lähtöviiva radan alussa (s = 0) poikittain: rata alkaa origosta suuntaan +x, joten
    # vasen reuna on +y. Viivan keskikohta siirretään leveyksien erotuksen verran.
    wl, wr = float(track.width_left(0.0)), float(track.width_right(0.0))
    start = (f'<visual name="start"><pose>0 {(wl - wr) / 2:.3f} 0.006 0 0 0</pose><geometry><box><size>'
             f'0.08 {wl + wr:.3f} 0.01</size></box></geometry>'
             f'<material><diffuse>0.9 0.1 0.1 1</diffuse></material></visual>')
    return ('<model name="track"><static>true</static><link name="lines">'
            + mesh_visual("lines", lines_path, "0.95 0.95 0.95") + start + "</link></model>")


def walls_model(track, mesh_dir):
    """Seinät kuten walls::segments(): kärki i kohdassa s = L i / WALL_SEGMENTS, WALL_OFFSET
    radan reunasta (leveydet vasemmalle ja oikealle erikseen). Yksi laatikko / pala;
    laatikkoa pidennetään paksuuden verran, jotta kaarteen ulkoreunalle ei jää rakoja.
    Näkö JA törmäys: sama yksi mesh (BoxMesh).

    Huom: suorituskyky. 600 erillistä törmäyslaatikkoa = 600 entiteettiä, jotka palvelin käy
    läpi joka askeleella, kun Gazebo-ikkuna on kytketty: ikkunan kanssa simulaatio kulki
    ~0.5–0.7 reaaliajasta. Yksi mesh: ~1.9 (rajoittamattomana), mitattu 2026-12-11."""
    s = np.linspace(0.0, track.length, WALL_SEGMENTS + 1)
    mesh = BoxMesh()
    for sign in (1, -1):
        edge = track.boundary(s, sign, WALL_OFFSET)
        for i in range(WALL_SEGMENTS):
            a, b = edge[i], edge[i + 1]
            mid, d = (a + b) / 2, b - a
            yaw = math.atan2(d[1], d[0])
            size = (np.linalg.norm(d) + WALL_THICKNESS, WALL_THICKNESS, WALL_HEIGHT)
            mesh.add(mid[0], mid[1], WALL_HEIGHT / 2, yaw, size)
    mesh_path = Path(mesh_dir) / "walls.obj"
    mesh.write(mesh_path)
    collision = (f'<collision name="walls_collision"><geometry><mesh><uri>file://{mesh_path.resolve()}</uri></mesh>'
                 f'</geometry></collision>')
    return ('<model name="walls"><static>true</static><link name="walls">'
            + mesh_visual("walls", mesh_path, "0.8 0.35 0.1") + collision + "</link></model>")


def world(track, rtf, steer_gain=STEER_P_GAIN, mesh_dir=Path(__file__).parent):
    return f"""<?xml version="1.0"?>
<!-- GENEROITU: gazebo/make_world.py. Älä muokkaa käsin. -->
<sdf version="1.9">
  <world name="racetrack">
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>{rtf}</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <!-- Lidar (gpu_lidar) tarvitsee renderöinnin; headless-ajossa gz sim --headless-rendering. -->
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material><diffuse>0.35 0.35 0.38 1</diffuse></material></visual>
      </link>
    </model>
    {track_model(track, mesh_dir)}
    {walls_model(track, mesh_dir)}
    {car_model(steer_gain)}
  </world>
</sdf>
"""


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("output", nargs="?", default=str(Path(__file__).with_name("world.sdf")))
    parser.add_argument("--track", type=Path, required=True,
                        help="radan CSV (sama kuin buildin RR_TRACK: build/track_path.txt)")
    parser.add_argument("--rtf", type=float, default=1.0, help="real-time factor (0 = niin nopeasti kuin voi)")
    parser.add_argument("--steer-gain", type=float, default=STEER_P_GAIN,
                        help="ohjausservon P-vahvistus (aikavakio ~ 1/arvo s)")
    args = parser.parse_args()
    # Mesh-tiedostot (walls.obj, track_lines.obj) kirjoitetaan maailman viereen.
    out = Path(args.output)
    out.write_text(world(load_track(args.track), args.rtf, args.steer_gain, out.parent), encoding="utf-8")
    print(f"Maailma kirjoitettu: {args.output}")


if __name__ == "__main__":
    main()
