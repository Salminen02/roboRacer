# roboRacer — arkkitehtuuri

F1TENTH-tyyppinen auto: MPCC-säädin (acados), tilaestimointi (EKF), lidar-paikannus
(partikkelisuodin), oma SLAM kartoituskierrokselle ja radan irrotus kartasta. Sama säädin
ja estimointi ajetaan omassa simulaatiossa (raylib), headless-tarkistuksessa ja Gazebossa
(ROS 2), ja ROS-solmut on tehty ajettaviksi sellaisenaan oikeassa autossa.

Koordinaatistot: auton asento taka-akselilla (CarModel), `base_link` auton keskellä
(0.15 m edellä). Radan / kartan origo = auton lähtöpaikka, suunta +x.

Muut dokumentit: säätimen muotoilu `MPC.md`, mittaustulokset ja opit `docs/HISTORY.md`.
Yhteiset vakiot (auto, MPC:n rajat, seinät, anturit): `constants.py`; C++:n oletusarvot
tarkistetaan sitä vasten (`tools/model_consistency`).

Tarkistus: `./check.sh` (oma simulaatio, kaikki radat, kartoitus) ja `gazebo/check.sh`.
Koodin kommentit ja tämä dokumentti ovat suomeksi; ks. README.md (englanniksi).

## Ajosilmukka

Auto on vaihdettavissa, säätö ja estimointi eivät. Taajuudet ovat simulaatioaikaa.

```mermaid
flowchart LR
    subgraph plant["Auto (yksi näistä)"]
        own["oma simulaatio<br/>CarModel tai CarDynamicsModel"]
        gazebo["Gazebo"]
        real["oikea auto<br/>(ei vielä ajettu)"]
    end

    pf["ParticleFilter<br/>paikka kartalla"]
    ekf["CarEstimator (EKF)<br/>paikka, suunta, nopeus, gyron bias"]
    mpc["acadosNMPC (MPCC)<br/>horisontti 5 s"]
    worldmap[("kartta<br/>seinistä tai SLAMista")]
    track[("rata<br/>leivottu solveriin")]

    plant -->|"lidar 40 Hz"| pf
    plant -->|"gyro ja pyörät 100 Hz"| pf
    plant -->|"gyro ja pyörät 100 Hz"| ekf
    worldmap --> pf
    pf -->|"paikka 40 Hz"| ekf
    ekf -->|"tila 100 Hz"| mpc
    track --> mpc
    mpc -->|"kiihtyvyys ja ohjausnopeus<br/>ratkaisu 20 Hz, välillä pito"| plant
```

- Kaikki ajotavat eivät käytä koko ketjua. `./build/roboRacer` (kaksi autoa) sekä
  `mpc_benchmark`in `normal` ja `offset` antavat säätimelle todellisen tilan. `estimated`
  käyttää EKF:ää ja kohinaista tosipaikkaa (20 Hz), `lidar` ja Gazebo koko ketjua.
- Gazebossa `rr_mpc_node` integroi MPC:n ohjauksen nopeus- ja ohjauskulmakomennoksi.

## Gazebo

```mermaid
flowchart LR
    subgraph simonly["Vain simulaatiossa"]
        gz["gz sim + ros_gz_bridge"]
        sens["rr_sim_sensors"]
    end
    subgraph car["Samat solmut oikeassa autossa"]
        loc["rr_localization<br/>(kisa)"]
        mpc["rr_mpc_node<br/>(kisa)"]
        mapping["rr_mapping<br/>(kartoituskierros)"]
    end

    gz -->|"/joint_states"| sens
    gz -->|"/scan, /imu"| loc
    gz -->|"/imu (tahdistaa silmukan)"| mpc
    gz -->|"/scan, /imu"| mapping
    sens -->|"/wheel_odom"| loc
    sens -->|"/wheel_odom"| mpc
    sens -->|"/wheel_odom"| mapping
    loc -->|"/pose"| mpc
    mpc -->|"/cmd_vel"| gz
    mapping -->|"/cmd_vel"| gz
    gz -.->|"/ground_truth/odom (vain mittarit)"| mpc
    gz -.->|"/ground_truth/odom (vain mittarit)"| mapping
```

Kisassa ajavat `rr_localization` ja `rr_mpc_node`, kartoituskierroksella (`--mapping`) vain
`rr_mapping`. Kaksi vertailutilaa käyttää tosipaikkaa muuhunkin kuin mittareihin:
`--localization truth` (`rr_sim_sensors` julkaisee `/pose`:n) ja `--state-source ground_truth`.

- Koodi: `gazebo/` (`make_world.py`, `mpc_node.cpp`, `localization_node.cpp`,
  `sim_sensors_node.cpp`, `run.sh`, `check.sh`).
- Rata ja seinät tulevat samasta CSV:stä (`tracklib.py`, ks. "Radat"), joten Gazebo-, MPC-,
  kartta- ja raylib-rata ovat samat. Seinät: `src/robot/localization/track_walls.hpp`
  ja `make_world.py`, mitat `constants.py`:stä. `run.sh --build <dir>` ajaa sen buildin radalla.
- Säädin, estimaattori ja partikkelisuodin ovat samat luokat kuin omassa simulaatiossa.
  `rr_mpc_node` ja `rr_localization` käyttävät vain oikean auton anturiaiheita (`/scan`,
  `/imu`, `/wheel_odom`); oikeassa autossa vain `rr_sim_sensors` vaihtuu VESC-ajuriin.
  `/ground_truth/odom` on vain mittareille (ja `--localization truth` -vertailulle).
- Ohjaussilmukan tahdittaa `/imu` (100 Hz, dt aikaleimoista), ei `/clock`-ajastin.
- Gazebo-palvelin ja -ikkuna ovat erilliset prosessit: palvelin renderöi lidarin aina
  NVIDIAlla ilman ikkunaa (EGL, `--headless-rendering`), ikkuna valinnan `--gpu` mukaan
  (oletus `nvidia`).
- Headless-ajo eristetään (`GZ_PARTITION`, `ROS_DOMAIN_ID`), joten tarkistus voi ajaa
  samaan aikaan auki olevan Gazebo-ikkunan kanssa.

## Radat

Rata on dataa: `tracks/<nimi>.csv`, rivit `x, y, w_right, w_left` (keskiviiva
ja reunojen etäisyydet oikealle / vasemmalle, F1TENTH/TUM-muoto). `tracklib.py` sovittaa
periodisen kuutiosplinin kaarenpituusparametrilla (0.5 m solmut, valinnainen tasoitus
kohinaiselle datalle), normalisoi lähdön origoon suuntaan +x ja tarkistaa geometrian
(kääntösäde, sisäseinä ei mene ristiin, kaukaiset osuudet eivät leikkaa).

```mermaid
flowchart LR
    csv[("tracks/x.csv")] --> lib["tracklib.py<br/>spline ja geometriatarkistus"]
    lib --> hpp["build/generated/track_data.hpp<br/>C++: track.hpp"]
    lib -->|"acados.py, ~40 s"| solver["build/acados/c_generated_code<br/>solveri, rata leivottuna"]
    lib -->|"make_world.py"| world["gazebo/world.sdf<br/>viivat ja seinät"]
```

- Rata valitaan buildille: `cmake -B build_x -DRR_TRACK=$PWD/tracks/x.csv`. Rata leivotaan
  solveriin kokonaisena (kilpailussa kartoituskierros -> rata -> generointi ennen kisaa).
- Solverin etenemismuuttuja: `theta = s / kProgressScale` (8.83 m / yksikkö, kiinteä).
  Metreinä suoraan LM-regularisointi (10) jarrutti etenemistä ~78-kertaisesti.
- Radan käytävä MPC:ssä: etumerkillinen sivuetäisyys kaistan keskeltä
  ((w_left − w_right)/2), puolileveys (w_left + w_right)/2 − trackMargin (0.15 m).
- `tools/make_tracks.py` generoi esimerkkiradat: `random22` (alkuperäinen arvottu,
  `splineTest.py`, poistettu) ja `hairpin` (epäsymmetriset leveydet, hiusneula, S-mutka).
- Rata kartasta: `trackextract.py kartta.yaml -o tracks/x.csv` (ROS map_server -kartta,
  YAML + PGM). Keskiviiva = etäisyysmuunnoksen harjanne (seinien puoliväli), leveydet
  poikkileikkauksista − `wall_clearance` (0.25 m = seinän pinta Gazebossa), tasoitettu.
  Tulos-CSV on kartan kehyksessä (`# tracklib: frame=map`, ei normalisointia), jotta
  rata, SLAM-kartta ja paikannus ovat samassa koordinaatistossa.
  `tools/extract_check.py`: tunnettu rata -> ideaali / kohinainen kartta -> irrotus ->
  reunaviivojen vertailu (check.sh).

## Kartoituskierros ja SLAM

Koko putki tuntemattomasta radasta kisaan (`gazebo/slam_race.sh`):

```mermaid
flowchart TB
    subgraph lap["Vaihe 1: kartoituskierros (rr_mapping, omassa simulaatiossa mapping_lap)"]
        lidar["lidar"] --> gap["GapFollower<br/>ajaa ilman karttaa"]
        lidar --> match["pyyhkäisyn sovitus paikalliseen karttaan<br/>avainkehys 0.25 m välein"]
        odom["gyro ja pyörät"] -->|"odometria priorina"| match
        match --> closure["silmukan sulkeminen<br/>raakahaku + Gauss-Newton"]
        closure --> pgraph["PoseGraph<br/>asentojen optimointi"]
        pgraph --> build["buildMap<br/>log-odds, solu 2.5 cm"]
    end

    build --> mapfile[("map.yaml + map.pgm")]
    mapfile --> extract["Vaihe 2: trackextract.py<br/>keskiviiva ja leveydet"]
    extract --> csv[("track.csv")]
    csv --> solver["Vaihe 3: CMake + acados<br/>solveri tälle radalle, ~40 s"]
    solver --> race["Vaihe 4: kisa<br/>rr_mpc_node + rr_localization"]
    mapfile -->|"paikannuskartta"| race
```

- Koodi: `src/robot/slam/` (`scan_matcher.hpp`, `pose_graph.hpp`, `slam.hpp`),
  `src/robot/mapping/gap_follower.hpp`, ajo omassa simulaatiossa `tools/mapping_lap.cpp`
  (check.sh: kaikki radat). Yhteiset: `localization/pose2d.hpp`, `distance_transform.hpp`.
- Kartan origo = auton lähtöasento (taka-akseli). Omassa simulaatiossa ja Gazebossa se on
  radan origo, joten irrotettu rata, kartta ja tosirata ovat samassa kehyksessä.
- Gyron bias kalibroidaan 1 s paikallaan ennen lähtöä.
- Gazebo: `rr_mapping` (`gazebo/mapping_node.cpp`, `run.sh --mapping`) ajaa saman koodin
  Gazebon antureista. Odometria syötetään SLAMille vain pyyhkäisyn aikaleimaan asti
  (pyyhkäisy saapuu myöhässä). `--csv` tallentaa SLAMin syötteet; `build/slam_replay`
  toistaa ne ilman Gazeboa (sama tulos, diagnostiikka ja viritys).
- Koko putki: `gazebo/slam_race.sh [--track tracks/x.csv]`: kartoituskierros -> rata
  kartasta -> solveri -> kisa todellisessa maailmassa (`--world-track`), partikkelisuodin
  SLAM-kartalla (`--map`, `OccupancyMap::fromMapServer`).
- AVOIN: hairpin + `--dynamic` + estimaattori ajaa ulos rajoilla 7 / 8.5 (30 s: estimated
  130 ja lidar 306..579 käytävärikettä, lidar myös solverivirheitä), tositilalla ei.
  Rajat haettiin random22:lla, ja `check.sh` ajaa dynaamisen fysiikan vain sillä.
- AVOIN: SLAMin etuosan kulmaharha. Gazebon hairpin-lokeilla gyrossa jää ~−1 mrad/s bias,
  ja pyyhkäisysovituksella on oma, suurempi kulmaharha (väljä kulmapriori: −0.2 rad /
  kierros), joten tiukka priori seuraa gyroa. Gazebon hairpin-kartoitus vaihtelee 13–27 cm,
  ja huonoimmalla kartalla radan irrotus epäonnistui (sisäseinä ristiin). Tiheämpi kenttä
  (kaikki säteet + interpolointi) ei auttanut. Diagnostiikka: `mapping_lap --log`
  ja `--truth-poses`, `slam_replay --odom-std`, `--no-loop` ja `--all-keyframes`.

## Tilaestimointi (`src/robot/estimator/`)

- `sensors.hpp`: `SensorSpec` (anturikohinat; Gazeboon samat `constants.py`:stä) ja
  `SimulatedSensors` omaan simulaatioon (kiinteä siemen).
- `car_estimator.hpp`: EKF, tila [px, py, yaw, v, gyroBias]. Gyro on ennustuksen
  sisääntulo; korjaukset pyörien nopeudesta (100 Hz) ja paikannuksesta
  (lidar 40 Hz tai simuloitu 20 Hz; base_link, siirto taka-akselille mittausmallissa). Jacobiaani `s::linearize`:lla.
- Paikannuksen mittausmalli ottaa viiveen huomioon: `updatePose(..., age)` siirtää
  mittauksen nykyhetkeen.
- Tarkistus: `mpc_benchmark --scenario estimated` ja `lidar` (deterministisiä) ja Gazebo-check.

## Lidar-paikannus (`src/robot/localization/`)

- `lidar.hpp`: `LidarSpec` (Hokuyo UST-10LX: 270°, 1081 sädettä, 40 Hz, 10 m, 2 cm kohina,
  0.25 m taka-akselin edellä) ja `SimulatedLidar` (tarkka leikkaus seinäpintoja vasten,
  omaan simulaatioon).
- `occupancy_map.hpp`: ruudukko seinistä (5 cm) tai SLAM-kartasta (map_server, 2.5 cm) +
  tarkka etäisyysmuunnos (EDT); säteenheitto hyppimällä etäisyyden verran ja puolittamalla viimeinen hyppy (~0.5 µs / säde).
- `particle_filter.hpp`: MCL, 800 partikkelia, 60 sädettä, sädemalli (Gauss + tasainen),
  systemaattinen uudelleenotanta. ~7–20 ms / pyyhkäisy. Pyyhkäisyn viive kompensoidaan
  (`motionSinceScan`).
- `tools/localization_check.cpp`: kartan säteenheitto vs. tarkka geometria (checkissä).
- Ei vielä: globaali paikannus (alkupaikka annetaan), toipuminen kaappauksesta, viiveen
  mallinnus omassa simulaatiossa.
