# roboRacer — arkkitehtuuri

F1TENTH-tyyppinen auto: MPCC-säädin (acados), tilaestimointi (EKF), lidar-paikannus
(partikkelisuodin), oma SLAM kartoituskierrokselle ja radan irrotus kartasta. Sama säädin
ja estimointi ajetaan omassa simulaatiossa (raylib), headless-tarkistuksessa ja Gazebossa
(ROS 2), ja ROS-solmut on tehty ajettaviksi sellaisenaan oikeassa autossa.

Koordinaatistot: auton asento taka-akselilla (CarModel), `base_link` auton keskellä
(0.15 m edellä). Radan / kartan origo = auton lähtöpaikka, suunta +x.

Tarkistus: `./check.sh` (oma simulaatio, kaikki radat, kartoitus) ja `gazebo/check.sh`.
Koodin kommentit ja tämä dokumentti ovat suomeksi; ks. README.md (englanniksi).

## Gazebo

```
gz sim --/scan, /imu --------------------> bridge --> rr_localization (ParticleFilter) --/pose--+
gz sim --/imu ---------------------------> bridge --> rr_mpc_node (CarEstimator + acadosNMPC) <-+
gz sim --/joint_states, /ground_truth/odom -> bridge --> rr_sim_sensors --/wheel_odom--> (molemmat)
gz sim <--/cmd_vel------------------------- bridge <-- rr_mpc_node
```

- Koodi: `gazebo/` (`make_world.py`, `mpc_node.cpp`, `localization_node.cpp`,
  `sim_sensors_node.cpp`, `run.sh`, `check.sh`).
- Rata ja seinät tulevat samasta CSV:stä (`tracklib.py`, ks. "Radat"), joten Gazebo-, MPC-,
  kartta- ja raylib-rata ovat samat. Seinät: `src/robot/localization/track_walls.hpp`
  (Gazebo-kopio `make_world.py`:ssä). `run.sh --build <dir>` ajaa sen buildin radalla.
- Säädin, estimaattori ja partikkelisuodin ovat samat luokat kuin omassa simulaatiossa.
  `rr_mpc_node` ja `rr_localization` käyttävät vain oikean auton anturiaiheita (`/scan`,
  `/imu`, `/wheel_odom`); oikeassa autossa vain `rr_sim_sensors` vaihtuu VESC-ajuriin.
  `/ground_truth/odom` on vain mittareille (ja `--localization truth` -vertailulle).
- Ohjaussilmukan tahdittaa `/imu` (100 Hz, dt aikaleimoista), ei `/clock`-ajastin.
- Gazebo-palvelin ja -ikkuna ovat erilliset prosessit: palvelin renderöi lidarin aina
  NVIDIAlla ilman ikkunaa (EGL, `--headless-rendering`), ikkuna oletuksena Intelillä.
- Headless-ajo eristetään (`GZ_PARTITION`, `ROS_DOMAIN_ID`), joten tarkistus voi ajaa
  samaan aikaan auki olevan Gazebo-ikkunan kanssa.
- Tulos 30 s (lidar + EKF): 1.509–1.510 kierrosta, suurin etäisyys 0.22 m, estimointivirhe
  2.5–2.8 cm RMS. Tosipaikalla (`run.sh --state-source ground_truth`) 1.510 / 0.22 m;
  oma simulaatio 1.510 / 0.179 m.

## Radat

Rata on dataa: `tracks/<nimi>.csv`, rivit `x, y, w_right, w_left` (keskiviiva
ja reunojen etäisyydet oikealle / vasemmalle, F1TENTH/TUM-muoto). `tracklib.py` sovittaa
periodisen kuutiosplinin kaarenpituusparametrilla (0.5 m solmut, valinnainen tasoitus
kohinaiselle datalle), normalisoi lähdön origoon suuntaan +x ja tarkistaa geometrian
(kääntösäde, sisäseinä ei mene ristiin, kaukaiset osuudet eivät leikkaa).

```
tracks/x.csv --tracklib--> build/generated/track_data.hpp --> track.hpp (C++: s [m], leveydet)
             --tracklib--> build/acados/c_generated_code     (solver: rata leivottu, ~40 s)
             --tracklib--> gazebo/world.sdf (make_world.py: reunaviivat, seinät)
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
  reunaviivojen vertailu (check.sh). 2026-12-11: reunat max 9 cm; kohinaisesta kartasta
  irrotetulla random22:lla kilpa-ajo 2.453 kierrosta / 30 s (alkuperäinen 2.443).

## Kartoituskierros ja SLAM

```
lidar 40 Hz ----+--> GapFollower (follow the gap, ei karttaa) --> ajo
pyörät + gyro --+--> Slam: avainkehys 0.25 m -> sovitus paikalliseen karttaan (odometria priorina)
                         -> silmukan sulkeminen (raakahaku + GN) -> PoseGraph (harva GN)
                         -> buildMap (log-odds) -> map.yaml + map.pgm --> trackextract.py --> rata.csv
```

- Koodi: `src/robot/slam/` (`scan_matcher.hpp`, `pose_graph.hpp`, `slam.hpp`),
  `src/robot/mapping/gap_follower.hpp`, ajo omassa simulaatiossa `tools/mapping_lap.cpp`
  (check.sh: kaikki radat). Yhteiset: `localization/pose2d.hpp`, `distance_transform.hpp`.
- Kartan origo = auton lähtöasento (taka-akseli). Omassa simulaatiossa ja Gazebossa se on
  radan origo, joten irrotettu rata, kartta ja tosirata ovat samassa kehyksessä.
- Gyron bias kalibroidaan 1 s paikallaan ennen lähtöä.
- 2026-12-11: random22 avainkehykset 4.3 cm rms, hairpin 11.6 cm (pitkä suora); SLAM-
  kartasta irrotetun radan reunat rms 5.1 / 8.3 cm.
- Gazebo: `rr_mapping` (`gazebo/mapping_node.cpp`, `run.sh --mapping`) ajaa saman koodin
  Gazebon antureista. Odometria syötetään SLAMille vain pyyhkäisyn aikaleimaan asti
  (pyyhkäisy saapuu myöhässä). `--csv` tallentaa SLAMin syötteet; `build/slam_replay`
  toistaa ne ilman Gazeboa (sama tulos, diagnostiikka ja viritys).
- Koko putki: `gazebo/slam_race.sh [--track tracks/x.csv]`: kartoituskierros -> rata
  kartasta -> solveri -> kisa todellisessa maailmassa (`--world-track`), partikkelisuodin
  SLAM-kartalla (`--map`, `OccupancyMap::fromMapServer`). 2026-12-11 random22: kartoitus
  8.5 cm rms, reunat 8.1 / 18.8 cm; kisa 2.35 kierrosta / 30 s (tunnetulla radalla 2.34),
  paikannus 9.6 cm rms (tunnetulla kartalla 1.5 cm), tosiseiniin vähintään 0.40 m.
  Hairpin: kartoitus 13 cm rms, reunat 11 / 29 cm.
- Paikannus SLAM-kartalla (oma simulaattori: `mpc_benchmark 30 - lidar 8 200 0.15 kartta.yaml`;
  tulostaa myös virheen ajosuuntaan / sivulle). 2026-12-11 kartan rasterointi korjattu
  (ks. opitut 17): random22 5.7 -> 4.5 cm rms, hairpin 19 -> 16 cm. Tosiasennoista
  rakennetulla kartalla (`RR_MAP_TRUTH_POSES=1 mapping_lap`) 1.0 / 3.9 cm eli kuten
  tunnetulla kartalla: jäljellä oleva virhe tulee SLAMin asentovirheestä.
  2026-12-15 MPC-rajoilla 7 / 8.5 vanha -> uusi rasterointi: random22 5.2 -> 4.4 cm
  (`--dynamic` 5.2 -> 4.6), hairpin 18.8 -> 13.6 cm (`--dynamic` 16.5 -> 16.2).
- AVOIN: hairpin + `--dynamic` + estimaattori ajaa ulos rajoilla 7 / 8.5 (30 s: estimated
  130 ja lidar 306..579 käytävärikettä, lidar myös solverivirheitä), tositilalla ei.
  Rajat haettiin random22:lla, ja `check.sh` ajaa dynaamisen fysiikan vain sillä.
- AVOIN: SLAMin etuosan kulmaharha. Gazebon hairpin-lokeilla gyrossa jää ~−1 mrad/s bias,
  ja pyyhkäisysovituksella on oma, suurempi kulmaharha (väljä kulmapriori: −0.2 rad /
  kierros), joten tiukka priori seuraa gyroa. Gazebon hairpin-kartoitus vaihtelee 13–27 cm,
  ja huonoimmalla kartalla radan irrotus epäonnistui (sisäseinä ristiin). Tiheämpi kenttä
  (kaikki säteet + interpolointi) ei auttanut. Diagnostiikka: `RR_SLAM_LOG` (mapping_lap)
  ja `SLAM_ODOM`, `SLAM_NO_LOOP` (slam_replay).

## Tilaestimointi (`src/robot/estimator/`)

- `sensors.hpp`: `SensorSpec` (kaikki anturikohinat yhdessä paikassa; Gazebon IMU-kohina
  on kopioitu `make_world.py`:hin) ja `SimulatedSensors` omaan simulaatioon (kiinteä siemen).
- `car_estimator.hpp`: EKF, tila [px, py, yaw, v, gyroBias]. Gyro on ennustuksen
  sisääntulo; korjaukset pyörien nopeudesta (100 Hz) ja paikannuksesta (20 Hz, base_link,
  siirto taka-akselille mittausmallissa). Jacobiaani `s::linearize`:lla.
- Paikannuksen mittausmalli ottaa viiveen huomioon: `updatePose(..., age)` siirtää
  mittauksen nykyhetkeen.
- Tarkistus: `mpc_benchmark 30 - estimated` ja `- lidar` (deterministisiä) ja Gazebo-check.

## Lidar-paikannus (`src/robot/localization/`)

- `lidar.hpp`: `LidarSpec` (Hokuyo UST-10LX: 270°, 1081 sädettä, 40 Hz, 10 m, 2 cm kohina,
  0.25 m taka-akselin edellä; Gazebo-kopio `make_world.py`:ssä) ja `SimulatedLidar`
  (tarkka leikkaus seinäpintoja vasten, omaan simulaatioon).
- `occupancy_map.hpp`: 5 cm ruudukko + tarkka etäisyysmuunnos (EDT); säteenheitto
  hyppimällä etäisyyden verran ja puolittamalla viimeinen hyppy (~0.5 µs / säde).
- `particle_filter.hpp`: MCL, 800 partikkelia, 60 sädettä, sädemalli (Gauss + tasainen),
  systemaattinen uudelleenotanta. ~7–20 ms / pyyhkäisy. Pyyhkäisyn viive kompensoidaan
  (`motionSinceScan`).
- `tools/localization_check.cpp`: kartan säteenheitto vs. tarkka geometria (checkissä).
- Ei vielä: globaali paikannus (alkupaikka annetaan), toipuminen kaappauksesta, SLAM-kartan
  lataus (map_server), viiveen mallinnus omassa simulaatiossa.

## Opit siirrosta Gazeboon (pätevät myös oikeaan autoon)

1. **Suuntakulman kääre.** Tilaestimaatti antaa yaw ∈ [−π, π]; MPC:n lämmin aloitus
   on jatkuvassa kulmassa. Hyppy ±π:ssä kaatoi SQP-RTI:n joka kerta. Korjattu
   säätimeen (`acadosNMPC::unwrapYaw`).
2. **Vertailupiste.** Polkupyörämallin paikka on taka-akselilla, Gazebon odometria
   keskipisteessä (L/2 edellä). Solmu siirtää paikan taka-akselille.
3. **Ohjauksen merkitys.** MPC:n "kiihtyvyys" sisältää mallin vastukset. Kun auto
   ottaa nopeuskomennon, komento integroidaan CarModelin derivaatalla, ei pelkällä a:lla.
4. 50 ms ohjausviive ei yksinään haitannut (testattu omassa simulaatiossa).
5. **Älä tahdista säädintä /clockilla.** Noin joka toisessa headless-ajossa
   ros_gz_bridge ei välittänyt `/clock`-aihetta (muut aiheet kulkivat), jolloin
   sim-ajan ajastin ei lauennut. Anturin (IMU) tahdistus toimii myös oikeassa autossa.
6. **Viive on suurin virhelähde.** Gazebossa lidar-paikka jäi ~18 ms jälkeen (7 cm
   kulkusuunnassa, sivuttain vain 4 mm). Pyyhkäisyhetken ja nykyhetken välinen liike
   odometriasta + mittauksen siirto EKF:ssä pudotti virheen 6.6 cm -> 2.7 cm.
7. **Säteenheiton harha.** Viimeinen etäisyyshyppy meni solun verran seinän sisään:
   säteet 2.5 cm liian pitkiä. Löytyi vertaamalla Gazebon pyyhkäisyä karttaan samasta paikasta.
8. **Seinän paksuus.** Simuloidun lidarin pitää osua seinän pintaan, ei keskilinjaan:
   seinän suuntaiset säteet muuten livahtavat ohi.
9. **Piirtokutsut ja GPU (WSL2).** gpu_lidar renderöi koko näkymän joka pyyhkäisyllä.
   1200 erillistä visualia oli Intelillä pullonkaula (meshiksi yhdistäminen 7× nopeampi).
   Loput ~90 ms / kuva Intelillä on kiinteä kustannus (ei riipu säteistä), NVIDIAlla ei.
   Simulaation tulos ei riipu nopeudesta, koska kaikki kulkee sim-ajassa.
10. **Ikkunan hitaus = entiteetit, ei GPU.** Gazebo-ikkuna hidasti palvelimen RTF:n
    ~0.5:een myös ilman lidaria ja reaaliaikarajaa. Syy: 600 seinän törmäyslaatikkoa
    (entiteettiä). Yksi mesh-törmäysmalli + kevyt `gui.config`: RTF 0.88 ikkunan kanssa.
    Mittaa ennen kuin arvaat: `rr_mpc_node` tulostaa RTF:n.
11. **Kilpavauhti paljastaa mallivirheet, joita rauhallinen ajo ei näe.** Painolla 8 oma
    (ideaalinen) simulaatio ajoi ideaalilinjaa, mutta Gazebossa auto ajoi seinään kolmesta
    syystä: pito (jarrutus + kaarre yli μg), takapyöräjarrutus (lukitus, pyörähdys) ja
    ohjausservon 0.1 s viive (pääsyy: liian tiukka ennustettu linja). Diagnoosi Gazebon
    csv:stä: sivuluisto ≈ 0° ennen törmäystä -> ei liukumista vaan mallivirhe; nopeampi
    servo (`--steer-gain 40`) poisti törmäykset -> viive. Korjaus malliin, ei marginaaleihin.
12. **Vertaa virhe samaan hetkeen.** Gazebon paikannusvirhe näytti kilpavauhdissa
    10 cm:ltä, koska /pose (pyyhkäisyhetki) verrattiin uusimpaan tosipaikkaan: 7 m/s × 15 ms
    ≈ 10 cm. Samalla aikaleimalla 1.3 cm. Sama EKF:lle (tosipaikka ~6 ms vanha): 4 -> 2.3 cm.
    Todellinen jäljelle jäävä virhe: jarrutuksessa pyöräanturi näyttää ~0.27 m/s liian vähän
    (takapyörät luistavat).
13. **Muuttujan yksikkö muuttaa virityksen.** Kun MPC:n etenemismuuttuja vaihdettiin
    radiaaneista metreiksi, kaikki painot oli skaalattu oikein, mutta rauhallinen ajo
    hidastui 1.9 / 3.4 kierrokseen: Levenberg–Marquardt-regularisointi on yksikköä kohden.
    Korjaus: solverin sisäinen skaala (kProgressScale), ulospäin metrit.
14. **Sovitus ei saa vetää kohti tuntematonta.** SLAMin pyyhkäisysovitus jäi joka
    avainkehyksellä jälkeen: uudet seinänpätkät (ei vielä kartassa) vetivät kohti tunnetun
    seinän päätä. Kaukaiset pisteet (> 0.15 m) hylätään. Lisäksi gyro on avainkehysten
    välillä sovitusta tarkempi: väljä kulmapriori päästi kulman ajautumaan 0.4 rad / kierros.
15. **Degeneroitunut silmukan sulkeminen.** Pitkällä suoralla pyyhkäisy ei rajoita
    ajosuuntaa; hyväksytty sulkeminen siirsi hiusneulakartan 0.66 m. Ehtolukuraja (0.3).
16. **Hidas callback hukkaa anturiviestejä.** Gazebossa kartta hajosi kohdassa, jossa
    silmukan raakahaku alkoi (520 ms / avainkehys): ROS-jono (syvyys 5) vuoti yli, IMU-
    viestejä hukkui ja odometria katkesi. Löytyi toistamalla tallennettu loki
    (slam_replay) ilman Gazeboa. Korjaus: harvempi haku (0.1 m / 0.02 rad, joka 3.
    avainkehys, max ~90 ms) ja syvä jono (1000). Mittaa callbackin kesto.
17. **Kartan rasterointi siirsi seiniä.** Lidarin kohina vie osumia seinän eteen; kun osuman
    log-odds (0.85) painoi ohitusta (−0.4) enemmän ja solu oli 5 cm, seinän eteen kasvoi
    varattuja soluja ja kartan säteet olivat keskimäärin 5.9 cm liian lyhyitä. Partikkeli-
    suodin ajautui. Korjaus: ohitus −1.1, solu 2.5 cm (harha −0.8 cm). Erota kartan virhe
    asentovirheestä rakentamalla kartta tosiasennoista.

