# roboRacer — mittaukset ja opit

Päivätyt tulokset ja niistä opitut asiat. Nykyinen rakenne on `ARCHITECTURE.md`:ssä, nykyiset
hyväksymisrajat `check.sh`:ssa ja `gazebo/check.sh`:ssa. Luvut pätevät päivänsä koodiin.

## Mittaukset

**Ajo, 30 s, random22**

| Päivä | Ajo | Tulos |
|---|---|---|
| 2026-12-11 | Gazebo, rauhallinen (progress_weight 1), lidar + EKF | 1.51 kierrosta, etäisyys keskiviivasta max 0.22 m, estimointi 2.5–2.8 cm rms; tosipaikalla sama, oma simulaatio 1.510 / 0.18 m |
| 2026-12-13 | Gazebo, kilpa-ajo, rajat 7 / 8.5 m/s² | 2.754 kierrosta, estimointi 2.0 cm, paikannus 1.4 cm rms |
| 2026-12-15 | Gazebo, kilpa-ajo | 2.704 kierrosta, paikannus 1.3 cm rms |
| 2026-12-15 | Oma simulaatio, kilpa-ajo | 3.194 kierrosta; `--dynamic` + estimaattori 3.036 |

**Radan irrotus** (2026-12-11): reunat max 9 cm. Kohinaisesta kartasta irrotetulla random22:lla
kilpa-ajo 2.453 kierrosta / 30 s, alkuperäisellä 2.443.

**Kartoitus, avainkehysten paikkavirhe ja irrotetun radan reunat, rms**

| Päivä | Ajo | random22 | hairpin |
|---|---|---|---|
| 2026-12-11 | oma simulaatio | 4.3 / 5.1 cm | 11.6 / 8.3 cm (pitkä suora) |
| 2026-12-11 | Gazebo | 8.5 / 8.1 cm | 13 / 11 cm, myöhemmin 13–27 cm (vaihtelee) |
| 2026-12-15 | oma simulaatio | 4.7 / 4.3 cm | 11.6 / 8.3 cm |
| 2026-12-15 | Gazebo | 5.2 / 4.8 cm | ei ajettu |

**Koko kisaputki Gazebossa** (2026-12-11, random22, ennen kartan rasteroinnin korjausta):
2.35 kierrosta / 30 s (tunnetulla radalla 2.34), paikannus 9.6 cm rms (tunnetulla kartalla
1.5 cm), tosiseiniin vähintään 0.40 m.

**Paikannus SLAM-kartalla, oma simulaatio, rms** (rasteroinnin korjaus, oppi 17)

| Päivä | Ajo | random22 | hairpin |
|---|---|---|---|
| 2026-12-11 | vanha -> uusi | 5.7 -> 4.5 cm | 19 -> 16 cm |
| 2026-12-11 | kartta tosiasennoista (`mapping_lap --truth-poses`) | 1.0 cm | 3.9 cm |
| 2026-12-15 | vanha -> uusi, rajat 7 / 8.5 | 5.2 -> 4.4 cm | 18.8 -> 13.6 cm |
| 2026-12-15 | sama, `--dynamic` | 5.2 -> 4.6 cm | 16.5 -> 16.2 cm |

Tosiasennoista rakennettu kartta on yhtä hyvä kuin tunnettu, joten jäljellä oleva virhe tulee
SLAMin asentovirheestä.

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

