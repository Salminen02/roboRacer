# MPC:n mittausajo

Solveri, grafiikka, vertailu ja Gazebo käyttävät samaa rataa: CSV-tiedosto
`tracks/<nimi>.csv` (`tracklib.py`, ks. `docs/ARCHITECTURE.md` -> Radat). Solverin
generointi sisällyttää radan sen C-koodiin build-hakemistoon. Rata valitaan
CMake-muuttujalla `RR_TRACK`; sen vaihtaminen generoi ja kääntää solverin uudelleen.
Huom: alla oleva teksti on osin vanhentunut (make, leveyskaava); ajantasainen käyttö:
`sim.yaml` ja `check.sh`.

Generoi ratkaisija ja käännä graafinen simulaattori komennolla `make`. Acadosin
asennuskansion voi tarvittaessa antaa muodossa `make ACADOS_DIR=/polku/acadosiin`.
Generointiin tarvitaan kyseiseen acados-asennukseen sopiva `acados_template`,
CasADi, NumPy, SciPy ja Matplotlib.

Ilman grafiikkaa ajettava vertailu:

```sh
make benchmark
./mpc_benchmark 100 ajo.csv
```

Ensimmäinen argumentti on simulaation kesto sekunteina ja toinen valinnainen
CSV-lokitiedosto. Yhteenveto näyttää kierrosajat, suurimman keskiviivapoikkeaman,
sivuttaiskiihtyvyyden, rajanylitysten näytemäärät sekä ratkaisujen virheet ja
suurimman ohjauslaskennan ajan. Ensimmäinen kierros sisältää lähdön paikaltaan.
Keskiviivan etäisyys kuvaa auton keskipistettä, ei koko auton korin pysymistä radalla.
Kolmas valinnainen argumentti `offset` aloittaa kolme metriä keskiviivasta
nopeudella 8 m/s: `./mpc_benchmark 100 offset.csv offset`.

MPC ennakoi 5 sekuntia ja ohjaa 50 ms:n välein. Etenemisen palkkio ohjaa
hakemaan nopeaa ajolinjaa; poikittaisvirheen ja ohjausnopeuden kustannukset
rauhoittavat liikettä. Radan puolileveys vaihtelee kahden siniaallon sekä
kierroksen puoliväliin sijoitetun paikallisen Gaussin muotoisen kavennuksen mukaan;
keskipisteelle sallittu poikkeama on puolileveys miinus 0,1 metriä nykyisellä
`maxPathDistance`-asetuksella (6,9 m nimellisellä 7 m:n puolileveydellä).
Tämä marginaali ei takaa auton korin pysymistä radalla. Sivuttaiskiihtyvyyden
tavoiteraja on 9 m/s². Molemmat
rajat ovat pehmeitä, joten optimointi voi ylittää ne ja ylitykset on tarkistettava
mittausajosta. Ratkaisimen virheessä auto jarruttaa ja ennustereitti poistetaan.

Graafisessa simulaattorissa on kaksi autoa, joilla on omat solveri-instanssit
ja eri lähtöpisteet. Autokohtaisia nopeusrajoja, etenemisen palkkiota ja
turvaetäisyyttä voi muokata `carSettings`-taulukosta tiedostossa
`src/simulation/sim.cpp`. Kumpikin solveri käyttää vastustajan edellistä
ennustetta, joka kohdistetaan nykyhetkeen ja siirretään vastaamaan mitattua
sijaintia. Ennusteen lopun yli jatketaan sen viimeisellä nopeusvektorilla.
Jos ennustetta ei ole tai se on yli 0,2 sekuntia vanha, käytetään vastustajan
nykyisen sijainnin, suunnan ja nopeuden mukaista suoraviivaista ennustetta.
Ennustepisteissä sovellettava keskipisteiden etäisyysrajoite on pehmeä, kuten
radan reuna ja sivuttaiskiihtyvyys; nopeusraja on kova. Ympyrät kuvaavat
vastustajien tämänhetkisiä sijainteja. Törmäysfysiikkaa ei mallinneta, eikä
rajoite takaa törmäysten välttämistä: se voidaan ylittää, ennuste voi poiketa
todellisesta liikkeestä, ja törmäys voi tapahtua ennustepisteiden välissä.
Simulaation 100 Hz:n päivitysaika, sen suurin arvo ja yli 10 ms:n päivitysten
määrä näkyvät ruudulla. Molemmat solverit ratkaistaan peräkkäin 20 Hz:n välein;
päivitysaika ei sisällä piirtämistä tai säikeen odotusta.

Simulaattorissa on kinemaattinen polkupyörämalli: se ei mallinna renkaiden luistoa,
pidon vaihtelua tai jousitusta. Tulokset koskevat tätä simulaattoria eivätkä todista
turvallisuutta tai suorituskykyä oikeassa ralliautossa.
