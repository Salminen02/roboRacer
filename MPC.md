# MPCC-säätimen muotoilu

Model predictive contouring control: säädin etenee rataa pitkin mahdollisimman nopeasti ja
valitsee itse ajolinjan radan leveyden sisältä. Toteutus: `src/robot/controller/acados.py`
(ongelma, CasADi + acados) ja `controller.cpp` (ajoitus, parametrit, virhetilanteet). Arvot
ovat koodin arvoja 2026-12-15; koodi on lähde, jos ne eroavat.

## Tila, ohjaus ja parametrit

| | Muuttujat |
|---|---|
| Tila (7) | taka-akselin paikka x, y [m], suunta ψ, servon asetusarvo δ, nopeus v, pyörien kulma δ_s, etenemismuuttuja θ |
| Ohjaus (3) | kiihtyvyys a [m/s²], asetusarvon muutosnopeus δ̇ [rad/s], etenemisnopeus θ̇ |
| Parametrit (6) | etenemisen paino q, radan marginaali [m], vastustajan ennustettu paikka x, y, turvaetäisyys [m], suurin nopeus [m/s] |

Parametrit annetaan ajon aikana joka horisonttiaskeleelle. Rata on leivottu solveriin, joten
toinen rata vaatii uuden buildin (`RR_TRACK`). Kaarenpituus s = 8.83 m · θ (kiinteä skaala, ks.
`PROGRESS_SCALE`).

## Malli

Kinemaattinen polkupyörämalli taka-akselilla, L = 0.30 m, servon viive τ = 0.1 s:

```
ẋ = v cos ψ      ẏ = v sin ψ      ψ̇ = v tan(δ_s) / L
v̇ = a − 0.45 v²/(v² + 0.01) − 0.04 v²
δ̇ = ohjaus       δ̇_s = (δ − δ_s) / τ
```

Malli ei tunne renkaiden luistoa. Pito otetaan huomioon kiihtyvyysrajoilla.
`tools/model_consistency` vertaa mallia simulaattorin `CarModel`iin.

## Kustannus

Vertailupiste radalla määräytyy θ:sta. e_l on auton poikkeama siitä radan suunnassa ja e_c
sivusuunnassa.

```
askel:  4 e_l² + 0.25 e_c² − q ṡ + 0.04 a² + 0.5 δ̇²
loppu:  4 e_l² + 0.25 e_c² − 20 θ
```

q = 1 on rauhallinen ajo lähellä keskiviivaa, q = 8 kilpa-ajo.

## Rajoitteet

| Rajoite | Raja | Pehmeä |
|---|---|---|
| Radan käytävä | reunat − marginaali 0.15 m (auton puolikas leveys) | kyllä |
| Eteneminen | ṡ (1 − n κ) ≤ v cos(ψ − ψ_rata) | vain 1. askel |
| Sivukiihtyvyys v² tan(δ_s) / L | ± 7 m/s² | kyllä |
| Pitoympyrä a² + a_y² | ≤ 8.5² | kyllä |
| Etäisyys vastustajan ennusteeseen | ≥ turvaetäisyys (0 = pois) | kyllä |
| Nopeus | ≤ parametri | vain 1. askel |
| Kiihtyvyys | −4 … 4 m/s² | ei |
| Ohjauksen muutosnopeus, asetusarvo | ± 1 rad/s, ± 0.65 rad | ei |

Pehmeitä rajoja voi rikkoa sakolla, joten ylitykset tarkistetaan ajon mittareista.
Kiihtyvyysrajat haettiin dynaamisella fysiikalla (`--dynamic`) radalla random22. Hairpinillä ne
ovat estimaattorin kanssa liian kovat (avoin ongelma, ks. `docs/ARCHITECTURE.md`).

## Ratkaisu

- Horisontti 100 × 0.05 s = 5 s, ratkaisu 20 Hz, ohjaus pidetään ratkaisujen välillä.
- SQP-RTI (yksi iteraatio / ratkaisu), HPIPM, RK4, Levenberg–Marquardt 10. Edellinen ratkaisu
  siirrettynä askeleella on seuraavan alkuarvaus.
- Jos solveri epäonnistuu: auto jarruttaa −4 m/s², pyörät käännetään suoraan ja seuraava
  ratkaisu aloitetaan nykytilasta.

## Kaksi autoa

Graafisessa simulaatiossa (`src/simulation/sim.cpp`) kummallakin autolla on oma solveri. Kumpikin
saa toisen ennustetun reitin, joka siirretään mitattuun paikkaan. Yli 0.2 s vanhan ennusteen
tilalla käytetään suoraviivaista liikettä. Törmäyksiä ei mallinneta, eikä pehmeä rajoite takaa,
etteivät autot osu toisiinsa. Varsinaista ohituslogiikkaa ei ole.

Aiemmin ongelmassa oli myös kova turvaetäisyys vastustajan mitattuun paikkaan. Se teki ongelmasta
ratkeamattoman, kun auto oli jo rajan sisällä, joten se oli pois käytöstä ja poistettiin 2026-12-15.

## Mittaaminen

`build/mpc_benchmark` ajaa yhden auton ilman grafiikkaa ja tulostaa kierrosajat, rajojen
ylitykset ja solverin virheet. `tools/min_time_line.py` laskee vertailuksi nopeimman mahdollisen
kierroksen samalla mallilla ja rajoilla.
