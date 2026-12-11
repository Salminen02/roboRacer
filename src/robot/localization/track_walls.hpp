#pragma once
// Radan seinät: suljetut murtoviivat radan molemmin puolin, wallOffset radan reunasta
// (track::boundary, leveydet vasemmalle ja oikealle erikseen). Lidar näkee nämä (oikeilla F1TENTH-radoilla
// seinät ovat yleensä putkia tai pahvia radan reunoilla).
//
// Sama geometria kolmessa paikassa:
//   - Gazebon seinät (gazebo/make_world.py, Pythonilla samasta splinestä)
//     Huom: WALL_OFFSET ja WALL_SEGMENTS on kopioitu sinne; pidä samana.
//   - SimulatedLidar (oma simulaatio): säteet leikataan näitä janoja vasten
//   - OccupancyMap: partikkelisuotimen kartta rasteroidaan näistä
// Koordinaatisto: radan / maailman (x, y) metreinä.

#include "../../track.hpp"

#include <vector>

namespace walls {

// [m] seinän etäisyys radan reunasta. Huom: kopio tracklib.py:ssä (WALL_OFFSET,
// WALL_THICKNESS), joka tarkistaa, ettei sisäseinä mene ristiin tiukassa kaarteessa
// (random22: sisäseinän pienin säde 0.14 m kohdassa s ≈ 28 m).
constexpr double wallOffset = 0.3;
constexpr int segmentsPerSide = 300;  // seinän palat / puoli (Gazebossa yksi laatikko / pala)
constexpr double thickness = 0.10;    // [m] (vain Gazebo ja kartan rasterointi)
constexpr double height = 0.30;       // [m] (vain Gazebo)

struct Segment {
    track::Point a, b;
};

// Kaikki seinäjanat: ensin vasen (radan kulkusuunnasta), sitten oikea.
inline std::vector<Segment> segments()
{
    std::vector<Segment> out;
    out.reserve(2 * segmentsPerSide);
    for (const double side : {1.0, -1.0}) {
        auto point = [side](int i) {
            return track::boundary(track::length() * i / segmentsPerSide, side > 0 ? 1 : -1, wallOffset);
        };
        for (int i = 0; i < segmentsPerSide; ++i) out.push_back({point(i), point(i + 1)});
    }
    return out;
}

}  // namespace walls
