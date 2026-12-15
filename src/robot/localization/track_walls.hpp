#pragma once
// Radan seinät: suljetut murtoviivat radan molemmin puolin, wallOffset radan reunasta
// (track::boundary, leveydet vasemmalle ja oikealle erikseen). Lidar näkee nämä (oikeilla F1TENTH-radoilla
// seinät ovat yleensä putkia tai pahvia radan reunoilla).
//
// Sama geometria kolmessa paikassa:
//   - Gazebon seinät (gazebo/make_world.py, Pythonilla samasta splinestä)
//     Mitat constants.py:stä; model_consistency tarkistaa, että ne vastaavat tätä.
//   - SimulatedLidar (oma simulaatio): säteet leikataan näitä janoja vasten
//   - OccupancyMap: partikkelisuotimen kartta rasteroidaan näistä
// Koordinaatisto: radan / maailman (x, y) metreinä.

#include "../../track.hpp"

#include <algorithm>
#include <vector>

namespace walls {

// [m] seinän etäisyys radan reunasta. tracklib.py tarkistaa, ettei sisäseinä mene ristiin
// tiukassa kaarteessa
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

// Pisteen (x, y) etäisyys lähimmän seinän pintaan [m], s = pisteen projektio (track::project).
inline double clearance(double x, double y, double s)
{
    constexpr double surface = wallOffset - thickness / 2;  // radan reunasta
    const double e = track::lateral(x, y, s);
    const track::Sample sample = track::evaluate(s);
    return std::min(sample.widthLeft + surface - e, sample.widthRight + surface + e);
}

}  // namespace walls
