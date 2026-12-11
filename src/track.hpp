#pragma once
// Rata C++:lle: kaarenpituudella parametroitu suljettu keskiviiva ja leveydet.
//
// Data: generoitu track_data.hpp (CMake: tracklib.py --export-header radasta RR_TRACK,
// build-hakemistoon). Sama sovitus kuin MPC-solverissa (acados.py) ja Gazebossa.
//
// Koordinaatit:
//   s [m]       kaarenpituus keskiviivaa pitkin, 0 = lähtö (origo, suunta +x).
//               Funktiot hyväksyvät minkä tahansa s:n (kääritään välille [0, length)).
//               Kierroksia = s / length (s "aukikäärittynä" kasvaa kierrosten mukana).
//   leveys      widthLeft / widthRight [m]: radan reunan etäisyys keskiviivasta
//               vasemmalle / oikealle kulkusuuntaan katsottuna (epäsymmetrinen).
//   lateral [m] etumerkillinen sivuetäisyys keskiviivasta: > 0 vasemmalla.
// Ennen 2026-12-11: parametri oli kulma θ ∈ [0, 2π) jänneväliparametrilla, ja leveys
// symmetrinen analyyttinen kaava (splineTest.py).

#include "track_data.hpp"

#include <algorithm>
#include <cmath>

namespace track {
constexpr double twoPi = 6.28318530717958647692;

struct Point {
    double x;
    double y;
};

struct Sample {
    Point position;
    Point tangent;      // dr/ds, ≈ yksikkövektori (kaarenpituusparametrointi)
    double widthLeft;   // [m]
    double widthRight;  // [m]
};

inline double length() { return track_data::length; }

// s -> [0, length)
inline double wrap(double s)
{
    double w = std::fmod(s, track_data::length);
    if (w < 0.0) w += track_data::length;
    return w;
}

inline Sample evaluate(double s)
{
    const double wrapped = wrap(s);
    // Solmut ovat tasavälein (tracklib.fit_track), joten pala löytyy suoraan.
    const int index = std::clamp(static_cast<int>(wrapped / track_data::segmentLength), 0,
                                 track_data::segmentCount - 1);
    const auto& segment = track_data::segments[index];
    const double t = wrapped - segment.start;
    const auto value = [t](const double* c) { return ((c[0] * t + c[1]) * t + c[2]) * t + c[3]; };
    const auto derivative = [t](const double* c) { return (3.0 * c[0] * t + 2.0 * c[1]) * t + c[2]; };
    return {{value(segment.x), value(segment.y)},
            {derivative(segment.x), derivative(segment.y)},
            value(segment.widthLeft),
            value(segment.widthRight)};
}

inline double widthLeft(double s) { return evaluate(s).widthLeft; }
inline double widthRight(double s) { return evaluate(s).widthRight; }

// Vasemmalle osoittava yksikkönormaali (tangentti käännettynä +90°).
inline Point normalLeft(const Sample& sample)
{
    const double norm = std::hypot(sample.tangent.x, sample.tangent.y);
    return {-sample.tangent.y / norm, sample.tangent.x / norm};
}

// Reunaviivan piste: side = +1 vasen, −1 oikea; offset [m] reunasta ulospäin (seinät).
inline Point boundary(double s, int side, double offset = 0.0)
{
    const Sample sample = evaluate(s);
    const Point n = normalLeft(sample);
    const double d = side * ((side > 0 ? sample.widthLeft : sample.widthRight) + offset);
    return {sample.position.x + d * n.x, sample.position.y + d * n.y};
}

inline double distanceSquared(double x, double y, double s)
{
    const Point position = evaluate(s).position;
    return (position.x - x) * (position.x - x) + (position.y - y) * (position.y - y);
}

// Etumerkillinen sivuetäisyys keskiviivan pisteestä s (> 0 vasemmalla). s:n pitää olla
// projektio (project), jotta tämä on kohtisuora etäisyys.
inline double lateral(double x, double y, double s)
{
    const Sample sample = evaluate(s);
    const Point n = normalLeft(sample);
    return n.x * (x - sample.position.x) + n.y * (y - sample.position.y);
}

// Onko piste radalla, kun reunoista jätetään margin [m] (0 = rataviivat).
inline bool inside(double x, double y, double s, double margin = 0.0)
{
    const Sample sample = evaluate(s);
    const double e = lateral(x, y, s);
    return e <= sample.widthLeft - margin && -e <= sample.widthRight - margin;
}

// Lähin keskiviivan piste: karkea haku koko radalta (0.25 m välein), sitten kultainen
// leikkaus ±1 näyteväli. Palauttaa s:n, joka on lähimpänä nearS:ää (kierroslaskenta:
// aukikäärityn s:n kokonaiset kierrokset säilyvät). Huom: globaali haku, ei paikallinen:
// toimii myös, jos auto hyppää (alustus), mutta kahden lähekkäisen rataosuuden välissä
// voi valita väärän (tracklib.check_track varmistaa välin seinineen).
inline double project(double x, double y, double nearS)
{
    const int sampleCount = std::max(64, static_cast<int>(track_data::length / 0.25));
    const double step = track_data::length / sampleCount;
    double best = 0.0;
    double bestDistance = distanceSquared(x, y, best);
    for (int index = 1; index < sampleCount; ++index) {
        const double s = index * step;
        const double distance = distanceSquared(x, y, s);
        if (distance < bestDistance) {
            best = s;
            bestDistance = distance;
        }
    }
    double left = best - step;
    double right = best + step;
    constexpr double ratio = 0.6180339887498948482;
    double lower = right - ratio * (right - left);
    double upper = left + ratio * (right - left);
    double lowerDistance = distanceSquared(x, y, lower);
    double upperDistance = distanceSquared(x, y, upper);
    for (int iteration = 0; iteration < 32; ++iteration) {
        if (lowerDistance < upperDistance) {
            right = upper;
            upper = lower;
            upperDistance = lowerDistance;
            lower = right - ratio * (right - left);
            lowerDistance = distanceSquared(x, y, lower);
        } else {
            left = lower;
            lower = upper;
            lowerDistance = upperDistance;
            upper = left + ratio * (right - left);
            upperDistance = distanceSquared(x, y, upper);
        }
    }
    const double s = wrap((left + right) * 0.5);
    return s + track_data::length * std::round((nearS - s) / track_data::length);
}
}  // namespace track
