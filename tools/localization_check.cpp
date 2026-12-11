// Lidar-paikannuksen osien tarkistus (check.sh):
//   1) Kartan säteenheitto (OccupancyMap::rayCast, ruudukko + EDT) vs. tarkka leikkaus
//      seinäjanoja vasten (SimulatedLidar ilman kohinaa). Satunnaiset paikat radalla.
//   2) Rakennus- ja säteenheittoajat (tiedoksi; ei rajoja, riippuu koneesta).
// Tulostaa: raycast_median_error, raycast_p95_error [m] ja raycast_outliers (osuus, |virhe| > 0.5 m).
// Huom: poikkeamat ovat lähes seinän suuntaisia säteitä, jotka kulkevat 1–2 cm seinän pinnan
// vieressä; kartan 5 cm ruudukko tekee niistä osumia. 2026-12-11: 0.14 % säteistä.
// Partikkelisuotimen sädemallin tasainen osa (hitWeight < 1) on näitä varten.

#include "../src/robot/localization/lidar.hpp"
#include "../src/robot/localization/occupancy_map.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

int main()
{
    using clock = std::chrono::steady_clock;
    const auto t0 = clock::now();
    const OccupancyMap map = OccupancyMap::fromWalls(walls::segments());
    const double buildMs = std::chrono::duration<double, std::milli>(clock::now() - t0).count();

    LidarSpec spec;
    spec.rangeNoise = 0.0;
    SimulatedLidar exact(spec);
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> along(0.0, track::length()), unit(-1.0, 1.0);

    std::vector<double> errors;
    double castSeconds = 0.0;
    long casts = 0;
    for (int n = 0; n < 200; ++n) {
        // Paikka radalla (enintään 80 % leveydestä keskiviivasta kumpaankin suuntaan), suunta
        // ± 0.5 rad radan suunnasta.
        const track::Sample s = track::evaluate(along(rng));
        const double u = unit(rng);
        const double lateral = 0.8 * (u > 0.0 ? s.widthLeft : s.widthRight) * u;  // > 0 vasemmalle
        const track::Point normal = track::normalLeft(s);
        const double x = s.position.x + lateral * normal.x;
        const double y = s.position.y + lateral * normal.y;
        const double yaw = std::atan2(s.tangent.y, s.tangent.x) + 0.5 * unit(rng);

        const LidarScan truth = exact.scan(x, y, yaw, 0.0);
        const double ox = x + spec.mountOffset * std::cos(yaw), oy = y + spec.mountOffset * std::sin(yaw);
        const auto c0 = clock::now();
        for (int i = 9; i < spec.beams; i += 18) {
            const double r = map.rayCast(ox, oy, yaw + spec.angle(i), spec.rangeMax);
            ++casts;
            if (std::isfinite(truth.ranges[i]) && r < spec.rangeMax) errors.push_back(std::abs(r - truth.ranges[i]));
        }
        castSeconds += std::chrono::duration<double>(clock::now() - c0).count();
    }
    std::sort(errors.begin(), errors.end());
    const double outliers =
        static_cast<double>(errors.end() - std::upper_bound(errors.begin(), errors.end(), 0.5)) / errors.size();
    std::printf("map=%dx%d cells res=%.2f m build=%.1f ms raycast=%.2f us/ray\n", map.width(), map.height(),
                map.resolution(), buildMs, 1e6 * castSeconds / casts);
    std::printf("raycast_median_error=%.4f m raycast_p95_error=%.4f m raycast_outliers=%.4f samples=%zu\n",
                errors[errors.size() / 2], errors[errors.size() * 95 / 100], outliers, errors.size());
}
