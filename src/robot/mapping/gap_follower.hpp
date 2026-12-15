#pragma once
// Kartoituskierroksen kuljettaja: reaktiivinen "follow the gap" (disparity extender)
// pelkästä lidar-pyyhkäisystä. Ei tarvitse karttaa eikä paikannusta, joten sillä voi
// ajaa ensimmäisen kierroksen tuntemattomalla radalla SLAMin kerätessä kartan.
// (Oikeassa kisassa kartoituskierros ajetaan usein käsin; tämä korvaa kuljettajan.)
//
// Algoritmi pyyhkäisyllä:
//   1. Etäisyydet eteenpäin ±fov; inf -> rangeMax.
//   2. Disparity extender: kun vierekkäisten säteiden ero > disparity, lähempi etäisyys
//      levitetään kauemman puolelle niin monelle säteelle, että auto (bubble = puolileveys
//      + marginaali) mahtuu kulman ohi. Muuten auto oikaisisi sisäkurvin kulman yli.
//   3. Kohde = pisimmän säteen suunta (tasapelissä lähimpänä suoraan eteenpäin).
//   4. Pure pursuit pisteeseen min(etäisyys, lookahead) kohteen suuntaan:
//      δ = atan(2 L y / d²) taka-akselin koordinaatistossa.
// Nopeus: speed, pienennetään jyrkässä ohjauksessa (cornerSpeed, kun |δ| > 0.25 rad).

#include "../car_model.hpp"
#include "../localization/lidar.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

struct GapFollowerConfig {
    double speed = 2.0;        // [m/s] suorilla
    double cornerSpeed = 1.5;  // [m/s] jyrkässä ohjauksessa
    double fov = 1.75;         // [rad] ± eteenpäin (100°)
    double bubble = 0.35;      // [m] auton puolileveys (0.15) + marginaali
    double disparity = 0.3;    // [m]
    double lookahead = 2.0;    // [m]
    double wheelbase = CarModel{}.wheelbase;  // [m]
    double maxSteer = CarModel{}.maxSteer;    // [rad]
};

struct DriveCommand {
    double speed = 0.0;  // [m/s]
    double steer = 0.0;  // [rad] etupyörien kulma
};

class GapFollower {
public:
    explicit GapFollower(LidarSpec lidar = {}, GapFollowerConfig config = {}) : lidar_(lidar), cfg_(config) {}

    DriveCommand command(const LidarScan& scan) const
    {
        const int n = lidar_.beams;
        std::vector<double> r(n);
        for (int i = 0; i < n; ++i) {
            const double v = scan.ranges[i];
            r[i] = std::isfinite(v) ? std::min(v, lidar_.rangeMax) : lidar_.rangeMax;
        }
        std::vector<double> extended = r;
        for (int i = 0; i + 1 < n; ++i) {
            if (std::abs(r[i + 1] - r[i]) < cfg_.disparity) continue;
            const bool rightNear = r[i] < r[i + 1];  // lähempi säde i (oikealla) vai i+1
            const double near = std::min(r[i], r[i + 1]);
            const int count = static_cast<int>(std::ceil(std::atan2(cfg_.bubble, near) / lidar_.angleStep));
            for (int k = 1; k <= count; ++k) {
                const int j = rightNear ? i + k : i + 1 - k;
                if (j < 0 || j >= n) break;
                extended[j] = std::min(extended[j], near);
            }
        }
        int best = -1;
        for (int i = 0; i < n; ++i) {
            const double a = lidar_.angle(i);
            if (std::abs(a) > cfg_.fov) continue;
            if (best < 0 || extended[i] > extended[best] + 1e-9 ||
                (std::abs(extended[i] - extended[best]) <= 1e-9 && std::abs(a) < std::abs(lidar_.angle(best))))
                best = i;
        }
        DriveCommand cmd;
        if (best < 0) return cmd;
        const double a = lidar_.angle(best);
        const double d = std::min(extended[best], cfg_.lookahead);
        // Kohdepiste taka-akselin koordinaatistossa (lidar mountOffset edellä).
        const double tx = lidar_.mountOffset + d * std::cos(a), ty = d * std::sin(a);
        const double dist2 = tx * tx + ty * ty;
        cmd.steer = std::clamp(std::atan(2.0 * cfg_.wheelbase * ty / dist2), -cfg_.maxSteer, cfg_.maxSteer);
        cmd.speed = std::abs(cmd.steer) > 0.25 ? cfg_.cornerSpeed : cfg_.speed;
        return cmd;
    }

private:
    LidarSpec lidar_;
    GapFollowerConfig cfg_;
};
