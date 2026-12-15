#pragma once
// Asentovirheen tilasto (estimaatti − tosi): rms ja maksimi, sekä jako auton ajosuuntaan ja
// sivulle (pitkällä suoralla lidar rajoittaa vain sivusuunnan). Käyttäjät: mpc_benchmark,
// mapping_lap, slam_replay, rr_mpc_node, rr_mapping. Yksiköt [m] ja [rad].

#include "pose2d.hpp"

#include <algorithm>
#include <cmath>

class PoseErrorStats {
public:
    // Palauttaa tämän näytteen paikkavirheen [m].
    double add(const Pose2D& estimate, const Pose2D& truth)
    {
        const double ex = estimate.x - truth.x, ey = estimate.y - truth.y;
        const double c = std::cos(truth.yaw), s = std::sin(truth.yaw);
        const double e = std::hypot(ex, ey);
        sumSqPos_ += e * e;
        sumSqAlong_ += std::pow(ex * c + ey * s, 2);
        sumSqLateral_ += std::pow(-ex * s + ey * c, 2);
        sumSqYaw_ += std::pow(wrapAngle(estimate.yaw - truth.yaw), 2);
        max_ = std::max(max_, e);
        ++samples_;
        return e;
    }

    int samples() const { return samples_; }
    double max() const { return max_; }
    double rms() const { return rootMean(sumSqPos_); }
    double rmsAlong() const { return rootMean(sumSqAlong_); }
    double rmsLateral() const { return rootMean(sumSqLateral_); }
    double rmsYaw() const { return rootMean(sumSqYaw_); }

private:
    double rootMean(double sum) const { return samples_ > 0 ? std::sqrt(sum / samples_) : 0.0; }

    double sumSqPos_ = 0.0, sumSqAlong_ = 0.0, sumSqLateral_ = 0.0, sumSqYaw_ = 0.0, max_ = 0.0;
    int samples_ = 0;
};
