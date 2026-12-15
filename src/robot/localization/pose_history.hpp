#pragma once
// Aikaleimatut asennot ja asento halutulla hetkellä. Käyttö: tosipaikka samalla aikaleimalla
// kuin estimaatti (rr_mpc_node, rr_mapping, slam_replay). Eri hetkien vertailu näyttäisi
// viestien aikaeron virheenä (7 m/s × 15 ms ≈ 10 cm).

#include "pose2d.hpp"

#include <algorithm>
#include <deque>
#include <iterator>
#include <limits>
#include <optional>

class PoseHistory {
public:
    // keep [s]: vanhemmat kuin uusin − keep poistetaan. Oletus: koko historia säilyy.
    explicit PoseHistory(double keep = std::numeric_limits<double>::infinity()) : keep_(keep) {}

    // t [s] kasvavassa järjestyksessä.
    void push(double t, const Pose2D& pose)
    {
        samples_.push_back({t, pose});
        while (samples_.size() > 2 && samples_.back().t - samples_.front().t > keep_) samples_.pop_front();
    }

    // Lineaarinen interpolointi; nullopt, jos t on historian ulkopuolella.
    std::optional<Pose2D> at(double t) const
    {
        if (samples_.size() < 2 || t < samples_.front().t || t > samples_.back().t) return std::nullopt;
        const auto b = std::lower_bound(samples_.begin(), samples_.end(), t,
                                        [](const Sample& s, double time) { return s.t < time; });
        if (b == samples_.begin()) return b->pose;
        const auto a = std::prev(b);
        const double w = b->t > a->t ? (t - a->t) / (b->t - a->t) : 0.0;
        return Pose2D{a->pose.x + w * (b->pose.x - a->pose.x), a->pose.y + w * (b->pose.y - a->pose.y),
                      wrapAngle(a->pose.yaw + w * wrapAngle(b->pose.yaw - a->pose.yaw))};
    }

private:
    struct Sample {
        double t;
        Pose2D pose;
    };
    double keep_;
    std::deque<Sample> samples_;
};
