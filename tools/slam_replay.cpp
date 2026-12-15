// SLAMin toisto lokista (rr_mapping --ros-args -p log_path:=...): samat syötteet samassa
// järjestyksessä kuin ajossa, joten tulos on sama ja SLAMia voi virittää ilman Gazeboa.
//
//   slam_replay loki.txt [kartta.yaml|-]
//
// Tulostaa avainkehysten virheen todelliseen (T-rivit, interpoloitu pyyhkäisyn hetkeen)
// 20 kehyksen välein ennen lopullista optimointia, hyväksytyt silmukan sulkemiset ja
// lopulliset mittarit (avain=arvo kuten mapping_lap) sekä addScanin pisimmän keston
// (ROS-solmussa pyyhkäisyväli 25 ms; pidempi jumittaa solmun).
// Ympäristömuuttujat (diagnostiikka): SLAM_NO_LOOP=1 ilman silmukan sulkemista,
// KF_FROM=a KF_TO=b tulostaa avainkehykset a..b (tosi- ja arvioasento).
#include "../src/robot/slam/slam.hpp"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

struct TruthSample {
    double t;
    Pose2D pose;
};

static std::optional<Pose2D> truthAt(const std::vector<TruthSample>& truth, double t)
{
    for (size_t i = 1; i < truth.size(); ++i) {
        if (truth[i].t < t) continue;
        const auto& a = truth[i - 1];
        const auto& b = truth[i];
        if (a.t > t) return std::nullopt;
        const double w = b.t > a.t ? (t - a.t) / (b.t - a.t) : 0.0;
        return Pose2D{a.pose.x + w * (b.pose.x - a.pose.x), a.pose.y + w * (b.pose.y - a.pose.y),
                      wrapAngle(a.pose.yaw + w * wrapAngle(b.pose.yaw - a.pose.yaw))};
    }
    return std::nullopt;
}

int main(int argc, char** argv)
{
    if (argc < 2) {
        std::cerr << "Usage: slam_replay log.txt [map.yaml|-]\n";
        return 2;
    }
    std::ifstream in(argv[1]);
    if (!in) {
        std::cerr << "Cannot open " << argv[1] << '\n';
        return 2;
    }
    // Ensin tosiasennot (ne voivat tulla lokiin myöhemmin kuin pyyhkäisyt).
    std::vector<TruthSample> truth;
    std::vector<std::string> lines;
    for (std::string line; std::getline(in, line);) {
        if (line.rfind("T ", 0) == 0) {
            std::istringstream s(line.substr(2));
            TruthSample t;
            s >> t.t >> t.pose.x >> t.pose.y >> t.pose.yaw;
            truth.push_back(t);
        } else {
            lines.push_back(std::move(line));
        }
    }
    LidarSpec spec;
    SlamConfig config;
    if (std::getenv("SLAM_NO_LOOP")) config.loopMinSeparation = 1 << 30;  // vain etuosa (diagnostiikka)
    // Diagnostiikka: odometriaprioreiden keskihajonnat (SLAM_ODOM="pos perMeter yaw perMeter").
    if (const char* v = std::getenv("SLAM_ODOM")) {
        std::istringstream o(v);
        o >> config.odomPosStd >> config.odomPosStdPerMeter >> config.odomYawStd >> config.odomYawStdPerMeter;
    }
    Slam slam(spec, config);
    std::vector<double> stamps;
    double maxMs = 0.0;
    int slowScans = 0;
    for (const auto& line : lines) {
        std::istringstream s(line.substr(2));
        if (line[0] == 'O') {
            double speed, yawRate, dt;
            s >> speed >> yawRate >> dt;
            slam.addOdometry(speed, yawRate, dt);
        } else if (line[0] == 'S') {
            LidarScan scan;
            s >> scan.stamp;
            scan.ranges.resize(spec.beams);
            for (auto& r : scan.ranges) {
                std::string v;
                s >> v;
                r = (v == "inf") ? std::numeric_limits<double>::infinity() : std::stod(v);
            }
            const auto t0 = std::chrono::steady_clock::now();
            const bool keyframe = slam.addScan(scan);
            const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            maxMs = std::max(maxMs, ms);
            if (ms > 25.0) ++slowScans;  // pyyhkäisyväli 25 ms (40 Hz)
            if (!keyframe) continue;
            stamps.push_back(scan.stamp);
            const int k = slam.keyframes() - 1;
            static const int dbgFrom = std::getenv("KF_FROM") ? std::atoi(std::getenv("KF_FROM")) : 1 << 30;
            static const int dbgTo = std::getenv("KF_TO") ? std::atoi(std::getenv("KF_TO")) : -1;
            if (k % 20 == 0 || (k >= dbgFrom && k <= dbgTo))
                if (const auto q = truthAt(truth, scan.stamp)) {
                    const Pose2D& p = slam.keyframePose(k);
                    std::cout << "kf " << k << " err " << std::hypot(p.x - q->x, p.y - q->y) << " yaw "
                              << wrapAngle(p.yaw - q->yaw) << " loops " << slam.loopClosures() << " t " << scan.stamp
                              << " inl " << slam.lastInliers() << " truth " << q->x << "," << q->y << "," << q->yaw
                              << " est " << p.x << "," << p.y << "," << p.yaw << '\n';
                }
        }
    }
    for (const auto& l : slam.loopLog())
        std::cout << "loop " << l.from << "->" << l.to << " inliers " << l.inliers << " cond " << l.conditioning << '\n';
    slam.optimize(30);
    double sumSq = 0.0, maxError = 0.0;
    int n = 0;
    for (int k = 0; k < slam.keyframes(); ++k)
        if (const auto q = truthAt(truth, stamps[k])) {
            const double e = std::hypot(slam.keyframePose(k).x - q->x, slam.keyframePose(k).y - q->y);
            sumSq += e * e;
            maxError = std::max(maxError, e);
            ++n;
        }
    std::cout << std::fixed << std::setprecision(3) << "keyframes=" << slam.keyframes()
              << " loop_closures=" << slam.loopClosures() << " slam_rms_pos=" << std::sqrt(sumSq / std::max(n, 1))
              << " m slam_max_pos=" << maxError << " m\n"
              << "max_add_scan_ms=" << maxMs << " slow_scans=" << slowScans << '\n';
    if (argc > 2 && std::string(argv[2]) != "-") writeMapServer(slam.buildMap(), argv[2]);
    return 0;
}
