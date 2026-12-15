// SLAMin toisto lokista (rr_mapping --ros-args -p log_path:=...): samat syötteet samassa
// järjestyksessä kuin ajossa, joten tulos on sama ja SLAMia voi virittää ilman Gazeboa.
//
//   slam_replay loki.txt [kartta.yaml|-] [--no-loop] [--all-keyframes]
//               [--odom-std "paikka paikka/m kulma kulma/m"]
//
//   --no-loop        ilman silmukan sulkemista (vain etuosa)
//   --all-keyframes  tulosta jokainen avainkehys (oletus: joka 20.)
//   --odom-std       odometriapriorin keskihajonnat (SlamConfig::odom*Std*), [m] ja [rad]
//
// Tulostaa avainkehysten virheen todelliseen (T-rivit, interpoloitu pyyhkäisyn hetkeen)
// 20 kehyksen välein ennen lopullista optimointia, hyväksytyt silmukan sulkemiset ja
// lopulliset mittarit (avain=arvo kuten mapping_lap) sekä addScanin pisimmän keston
// (ROS-solmussa pyyhkäisyväli 25 ms; pidempi jumittaa solmun).
#include "../src/robot/localization/pose_error.hpp"
#include "../src/robot/localization/pose_history.hpp"
#include "../src/robot/slam/slam.hpp"
#include "options.hpp"

#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

int main(int argc, char** argv)
{
    const Options options(argc, argv,
                          "slam_replay loki.txt [kartta.yaml|-] [--no-loop] [--all-keyframes]"
                          " [--odom-std \"paikka paikka/m kulma kulma/m\"]",
                          {"--odom-std"}, {"--no-loop", "--all-keyframes"}, 2);
    std::ifstream in(options.positional(0, ""));
    if (!in) options.fail("lokia ei voi lukea: " + options.positional(0, "(puuttuu)"));
    // Ensin tosiasennot (ne voivat tulla lokiin myöhemmin kuin pyyhkäisyt).
    PoseHistory truth;
    std::vector<std::string> lines;
    for (std::string line; std::getline(in, line);) {
        if (line.rfind("T ", 0) == 0) {
            std::istringstream s(line.substr(2));
            double t;
            Pose2D pose;
            s >> t >> pose.x >> pose.y >> pose.yaw;
            truth.push(t, pose);
        } else {
            lines.push_back(std::move(line));
        }
    }
    LidarSpec spec;
    SlamConfig config;
    if (options.has("--no-loop")) config.loopMinSeparation = 1 << 30;
    if (options.has("--odom-std")) {
        std::istringstream o(options.text("--odom-std", ""));
        if (!(o >> config.odomPosStd >> config.odomPosStdPerMeter >> config.odomYawStd >> config.odomYawStdPerMeter))
            options.fail("--odom-std: neljä lukua");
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
            if (k % 20 == 0 || options.has("--all-keyframes"))
                if (const auto q = truth.at(scan.stamp)) {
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
    PoseErrorStats error;
    for (int k = 0; k < slam.keyframes(); ++k)
        if (const auto q = truth.at(stamps[k])) error.add(slam.keyframePose(k), *q);
    std::cout << std::fixed << std::setprecision(3) << "keyframes=" << slam.keyframes()
              << " loop_closures=" << slam.loopClosures() << " slam_rms_pos=" << error.rms()
              << " m slam_max_pos=" << error.max() << " m\n"
              << "max_add_scan_ms=" << maxMs << " slow_scans=" << slowScans << '\n';
    const std::string map = options.positional(1, "-");
    if (map != "-" && !writeMapServer(slam.buildMap(), map)) options.fail("karttaa ei voi kirjoittaa: " + map);
    return 0;
}
