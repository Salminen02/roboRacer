// Kartoituskierros omassa simulaatiossa: auto ajaa radan tuntematta sitä (GapFollower
// pelkästä lidarista), SLAM rakentaa kartan simuloiduista antureista, ja kartta
// kirjoitetaan ROSin map_server-muodossa. Seuraava askel: trackextract.py kartasta.
//
//   mapping_lap [kartta.yaml|-] [--max-time s] [--log loki.txt] [--truth-poses]
//
//   --log          anturiloki slam_replayn muodossa (O/S/T-rivit, ks. slam_replay.cpp)
//   --truth-poses  kartta todellisista asennoista: kartan piirtämisen virhe erikseen SLAMin
//                  asentovirheestä (diagnostiikka)
//
// Kulku:
//   1. 1 s paikallaan: gyron bias = keskiarvo (kuten oikeassa autossa ennen lähtöä).
//   2. Ajo: anturit 100 Hz (pyörien nopeus, gyro), lidar 40 Hz -> SLAM ja kuljettaja.
//   3. Lopetus, kun silmukka on suljettu stopLoopClosures kertaa (auto on ajanut lähdön
//      ohi ~2–3 m), tai max_aika. Lopuksi koko graafin optimointi.
// Mittarit (avain=arvo, check.sh): avainkehysten paikkavirhe todelliseen (kartan origo =
// auton lähtöasento = radan origo, joten vertailu suoraan), pelkän odometrian
// loppuvirhe vertailuksi ja törmäykset (auto liian lähellä seinää).
#include "../src/robot/estimator/sensors.hpp"
#include "../src/robot/localization/lidar.hpp"
#include "../src/robot/localization/pose_error.hpp"
#include "../src/robot/mapping/gap_follower.hpp"
#include "../src/robot/robot.hpp"
#include "../src/robot/slam/slam.hpp"
#include "../src/track.hpp"
#include "options.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

int main(int argc, char** argv)
{
    const Options options(argc, argv, "mapping_lap [kartta.yaml|-] [--max-time s] [--log loki.txt] [--truth-poses]",
                          {"--max-time", "--log"}, {"--truth-poses"}, 1);
    const std::string output = options.positional(0, "-");
    const double maxTime = options.number("--max-time", 90.0);
    constexpr double dt = 0.01;              // [s] anturiaskel
    constexpr double calibrationTime = 1.0;  // [s]
    constexpr int stopLoopClosures = 10;

    Robot robot;  // lähtö radan origossa suuntaan +x (track.hpp: normalisoitu rata)
    SimulatedSensors sensors;
    SimulatedLidar lidar;
    GapFollower driver(lidar.spec());
    Slam slam(lidar.spec());
    std::ofstream slamLog;
    if (options.has("--log")) {
        slamLog.open(options.text("--log", ""));
        if (!slamLog) options.fail("lokia ei voi kirjoittaa");
        slamLog << std::setprecision(9);
    }
    const auto wall = std::chrono::steady_clock::now();

    // 1. Gyron biaskalibrointi paikallaan.
    double gyroSum = 0.0;
    int gyroSamples = 0;
    double simTime = 0.0;
    for (; simTime < calibrationTime - 1e-9; simTime += dt) {
        robot.step(dt);
        gyroSum += sensors.read(robot.state(), robot.yawRate(), robot.wheelSpeed(), dt).gyro;
        ++gyroSamples;
    }
    const double gyroBias = gyroSum / gyroSamples;

    // 2. Ajo.
    std::vector<Pose2D> truthAtKeyframe;
    Pose2D deadReckoning;  // pelkkä odometria (vertailu)
    DriveCommand cmd;
    double sinceScan = 1e9, travelled = 0.0, minWallClearance = 1e9, trackS = 0.0;
    int collisions = 0;
    for (; simTime < maxTime && slam.loopClosures() < stopLoopClosures; simTime += dt) {
        // Alemman tason säätö: nopeus P-säätimellä, ohjauksen asetusarvo nopeusrajoitetulla P:llä.
        State& x = robot.state();
        robot.setAcceleration(std::clamp(2.0 * (cmd.speed - x[CarModel::v]), -4.0, 3.0));
        robot.setSteeringRate(std::clamp(10.0 * (cmd.steer - x[CarModel::delta]), -3.0, 3.0));
        robot.step(dt);

        const SensorReadings r = sensors.read(robot.state(), robot.yawRate(), robot.wheelSpeed(), dt);
        const double yawRate = r.gyro - gyroBias;
        slam.addOdometry(r.wheelSpeed, yawRate, dt);
        if (slamLog.is_open()) slamLog << "O " << r.wheelSpeed << ' ' << yawRate << ' ' << dt << '\n';
        const double yawMid = deadReckoning.yaw + 0.5 * yawRate * dt;
        deadReckoning.x += r.wheelSpeed * std::cos(yawMid) * dt;
        deadReckoning.y += r.wheelSpeed * std::sin(yawMid) * dt;
        deadReckoning.yaw = wrapAngle(deadReckoning.yaw + yawRate * dt);
        travelled += robot.state()[CarModel::v] * dt;

        const State& t = robot.state();
        trackS = track::project(t[CarModel::px], t[CarModel::py], trackS);
        const double clearance = walls::clearance(t[CarModel::px], t[CarModel::py], trackS);
        minWallClearance = std::min(minWallClearance, clearance);
        if (clearance < 0.10) ++collisions;  // auton puolileveys ~0.10 m

        sinceScan += dt;
        if (sinceScan >= 1.0 / lidar.spec().rate - 1e-9) {
            sinceScan = 0.0;
            const LidarScan scan = lidar.scan(t[CarModel::px], t[CarModel::py], t[CarModel::yaw], simTime);
            cmd = driver.command(scan);
            if (slamLog.is_open()) {
                slamLog << "T " << simTime << ' ' << t[CarModel::px] << ' ' << t[CarModel::py] << ' ' << t[CarModel::yaw]
                        << "\nS " << simTime;
                for (double range : scan.ranges) slamLog << ' ' << range;
                slamLog << '\n';
            }
            if (slam.addScan(scan)) truthAtKeyframe.push_back({t[CarModel::px], t[CarModel::py], t[CarModel::yaw]});
        }
    }
    const int closuresBeforeFinal = slam.loopClosures();
    slam.optimize(30);

    // 3. Mittarit.
    PoseErrorStats error;
    for (int k = 0; k < slam.keyframes(); ++k) error.add(slam.keyframePose(k), truthAtKeyframe[k]);
    const State& t = robot.state();
    std::cout << std::fixed << std::setprecision(3)
              << "simulated=" << simTime << " s wall="
              << std::chrono::duration<double>(std::chrono::steady_clock::now() - wall).count()
              << " s travelled=" << travelled << " m track=" << track_data::name << " track_length=" << track::length()
              << " m\n"
              << "keyframes=" << slam.keyframes() << " loop_closures=" << closuresBeforeFinal
              << " gyro_bias_est=" << gyroBias << " rad/s\n"
              << "slam_rms_pos=" << error.rms() << " m slam_max_pos=" << error.max()
              << " m slam_rms_yaw=" << error.rmsYaw() << " rad\n"
              << "odom_end_error=" << std::hypot(deadReckoning.x - t[CarModel::px], deadReckoning.y - t[CarModel::py])
              << " m min_wall_clearance=" << minWallClearance << " m collisions=" << collisions << '\n';
    if (output != "-") {
        if (!writeMapServer(slam.buildMap(options.has("--truth-poses") ? &truthAtKeyframe : nullptr), output)) {
            std::cerr << "Cannot write map: " << output << '\n';
            return 2;
        }
        std::cout << "map=" << output << '\n';
    }
    return slam.loopClosures() > 0 ? 0 : 1;
}
