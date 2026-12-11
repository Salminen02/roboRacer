// Headless-ajo yhdellä autolla. Skenaariot:
//   normal     säädin näkee todellisen tilan
//   offset     kuten normal, mutta lähtö sivussa ja kovassa vauhdissa
//   estimated  säädin näkee vain estimaattorin tilan (CarEstimator) simuloiduista
//              antureista (SimulatedSensors, kiinteä siemen -> deterministinen)
//   lidar      kuten estimated, mutta paikannus tulee lidarista partikkelisuotimella
//              (SimulatedLidar -> ParticleFilter -> CarEstimator::updatePose)
#include "../src/robot/controller/controller.hpp"
#include "../src/robot/estimator/car_estimator.hpp"
#include "../src/robot/localization/particle_filter.hpp"
#include "../src/robot/robot.hpp"
#include "../src/track.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

int main(int argc, char** argv)
{
    const double duration = argc > 1 ? std::atof(argv[1]) : 120.0;
    if (!(duration > 0.0) || !std::isfinite(duration)) {
        std::cerr << "Usage: mpc_benchmark [duration_seconds] [output.csv|-] [normal|offset|estimated|lidar]"
                     " [progress_weight] [max_speed_m_s] [track_margin_m]\n";
        return 2;
    }
    std::ofstream csv;
    if (argc > 2 && std::string(argv[2]) != "-") {
        csv.open(argv[2]);
        if (!csv) {
            std::cerr << "Cannot open output file: " << argv[2] << '\n';
            return 2;
        }
        csv << "time,x,y,heading,speed,steering,acceleration,path_theta,path_distance,lateral_acceleration,solves,failures,width_left,width_right,lateral_offset\n";
    }

    Robot robot;
    bool useEstimator = false;
    bool useLidar = false;
    if (argc > 3) {
        const std::string scenario = argv[3];
        if (scenario == "offset") {
            robot.state()[CarModel::py] = 3.0;
            robot.state()[CarModel::v] = 8.0;
        } else if (scenario == "estimated") {
            useEstimator = true;
        } else if (scenario == "lidar") {
            useEstimator = useLidar = true;
        } else if (scenario != "normal") {
            std::cerr << "Unknown scenario: " << scenario << '\n';
            return 2;
        }
    }
    SimulatedSensors sensors;
    CarEstimator estimator(sensors.spec());
    const OccupancyMap map = OccupancyMap::fromWalls(walls::segments());
    SimulatedLidar lidar;
    ParticleFilter localizer(map, lidar.spec());
    double sinceScan = 1e9;  // ensimmäisellä kutsulla heti pyyhkäisy (alustus)
    double simTime = 0.0;
    double locSumSqPos = 0.0, locMaxPos = 0.0, locSumSqYaw = 0.0;
    int locSamples = 0;
    // Paikannus lidarista: pyyhkäisy lidarin tahdissa (40 Hz), suodin -> base_linkin paikka EKF:lle.
    const auto lidarLocalize = [&](const SensorReadings& r, double stepDt) {
        const State& truth = robot.state();
        if (!localizer.initialized())
            // Alkupaikka annetaan (kuten oikeassa autossa), epävarmuus 0.1 m / 0.05 rad.
            localizer.initialize({truth[CarModel::px], truth[CarModel::py], truth[CarModel::yaw]});
        localizer.predict(r.wheelSpeed, r.gyro, stepDt);
        sinceScan += stepDt;
        if (sinceScan < 1.0 / lidar.spec().rate - 1e-9) return;
        sinceScan = std::fmod(sinceScan, 1.0 / lidar.spec().rate);
        localizer.update(lidar.scan(truth[CarModel::px], truth[CarModel::py], truth[CarModel::yaw], simTime));
        const Pose2D p = localizer.estimate();
        const double d = sensors.spec().poseOffset;  // taka-akseli -> base_link
        estimator.updatePose(p.x + d * std::cos(p.yaw), p.y + d * std::sin(p.yaw), p.yaw);

        const double e = std::hypot(p.x - truth[CarModel::px], p.y - truth[CarModel::py]);
        const double eYaw = std::remainder(p.yaw - truth[CarModel::yaw], track::twoPi);
        locSumSqPos += e * e;
        locMaxPos = std::max(locMaxPos, e);
        locSumSqYaw += eYaw * eYaw;
        ++locSamples;
    };
    // Alustus: ensimmäinen anturilukema (sisältää paikannuksen) ennen säätimen luontia.
    const auto observe = [&](double stepDt) {
        simTime += stepDt;
        const SensorReadings r = sensors.read(robot.model(), robot.state(), stepDt);
        estimator.predict(r.gyro, stepDt);
        estimator.updateWheelSpeed(r.wheelSpeed);  // ei luistoa eikä kiihtyvyysanturia: accel = 0
        if (useLidar)
            lidarLocalize(r, stepDt);
        else if (r.hasPose)
            estimator.updatePose(r.x, r.y, r.yaw);
    };
    // Säätimen näkemä tila. δ = komennettu asetusarvo, steer = servon tila. Omassa
    // simulaatiossa servo on täsmälleen CarModelin malli, joten käytetään sen tilaa suoraan
    // (Gazebossa rr_mpc_node integroi servomallia komennoista).
    const auto controllerView = [&]() -> State {
        return useEstimator ? estimator.state(robot.state()[CarModel::delta], robot.state()[CarModel::steer]) : robot.state();
    };
    if (useEstimator) observe(0.0);
    acadosNMPC controller(controllerView());
    // Viritys kuten Gazebon rr_mpc_node (progress_weight, max_speed); oletukset = acadosNMPC:n.
    if (argc > 4) controller.progressWeight = std::atof(argv[4]);
    if (argc > 5) controller.maxSpeed = std::atof(argv[5]);
    if (argc > 6) controller.trackMargin = std::atof(argv[6]);
    double estSumSqPos = 0.0, estMaxPos = 0.0, estSumSqYaw = 0.0, estSumSqV = 0.0;
    int estSamples = 0;
    constexpr float dt = 0.01f;
    double theta = 0.0;
    double maxDistance = 0.0;
    double maxLateralAcceleration = 0.0;
    double maxSpeed = 0.0;
    double maxControlMs = 0.0;
    int corridorViolations = 0;
    int trackViolations = 0;
    int slowControls = 0;
    double lastLapTime = 0.0;
    int laps = 0;
    std::cout << std::fixed << std::setprecision(3);
    const auto start = std::chrono::steady_clock::now();
    for (int step = 1; step <= static_cast<int>(duration / dt); ++step) {
        robot.step(dt);
        const auto controlStart = std::chrono::steady_clock::now();
        if (useEstimator) {
            observe(dt);
            const State est = controllerView();
            const State& truth = robot.state();
            const double ePos = std::hypot(est[CarModel::px] - truth[CarModel::px], est[CarModel::py] - truth[CarModel::py]);
            const double eYaw = std::remainder(est[CarModel::yaw] - truth[CarModel::yaw], track::twoPi);
            estSumSqPos += ePos * ePos;
            estMaxPos = std::max(estMaxPos, ePos);
            estSumSqYaw += eYaw * eYaw;
            estSumSqV += std::pow(est[CarModel::v] - truth[CarModel::v], 2);
            ++estSamples;
        }
        robot.input() = controller.control(controllerView(), dt);
        const auto controlEnd = std::chrono::steady_clock::now();
        const double controlMs = std::chrono::duration<double, std::milli>(controlEnd - controlStart).count();
        maxControlMs = std::max(maxControlMs, controlMs);
        if (controlMs > 50.0) ++slowControls;
        const State& state = robot.state();
        const double time = step * static_cast<double>(dt);
        theta = track::project(state[CarModel::px], state[CarModel::py], theta);
        // Etumerkillinen sivuetäisyys (> 0 vasemmalla); |·| = etäisyys keskiviivasta.
        const double lateralOffset = track::lateral(state[CarModel::px], state[CarModel::py], theta);
        const double distance = std::abs(lateralOffset);
        const double lateral = state[CarModel::v] * state[CarModel::v] * std::tan(state[CarModel::steer]) / robot.model().wheelbase;
        maxDistance = std::max(maxDistance, distance);
        if (!track::inside(state[CarModel::px], state[CarModel::py], theta, controller.trackMargin)) ++corridorViolations;
        if (!track::inside(state[CarModel::px], state[CarModel::py], theta)) ++trackViolations;
        maxLateralAcceleration = std::max(maxLateralAcceleration, std::abs(lateral));
        maxSpeed = std::max(maxSpeed, static_cast<double>(state[CarModel::v]));
        if (theta >= (laps + 1) * track::length()) {
            ++laps;
            std::cout << "lap=" << laps << " time=" << time - lastLapTime << " s\n";
            lastLapTime = time;
        }
        if (csv && step % 10 == 0) {
            csv << time << ',' << state[CarModel::px] << ',' << state[CarModel::py] << ',' << state[CarModel::yaw] << ','
                << state[CarModel::v] << ',' << state[CarModel::steer] << ',' << robot.input()[CarModel::accel] << ',' << theta << ','
                << distance << ',' << lateral << ',' << controller.getSolveCount() << ','
                << controller.getFailureCount() << ',' << track::widthLeft(theta) << ','
                << track::widthRight(theta) << ',' << lateralOffset << '\n';
        }
    }
    const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    std::cout << "simulated=" << duration << " s wall=" << elapsed << " s laps=" << laps
              << " progress=" << theta / track::length() << " laps track=" << track_data::name
              << " track_length=" << track::length() << " m\n"
              << "max_distance=" << maxDistance << " m max_speed=" << maxSpeed
              << " m/s max_lateral_accel=" << maxLateralAcceleration << " m/s^2\n"
              << "corridor_violations=" << corridorViolations << " track_center_violations=" << trackViolations << '\n'
              << "solves=" << controller.getSolveCount() << " failures=" << controller.getFailureCount()
              << " max_control_time=" << maxControlMs << " ms controls_over_50ms=" << slowControls << '\n';
    if (useEstimator && estSamples > 0) {
        std::cout << "est_rms_pos=" << std::sqrt(estSumSqPos / estSamples) << " m est_max_pos=" << estMaxPos
                  << " m est_rms_yaw=" << std::sqrt(estSumSqYaw / estSamples)
                  << " rad est_rms_v=" << std::sqrt(estSumSqV / estSamples) << " m/s\n"
                  << "gyro_bias_true=" << sensors.spec().gyroBias
                  << " gyro_bias_est=" << estimator.estimate()[EstimatorModel::gyroBias] << " rad/s\n";
    }
    if (useLidar && locSamples > 0) {
        std::cout << "loc_rms_pos=" << std::sqrt(locSumSqPos / locSamples) << " m loc_max_pos=" << locMaxPos
                  << " m loc_rms_yaw=" << std::sqrt(locSumSqYaw / locSamples) << " rad scans=" << locSamples << '\n';
    }
}
