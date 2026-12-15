// Headless-ajo yhdellä autolla omassa simulaatiossa. Tulostaa mittarit avain=arvo-muodossa.
//
//   mpc_benchmark [--duration s] [--scenario nimi] [--dynamic] [--progress-weight q]
//                 [--max-speed v] [--track-margin m] [--map kartta.yaml] [--csv ajo.csv]
//
//   --scenario  normal     (oletus) säädin näkee todellisen tilan
//               offset     kuten normal, mutta lähtö sivussa ja kovassa vauhdissa
//               estimated  säädin näkee vain estimaattorin tilan (CarEstimator) simuloiduista
//                          antureista (SimulatedSensors, kiinteä siemen -> deterministinen)
//               lidar      kuten estimated, mutta paikannus tulee lidarista partikkelisuotimella
//                          (SimulatedLidar -> ParticleFilter -> CarEstimator::updatePose)
//   --dynamic   auton fysiikka CarDynamicsModel (renkaat luistavat, lähempänä Gazeboa);
//               oletus CarModel (= MPC:n malli). Ks. src/robot/robot.hpp.
//   --map       (vain lidar) partikkelisuotimen kartta map_server-tiedostosta, esim.
//               mapping_lapin SLAM-kartta. Lidar näkee silti todelliset seinät, joten tämä mittaa
//               paikannusta epätarkalla kartalla kuten kisassa. Oletus: kartta radan seinistä.
//   MPC:n viritys: --progress-weight (1 = rauhallinen, 8 = kilpa-ajo), --max-speed [m/s] ja
//   --track-margin [m]; oletukset = acadosNMPC:n.
#include "../src/robot/controller/controller.hpp"
#include "../src/robot/estimator/car_estimator.hpp"
#include "../src/robot/localization/particle_filter.hpp"
#include "../src/robot/localization/pose_error.hpp"
#include "../src/robot/robot.hpp"
#include "../src/track.hpp"
#include "options.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

static Pose2D poseOf(const State& x) { return {x[CarModel::px], x[CarModel::py], x[CarModel::yaw]}; }

int main(int argc, char** argv)
{
    const Options options(argc, argv,
                          "mpc_benchmark [--duration s] [--scenario normal|offset|estimated|lidar] [--dynamic]"
                          " [--progress-weight q] [--max-speed v] [--track-margin m] [--map kartta.yaml] [--csv ajo.csv]",
                          {"--duration", "--scenario", "--progress-weight", "--max-speed", "--track-margin", "--map", "--csv"},
                          {"--dynamic"}, 0);
    const double duration = options.number("--duration", 120.0);
    if (!(duration > 0.0) || !std::isfinite(duration)) options.fail("--duration: positiivinen luku");
    const std::string scenario = options.text("--scenario", "normal");
    if (scenario != "normal" && scenario != "offset" && scenario != "estimated" && scenario != "lidar")
        options.fail("tuntematon skenaario: " + scenario);
    const bool useLidar = scenario == "lidar", useEstimator = useLidar || scenario == "estimated";
    if (options.has("--map") && !useLidar) options.fail("--map vaatii --scenario lidar");
    const Robot::Physics physics = options.has("--dynamic") ? Robot::Physics::dynamic : Robot::Physics::kinematic;
    std::ofstream csv;
    if (options.has("--csv")) {
        csv.open(options.text("--csv", ""));
        if (!csv) options.fail("CSV-tiedostoa ei voi kirjoittaa: " + options.text("--csv", ""));
        csv << "time,x,y,heading,speed,steering,acceleration,path_theta,path_distance,lateral_acceleration,solves,failures,width_left,width_right,lateral_offset\n";
    }

    Robot robot(physics);
    if (scenario == "offset") {
        robot.state()[CarModel::py] = 3.0;
        robot.state()[CarModel::v] = 8.0;
    }
    SimulatedSensors sensors;
    CarEstimator estimator(sensors.spec());
    const std::string mapPath = options.text("--map", "");
    const OccupancyMap map =
        mapPath.empty() ? OccupancyMap::fromWalls(walls::segments()) : OccupancyMap::fromMapServer(mapPath);
    if (map.width() == 0) options.fail("karttaa ei voi lukea: " + mapPath);
    SimulatedLidar lidar;
    ParticleFilter localizer(map, lidar.spec());
    double sinceScan = 1e9;  // ensimmäisellä kutsulla heti pyyhkäisy (alustus)
    double simTime = 0.0;
    double previousSpeed = 0.0;
    PoseErrorStats locError, estError;
    double estSumSqV = 0.0;
    // Paikannus lidarista: pyyhkäisy lidarin tahdissa (40 Hz), suodin -> base_linkin paikka EKF:lle.
    const auto lidarLocalize = [&](const SensorReadings& r, double stepDt) {
        const State& truth = robot.state();
        if (!localizer.initialized())
            // Alkupaikka annetaan (kuten oikeassa autossa), epävarmuus 0.1 m / 0.05 rad.
            localizer.initialize(poseOf(truth));
        localizer.predict(r.wheelSpeed, r.gyro, stepDt);
        sinceScan += stepDt;
        if (sinceScan < 1.0 / lidar.spec().rate - 1e-9) return;
        sinceScan = std::fmod(sinceScan, 1.0 / lidar.spec().rate);
        localizer.update(lidar.scan(truth[CarModel::px], truth[CarModel::py], truth[CarModel::yaw], simTime));
        const Pose2D p = localizer.estimate();
        const Pose2D base = moveForward(p, sensors.spec().poseOffset);  // taka-akseli -> base_link
        estimator.updatePose(base.x, base.y, base.yaw);
        locError.add(p, poseOf(truth));
    };
    // Alustus: ensimmäinen anturilukema (sisältää paikannuksen) ennen säätimen luontia.
    const auto observe = [&](double stepDt) {
        simTime += stepDt;
        const SensorReadings r = sensors.read(robot.state(), robot.yawRate(), robot.wheelSpeed(), stepDt);
        estimator.predict(r.gyro, stepDt);
        // Kiihtyvyys pyörien luiston epävarmuuteen (EstimatorTuning::slipNoise), kuten Gazebossa
        // IMU:n x-kiihtyvyys. Kinemaattisessa mallissa ei luistoa: 0. Huom: dynaamisessa
        // mallissa toteutunut kiihtyvyys ilman IMU:n kohinaa.
        const double accel = physics == Robot::Physics::dynamic && stepDt > 0.0
                                 ? (robot.state()[CarModel::v] - previousSpeed) / stepDt : 0.0;
        previousSpeed = robot.state()[CarModel::v];
        estimator.updateWheelSpeed(r.wheelSpeed, accel);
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
    controller.progressWeight = options.number("--progress-weight", controller.progressWeight);
    controller.maxSpeed = options.number("--max-speed", controller.maxSpeed);
    controller.trackMargin = options.number("--track-margin", controller.trackMargin);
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
            estError.add(poseOf(est), poseOf(truth));
            estSumSqV += std::pow(est[CarModel::v] - truth[CarModel::v], 2);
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
        const double lateral = state[CarModel::v] * robot.yawRate();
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
        if (csv.is_open() && step % 10 == 0) {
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
              << " physics=" << (physics == Robot::Physics::dynamic ? "dynamic" : "kinematic")
              << " track_length=" << track::length() << " m\n"
              << "max_distance=" << maxDistance << " m max_speed=" << maxSpeed
              << " m/s max_lateral_accel=" << maxLateralAcceleration << " m/s^2\n"
              << "corridor_violations=" << corridorViolations << " track_center_violations=" << trackViolations << '\n'
              << "solves=" << controller.getSolveCount() << " failures=" << controller.getFailureCount()
              << " max_control_time=" << maxControlMs << " ms controls_over_50ms=" << slowControls << '\n';
    if (estError.samples() > 0) {
        std::cout << "est_rms_pos=" << estError.rms() << " m est_max_pos=" << estError.max()
                  << " m est_rms_yaw=" << estError.rmsYaw()
                  << " rad est_rms_v=" << std::sqrt(estSumSqV / estError.samples()) << " m/s\n"
                  << "gyro_bias_true=" << sensors.spec().gyroBias
                  << " gyro_bias_est=" << estimator.estimate()[EstimatorModel::gyroBias] << " rad/s\n";
    }
    if (locError.samples() > 0) {
        std::cout << "loc_rms_pos=" << locError.rms() << " m loc_max_pos=" << locError.max()
                  << " m loc_rms_along=" << locError.rmsAlong()
                  << " m loc_rms_lat=" << locError.rmsLateral()
                  << " m loc_rms_yaw=" << locError.rmsYaw() << " rad scans=" << locError.samples() << '\n';
    }
}
