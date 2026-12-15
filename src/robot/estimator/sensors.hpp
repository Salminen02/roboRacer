#pragma once
// Auton anturit ja niiden kohinat. Samat anturit kuin oikeassa F1TENTH-autossa:
//
//   anturi            oikea auto                     tässä
//   gyro (yaw rate)   IMU                            Gazebo: IMU-sensori; oma sim: SimulatedSensors
//   pyörien nopeus    VESC (moottorin kierrokset)    Gazebo: takapyörien nivelnopeus; oma sim: v + kohina
//   paikka + suunta   lidar-paikannus (partikkelisuodin)  molemmissa: tosipaikka + kohina
//
// Koordinaatistot ja vertailupisteet:
//   - Gyro mittaa kulmanopeutta z-akselin ympäri [rad/s]; sama joka pisteessä jäykässä kappaleessa.
//   - Pyörien nopeus = takapyörien keskimääräinen kehänopeus [m/s] = taka-akselin nopeus,
//     eli sama kuin CarModel::v (polkupyörämallin vertailupiste on taka-akselilla).
//   - Paikannus antaa base_linkin (auton keskipiste) paikan maailmassa: se on
//     poseOffset = L/2 taka-akselin edellä. Estimaattori ottaa siirron huomioon mittausmallissa.
//
// SensorSpec on ainoa paikka, jossa kohinatasot määritellään. Huom: Gazebon IMU:n kohina
// asetetaan SDF:ssä (gazebo/make_world.py), ja arvot on kopioitu sinne käsin.

#include "../car_model.hpp"

#include <cmath>
#include <random>

struct SensorSpec {
    double gyroNoise = 0.01;        // [rad/s] valkoinen kohina, keskihajonta yhdessä näytteessä
    double gyroBias = 0.02;         // [rad/s] vakiobias (oikeassa IMU:ssa lämpötilariippuvainen)
    double wheelSpeedNoise = 0.05;  // [m/s]
    double posNoise = 0.03;         // [m]   paikannuksen paikka, per akseli
    double yawNoise = 0.02;         // [rad] paikannuksen suunta
    double poseRate = 20.0;         // [Hz]  paikannuksen tahti (gyro ja pyörät: joka ohjausaskel)
    double poseOffset = 0.15;       // [m]   base_link taka-akselin edellä (= wheelbase / 2)
};

// Mittaukset yhdeltä ohjausaskeleelta. Paikannus vain osalla askelista (hasPose).
struct SensorReadings {
    double gyro = 0.0;        // [rad/s]
    double wheelSpeed = 0.0;  // [m/s]
    bool hasPose = false;
    double x = 0.0, y = 0.0, yaw = 0.0;  // base_linkin paikka [m] ja suunta [rad] maailmassa
};

// Anturit omaan simulaatioon. Kiinteä siemen -> deterministinen tarkistus.
class SimulatedSensors {
public:
    explicit SimulatedSensors(SensorSpec spec = {}, unsigned seed = 1) : spec_(spec), rng_(seed) {}

    // Lukemat todellisesta tilasta. Kutsutaan kerran askeleella (dt = askeleen pituus).
    // Kinemaattinen malli: kiertymisnopeus v tan(steer) / L, pyörä = kori.
    SensorReadings read(const CarModel& model, const CarModel::State& x, double dt)
    {
        return read(x, x[CarModel::v] * std::tan(x[CarModel::steer]) / model.wheelbase, x[CarModel::v], dt);
    }

    // Yleinen: todellinen kiertymisnopeus [rad/s] ja takapyörien kehänopeus [m/s] annetaan
    // (dynaamisessa mallissa renkaat luistavat, ks. Robot::yawRate, Robot::wheelSpeed).
    SensorReadings read(const CarModel::State& x, double trueYawRate, double trueWheelSpeed, double dt)
    {
        SensorReadings r;
        r.gyro = trueYawRate + spec_.gyroBias + spec_.gyroNoise * normal_(rng_);
        r.wheelSpeed = trueWheelSpeed + spec_.wheelSpeedNoise * normal_(rng_);

        sinceLastPose_ += dt;
        if (sinceLastPose_ >= 1.0 / spec_.poseRate - 1e-9) {
            sinceLastPose_ = 0.0;
            r.hasPose = true;
            const double yaw = x[CarModel::yaw];
            r.x = x[CarModel::px] + spec_.poseOffset * std::cos(yaw) + spec_.posNoise * normal_(rng_);
            r.y = x[CarModel::py] + spec_.poseOffset * std::sin(yaw) + spec_.posNoise * normal_(rng_);
            r.yaw = yaw + spec_.yawNoise * normal_(rng_);
        }
        return r;
    }

    const SensorSpec& spec() const { return spec_; }

private:
    SensorSpec spec_;
    std::mt19937 rng_;
    std::normal_distribution<double> normal_{0.0, 1.0};
    double sinceLastPose_ = 1e9;  // ensimmäisellä askeleella heti paikannus (estimaattorin alustus)
};
