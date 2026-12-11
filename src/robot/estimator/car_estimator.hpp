#pragma once
// Tilaestimaattori: laajennettu Kalman-suodin (EKF), joka tuottaa säätimelle CarModel::State:n
// antureista (sensors.hpp). Ei riipu simulaattorista: sama luokka omassa simulaatiossa,
// Gazebon ROS-solmussa ja oikeassa autossa.
//
// Suotimen tila z = [px, py, yaw, v, gyroBias]  (EstimatorModel::X)
//   px, py   taka-akselin paikka maailmassa [m] (sama vertailupiste kuin CarModel)
//   yaw      suunta [rad], JATKUVA (ei kääritä välille [-π, π]; säädin hoitaa saman)
//   v        nopeus eteenpäin [m/s]
//   gyroBias gyron vakiovirhe [rad/s]; estimoidaan, koska paikannus näkee sen suunnan ajautumana
//
// Ennustus (predict): gyro on mallin SISÄÄNTULO, ei mittaus:
//   ṗx = v cos yaw,  ṗy = v sin yaw,  yȧw = gyro − gyroBias,  v̇ = 0 (+kohina),  ḃ = 0 (+kohina)
// Nopeutta ei ennusteta säätimen kiihtyvyyskomennosta: pyörien nopeus 100 Hz:llä riittää, ja
// näin estimaattori ei riipu siitä, kuinka hyvin auto seuraa komentoja.
// Korjaukset (update): pyörien nopeus (h = v) ja paikannus (h = base_linkin paikka ja suunta).
// Pyörien nopeuden epävarmuus kasvaa kiihtyvyyden mukana (luisto, EstimatorTuning::slipNoise).
//
// Ohjauskulma δ ei kuulu suotimen tilaan: sitä ei mitata (servo), joten säätimelle annetaan
// komennettu δ ja servomallin pyöräkulma (state(delta, steer)).

#include "../car_model.hpp"
#include "sensors.hpp"

#include <s/linearize.hpp>

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <numbers>

// Suotimen prosessimalli DynamicsModelina, jotta Jacobiaani saadaan s::linearize:lla.
struct EstimatorModel : s::DynamicsModel<5, 1> {
    enum X { px, py, yaw, v, gyroBias };
    enum U { gyro };  // mitattu kulmanopeus [rad/s]

    State derivative(const State& z, const Input& u, double) const override
    {
        State dz;
        dz[px] = z[v] * std::cos(z[yaw]);
        dz[py] = z[v] * std::sin(z[yaw]);
        dz[yaw] = u[gyro] - z[gyroBias];
        dz[v] = 0.0;
        dz[gyroBias] = 0.0;
        return dz;
    }

    std::array<std::string, 5> stateNames() const override { return {"x", "y", "yaw", "v", "gyro_bias"}; }
    std::array<std::string, 1> inputNames() const override { return {"gyro"}; }
};

// Prosessikohinat (jatkuva-aikaiset tiheydet; diskreetti varianssi = arvo² dt).
// Nämä ovat suotimen virityksiä, eivät anturien ominaisuuksia: ne kertovat, kuinka
// paljon malli voi olla väärässä (luisto, kiihdytys) yhden sekunnin aikana.
struct EstimatorTuning {
    double positionNoise = 0.05;  // [m/√s]  sivuluisto ja muu mallivirhe
    double accelNoise = 4.0;      // [m/s²·√s] v on satunnaiskävely; ~säätimen suurin kiihtyvyys
    double biasNoise = 0.001;     // [rad/s/√s] biaksen hidas ajautuma
    // Pyörien luisto: pyöräanturin lisäepävarmuus [m/s] per 1 m/s² pitkittäiskiihtyvyyttä.
    // Gazebossa takapyörät luistavat jarrutuksessa (~0.27 m/s, kun a ≈ −4), ja EKF seurasi
    // virheellistä pyörien nopeutta. Kiihtyvyys IMU:sta (updateWheelSpeed: accel).
    // 0.3 Gazebossa (2026-12-11, 30 s kilpa-ajo): est_rms_v 0.16 -> 0.08 m/s, paikka 2.2 ->
    // 1.7 cm; 0.1 liian vähän, 1.0 liikaa (nopeus jää paikannuksen varaan, 0.12 m/s).
    // Huom: kiihtyvyyttä ei integroida nopeudeksi: Gazebon IMU:n x-kiihtyvyydessä on
    // ~0.6 m/s² kohina ja kiihdytyksessä −0.9 m/s² virhe (kallistus), ei parempi kuin luisto.
    double slipNoise = 0.3;
};

class CarEstimator {
public:
    using Z = EstimatorModel::State;
    using P = Eigen::Matrix<double, 5, 5>;


    explicit CarEstimator(SensorSpec spec = {}, EstimatorTuning tuning = {}) : spec_(spec), tuning_(tuning) {}

    bool initialized() const { return initialized_; }

    // Aikapäivitys gyrolla. Ennen ensimmäistä paikannusta ei tehdä mitään.
    void predict(double gyroMeasurement, double dt)
    {
        if (!initialized_ || dt <= 0.0) return;
        const EstimatorModel::Input u{gyroMeasurement};
        yawRate_ = gyroMeasurement - z_[EstimatorModel::gyroBias];
        const auto lin = s::linearize(model_, z_, u);
        z_ += dt * model_.derivative(z_, u, 0.0);  // Euler: 10 ms askeleella virhe << kohina
        const P F = P::Identity() + dt * lin.A;
        P Q = P::Zero();
        // Gyron kohina siirtyy suoraan suuntaan: varianssi gyroNoise² dt² per askel.
        // Huom: tässä oletetaan, että gyroNoise on näytekohtainen ja predict kutsutaan
        // kerran per gyronäyte (100 Hz), kuten sekä omassa simulaatiossa että Gazebossa.
        Q(EstimatorModel::yaw, EstimatorModel::yaw) = std::pow(spec_.gyroNoise * dt, 2);
        Q(EstimatorModel::px, EstimatorModel::px) = Q(EstimatorModel::py, EstimatorModel::py) =
            std::pow(tuning_.positionNoise, 2) * dt;
        Q(EstimatorModel::v, EstimatorModel::v) = std::pow(tuning_.accelNoise, 2) * dt;
        Q(EstimatorModel::gyroBias, EstimatorModel::gyroBias) = std::pow(tuning_.biasNoise, 2) * dt;
        p_ = F * p_ * F.transpose() + Q;
        if (z_[EstimatorModel::v] < 0.0) z_[EstimatorModel::v] = 0.0;  // auto ei peruuta (CarModel)
    }

    // accel [m/s²]: IMU:n pitkittäiskiihtyvyys (0, jos ei ole): kasvattaa mittauksen
    // epävarmuutta luiston varalta (EstimatorTuning::slipNoise).
    void updateWheelSpeed(double speed, double accel = 0.0)
    {
        if (!initialized_) {
            pendingSpeed_ = speed;
            return;
        }
        Eigen::Matrix<double, 1, 5> H = Eigen::Matrix<double, 1, 5>::Zero();
        H(EstimatorModel::v) = 1.0;
        Eigen::Matrix<double, 1, 1> innovation{speed - z_[EstimatorModel::v]};
        Eigen::Matrix<double, 1, 1> R{spec_.wheelSpeedNoise * spec_.wheelSpeedNoise +
                                      std::pow(tuning_.slipNoise * accel, 2)};
        correct(H, innovation, R);
    }

    // Paikannus: base_linkin paikka [m] ja suunta [rad] maailmassa.
    // age [s]: kuinka vanha mittaus on (nykyhetki − mittauksen aikaleima). Mittaus siirretään
    // nykyhetkeen estimaatin nopeudella ja viimeisimmällä kulmanopeudella (lyhyet viiveet,
    // ≤ 0.2 s). Ilman tätä 20 ms viive = 7 cm virhe 3.5 m/s vauhdissa.
    void updatePose(double x, double y, double yaw, double age = 0.0)
    {
        age = std::clamp(age, 0.0, 0.2);
        if (initialized_ && age > 0.0) {
            const double v = z_[EstimatorModel::v];
            const double midYaw = yaw + 0.5 * yawRate_ * age;
            x += v * age * std::cos(midYaw);
            y += v * age * std::sin(midYaw);
            yaw += yawRate_ * age;
        }
        const double d = spec_.poseOffset;
        if (!initialized_) {
            // Alustus ensimmäisestä paikannuksesta; epävarmuus = mittauksen kohina.
            z_ << x - d * std::cos(yaw), y - d * std::sin(yaw), yaw, pendingSpeed_, 0.0;
            p_ = P::Zero();
            p_.diagonal() << std::pow(spec_.posNoise, 2) * 4, std::pow(spec_.posNoise, 2) * 4,
                std::pow(spec_.yawNoise, 2) * 4, 1.0, std::pow(0.05, 2);  // bias: ennakko ±0.05 rad/s
            initialized_ = true;
            return;
        }
        // Suunnan mittaus jatkuvaan kulmaan: lähin 2π-monikerta estimaatista.
        yaw -= 2.0 * std::numbers::pi * std::round((yaw - z_[EstimatorModel::yaw]) / (2.0 * std::numbers::pi));

        const double c = std::cos(z_[EstimatorModel::yaw]), s = std::sin(z_[EstimatorModel::yaw]);
        Eigen::Matrix<double, 3, 5> H = Eigen::Matrix<double, 3, 5>::Zero();
        H(0, EstimatorModel::px) = 1.0;
        H(0, EstimatorModel::yaw) = -d * s;
        H(1, EstimatorModel::py) = 1.0;
        H(1, EstimatorModel::yaw) = d * c;
        H(2, EstimatorModel::yaw) = 1.0;
        const Eigen::Vector3d predicted{z_[EstimatorModel::px] + d * c, z_[EstimatorModel::py] + d * s,
                                        z_[EstimatorModel::yaw]};
        const Eigen::Vector3d innovation = Eigen::Vector3d{x, y, yaw} - predicted;
        Eigen::Matrix3d R = Eigen::Vector3d{spec_.posNoise * spec_.posNoise, spec_.posNoise * spec_.posNoise,
                                            spec_.yawNoise * spec_.yawNoise}
                                .asDiagonal();
        correct(H, innovation, R);
    }

    // Säätimelle: CarModelin tila. δ = komennettu ohjauskulma, steer = pyörien kulma
    // servomallista (kumpaakaan ei mitata; ks. CarModel).
    CarModel::State state(double commandedDelta, double steer) const
    {
        CarModel::State x;
        x[CarModel::steer] = steer;
        x[CarModel::px] = z_[EstimatorModel::px];
        x[CarModel::py] = z_[EstimatorModel::py];
        x[CarModel::yaw] = z_[EstimatorModel::yaw];
        x[CarModel::delta] = commandedDelta;
        x[CarModel::v] = std::max(0.0, z_[EstimatorModel::v]);
        return x;
    }

    const Z& estimate() const { return z_; }
    const P& covariance() const { return p_; }

private:
    template <int M>
    void correct(const Eigen::Matrix<double, M, 5>& H, const Eigen::Matrix<double, M, 1>& innovation,
                 const Eigen::Matrix<double, M, M>& R)
    {
        const Eigen::Matrix<double, M, M> S = H * p_ * H.transpose() + R;
        const Eigen::Matrix<double, 5, M> K = p_ * H.transpose() * S.inverse();
        z_ += K * innovation;
        // Josephin muoto: pysyy symmetrisenä ja positiivisena myös pyöristysvirheillä.
        const P IKH = P::Identity() - K * H;
        p_ = IKH * p_ * IKH.transpose() + K * R * K.transpose();
    }

    SensorSpec spec_;
    EstimatorTuning tuning_;
    EstimatorModel model_;
    Z z_ = Z::Zero();
    P p_ = P::Identity();
    double pendingSpeed_ = 0.0;
    double yawRate_ = 0.0;  // viimeisin biaksella korjattu kulmanopeus (viiveen kompensointi)
    bool initialized_ = false;
};
