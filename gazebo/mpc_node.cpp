// ROS 2 -solmu: tilaestimaattori (CarEstimator) + MPCC-säädin (acadosNMPC) ajavat autoa.
// Sama estimaattori- ja säädinkoodi kuin omassa simulaatiossa (tools/mpc_benchmark.cpp,
// skenaario "estimated"). Solmu on tarkoitettu ajettavaksi sellaisenaan myös oikeassa autossa.
//
// Sisään (anturit, ks. src/robot/estimator/sensors.hpp):
//   /imu         sensor_msgs/Imu: angular_velocity.z = gyro [rad/s]
//   /wheel_odom  nav_msgs/Odometry: twist.twist.linear.x = pyörien nopeus [m/s]
//   /pose        geometry_msgs/PoseStamped: base_linkin paikka ja suunta maailmassa
//                (rr_localization tai simulaatiossa rr_sim_sensors)
//   /ground_truth/odom  nav_msgs/Odometry, VAIN simulaatiossa: mittarit (eteneminen,
//                etäisyys keskiviivasta, estimointivirhe) ja state_source = ground_truth.
//                pose = base_link maailmassa, twist = auton koordinaatistossa.
// Ulos:   /cmd_vel (geometry_msgs/Twist): linear.x = nopeuskomento [m/s],
//         angular.z = v tan(δ) / L [rad/s]. Gazebon AckermannSteering muuntaa
//         tämän ohjauskulmaksi ja takapyörien nopeudeksi.
// Aika:   ohjaussilmukan tahdin antaa IMU: jokainen /imu-viesti (100 Hz) = yksi askel, ja
//         dt lasketaan IMU-viestien aikaleimoista. Simulaatiossa aikaleimat ovat Gazebon
//         sim-aikaa, oikeassa autossa IMU-ajurin kelloa. Solmu ei siis tarvitse /clockia.
//         Huom: aiemmin askel tuli ROS-ajastimesta sim-ajassa (/clock); 2026-12-10 noin
//         joka toisessa headless-ajossa ros_gz_bridge ei välittänyt /clockia, jolloin
//         ajastin ei koskaan lauennut. IMU-tahdistus poistaa riippuvuuden kokonaan.
//
// Askel (tick): estimaattorin ennustus tällä gyronäytteellä, korjaus uusilla pyörä- ja
// paikannusmittauksilla, säätimen ohjaus estimaatista. Mittausten viivettä ei vielä
// kompensoida (paikannus on tuoreimmillaan 0–10 ms vanha).
//
// MPC antaa ohjauksen muodossa u = [kiihtyvyys, ohjauskulman muutosnopeus]
// (CarModel::Input). Auto ottaa nopeuden ja ohjauskulman, joten solmu integroi
// CarModelin omalla derivaatalla ne nopeuden ja ohjauskulman, jotka MPC suunnitteli:
//   v_cmd  += (accel − vierintä- ja ilmanvastus(v_cmd)) dt
//   δ_cmd  += steerRate dt,  rajat CarModel::project (±maxSteer, v ≥ 0)
//   steer  += (δ_cmd − steer) / τ dt   servomalli: pyörien kulma, jota ei mitata (CarModel)
// Huom: pelkkä v_cmd += accel dt on väärin, koska MPC:n kiihtyvyys sisältää
// vastukset (CarModel: v̇ = a − vastus). Gazebon AckermannSteering seuraa
// nopeuskomentoa ideaalisesti, joten vastukset pitää vähentää tässä.
// v_cmd rajataan välille [v_estimaatti − 1, v_estimaatti + 1], ettei komento karkaa, jos
// auto ei pysty seuraamaan. Ohjauskulmaa ei mitata (kuten oikean auton servossa):
// MPC:n tilaan menee δ_cmd.
//
// Vertailupiste: CarModel (ja MPC, estimaattori) kuvaa TAKA-AKSELIN paikkaa
// (kinemaattinen polkupyörämalli: taka-akselilla ei ole sivuttaisnopeutta). Gazebon
// odometria ja paikannus ovat base_linkin eli auton keskipisteen, joka on L/2
// taka-akselin edellä. Estimaattori hoitaa siirron paikannukselle; tosipaikka siirretään
// tässä (truthState).
//
// Parametrit:
//   state_source [estimator | ground_truth, oletus estimator]: mistä säädin saa tilan.
//                ground_truth = vanha tapa, vertailuun.
//   csv          [polku, oletus "" = ei]: loki joka ohjausaskeleelta analyysiä varten.
//   report_after [s, oletus 0 = ei]: tulosta yhteenveto (kuten mpc_benchmark) ja
//                sammu, kun simulaatioaikaa on kulunut näin paljon. check.sh käyttää tätä.

#include "robot/controller/controller.hpp"
#include "robot/estimator/car_estimator.hpp"
#include "track.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <fstream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>

namespace {

constexpr double kSpeedBand = 1.0;       // [m/s] v_cmd:n suurin ero estimoituun nopeuteen

double yawFromQuaternion(const geometry_msgs::msg::Quaternion& q)
{
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

// Uusin mittaus ja tieto, onko se jo käytetty.
template <class T>
struct Latest {
    std::optional<T> value;
    bool fresh = false;
    void set(const T& v)
    {
        value = v;
        fresh = true;
    }
    bool take() { return std::exchange(fresh, false); }
};

}  // namespace

class MpcNode : public rclcpp::Node {
public:
    MpcNode() : Node("rr_mpc_node")
    {
        reportAfter_ = declare_parameter("report_after", 0.0);
        const std::string source = declare_parameter("state_source", std::string{"estimator"});
        if (source != "estimator" && source != "ground_truth")
            throw std::invalid_argument("state_source: estimator | ground_truth, ei " + source);
        useEstimator_ = source == "estimator";
        if (const auto path = declare_parameter("csv", std::string{}); !path.empty()) {
            csv_.open(path);
            csv_ << "t,x,y,yaw,v,true_x,true_y,true_yaw,true_v,v_cmd,delta_cmd,accel,steer_rate,"
                    "path_distance,gyro_bias_est,solves,failures,imu_ax\n";
        }
        // Oletukset kuten mpc_benchmarkissa (acadosNMPC:n oletusarvot), jotta tulokset
        // ovat vertailukelpoisia. Graafisen simulaation autot ajavat kovempaa (sim.cpp: carSettings).
        maxSpeed_ = declare_parameter("max_speed", 200.0);
        progressWeight_ = declare_parameter("progress_weight", 1.0);
        // Marginaali radan reunoista [m]; < 0: acadosNMPC:n oletus (controller.hpp, trackMargin).
        trackMargin_ = declare_parameter("track_margin", -1.0);

        const auto qos = rclcpp::SensorDataQoS();
        cmdPub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        imuSub_ = create_subscription<sensor_msgs::msg::Imu>(
            "/imu", qos, [this](sensor_msgs::msg::Imu::SharedPtr m) {
                gyro_.set(m->angular_velocity.z);
                accelX_ = m->linear_acceleration.x;
                tick(rclcpp::Time(m->header.stamp).seconds());  // IMU tahdistaa silmukan
            });
        wheelSub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/wheel_odom", qos,
            [this](nav_msgs::msg::Odometry::SharedPtr m) { wheel_.set(m->twist.twist.linear.x); });
        poseSub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            "/pose", qos, [this](geometry_msgs::msg::PoseStamped::SharedPtr m) {
                pose_.set(m->pose);
                poseStamp_ = rclcpp::Time(m->header.stamp).seconds();
            });
        truthSub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/ground_truth/odom", qos, [this](nav_msgs::msg::Odometry::SharedPtr m) {
                truth_.set(*m);
                const auto& p = m->pose.pose;
                truthHistory_.push_back({rclcpp::Time(m->header.stamp).seconds(), p.position.x, p.position.y,
                                         yawFromQuaternion(p.orientation)});
                while (truthHistory_.size() > 2 && truthHistory_.back().t - truthHistory_.front().t > 1.0)
                    truthHistory_.pop_front();
            });
        RCLCPP_INFO(get_logger(), "Tilan lähde: %s. Odotetaan antureita (/imu tahdistaa) ...", source.c_str());
    }

private:
    // Tosipaikka (base_link) hetkellä t lineaarisesti interpoloituna historiasta (1 s).
    struct TruthSample { double t, x, y, yaw; };
    std::optional<TruthSample> truthAt(double t) const
    {
        if (truthHistory_.size() < 2 || t < truthHistory_.front().t || t > truthHistory_.back().t)
            return std::nullopt;
        auto b = std::lower_bound(truthHistory_.begin(), truthHistory_.end(), t,
                                  [](const TruthSample& s, double time) { return s.t < time; });
        if (b == truthHistory_.begin()) return *b;
        const auto a = std::prev(b);
        const double f = b->t > a->t ? (t - a->t) / (b->t - a->t) : 0.0;
        return TruthSample{t, a->x + f * (b->x - a->x), a->y + f * (b->y - a->y),
                           a->yaw + f * std::remainder(b->yaw - a->yaw, track::twoPi)};
    }

    // Tosipaikka taka-akselille siirrettynä (ks. "Vertailupiste" yllä).
    std::optional<State> truthState() const
    {
        if (!truth_.value) return std::nullopt;
        const auto& pose = truth_.value->pose.pose;
        State x = State::Zero();
        x[CarModel::yaw] = yawFromQuaternion(pose.orientation);
        x[CarModel::px] = pose.position.x - 0.5 * model_.wheelbase * std::cos(x[CarModel::yaw]);
        x[CarModel::py] = pose.position.y - 0.5 * model_.wheelbase * std::sin(x[CarModel::yaw]);
        x[CarModel::v] = std::max(0.0, truth_.value->twist.twist.linear.x);
        x[CarModel::delta] = deltaCmd_;
        x[CarModel::steer] = steerModel_;
        return x;
    }

    // Estimaattorin päivitys tämän askeleen mittauksilla (sama järjestys kuin mpc_benchmark).
    void updateEstimator(double dt, double now)
    {
        gyro_.take();
        estimator_.predict(*gyro_.value, dt);  // tick tulee aina IMU-viestistä, joten näyte on uusi
        if (wheel_.take()) estimator_.updateWheelSpeed(*wheel_.value, accelX_);
        if (pose_.take()) {
            const auto& p = *pose_.value;
            // Aikaleima = hetki, jota paikka kuvaa; EKF siirtää sen nykyhetkeen.
            estimator_.updatePose(p.position.x, p.position.y, yawFromQuaternion(p.orientation), now - poseStamp_);
            // Paikannuksen virhe (base_link vs. tosi base_link) SAMALLA aikaleimalla; vain
            // simulaatiossa. Huom: aiemmin verrattiin uusimpaan tosipaikkaan, jolloin viestien
            // aikaero näkyi virheenä (7 m/s × 15 ms ≈ 10 cm). Jako ajosuuntaan ja sivulle.
            if (const auto t = truthAt(poseStamp_)) {
                const double ex = p.position.x - t->x, ey = p.position.y - t->y;
                const double along = ex * std::cos(t->yaw) + ey * std::sin(t->yaw);
                const double lateral = -ex * std::sin(t->yaw) + ey * std::cos(t->yaw);
                const double e = std::hypot(ex, ey);
                locSumSqPos_ += e * e;
                locSumSqAlong_ += along * along;
                locSumSqLat_ += lateral * lateral;
                locMaxPos_ = std::max(locMaxPos_, e);
                ++locSamples_;
            }
        }
    }

    // now = IMU-viestin aikaleima [s].
    void tick(double now)
    {
        // dt aikaleimoista; rajataan, ettei tauko tai hyppy kellossa riko integrointia.
        const double dt = lastTime_ ? std::clamp(now - *lastTime_, 0.0, 0.1) : 0.0;
        lastTime_ = now;

        if (useEstimator_) updateEstimator(dt, now);
        const std::optional<State> truth = truthState();
        std::optional<State> x;
        if (useEstimator_ && estimator_.initialized()) x = estimator_.state(deltaCmd_, steerModel_);
        if (!useEstimator_) x = truth;
        if (!x) return;

        if (!controller_) {
            controller_ = std::make_unique<acadosNMPC>(*x);
            controller_->maxSpeed = maxSpeed_;
            if (trackMargin_ >= 0.0) controller_->trackMargin = trackMargin_;
            controller_->progressWeight = progressWeight_;
            startTime_ = now;
            wallStart_ = wallLast_ = std::chrono::steady_clock::now();
            simLast_ = now;
            vCmd_ = (*x)[CarModel::v];
            theta_ = track::project((*x)[CarModel::px], (*x)[CarModel::py], 0.0);
            RCLCPP_INFO(get_logger(), "Säädin käynnistyi (t = %.2f s)", now);
            return;
        }
        if (dt <= 0.0) return;

        const CarModel::Input u = controller_->control(*x, dt);
        State commanded = *x;
        commanded[CarModel::v] = vCmd_;
        commanded[CarModel::delta] = deltaCmd_;
        commanded[CarModel::steer] = steerModel_;
        commanded += dt * model_.derivative(commanded, u, now);
        model_.project(commanded);
        deltaCmd_ = commanded[CarModel::delta];
        steerModel_ = commanded[CarModel::steer];
        vCmd_ = std::clamp(commanded[CarModel::v], std::max(0.0, (*x)[CarModel::v] - kSpeedBand),
                           (*x)[CarModel::v] + kSpeedBand);

        geometry_msgs::msg::Twist cmd;
        cmd.linear.x = vCmd_;
        cmd.angular.z = vCmd_ * std::tan(deltaCmd_) / model_.wheelbase;
        cmdPub_->publish(cmd);

        if (!truth) return;  // oikeassa autossa ei tosipaikkaa: ei mittareita
        record(*x, *truth, now);
        if (csv_)
            csv_ << now - startTime_ << ',' << (*x)[CarModel::px] << ',' << (*x)[CarModel::py] << ','
                 << (*x)[CarModel::yaw] << ',' << (*x)[CarModel::v] << ',' << (*truth)[CarModel::px] << ','
                 << (*truth)[CarModel::py] << ',' << (*truth)[CarModel::yaw] << ',' << (*truth)[CarModel::v]
                 << ',' << vCmd_ << ',' << deltaCmd_ << ',' << u[CarModel::accel] << ','
                 << u[CarModel::steerRate] << ',' << lastDistance_ << ','
                 << estimator_.estimate()[EstimatorModel::gyroBias] << ',' << controller_->getSolveCount()
                 << ',' << controller_->getFailureCount() << ',' << accelX_ << '\n';
    }

    // Mittarit TOSIPAIKASTA (kuten mpc_benchmark): eteneminen radalla, etäisyys
    // keskiviivasta. Lisäksi estimointivirhe (säätimen näkemä tila − tosi tila).
    void record(const State& x, const State& truth, double now)
    {
        const double previous = theta_;
        theta_ = track::project(truth[CarModel::px], truth[CarModel::py], theta_);
        double dTheta = theta_ - previous;
        dTheta -= track::length() * std::round(dTheta / track::length());
        progress_ += dTheta / track::length();  // kierroksia (theta_ = s [m])
        const double distance = std::abs(track::lateral(truth[CarModel::px], truth[CarModel::py], theta_));
        lastDistance_ = distance;
        maxDistance_ = std::max(maxDistance_, distance);
        if (!track::inside(truth[CarModel::px], truth[CarModel::py], theta_)) ++offTrackSamples_;
        maxSpeedSeen_ = std::max(maxSpeedSeen_, truth[CarModel::v]);
        finite_ = finite_ && x.allFinite() && truth.allFinite();

        // Estimaatti kuvaa hetkeä now (IMU), tosipaikan viesti on keskimäärin ~6 ms vanhempi:
        // 7 m/s:ssa se on ~4 cm näennäistä virhettä. Siirretään tosipaikka hetkeen now
        // nopeudella ja suunnalla (vain mittariin; säätö ei käytä tosipaikkaa).
        const double truthAge = now - rclcpp::Time(truth_.value->header.stamp).seconds();
        truthAgeSum_ += truthAge;
        const double ePos = std::hypot(
            x[CarModel::px] - (truth[CarModel::px] + truthAge * truth[CarModel::v] * std::cos(truth[CarModel::yaw])),
            x[CarModel::py] - (truth[CarModel::py] + truthAge * truth[CarModel::v] * std::sin(truth[CarModel::yaw])));
        const double eYaw = std::remainder(x[CarModel::yaw] - truth[CarModel::yaw], track::twoPi);
        estSumSqPos_ += ePos * ePos;
        estMaxPos_ = std::max(estMaxPos_, ePos);
        estSumSqYaw_ += eYaw * eYaw;
        estSumSqV_ += std::pow(x[CarModel::v] - truth[CarModel::v], 2);
        ++estSamples_;

        if (now - lastLog_ >= 5.0) {
            lastLog_ = now;
            // Reaaliaikakerroin viimeiseltä lokiväliltä: sim-aika / seinäkelloaika. Tulokset
            // eivät riipu siitä (kaikki kulkee sim-ajassa), mutta visualisointi näyttää hitaalta, jos < 1.
            const auto wallNow = std::chrono::steady_clock::now();
            const double wall = std::chrono::duration<double>(wallNow - wallLast_).count();
            const double rtf = wall > 0.0 ? (now - simLast_) / wall : 0.0;
            wallLast_ = wallNow;
            simLast_ = now;
            RCLCPP_INFO(get_logger(),
                        "t=%.1f s  kierroksia=%.2f  v=%.2f m/s  etäisyys=%.2f m  estimointivirhe=%.3f m  "
                        "solverivirheet=%u  RTF=%.2f",
                        now - startTime_, progress_, truth[CarModel::v], distance, ePos,
                        controller_->getFailureCount(), rtf);
        }
        if (reportAfter_ > 0.0 && now - startTime_ >= reportAfter_) {
            report(now);
            rclcpp::shutdown();
        }
    }

    void report(double now) const
    {
        // Tulostus stdoutiin samassa muodossa kuin mpc_benchmark, jotta check.sh voi jäsentää sen.
        std::printf("simulated=%.3f s laps=%.3f max_distance=%.3f m max_speed=%.3f m/s\n", now - startTime_,
                    progress_, maxDistance_, maxSpeedSeen_);
        std::printf("off_track_samples=%d finite=%d\n", offTrackSamples_, finite_ ? 1 : 0);
        std::printf("solves=%u failures=%u\n", controller_->getSolveCount(), controller_->getFailureCount());
        // Koko ajon reaaliaikakerroin (sim-aika / seinäkelloaika); vain tiedoksi, ei check-rajaa.
        const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - wallStart_).count();
        std::printf("rtf=%.2f wall=%.1f s\n", wall > 0.0 ? (now - startTime_) / wall : 0.0, wall);
        if (useEstimator_ && estSamples_ > 0) {
            std::printf("est_rms_pos=%.3f m est_max_pos=%.3f m est_rms_yaw=%.3f rad est_rms_v=%.3f m/s\n",
                        std::sqrt(estSumSqPos_ / estSamples_), estMaxPos_, std::sqrt(estSumSqYaw_ / estSamples_),
                        std::sqrt(estSumSqV_ / estSamples_));
            // Gazebo arpoo biaksen etumerkin, joten tosiarvo on ±SensorSpec::gyroBias.
            std::printf("gyro_bias_est=%.4f rad/s\n", estimator_.estimate()[EstimatorModel::gyroBias]);
        }
        if (locSamples_ > 0) {
            std::printf("truth_age_mean=%.4f s\n", truthAgeSum_ / std::max(1L, static_cast<long>(estSamples_)));
            std::printf("loc_rms_pos=%.3f m loc_max_pos=%.3f m loc_rms_along=%.3f m loc_rms_lat=%.3f m poses=%ld\n",
                        std::sqrt(locSumSqPos_ / locSamples_), locMaxPos_, std::sqrt(locSumSqAlong_ / locSamples_),
                        std::sqrt(locSumSqLat_ / locSamples_), locSamples_);
        }
        std::fflush(stdout);
    }

    CarModel model_;          // komentojen integrointiin (ks. yllä); auton fysiikka tulee Gazebosta
    CarEstimator estimator_;  // kohinat ja anturien sijainnit: SensorSpec (sensors.hpp)
    std::unique_ptr<acadosNMPC> controller_;
    bool useEstimator_ = true;

    Latest<double> gyro_, wheel_;
    double accelX_ = 0.0;  // IMU:n x-kiihtyvyys base_linkissä [m/s^2]: luiston arvio (EKF) ja csv
    Latest<geometry_msgs::msg::Pose> pose_;
    double poseStamp_ = 0.0;  // [s] pose_:n aikaleima
    Latest<nav_msgs::msg::Odometry> truth_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmdPub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imuSub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheelSub_, truthSub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr poseSub_;

    double reportAfter_ = 0.0, maxSpeed_ = 200.0, progressWeight_ = 1.0, trackMargin_ = -1.0;
    double deltaCmd_ = 0.0, vCmd_ = 0.0;
    double steerModel_ = 0.0;  // servomallin pyöräkulma [rad] (CarModel::steer), ei mitattu
    std::optional<double> lastTime_;
    double startTime_ = 0.0, lastLog_ = 0.0;
    std::chrono::steady_clock::time_point wallStart_, wallLast_;  // RTF-mittaus (seinäkello)
    double simLast_ = 0.0;
    double theta_ = 0.0, progress_ = 0.0, maxDistance_ = 0.0, maxSpeedSeen_ = 0.0;
    double lastDistance_ = 0.0;
    double estSumSqPos_ = 0.0, estMaxPos_ = 0.0, estSumSqYaw_ = 0.0, estSumSqV_ = 0.0;
    long estSamples_ = 0;
    double locSumSqPos_ = 0.0, locMaxPos_ = 0.0;  // paikannus (/pose) vs. tosipaikka
    double locSumSqAlong_ = 0.0, locSumSqLat_ = 0.0;
    std::deque<TruthSample> truthHistory_;
    double truthAgeSum_ = 0.0;
    long locSamples_ = 0;
    std::ofstream csv_;
    int offTrackSamples_ = 0;
    bool finite_ = true;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MpcNode>());
    rclcpp::shutdown();
    return 0;
}
