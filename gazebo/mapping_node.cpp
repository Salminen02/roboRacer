// ROS 2 -solmu: kartoituskierros. GapFollower ajaa radan pelkän lidarin varassa, Slam
// rakentaa kartan, ja kierroksen jälkeen kartta kirjoitetaan map_server-muodossa.
// Sama koodi kuin omassa simulaatiossa (tools/mapping_lap.cpp); tarkoitettu ajettavaksi
// sellaisenaan myös oikeassa autossa (ilman /ground_truth/odomia ei vain mittareita).
//
// Sisään:
//   /scan        sensor_msgs/LaserScan (LidarSpec: 1081 sädettä, ±135°; muuten hylätään)
//   /imu         sensor_msgs/Imu: angular_velocity.z = gyro [rad/s], 100 Hz
//   /wheel_odom  nav_msgs/Odometry: twist.twist.linear.x = pyörien nopeus [m/s]
//   /ground_truth/odom  VAIN simulaatiossa: mittarit (base_link maailmassa)
// Ulos:
//   /cmd_vel     geometry_msgs/Twist: linear.x = nopeus [m/s], angular.z = v tan(δ) / L
//
// Ajoitus:
//   - Ensimmäiset calibration_time sekuntia (sim-aikaa IMU:n aikaleimoista) auto seisoo, ja
//     gyron bias = keskiarvo.
//   - Odometria (IMU-näyte + viimeisin pyörien nopeus) puskuroidaan ja syötetään Slamille
//     vain pyyhkäisyn aikaleimaan asti: pyyhkäisy saapuu renderöinnin ja sillan takia
//     myöhässä, ja Slamin odometria-priori olettaa, että odometria kuvaa samaa hetkeä kuin
//     pyyhkäisy (2 m/s × 20 ms = 4 cm, priorin keskihajonta ~1.5 cm).
//   - Kuljettajan komento päivitetään jokaisella pyyhkäisyllä (40 Hz).
// Lopetus: kun silmukka on suljettu stop_loop_closures kertaa tai max_time ylittyy. Sitten
//   koko graafin optimointi, kartta tiedostoon map_path, yhteenveto ja solmu päättyy.
//
// Parametrit: map_path (pakollinen), initial_x/y/yaw (base_linkin lähtöasento, oletus 0), max_time [s, 120], speed [m/s, 2.0],
//   calibration_time [s, 1.0], stop_loop_closures [10],
//   log_path [tyhjä = ei lokia]: Slamin syötteet tekstinä, toistettavissa ilman Gazeboa
//     (tools/slam_replay.cpp). Rivit: "O speed yawRate dt" (addOdometry), "S stamp r0..r1080"
//     (addScan), "T stamp x y yaw" (tosiasento taka-akselilla, vain mittareihin).

#include "robot/estimator/sensors.hpp"
#include "robot/mapping/gap_follower.hpp"
#include "robot/slam/slam.hpp"
#include "track.hpp"

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include <cmath>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <vector>

class MappingNode : public rclcpp::Node {
public:
    MappingNode() : Node("rr_mapping"), driver_(LidarSpec{}, driverConfig()), slam_(LidarSpec{}, SlamConfig{}, initialPose())
    {
        mapPath_ = declare_parameter("map_path", std::string{});
        maxTime_ = declare_parameter("max_time", 120.0);
        calibrationTime_ = declare_parameter("calibration_time", 1.0);
        stopLoopClosures_ = static_cast<int>(declare_parameter("stop_loop_closures", 10));
        if (mapPath_.empty()) throw std::runtime_error("parametri map_path puuttuu");
        if (const auto path = declare_parameter("log_path", std::string{}); !path.empty()) {
            log_.open(path);
            log_ << std::setprecision(9);
        }

        // Syvä jono: silmukan sulkemisen raakahaku voi viedä ~80 ms, ja oletussyvyydellä (5)
        // IMU-viestejä hukkui -> odometria katkesi ja kartta hajosi (2026-12-11).
        const auto qos = rclcpp::SensorDataQoS(rclcpp::KeepLast(1000));
        cmdPub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        imuSub_ = create_subscription<sensor_msgs::msg::Imu>(
            "/imu", qos, [this](sensor_msgs::msg::Imu::SharedPtr m) { onImu(*m); });
        wheelSub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/wheel_odom", qos, [this](nav_msgs::msg::Odometry::SharedPtr m) { speed_ = m->twist.twist.linear.x; });
        scanSub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", qos, [this](sensor_msgs::msg::LaserScan::SharedPtr m) { onScan(*m); });
        truthSub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/ground_truth/odom", qos, [this](nav_msgs::msg::Odometry::SharedPtr m) { onTruth(*m); });
        RCLCPP_INFO(get_logger(), "Kartoituskierros: kartta -> %s", mapPath_.c_str());
    }

private:
    // Kartan origo = radan origo: auton base_link on lähdössä (initial_x, initial_y, initial_yaw),
    // oletus 0 (make_world.py). SLAMin asennot ovat taka-akselilla, poseOffset base_linkin takana.
    // Ilman tätä kartta oli 0.15 m siirtynyt radan kehykseen nähden (2026-12-11).
    Pose2D initialPose()
    {
        const double x = declare_parameter("initial_x", 0.0), y = declare_parameter("initial_y", 0.0);
        const double yaw = declare_parameter("initial_yaw", 0.0);
        const double d = SensorSpec{}.poseOffset;
        return {x - d * std::cos(yaw), y - d * std::sin(yaw), yaw};
    }

    GapFollowerConfig driverConfig()
    {
        GapFollowerConfig c;
        c.speed = declare_parameter("speed", c.speed);
        c.cornerSpeed = std::min(c.cornerSpeed, c.speed);
        return c;
    }

    void onImu(const sensor_msgs::msg::Imu& m)
    {
        if (done_) return;
        const double t = rclcpp::Time(m.header.stamp).seconds();
        if (!startTime_) startTime_ = t;
        if (lastImu_) {
            const double dt = std::clamp(t - *lastImu_, 0.0, 0.1);
            if (t - *startTime_ < calibrationTime_) {
                gyroSum_ += m.angular_velocity.z;
                ++gyroSamples_;
                publish({});  // seisoo
            } else {
                if (!gyroBias_) {
                    gyroBias_ = gyroSamples_ ? gyroSum_ / gyroSamples_ : 0.0;
                    RCLCPP_INFO(get_logger(), "gyron bias %.4f rad/s (%d näytettä); lähtö", *gyroBias_, gyroSamples_);
                }
                pending_.push_back({t, dt, speed_, m.angular_velocity.z - *gyroBias_});
            }
        }
        lastImu_ = t;
        if (t - *startTime_ > maxTime_) finish("max_time");
    }

    void onScan(const sensor_msgs::msg::LaserScan& m)
    {
        if (done_ || !gyroBias_) return;
        const LidarSpec spec;
        if (static_cast<int>(m.ranges.size()) != spec.beams || std::abs(m.angle_min - spec.angleMin) > 1e-3 ||
            std::abs(m.angle_increment - spec.angleStep) > 1e-5) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Pyyhkäisy ei vastaa LidarSpeciä; hylätään");
            return;
        }
        LidarScan scan;
        scan.stamp = rclcpp::Time(m.header.stamp).seconds();
        scan.ranges.assign(m.ranges.begin(), m.ranges.end());

        // Odometria pyyhkäisyhetkeen asti. Näyte kattaa välin (t − dt, t]; rajan ylittävä
        // näyte jaetaan: alkuosa nyt, loppuosa jää jonoon.
        while (!pending_.empty() && pending_.front().t - pending_.front().dt < scan.stamp) {
            OdometrySample& s = pending_.front();
            const double part = std::min(s.dt, scan.stamp - (s.t - s.dt));
            slam_.addOdometry(s.speed, s.yawRate, part);
            if (log_) log_ << "O " << s.speed << ' ' << s.yawRate << ' ' << part << '\n';
            if (part >= s.dt - 1e-12) {
                pending_.pop_front();
            } else {
                s.dt -= part;
                break;
            }
        }
        if (log_) {
            log_ << "S " << scan.stamp;
            for (double r : scan.ranges) log_ << ' ' << r;
            log_ << '\n';
        }
        // Komento ensin: kuljettaja ei odota SLAMia.
        publish(driver_.command(scan));
        if (slam_.addScan(scan)) {
            keyframeStamps_.push_back(scan.stamp);
            // Diagnostiikka simulaatiossa: viimeisimmän avainkehyksen virhe (ennen lopullista optimointia).
            const int k = slam_.keyframes() - 1;
            if (k % 20 == 0)
                if (const auto q = truthAt(scan.stamp)) {
                    const Pose2D& p = slam_.keyframePose(k);
                    RCLCPP_INFO(get_logger(), "avainkehys %d: virhe %.3f m, kulma %.4f rad, sulkemisia %d", k,
                                std::hypot(p.x - q->x, p.y - q->y), wrapAngle(p.yaw - q->yaw), slam_.loopClosures());
                }
        }

        if (slam_.loopClosures() >= stopLoopClosures_) finish("silmukka suljettu");
    }

    void onTruth(const nav_msgs::msg::Odometry& m)
    {
        const auto& q = m.pose.pose.orientation;
        const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        const double d = SensorSpec{}.poseOffset;  // base_link -> taka-akseli
        truth_.push_back({rclcpp::Time(m.header.stamp).seconds(),
                          {m.pose.pose.position.x - d * std::cos(yaw), m.pose.pose.position.y - d * std::sin(yaw), yaw}});
        // Seinävara kuten mapping_lap: seinän pinta 0.25 m radan reunasta.
        const Pose2D& p = truth_.back().pose;
        if (log_) log_ << "T " << truth_.back().t << ' ' << p.x << ' ' << p.y << ' ' << p.yaw << '\n';
        trackS_ = track::project(p.x, p.y, trackS_);
        const double e = track::lateral(p.x, p.y, trackS_);
        const track::Sample s = track::evaluate(trackS_);
        const double clearance = std::min(s.widthLeft + 0.25 - e, s.widthRight + 0.25 + e);
        minWallClearance_ = std::min(minWallClearance_, clearance);
        if (clearance < 0.10) ++collisionSamples_;
    }

    void publish(const DriveCommand& cmd)
    {
        geometry_msgs::msg::Twist out;
        out.linear.x = cmd.speed;
        out.angular.z = cmd.speed * std::tan(cmd.steer) / GapFollowerConfig{}.wheelbase;
        cmdPub_->publish(out);
    }

    // Tosiasento hetkellä t (lineaarinen interpolointi historiasta).
    std::optional<Pose2D> truthAt(double t) const
    {
        for (size_t i = 1; i < truth_.size(); ++i) {
            if (truth_[i].t < t) continue;
            const auto& a = truth_[i - 1];
            const auto& b = truth_[i];
            if (a.t > t) return std::nullopt;
            const double w = b.t > a.t ? (t - a.t) / (b.t - a.t) : 0.0;
            return Pose2D{a.pose.x + w * (b.pose.x - a.pose.x), a.pose.y + w * (b.pose.y - a.pose.y),
                          wrapAngle(a.pose.yaw + w * wrapAngle(b.pose.yaw - a.pose.yaw))};
        }
        return std::nullopt;
    }

    void finish(const char* reason)
    {
        if (done_) return;
        done_ = true;
        publish({});
        const int closures = slam_.loopClosures();
        slam_.optimize(30);
        const bool written = writeMapServer(slam_.buildMap(), mapPath_);

        double sumSq = 0.0, maxError = 0.0, sumSqYaw = 0.0;
        int samples = 0;
        for (int k = 0; k < slam_.keyframes(); ++k) {
            const auto q = truthAt(keyframeStamps_[k]);
            if (!q) continue;
            const Pose2D& p = slam_.keyframePose(k);
            const double e = std::hypot(p.x - q->x, p.y - q->y);
            sumSq += e * e;
            sumSqYaw += std::pow(wrapAngle(p.yaw - q->yaw), 2);
            maxError = std::max(maxError, e);
            ++samples;
        }
        const int n = std::max(1, samples);
        std::cout << std::fixed << std::setprecision(3) << "mapping_done reason=\"" << reason
                  << "\" simulated=" << (lastImu_ ? *lastImu_ - *startTime_ : 0.0) << " s track=" << track_data::name
                  << '\n'
                  << "keyframes=" << slam_.keyframes() << " loop_closures=" << closures
                  << " gyro_bias_est=" << gyroBias_.value_or(0.0) << " rad/s\n";
        if (samples > 0)
            std::cout << "slam_rms_pos=" << std::sqrt(sumSq / n) << " m slam_max_pos=" << maxError
                      << " m slam_rms_yaw=" << std::sqrt(sumSqYaw / n) << " rad truth_samples=" << samples << '\n'
                      << "min_wall_clearance=" << minWallClearance_ << " m collisions=" << collisionSamples_ << '\n';
        std::cout << (written ? "map=" : "MAP WRITE FAILED: ") << mapPath_ << std::endl;
        rclcpp::shutdown();
    }

    struct OdometrySample {
        double t, dt, speed, yawRate;
    };
    struct TruthSample {
        double t;
        Pose2D pose;
    };

    GapFollower driver_;
    Slam slam_;
    std::string mapPath_;
    double maxTime_ = 120.0, calibrationTime_ = 1.0;
    int stopLoopClosures_ = 10;
    std::optional<double> startTime_, lastImu_, gyroBias_;
    double gyroSum_ = 0.0;
    int gyroSamples_ = 0;
    double speed_ = 0.0;
    std::deque<OdometrySample> pending_;
    std::vector<double> keyframeStamps_;
    std::vector<TruthSample> truth_;  // koko ajo (~100 Hz × 2 min)
    double trackS_ = 0.0, minWallClearance_ = 1e9;
    int collisionSamples_ = 0;
    int scans_ = 0;
    bool done_ = false;
    std::ofstream log_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmdPub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imuSub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheelSub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scanSub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr truthSub_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MappingNode>();
    rclcpp::spin(node);
    if (rclcpp::ok()) rclcpp::shutdown();
    return 0;
}
