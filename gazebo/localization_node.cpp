// ROS 2 -solmu: lidar-paikannus (ParticleFilter). Julkaisee /pose, jonka rr_mpc_node
// syöttää EKF:lle. Sama koodi kuin omassa simulaatiossa (mpc_benchmark, skenaario "lidar");
// tarkoitettu ajettavaksi sellaisenaan myös oikeassa autossa.
//
// Sisään:
//   /scan        sensor_msgs/LaserScan: pitää vastata LidarSpeciä (1081 sädettä, ±135°),
//                muuten pyyhkäisy hylätään ja solmu varoittaa.
//   /imu         sensor_msgs/Imu: angular_velocity.z = gyro [rad/s]. Tahdistaa ennustuksen
//                (dt IMU-aikaleimoista, kuten rr_mpc_node).
//   /wheel_odom  nav_msgs/Odometry: twist.twist.linear.x = pyörien nopeus [m/s]
// Ulos:
//   /pose        geometry_msgs/PoseStamped: base_linkin paikka ja suunta maailmassa,
//                aikaleima = hetki, jota paikka kuvaa (viimeisin IMU-ennustus, ei pyyhkäisyn
//                hetki). Julkaistaan jokaisen pyyhkäisyn jälkeen (40 Hz).
//
// Viive: pyyhkäisy on vanhempi kuin partikkelit (renderöinti, silta, jono). Odometria-
// historiasta lasketaan liike pyyhkäisyhetkestä nykyhetkeen, ja suodin vertaa pyyhkäisyä
// partikkelien paikkaan pyyhkäisyhetkellä (ParticleFilter::update, motionSinceScan).
//
// Kartta: oletuksena radan seinät (track_walls.hpp), samat kuin Gazebossa. Parametri
// map_yaml: map_server-kartta (YAML + PGM), esim. SLAMin kartoituskierrokselta.
//
// Parametrit:
//   initial_x, initial_y, initial_yaw [m, m, rad; oletus 0]: base_linkin alkupaikka
//     (radan lähtöpaikka). Oikeassa autossa tämä annettaisiin RVizistä.
//   particles [oletus 800]

#include "robot/estimator/sensors.hpp"
#include "robot/localization/particle_filter.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <optional>

class LocalizationNode : public rclcpp::Node {
public:
    LocalizationNode()
        : Node("rr_localization"), map_(loadMap()), pf_(map_, LidarSpec{}, config())
    {
        // Alkupaikka base_linkille -> taka-akselille (partikkelien vertailupiste).
        const double x = declare_parameter("initial_x", 0.0), y = declare_parameter("initial_y", 0.0);
        const double yaw = declare_parameter("initial_yaw", 0.0);
        const double d = SensorSpec{}.poseOffset;
        pf_.initialize({x - d * std::cos(yaw), y - d * std::sin(yaw), yaw});

        const auto qos = rclcpp::SensorDataQoS();
        posePub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/pose", qos);
        imuSub_ = create_subscription<sensor_msgs::msg::Imu>(
            "/imu", qos, [this](sensor_msgs::msg::Imu::SharedPtr m) { onImu(*m); });
        wheelSub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/wheel_odom", qos, [this](nav_msgs::msg::Odometry::SharedPtr m) { speed_ = m->twist.twist.linear.x; });
        scanSub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", qos, [this](sensor_msgs::msg::LaserScan::SharedPtr m) { onScan(*m); });
        RCLCPP_INFO(get_logger(), "Kartta %dx%d solua (%.2f m), %d partikkelia, alku (%.2f, %.2f, %.2f)",
                    map_.width(), map_.height(), map_.resolution(), static_cast<int>(pf_.particles().size()), x, y,
                    yaw);
    }

private:
    // map_yaml tyhjä: kartta radan seinistä (track_walls.hpp). Muuten map_server-kartta
    // (SLAMin kartoituskierros, run.sh --map).
    OccupancyMap loadMap()
    {
        const std::string path = declare_parameter("map_yaml", std::string{});
        if (path.empty()) return OccupancyMap::fromWalls(walls::segments());
        OccupancyMap map = OccupancyMap::fromMapServer(path);
        if (map.width() == 0) throw std::runtime_error("karttaa ei voitu lukea: " + path);
        return map;
    }

    ParticleFilterConfig config()
    {
        ParticleFilterConfig c;
        c.particles = static_cast<int>(declare_parameter("particles", c.particles));
        return c;
    }

    void onImu(const sensor_msgs::msg::Imu& m)
    {
        const double t = rclcpp::Time(m.header.stamp).seconds();
        if (lastImu_) {
            const double dt = std::clamp(t - *lastImu_, 0.0, 0.1);
            pf_.predict(speed_, m.angular_velocity.z, dt);
            history_.push_back({t, dt, speed_, m.angular_velocity.z});
            while (!history_.empty() && history_.front().t < t - 1.0) history_.pop_front();  // 1 s riittää
        }
        lastImu_ = t;
    }

    void onScan(const sensor_msgs::msg::LaserScan& m)
    {
        const LidarSpec spec;
        if (static_cast<int>(m.ranges.size()) != spec.beams || std::abs(m.angle_min - spec.angleMin) > 1e-3 ||
            std::abs(m.angle_increment - spec.angleStep) > 1e-5) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "Pyyhkäisy ei vastaa LidarSpeciä (%zu sädettä, angle_min %.4f, askel %.6f); hylätään",
                                 m.ranges.size(), m.angle_min, m.angle_increment);
            return;
        }
        LidarScan scan;
        scan.stamp = rclcpp::Time(m.header.stamp).seconds();
        scan.ranges.assign(m.ranges.begin(), m.ranges.end());

        const auto start = std::chrono::steady_clock::now();
        pf_.update(scan, motionSince(scan.stamp));
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        maxUpdateMs_ = std::max(maxUpdateMs_, ms);
        if (++scans_ % 400 == 0)  // ~10 s välein
            RCLCPP_INFO(get_logger(), "pyyhkäisyjä %d, päivitys max %.1f ms, Neff %.0f", scans_, maxUpdateMs_,
                        pf_.effectiveSampleSize());

        const Pose2D p = pf_.estimate();
        const double d = SensorSpec{}.poseOffset;  // taka-akseli -> base_link
        geometry_msgs::msg::PoseStamped out;
        out.header.stamp = lastImu_ ? rclcpp::Time(static_cast<int64_t>(*lastImu_ * 1e9), RCL_ROS_TIME)
                                    : rclcpp::Time(m.header.stamp);
        out.header.frame_id = "odom";
        out.pose.position.x = p.x + d * std::cos(p.yaw);
        out.pose.position.y = p.y + d * std::sin(p.yaw);
        out.pose.orientation.z = std::sin(p.yaw / 2.0);
        out.pose.orientation.w = std::cos(p.yaw / 2.0);
        posePub_->publish(out);
    }

    // Liike hetkestä since nykyhetkeen (viimeisin IMU) odometriahistoriasta, auton
    // koordinaatistossa hetkellä since. Näyte i kattaa välin (t_i − dt_i, t_i].
    Pose2D motionSince(double since) const
    {
        Pose2D m;
        for (const auto& s : history_) {
            const double dt = std::min(s.dt, s.t - since);  // osittain ennen since
            if (dt <= 0.0) continue;
            m.x += s.speed * std::cos(m.yaw) * dt;
            m.y += s.speed * std::sin(m.yaw) * dt;
            m.yaw += s.yawRate * dt;
        }
        return m;
    }

    struct OdometrySample {
        double t, dt, speed, yawRate;
    };
    std::deque<OdometrySample> history_;

    OccupancyMap map_;  // ennen pf_:ää: suodin pitää viitteen karttaan
    ParticleFilter pf_;
    double speed_ = 0.0;
    std::optional<double> lastImu_;
    int scans_ = 0;
    double maxUpdateMs_ = 0.0;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr posePub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imuSub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheelSub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scanSub_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LocalizationNode>());
    rclcpp::shutdown();
    return 0;
}
