// ROS 2 -solmu: Gazebon simuloimat anturit samaan muotoon kuin oikean auton anturit.
// Oikeassa autossa tätä solmua EI ajeta: sen tilalla ovat VESC-ajuri (pyörien nopeus)
// ja lidar-paikannus (partikkelisuodin). IMU tulee Gazebosta suoraan (/imu).
//
//   Gazebo                    tämä solmu                       vastaa oikeassa autossa
//   /joint_states  ------->   /wheel_odom  (100 Hz)             VESC: moottorin kierrokset
//   /ground_truth/odom ---->  /pose        (SensorSpec::poseRate) lidar-paikannus
//                             (vain publish_pose = true; muuten /pose tulee rr_localizationilta)
//
// /wheel_odom (nav_msgs/Odometry): vain twist.twist.linear.x = takapyörien keskimääräinen
//   kehänopeus [m/s] + kohina. Gazebon pyörät luistavat, joten tämä EI ole täsmälleen auton
//   nopeus, kuten ei oikeassakaan autossa.
// /pose (geometry_msgs/PoseStamped): base_linkin (auton keskipiste) paikka ja suunta
//   maailmassa + kohina. Tosipaikkaan lisätään kohina, koska oikeaa lidar-paikannusta ei
//   vielä ole; kohinatasot SensorSpecistä (src/robot/estimator/sensors.hpp).
//
// Parametrit: seed [int, oletus 1] kohinageneraattorin siemen.
//            publish_pose [bool, oletus true]: julkaise simuloitu paikannus (tosi + kohina).
//            false, kun paikannus tulee lidarista (run.sh --localization lidar).

#include "robot/estimator/sensors.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <cmath>
#include <random>

namespace {

// Huom: sama kuin gazebo/make_world.py: WHEEL_RADIUS. Oikeassa autossa vastaava luku on
// VESC:n kierrokset -> m/s -kerroin, joka kalibroidaan.
constexpr double kWheelRadius = 0.05;  // [m]

double yawFromQuaternion(const geometry_msgs::msg::Quaternion& q)
{
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

}  // namespace

class SimSensorsNode : public rclcpp::Node {
public:
    SimSensorsNode() : Node("rr_sim_sensors"), rng_(static_cast<unsigned>(declare_parameter("seed", 1)))
    {
        wheelPub_ = create_publisher<nav_msgs::msg::Odometry>("/wheel_odom", rclcpp::SensorDataQoS());
        if (declare_parameter("publish_pose", true))
            posePub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/pose", rclcpp::SensorDataQoS());
        jointSub_ = create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::JointState::SharedPtr msg) { onJoints(*msg); });
        truthSub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/ground_truth/odom", rclcpp::SensorDataQoS(),
            [this](nav_msgs::msg::Odometry::SharedPtr msg) { onTruth(*msg); });
    }

private:
    void onJoints(const sensor_msgs::msg::JointState& msg)
    {
        // Takapyörät nimellä (järjestys viestissä ei ole taattu).
        double sum = 0.0;
        int count = 0;
        for (size_t i = 0; i < msg.name.size() && i < msg.velocity.size(); ++i) {
            if (msg.name[i] == "rear_left_wheel_joint" || msg.name[i] == "rear_right_wheel_joint") {
                sum += msg.velocity[i];  // [rad/s], positiivinen eteenpäin (testattu 2026-12-10)
                ++count;
            }
        }
        if (count == 0) return;
        nav_msgs::msg::Odometry out;
        out.header.stamp = msg.header.stamp;
        out.header.frame_id = "odom";
        out.child_frame_id = "base_link";
        out.twist.twist.linear.x = kWheelRadius * sum / count + spec_.wheelSpeedNoise * normal_(rng_);
        wheelPub_->publish(out);
    }

    void onTruth(const nav_msgs::msg::Odometry& msg)
    {
        if (!posePub_) return;
        const double t = rclcpp::Time(msg.header.stamp).seconds();
        if (t - lastPoseTime_ < 1.0 / spec_.poseRate - 1e-6) return;
        lastPoseTime_ = t;

        const auto& p = msg.pose.pose;
        const double yaw = yawFromQuaternion(p.orientation) + spec_.yawNoise * normal_(rng_);
        geometry_msgs::msg::PoseStamped out;
        out.header = msg.header;
        out.header.frame_id = "odom";
        out.pose.position.x = p.position.x + spec_.posNoise * normal_(rng_);
        out.pose.position.y = p.position.y + spec_.posNoise * normal_(rng_);
        out.pose.orientation.z = std::sin(yaw / 2.0);
        out.pose.orientation.w = std::cos(yaw / 2.0);
        posePub_->publish(out);
    }

    SensorSpec spec_;
    std::mt19937 rng_;
    std::normal_distribution<double> normal_{0.0, 1.0};
    double lastPoseTime_ = -1e9;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr wheelPub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr posePub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jointSub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr truthSub_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SimSensorsNode>());
    rclcpp::shutdown();
    return 0;
}
