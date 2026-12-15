#pragma once
// ROS-viestien muunnokset solmuille (rr_mpc_node, rr_localization, rr_mapping, rr_sim_sensors).

#include "robot/localization/lidar.hpp"
#include "robot/localization/pose2d.hpp"

#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include <cmath>
#include <optional>

inline double yawFromQuaternion(const geometry_msgs::msg::Quaternion& q)
{
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

inline Pose2D toPose2D(const geometry_msgs::msg::Pose& p)
{
    return {p.position.x, p.position.y, yawFromQuaternion(p.orientation)};
}

// nullopt ja varoitus (5 s välein), jos pyyhkäisy ei vastaa LidarSpeciä.
inline std::optional<LidarScan> toLidarScan(const sensor_msgs::msg::LaserScan& m, rclcpp::Node& node)
{
    const LidarSpec spec;
    if (static_cast<int>(m.ranges.size()) != spec.beams || std::abs(m.angle_min - spec.angleMin) > 1e-3 ||
        std::abs(m.angle_increment - spec.angleStep) > 1e-5) {
        RCLCPP_WARN_THROTTLE(node.get_logger(), *node.get_clock(), 5000,
                             "Pyyhkäisy ei vastaa LidarSpeciä (%zu sädettä, angle_min %.4f, askel %.6f); hylätään",
                             m.ranges.size(), m.angle_min, m.angle_increment);
        return std::nullopt;
    }
    LidarScan scan;
    scan.stamp = rclcpp::Time(m.header.stamp).seconds();
    scan.ranges.assign(m.ranges.begin(), m.ranges.end());
    return scan;
}
