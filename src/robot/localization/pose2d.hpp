#pragma once
// 2D-asento ja sen laskutoimitukset (SE(2)). Käyttäjät: partikkelisuodin, SLAM.
//
// Pose2D = [x, y, yaw]: paikka [m] ja suunta [rad] maailmassa (tai jonkin toisen asennon
// koordinaatistossa, ks. compose / between). Auton asento on TAKA-AKSELILLA, kuten CarModel.

#include <cmath>

struct Pose2D {
    double x = 0.0, y = 0.0, yaw = 0.0;
};

struct Point2D {
    double x = 0.0, y = 0.0;
};

inline double wrapAngle(double a) { return std::remainder(a, 2.0 * 3.14159265358979323846); }

// a ⊕ b: asento b on annettu a:n koordinaatistossa -> b maailmassa.
inline Pose2D compose(const Pose2D& a, const Pose2D& b)
{
    const double c = std::cos(a.yaw), s = std::sin(a.yaw);
    return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, wrapAngle(a.yaw + b.yaw)};
}

inline Pose2D inverse(const Pose2D& a)
{
    const double c = std::cos(a.yaw), s = std::sin(a.yaw);
    return {-(c * a.x + s * a.y), -(-s * a.x + c * a.y), wrapAngle(-a.yaw)};
}

// b a:n koordinaatistossa: a ⊕ between(a, b) = b.
inline Pose2D between(const Pose2D& a, const Pose2D& b) { return compose(inverse(a), b); }

// Sama suunta, paikka d metriä eteenpäin: taka-akseli -> base_link d = SensorSpec::poseOffset,
// base_link -> taka-akseli −poseOffset.
inline Pose2D moveForward(const Pose2D& a, double d)
{
    return {a.x + d * std::cos(a.yaw), a.y + d * std::sin(a.yaw), a.yaw};
}

// Piste p (asennon koordinaatistossa) maailmaan.
inline Point2D transform(const Pose2D& a, const Point2D& p)
{
    const double c = std::cos(a.yaw), s = std::sin(a.yaw);
    return {a.x + c * p.x - s * p.y, a.y + s * p.x + c * p.y};
}
