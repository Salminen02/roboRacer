#pragma once
// Kinemaattinen polkupyörämalli, jossa on vierintävastus, ilmanvastus ja ohjausservon viive.
// Tilan järjestys on sama kuin MPC-mallissa (controller/acados.py: car_ode),
// jonka tilassa on lisäksi radan etenemismuuttuja (7. tila).
//
// Ohjaus kahdessa osassa: delta = servon ASETUSARVO (komento, integroidaan steerRate:sta),
// steer = pyörien TODELLINEN kulma, joka seuraa asetusarvoa 1. kertaluvun viiveellä
// (aikavakio steerTimeConstant). Suunta muuttuu todellisen kulman mukaan. Ilman viivettä
// MPC ennusti 7 m/s:ssa liian tiukan linjan ja auto osui Gazebossa seinään (2026-12-11).

#include <s/dynamics.hpp>

#include <algorithm>
#include <cmath>

struct CarModel : s::DynamicsModel<6, 2> {
    // paikka [m] (taka-akselin keskipiste), suunta [rad], ohjauskulman asetusarvo [rad],
    // nopeus [m/s], pyörien todellinen ohjauskulma [rad]
    enum X { px, py, yaw, delta, v, steer };
    enum U { accel, steerRate };       // kiihtyvyys [m/s^2], ohjauskulman muutosnopeus [rad/s]

    double wheelbase = 0.30;           // [m]
    double rollingResistance = 0.45;   // [m/s^2]
    double quadraticDrag = 0.04;       // [1/m]
    double maxSteer = 0.65;            // [rad]
    // Servon aikavakio [s]. Huom: kopio Gazebon servosta (gazebo/make_world.py:
    // 1 / STEER_P_GAIN); pidä samana. Sama arvo on acados.py:ssä (steer_time_constant).
    double steerTimeConstant = 0.1;

    // Vierintä- ja ilmanvastus nopeudella v [m/s^2]. Vierintävastus pehmennetty nollan lähellä.
    double resistance(double speed) const
    {
        const double v2 = speed * speed;
        return rollingResistance * v2 / (v2 + 0.01) + quadraticDrag * v2;
    }

    State derivative(const State& x, const Input& u, double) const override
    {
        // Rajoilla oleva tila ei liiku rajan yli: paikallaan oleva auto ei peruuta
        // jarruttamalla, eikä ohjauskulma kasva rajan yli.
        double dv = u[accel] - resistance(x[v]);
        if (x[v] <= 0.0 && dv < 0.0) dv = 0.0;
        double dDelta = u[steerRate];
        if ((x[delta] >= maxSteer && dDelta > 0.0) || (x[delta] <= -maxSteer && dDelta < 0.0)) dDelta = 0.0;

        State dx;
        dx[px] = x[v] * std::cos(x[yaw]);
        dx[py] = x[v] * std::sin(x[yaw]);
        dx[yaw] = x[v] * std::tan(x[steer]) / wheelbase;
        dx[delta] = dDelta;
        dx[v] = dv;
        dx[steer] = (x[delta] - x[steer]) / steerTimeConstant;
        return dx;
    }

    void project(State& x) const override
    {
        x[v] = std::max(0.0, x[v]);
        x[delta] = std::clamp(x[delta], -maxSteer, maxSteer);
        x[steer] = std::clamp(x[steer], -maxSteer, maxSteer);
    }

    std::array<std::string, 6> stateNames() const override { return {"x", "y", "yaw", "delta", "v", "steer"}; }
    std::array<std::string, 2> inputNames() const override { return {"accel", "steer_rate"}; }
};
