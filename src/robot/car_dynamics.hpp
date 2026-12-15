#pragma once
// Dynaaminen polkupyörämalli (yksiraiteinen), jossa renkaat voivat luistaa. Tarkoitus: oma
// simulaatio lähemmäs Gazeboa (gazebo/make_world.py), kun MPC käyttää edelleen kinemaattista
// CarModelia. Ero näiden välillä on siis tahallinen mallivirhe, kuten Gazebossa.
//
// Mitä Gazebossa tapahtuu ja miten se mallinnetaan:
//  - Vain takapyörät vetävät ja jarruttavat (gz AckermannSteering asettaa takapyörien
//    nopeuden). Pyörän kehänopeus wheelSpeed seuraa komentoa kuten CarModelin v
//    (v̇ = a − vastus); kori seuraa pyörää rengasvoiman kautta. Jarrutuksessa takapyörien
//    pito loppuu: Gazebo-loki 2026-12-13 (tosipaikka, 30 s): komento −4 m/s² -> toteutunut
//    −4.5 m/s² (kinemaattisesti −5.4 vastuksineen), pyörä ~0.4 m/s koria hitaampi.
//  - Kitka on Coulombin kitka (ODE/DART, μ = 1): renkaat eivät juuri luista ennen pidon
//    loppumista. Mallissa voima = μ Fz tanh(liukunopeus / slipVelocityScale) liukunopeutta
//    vastaan, eli lähes Coulomb, mutta jatkuva (ei singulariteettia nollanopeudessa).
//    Kitkapyramidi kuten ODE/DART: pyörän pituus- ja sivusuunta rajataan ERIKSEEN (μ ja μ2),
//    ei kitkaympyrää. Huom: kitkaympyrällä jarrutus mutkassa vei takapään sivupidon ja auto
//    pyörähti (2026-12-13), mitä Gazebossa ei tapahdu.
//  - Pystykuorma siirtyy jarrutuksessa eteen (massakeskipisteen korkeus).
//
// Tilan järjestys: kuusi ensimmäistä tilaa ovat samat kuin CarModelissa (taka-akselin paikka,
// suunta, servon asetusarvo, pituussuuntainen nopeus, pyörien todellinen kulma), joten
// state().head<6>() kelpaa säätimelle ja grafiikalle sellaisenaan. Lisäksi:
//   vy         sivuttaisnopeus massakeskipisteessä, auton koordinaatistossa [m/s] (> 0 vasemmalle)
//   yawRate    kiertymisnopeus [rad/s]
//   wheelSpeed takapyörien kehänopeus [m/s] (pyöräanturi mittaa tätä)
// Ohjaus on sama kuin CarModelissa: [kiihtyvyys, ohjauskulman muutosnopeus].
//
// Huom: jäykkä malli (pito ~ μ Fz / slipVelocityScale). Integrointiaskel ≤ 1 ms
// (Robot asettaa setMaxStep).

#include "car_model.hpp"

#include <s/dynamics.hpp>

#include <algorithm>
#include <cmath>

struct CarDynamicsModel : s::DynamicsModel<9, 2> {
    enum X { px, py, yaw, delta, v, steer, vy, yawRate, wheelSpeed };
    enum U { accel, steerRate };

    // Yhteiset parametrit (akseliväli, ohjausraja, servo, vastus) kinemaattisesta mallista.
    CarModel kinematic;

    // Gazebon auto (gazebo/make_world.py): runko 3.0 kg + 4 pyörää 0.15 kg + 2 ohjauslinkkiä
    // 0.05 kg. Massakeskipiste akselien puolivälissä (base_link).
    double mass = 3.7;                 // [kg]
    double yawInertia = 0.087;         // [kg m^2] runko (0.45 x 0.20 m) + pyörät kulmissa
    double frontDistance = 0.15;       // [m] massakeskipisteestä etuakselille
    double friction = 1.0;             // μ (make_world.py: <mu>1.0</mu>)
    double gravity = 9.81;             // [m/s^2]
    // Massakeskipisteen "korkeus" kuormansiirrossa [m]. Huom: sovitettu Gazebo-lokiin
    // (jarrutusraja ~4.5 m/s²: μ g lf / (L + μ h)), ei geometriasta (rungon keskipiste 0.07 m).
    double centerHeight = 0.026;
    // Liukunopeus, jolla kitkavoima on tanh(1) = 76 % maksimista [m/s]. Pieni = lähes Coulomb.
    double slipVelocityScale = 0.05;
    // Pyörän ja korin nopeusero rajataan, kuten rr_mpc_node rajaa nopeuskomennon
    // (v_estimaatti ± 1 m/s). Ilman rajaa lukkiutunut pyörä jäisi kauas korista.
    double maxWheelSlip = 1.0;         // [m/s]

    double rearDistance() const { return kinematic.wheelbase - frontDistance; }

    // Kitkavoima yhteen suuntaan liukunopeutta slip [m/s] vastaan, enintään μ Fz.
    double tireForce(double slip, double normalForce) const
    {
        return -friction * normalForce * std::tanh(slip / slipVelocityScale);
    }

    State derivative(const State& x, const Input& u, double) const override
    {
        const double lf = frontDistance, lr = rearDistance(), wheelbase = kinematic.wheelbase;
        const double vx = x[v], r = x[yawRate];

        // Pyörän kehänopeus: kuten CarModelin v (rr_mpc_node vähentää vastukset komennosta).
        double dWheel = u[accel] - kinematic.resistance(x[wheelSpeed]);
        if (x[wheelSpeed] <= 0.0 && dWheel < 0.0) dWheel = 0.0;

        // Pystykuormat. Huom: pituuskiihtyvyytenä pyörän kiihtyvyys (algebrallinen silmukka
        // vältetään), rajattuna pitoon.
        const double ax = std::clamp(dWheel, -friction * gravity, friction * gravity);
        const double rearLoad = mass * (gravity * lf + ax * centerHeight) / wheelbase;
        const double frontLoad = mass * gravity - rearLoad;

        // Taka: liukunopeus = kosketuspisteen nopeus − pyörän kehänopeus (pituussuunta).
        const double rearFx = tireForce(vx - x[wheelSpeed], rearLoad);
        const double rearFy = tireForce(x[vy] - lr * r, rearLoad);

        // Etu: vapaasti pyörivä, joten voima vain pyörän sivusuuntaan.
        const double c = std::cos(x[steer]), s = std::sin(x[steer]);
        const double frontLateralVelocity = -vx * s + (x[vy] + lf * r) * c;
        const double frontFy = tireForce(frontLateralVelocity, frontLoad);

        const double fx = rearFx - frontFy * s;
        const double fy = rearFy + frontFy * c;

        double dDelta = u[steerRate];
        if ((x[delta] >= kinematic.maxSteer && dDelta > 0.0) || (x[delta] <= -kinematic.maxSteer && dDelta < 0.0))
            dDelta = 0.0;

        // Taka-akselin nopeus maailmassa: (vx, vy − lr r) auton koordinaatistossa.
        const double cy = std::cos(x[yaw]), sy = std::sin(x[yaw]);
        const double rearVy = x[vy] - lr * r;

        State dx;
        dx[px] = vx * cy - rearVy * sy;
        dx[py] = vx * sy + rearVy * cy;
        dx[yaw] = r;
        dx[delta] = dDelta;
        dx[v] = fx / mass + x[vy] * r;
        dx[steer] = (x[delta] - x[steer]) / kinematic.steerTimeConstant;
        dx[vy] = fy / mass - vx * r;
        dx[yawRate] = (lf * frontFy * c - lr * rearFy) / yawInertia;
        dx[wheelSpeed] = dWheel;
        return dx;
    }

    void project(State& x) const override
    {
        x[delta] = std::clamp(x[delta], -kinematic.maxSteer, kinematic.maxSteer);
        x[steer] = std::clamp(x[steer], -kinematic.maxSteer, kinematic.maxSteer);
        x[wheelSpeed] = std::clamp(x[wheelSpeed], std::max(0.0, x[v] - maxWheelSlip), x[v] + maxWheelSlip);
    }

    // Tila, jossa renkaat eivät luista (taka-akselilla ei sivunopeutta, pyörä = kori):
    // kinemaattisen mallin tila -> dynaamisen mallin tila.
    State fromKinematic(const CarModel::State& k) const
    {
        State x;
        x.head<6>() = k;
        x[yawRate] = k[CarModel::v] * std::tan(k[CarModel::steer]) / kinematic.wheelbase;
        x[vy] = rearDistance() * x[yawRate];
        x[wheelSpeed] = k[CarModel::v];
        return x;
    }

    std::array<std::string, 9> stateNames() const override
    {
        return {"x", "y", "yaw", "delta", "v", "steer", "vy", "yaw_rate", "wheel_speed"};
    }
    std::array<std::string, 2> inputNames() const override { return {"accel", "steer_rate"}; }
};
