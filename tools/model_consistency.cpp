// Yhtäpitävyystesti: simulaattorin malli (CarModel, C++) vs. MPC:n malli
// (acados.py: car_ode, CasADin generoima C-funktio). Ajaa kiinteällä siemenellä
// satunnaisia pisteitä rajojen sisältä ja vertaa ẋ:aa kuudessa yhteisessä tilassa.
// MPC-mallissa on lisäksi radan etenemismuuttuja (7. tila, 3. ohjaus).
// Tarkoituksellinen ero: CarModel pysäyttää liikkeen rajoilla (v = 0, |delta| = max),
// joten pisteet otetaan rajojen sisäpuolelta.
//
// Lisäksi: dynaaminen malli (CarDynamicsModel, oman simulaation --dynamic) palautuu
// kinemaattiseksi, kun pito riittää. Maltillinen ajo (sivukiihtyvyys < 3 m/s², kiihtyvyys
// ±1.5 m/s²) 10 s molemmilla malleilla samasta alkutilasta; taka-akselin paikkojen ero pieni.

#include "../src/robot/robot.hpp"

extern "C" {
#include "acados/utils/types.h"
#include "car_mpcc_model/car_mpcc_model.h"
}

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

int main()
{
    CarModel model;
    std::mt19937 rng(12345);
    auto uniform = [&](double lo, double hi) { return std::uniform_real_distribution<double>(lo, hi)(rng); };

    int szArg, szRes, szIw, szW;
    car_mpcc_expl_ode_fun_work(&szArg, &szRes, &szIw, &szW);
    std::vector<int> iw(szIw);
    std::vector<double> w(szW);

    const int samples = 2000;
    double maxError = 0.0;
    for (int i = 0; i < samples; ++i) {
        CarModel::State x;
        x << uniform(-50, 50), uniform(-50, 50), uniform(-M_PI, M_PI),
            uniform(-0.95 * model.maxSteer, 0.95 * model.maxSteer), uniform(0.05, 15.0),
            uniform(-0.95 * model.maxSteer, 0.95 * model.maxSteer);
        CarModel::Input u{uniform(-5, 5), uniform(-1, 1)};
        const double progressRate = uniform(0, 10);

        const double xMpc[7] = {x[0], x[1], x[2], x[3], x[4], x[5], 0.0};
        const double uMpc[3] = {u[0], u[1], progressRate};
        const double p[9] = {};  // parametrit eivät vaikuta dynamiikkaan
        double fMpc[7];
        const double* arg[3] = {xMpc, uMpc, p};
        double* res[1] = {fMpc};
        if (car_mpcc_expl_ode_fun(arg, res, iw.data(), w.data(), nullptr) != 0) {
            std::printf("CasADi-funktion kutsu epäonnistui\n");
            return 1;
        }

        const CarModel::State f = model.derivative(x, u, 0.0);
        for (int k = 0; k < CarModel::nx; ++k) {
            const double error = std::abs(f[k] - fMpc[k]) / std::max(1.0, std::abs(fMpc[k]));
            if (error > maxError) maxError = error;
        }
    }

    const double tolerance = 1e-9;
    std::printf("model_consistency: samples=%d max_rel_error=%.3e tolerance=%.0e\n", samples, maxError, tolerance);

    // Dynaaminen vs. kinemaattinen maltillisessa ajossa.
    Robot kinematicCar(Robot::Physics::kinematic), dynamicCar(Robot::Physics::dynamic);
    double maxGap = 0.0;
    for (int step = 0; step < 1000; ++step) {
        const double t = step * 0.01;
        CarModel::Input u{1.5 * std::sin(0.7 * t), 0.4 * std::cos(1.3 * t)};
        if (kinematicCar.state()[CarModel::v] > 3.0) u[CarModel::accel] = std::min(u[CarModel::accel], 0.0);
        if (std::abs(kinematicCar.state()[CarModel::delta]) > 0.15) u[CarModel::steerRate] = 0.0;
        kinematicCar.input() = dynamicCar.input() = u;
        kinematicCar.step(0.01);
        dynamicCar.step(0.01);
        const State& a = kinematicCar.state();
        const State& b = dynamicCar.state();
        maxGap = std::max(maxGap, std::hypot(a[CarModel::px] - b[CarModel::px], a[CarModel::py] - b[CarModel::py]));
    }
    // 2026-12-13: 0.072 m ~8 m:n ajolla (1 m/s). Ero on tanh-kitkan liukumaa: se on suoraan
    // verrannollinen slipVelocityScaleen (0.025 -> 0.036 m). Gazebossa liukuma on samaa luokkaa
    // (kiertymisnopeus 0.993 x kinemaattinen, dynaaminen malli 0.996 x).
    const double gapTolerance = 0.10;
    std::printf("dynamic_vs_kinematic: max_position_gap=%.4f m tolerance=%.2f m\n", maxGap, gapTolerance);
    return maxError <= tolerance && maxGap <= gapTolerance ? 0 : 1;
}
