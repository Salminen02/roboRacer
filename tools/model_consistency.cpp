// Yhtäpitävyystesti: simulaattorin malli (CarModel, C++) vs. MPC:n malli
// (acados.py: car_ode, CasADin generoima C-funktio). Ajaa kiinteällä siemenellä
// satunnaisia pisteitä rajojen sisältä ja vertaa ẋ:aa kuudessa yhteisessä tilassa.
// MPC-mallissa on lisäksi radan etenemismuuttuja (7. tila, 3. ohjaus).
// Tarkoituksellinen ero: CarModel pysäyttää liikkeen rajoilla (v = 0, |delta| = max),
// joten pisteet otetaan rajojen sisäpuolelta.

#include "../src/robot/car_model.hpp"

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
    return maxError <= tolerance ? 0 : 1;
}
