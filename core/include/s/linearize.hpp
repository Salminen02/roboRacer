#pragma once
// Linearisointi pisteessä (x, u):  ẋ ≈ f(x, u) + A (x - x̄) + B (u - ū).
// Keskeisdifferenssit; toimii kaikille malleille ilman lisätyötä (LQR, lineaarinen MPC).
//
// Huom: mallit, joiden tilassa on rajoite (esim. yksikkökvaternio), linearisoituvat
// tässä tilavektorin koordinaateissa, eivät tangenttiavaruudessa.

#include "dynamics.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace s {

template <Dynamics M>
struct Linearization {
    Eigen::Matrix<double, M::nx, M::nx> A;
    Eigen::Matrix<double, M::nx, M::nu> B;
};

template <Dynamics M>
Linearization<M> linearize(const M& m, const typename M::State& x, const typename M::Input& u,
                           double t = 0.0)
{
    // Keskeisdifferenssin optimaalinen askel ~ eps^(1/3), skaalattuna muuttujan suuruuteen.
    const double base = std::cbrt(std::numeric_limits<double>::epsilon());
    auto stepFor = [&](double value) { return base * std::max(1.0, std::abs(value)); };

    Linearization<M> lin;
    for (int i = 0; i < M::nx; ++i) {
        const double h = stepFor(x[i]);
        typename M::State xp = x, xm = x;
        xp[i] += h;
        xm[i] -= h;
        lin.A.col(i) = (m.derivative(xp, u, t) - m.derivative(xm, u, t)) / (2.0 * h);
    }
    for (int j = 0; j < M::nu; ++j) {
        const double h = stepFor(u[j]);
        typename M::Input up = u, um = u;
        up[j] += h;
        um[j] -= h;
        lin.B.col(j) = (m.derivative(x, up, t) - m.derivative(x, um, t)) / (2.0 * h);
    }
    return lin;
}

}  // namespace s
