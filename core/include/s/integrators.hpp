#pragma once
// Integraattorit: x(t + dt) mallista ja vakio-ohjauksesta (zero-order hold).
//
// Jokainen integraattori on tyyppi, jolla on staattinen step(). Uusi integraattori
// (esim. RK45, implisiittinen Euler) lisätään samalla muodolla, ja s::Plant voi
// käyttää sitä suoraan: s::Plant<Malli, OmaIntegraattori>.
// project() kutsutaan vain kokonaisen askeleen jälkeen.

#include "dynamics.hpp"

namespace s {

struct Euler {
    template <Dynamics M>
    static typename M::State step(const M& m, const typename M::State& x,
                                  const typename M::Input& u, double t, double dt)
    {
        typename M::State next = x + dt * m.derivative(x, u, t);
        m.project(next);
        return next;
    }
};

struct RK4 {
    template <Dynamics M>
    static typename M::State step(const M& m, const typename M::State& x,
                                  const typename M::Input& u, double t, double dt)
    {
        const typename M::State k1 = m.derivative(x, u, t);
        const typename M::State k2 = m.derivative(x + 0.5 * dt * k1, u, t + 0.5 * dt);
        const typename M::State k3 = m.derivative(x + 0.5 * dt * k2, u, t + 0.5 * dt);
        const typename M::State k4 = m.derivative(x + dt * k3, u, t + dt);
        typename M::State next = x + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
        m.project(next);
        return next;
    }
};

// Lyhyet funktiomuodot: s::rk4(malli, x, u, t, dt)
template <Dynamics M>
typename M::State euler(const M& m, const typename M::State& x, const typename M::Input& u,
                        double t, double dt)
{
    return Euler::step(m, x, u, t, dt);
}

template <Dynamics M>
typename M::State rk4(const M& m, const typename M::State& x, const typename M::Input& u,
                      double t, double dt)
{
    return RK4::step(m, x, u, t, dt);
}

}  // namespace s
