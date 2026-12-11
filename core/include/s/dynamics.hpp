#pragma once
// Dynamiikkamalli: jatkuva-aikainen tilamalli  ẋ = f(x, u, t).
//
// Uusi malli = aliluokka, jossa on vähintään derivative(). Kaikki muu on valinnaista:
//
//   struct Pendulum : s::DynamicsModel<2, 1> {
//       enum X { theta, omega };
//       enum U { torque };
//       double g = 9.81, l = 1.0;
//       State derivative(const State& x, const Input& u, double) const override {
//           return State{x[omega], -g / l * std::sin(x[theta]) + u[torque]};
//       }
//   };
//
// Sen jälkeen kaikki core-työkalut toimivat mallille sellaisenaan:
// s::rk4, s::euler (integrators.hpp), s::linearize (linearize.hpp), s::Plant (plant.hpp).

#include <Eigen/Core>

#include <array>
#include <concepts>
#include <string>

namespace s {

template <int NX, int NU>
class DynamicsModel {
public:
    static constexpr int nx = NX;
    static constexpr int nu = NU;
    using State = Eigen::Matrix<double, NX, 1>;
    using Input = Eigen::Matrix<double, NU, 1>;

    virtual ~DynamicsModel() = default;

    // ẋ = f(x, u, t). Ainoa pakollinen funktio.
    virtual State derivative(const State& x, const Input& u, double t) const = 0;

    // Kutsutaan jokaisen integrointiaskeleen jälkeen (ei RK4:n välivaiheissa).
    // Esim. kvaternion normalisointi, kulman kääritys tai fyysiset rajat.
    virtual void project(State& /*x*/) const {}

    // Nimet lokitukseen ja kuvaajiin. Oletuksena x0, x1, ... ja u0, u1, ...
    virtual std::array<std::string, NX> stateNames() const { return indexedNames<NX>("x"); }
    virtual std::array<std::string, NU> inputNames() const { return indexedNames<NU>("u"); }

private:
    template <int N>
    static std::array<std::string, N> indexedNames(const char* prefix)
    {
        std::array<std::string, N> names;
        for (int i = 0; i < N; ++i) names[i] = prefix + std::to_string(i);
        return names;
    }
};

// Mikä tahansa tyyppi, jolla on State, Input, derivative() ja project(), kelpaa
// core-työkaluille. DynamicsModel-aliluokat täyttävät tämän automaattisesti.
template <class M>
concept Dynamics = requires(const M& m, typename M::State x, const typename M::Input& u, double t) {
    { M::nx } -> std::convertible_to<int>;
    { M::nu } -> std::convertible_to<int>;
    { m.derivative(x, u, t) } -> std::convertible_to<typename M::State>;
    m.project(x);
};

}  // namespace s
