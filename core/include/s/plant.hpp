#pragma once
// Plant: simuloitu järjestelmä = malli + tila + ohjaus + aika + integraattori.
//
//   s::Plant<CarModel> car;          // RK4 oletuksena
//   car.input() = u;                 // ohjaus pysyy voimassa, kunnes se vaihdetaan
//   car.step(0.01);                  // integroi 10 ms (tarvittaessa pienemmissä osissa)
//   car.state()[CarModel::v];
//
// Simulaatiokohtaiset apufunktiot lisätään aliluokkaan:
//   class Robot : public s::Plant<CarModel> { void setAcceleration(double a) {...} };

#include "integrators.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace s {

template <Dynamics M, class Integrator = RK4>
class Plant {
public:
    using Model = M;
    using State = typename M::State;
    using Input = typename M::Input;

    explicit Plant(M model = M{}) : model_(std::move(model)) { reset(); }

    // Integroi dt eteenpäin. Jos dt > maxStep, askel jaetaan tasaisiin osiin.
    void step(double dt)
    {
        if (dt <= 0.0) return;
        const int n = maxStep_ > 0.0 ? std::max(1, static_cast<int>(std::ceil(dt / maxStep_ - 1e-9))) : 1;
        const double h = dt / n;
        for (int i = 0; i < n; ++i) {
            x_ = Integrator::step(model_, x_, u_, t_, h);
            t_ += h;
        }
    }

    void reset(const State& x0 = State::Zero())
    {
        x_ = x0;
        u_.setZero();
        t_ = 0.0;
    }

    State& state() { return x_; }
    const State& state() const { return x_; }
    Input& input() { return u_; }
    const Input& input() const { return u_; }
    double time() const { return t_; }

    M& model() { return model_; }
    const M& model() const { return model_; }

    // Suurin yksittäinen integrointiaskel; 0 = ei rajaa.
    void setMaxStep(double maxStep) { maxStep_ = maxStep; }

private:
    M model_;
    State x_ = State::Zero();
    Input u_ = Input::Zero();
    double t_ = 0.0;
    double maxStep_ = 0.0;
};

}  // namespace s
