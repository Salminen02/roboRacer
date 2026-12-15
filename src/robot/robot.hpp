#pragma once

#include "car_dynamics.hpp"
#include "car_model.hpp"

#include <s/plant.hpp>

using State = CarModel::State;

// Auto omassa simulaatiossa. Fysiikka valitaan luotaessa:
//   kinematic  CarModel (sama kuin MPC:n malli, ei mallivirhettä), RK4
//   dynamic    CarDynamicsModel (renkaat luistavat, lähempänä Gazeboa), RK4 ≤ 1 ms askelin
// Muu koodi näkee aina CarModelin tilan (state()[CarModel::v] jne.): dynaamisessa mallissa
// sen kuusi ensimmäistä tilaa. state()-viitteen kautta kirjoitettu tila (alkupaikka)
// otetaan käyttöön seuraavassa step()-kutsussa luistamattomana tilana (fromKinematic).
class Robot {
public:
    enum class Physics { kinematic, dynamic };

    explicit Robot(Physics physics = Physics::kinematic) : physics_(physics)
    {
        dynamic_.setMaxStep(0.001);
        reset();
    }

    void reset()
    {
        kinematic_.reset();
        dynamic_.reset();
        view_ = synced_ = kinematic_.state();
    }

    void step(double dt)
    {
        if (physics_ == Physics::kinematic) {
            kinematic_.state() = view_;
            kinematic_.input() = input_;
            kinematic_.step(dt);
            view_ = kinematic_.state();
        } else {
            if (view_ != synced_) dynamic_.state() = dynamic_.model().fromKinematic(view_);
            dynamic_.input() = input_;
            dynamic_.step(dt);
            view_ = dynamic_.state().head<CarModel::nx>();
        }
        synced_ = view_;
    }

    State& state() { return view_; }
    const State& state() const { return view_; }
    CarModel::Input& input() { return input_; }
    const CarModel::Input& input() const { return input_; }
    // Geometria ja kinemaattisen mallin parametrit (akseliväli, ohjausraja).
    const CarModel& model() const { return kinematic_.model(); }
    Physics physics() const { return physics_; }

    // Todellinen kiertymisnopeus [rad/s] (gyro mittaa tätä).
    double yawRate() const
    {
        if (physics_ == Physics::dynamic) return dynamic_.state()[CarDynamicsModel::yawRate];
        return view_[CarModel::v] * std::tan(view_[CarModel::steer]) / model().wheelbase;
    }
    // Takapyörien kehänopeus [m/s] (pyöräanturi mittaa tätä; luistaessa ≠ v).
    double wheelSpeed() const
    {
        return physics_ == Physics::dynamic ? dynamic_.state()[CarDynamicsModel::wheelSpeed] : view_[CarModel::v];
    }

    void setAcceleration(double acceleration) { input_[CarModel::accel] = acceleration; }
    void setSteeringRate(double rate) { input_[CarModel::steerRate] = rate; }

private:
    Physics physics_;
    s::Plant<CarModel> kinematic_;
    s::Plant<CarDynamicsModel> dynamic_;
    State view_ = State::Zero();
    State synced_ = State::Zero();  // view_ viimeisen step()-kutsun jälkeen
    CarModel::Input input_ = CarModel::Input::Zero();
};
