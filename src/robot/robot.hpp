#pragma once

#include "car_model.hpp"

#include <s/plant.hpp>

using State = CarModel::State;

// Auto = CarModel integroituna RK4:llä. Tila: state()[CarModel::v] jne.
class Robot : public s::Plant<CarModel> {
public:
    void setAcceleration(double acceleration) { input()[CarModel::accel] = acceleration; }
    void setSteeringRate(double rate) { input()[CarModel::steerRate] = rate; }
};
