#pragma once

#include "../robot/robot.hpp"
#include "../robot/controller/controller.hpp"

#include <array>
#include <memory>
#include <vector>

struct CarSnapshot {
    State state;
    std::vector<PredictedState> predictedTrajectory;
    unsigned int solverFailures = 0;
    double maxSpeed = 0.0;
    double safetyRadius = 0.0;
};

struct SimSnapshot {
    std::array<CarSnapshot, 2> cars;
    float time = 0.0f;
    double updateTimeMs = 0.0;
    double maxUpdateTimeMs = 0.0;
    unsigned int slowUpdates = 0;
    bool dynamicPhysics = false;  // Robot::Physics::dynamic
};

class Simulation {
public:
    // physics: auton fysiikka (Robot::Physics); dynamic = renkaat luistavat (lähempänä Gazeboa).
    explicit Simulation(Robot::Physics physics = Robot::Physics::kinematic);

    void update(float dt);
    void reset();

    SimSnapshot getSnapshot() const;

    Robot& getRobot() { return robots[0]; }
    const Robot& getRobot() const { return robots[0]; }

private:
    Robot::Physics physics;
    std::array<Robot, 2> robots;
    std::array<std::unique_ptr<acadosNMPC>, 2> controllers;
    std::array<double, 2> predictionTimes{};
    double time = 0.0;
};
