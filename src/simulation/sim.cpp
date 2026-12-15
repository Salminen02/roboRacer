#include "sim.hpp"
#include "../track.hpp"

#include <cmath>
#include <random>

namespace {
struct CarSettings {
    double maxSpeed;
    double progressWeight;
    double safetyRadius;
    double hardSafetyRadius;
};

constexpr std::array<CarSettings, 2> carSettings{{
    {5.2, 8.0, 0.60, 0.40},
    {5.0, 8.0, 0.60, 0.40},
}};
}

Simulation::Simulation(Robot::Physics physics) : physics(physics), robots{Robot(physics), Robot(physics)}
{
    reset();
}

void Simulation::update(float dt)
{
    constexpr std::size_t blueIndex = 0;
    constexpr std::size_t redIndex = 1;

    for (std::size_t index = 0; index < robots.size(); ++index) {
        robots[index].step(dt);
    }
    time += dt;

    auto runController = [&](std::size_t index, float stepDt, bool forceSolve) {
        const std::size_t opponentIndex = 1 - index;
        const State& opponent = robots[opponentIndex].state();
        controllers[index]->setOpponentPrediction(opponent,
                                                  controllers[opponentIndex]->getPredictedTrajectory(),
                                                  time - predictionTimes[opponentIndex]);
        const unsigned int previousSolveCount = controllers[index]->getSolveCount();
        if (forceSolve) {
            robots[index].input() = controllers[index]->solveImmediate(robots[index].state());
        } else {
            robots[index].input() = controllers[index]->control(robots[index].state(), stepDt);
        }
        if (controllers[index]->getSolveCount() != previousSolveCount) {
            predictionTimes[index] = time;
        }
        return controllers[index]->getSolveCount() != previousSolveCount;
    };

    runController(redIndex, dt, false);
    const bool blueSolved = runController(blueIndex, dt, false);

    if (blueSolved) {
        runController(redIndex, 0.0f, true);
        runController(blueIndex, 0.0f, true);
    }
}

SimSnapshot Simulation::getSnapshot() const
{
    SimSnapshot snapshot;
    snapshot.time = time;
    snapshot.dynamicPhysics = physics == Robot::Physics::dynamic;
    for (std::size_t index = 0; index < robots.size(); ++index) {
        snapshot.cars[index].state = robots[index].state();
        snapshot.cars[index].predictedTrajectory = controllers[index]->getPredictedTrajectory();
        snapshot.cars[index].solverFailures = controllers[index]->getFailureCount();
        snapshot.cars[index].maxSpeed = controllers[index]->maxSpeed;
        snapshot.cars[index].safetyRadius = controllers[index]->safetyRadius;
    }
    return snapshot;
}

void Simulation::reset()
{
    constexpr double startSeparation = 2.0;
    constexpr double startPositionVariation = 0.6;
    std::mt19937 randomGenerator(std::random_device{}());
    std::uniform_real_distribution<double> positionOffset(-startPositionVariation, startPositionVariation);
    for (std::size_t index = 0; index < robots.size(); ++index) {
        robots[index].reset();
        const track::Sample sample = track::evaluate(index * startSeparation);  // s [m]
        State& state = robots[index].state();
        state[CarModel::px] = static_cast<float>(sample.position.x + positionOffset(randomGenerator));
        state[CarModel::py] = static_cast<float>(sample.position.y + positionOffset(randomGenerator));
        state[CarModel::yaw] = static_cast<float>(std::atan2(sample.tangent.y, sample.tangent.x));
        controllers[index] = std::make_unique<acadosNMPC>(robots[index].state());
        controllers[index]->maxSpeed = carSettings[index].maxSpeed;
        controllers[index]->progressWeight = carSettings[index].progressWeight;
        controllers[index]->safetyRadius = carSettings[index].safetyRadius;
        controllers[index]->hardSafetyRadius = carSettings[index].hardSafetyRadius;
    }
    predictionTimes = {};
    time = 0.0;
}
