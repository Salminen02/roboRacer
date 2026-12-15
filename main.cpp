#include "src/graphics/graphics.hpp"
#include "src/simulation/simThread.hpp"

#include <cstring>
#include <memory>

// ./roboRacer [--dynamic]   --dynamic: renkaat luistavat (CarDynamicsModel, lähempänä Gazeboa)
int main(int argc, char** argv)
{
    Robot::Physics physics = Robot::Physics::kinematic;
    for (int i = 1; i < argc; ++i)
        if (std::strcmp(argv[i], "--dynamic") == 0) physics = Robot::Physics::dynamic;
    SimThread simThread(std::make_unique<Simulation>(physics));
    simThread.start();

    Graphics graphics(&simThread);
    graphics.initRaylib();

    while (!WindowShouldClose()) {
        if (IsKeyPressed(KEY_SPACE)) {
            simThread.togglePause();
        }
        if (IsKeyPressed(KEY_R)) {
            simThread.reset();
        }
        if (IsKeyPressed(KEY_COMMA)) {
            simThread.changeSpeed(4);
        }
        if (IsKeyPressed(KEY_PERIOD)) {
            simThread.changeSpeed(-4);
        }

        graphics.cast();
    }

    simThread.stop();
    graphics.closeRaylib();
    return 0;
}
