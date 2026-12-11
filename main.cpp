#include "src/graphics/graphics.hpp"
#include "src/simulation/simThread.hpp"

#include <memory>

int main()
{
    SimThread simThread(std::make_unique<Simulation>());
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
